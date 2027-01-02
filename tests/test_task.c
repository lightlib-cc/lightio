/*
 * test_task.c — lio_run's tasks and scopes, their waits and deadlines
 * (src/task.c).
 *
 * Each run is on a kernel of the suite's own, through the ring's seam, as
 * test_ops's and LIO-deferred-work's are, so the suite needs no io_uring:
 * it takes the ring's set-up, restrictions, enable and the check after it,
 * and maps the queues in memory of its own. The first kernel completes
 * nothing; the timed kernel (A.7's part, below) has a clock of its own,
 * waits with a timeout, and takes reads and their cancels. One test runs
 * lio_run on Linux too, where it must work or say why not.
 *
 * What it checks, as A.5's "Done when" asks:
 *   - 100,000 tasks spawn and end with no growth in memory: the process's
 *     mappings and size, from /proc/self, after the first 1,000 and after
 *     the 100,000, and the run's own counts;
 *   - a pass costs the same with 10 idle tasks and with 10,000: a pass
 *     switches into the ready task alone, by the run's counts, and the
 *     time of a pass, the least of three windows of 200,000 passes, is
 *     printed for each, and must not be twice as long with 10,000;
 *   - a scope that closes leaves no task behind, with a deadline or
 *     without, nested, cancelled, at every count of the run's.
 * And every misuse of design.md's table that A.5 brings is a death test.
 * As A.7's asks:
 *   - 10,000 deadlines in random order, sleeps' and reads', fire in
 *     order, never early, through one heap and the kernel's wait;
 *   - a completion that races its own deadline gives one result, in each
 *     order the timed kernel can give them;
 *   - lio_sleep_until, a cancel of a wait, and a run whose clock cannot
 *     be read.
 */

#include "test.h"
#include "../src/task.h"
#include <lightc/assert.h>
#include <lightc/heap.h>
#include <lightc/memory.h>
#include <lightc/print.h>
#include <lightc/signal.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

/* ===== A kernel of the suite's own =====
 *
 * It answers set-up with Linux 6.12's layout of the queues, maps them and
 * the SQEs in anonymous memory of the process's, takes the restrictions
 * and the enable, and once enabled refuses the enable with -EBADFD and
 * every other register call with -EACCES, as Linux does a restricted
 * ring. Enters submit what they are given, which in this release is
 * nothing, and complete nothing. */

#define FAKE_FD    1000   /* the first ring's fd: none of the process's */
#define FAKE_RINGS 4096

static _Atomic(bool) fake_enabled[FAKE_RINGS];   /* each ring's, by its fd */
static _Atomic(uint32_t) fake_setups, fake_enabled_rings, fake_open_rings;
static _Atomic(uint64_t) fake_allowed_ops;   /* the opcodes the last restrictions allowed */
static _Atomic(uint32_t) fake_submitted;
static uint32_t fake_sizes[FAKE_RINGS][2];   /* A.10: each ring's SQ and CQ entries, as the run asked */

static lc_sysret fake_setup(uint32_t entries, lio_uring_params *params) {
    uint32_t flags = params->flags, cq = params->cq_entries;
    lc_bytes_fill(params, 0, sizeof *params);
    params->flags = flags;
    params->sq_entries = entries;
    params->cq_entries = cq;
    params->features = 0xffff;
    params->sq_off.head = 0;
    params->sq_off.tail = 4;
    params->cq_off.head = 8;
    params->cq_off.tail = 12;
    params->sq_off.ring_mask = 16;
    params->cq_off.ring_mask = 20;
    params->sq_off.ring_entries = 24;
    params->cq_off.ring_entries = 28;
    params->sq_off.dropped = 32;
    params->sq_off.flags = 36;
    params->cq_off.flags = 40;
    params->cq_off.overflow = 44;
    params->cq_off.cqes = 64;
    params->sq_off.array = 64 + cq * (uint32_t)sizeof(lio_uring_cqe);
    uint32_t n = atomic_fetch_add(&fake_setups, 1);
    if (n >= FAKE_RINGS) return -LC_ERR_NOMEM;
    fake_sizes[n][0] = entries;
    fake_sizes[n][1] = cq;
    atomic_fetch_add(&fake_open_rings, 1);
    return FAKE_FD + (int32_t)n;
}

static lc_result_ptr fake_map(int32_t fd, size_t length, uint64_t offset) {
    void *at = lc_kernel_map_memory(NULL, length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (at == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    if (offset != LIO_IORING_OFF_SQES) {
        /* The queues' masks and counts, of the sizes the run asked for,
         * which its max_tasks gives (A.10, src/task.c) */
        uint32_t *word = at, sq = fake_sizes[fd - FAKE_FD][0], cq = fake_sizes[fd - FAKE_FD][1];
        word[16 / 4] = sq - 1;
        word[20 / 4] = cq - 1;
        word[24 / 4] = sq;
        word[28 / 4] = cq;
    }
    return lc_ok_ptr(at);
}

static void fake_unmap(void *address, size_t length) {
    (void)lc_kernel_unmap_memory(address, length);
}

static void fake_close(int32_t fd) {
    (void)fd;
    atomic_fetch_sub(&fake_open_rings, 1);
}

static lc_sysret fake_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)fd;
    (void)flags;
    atomic_fetch_add(&fake_submitted, to_submit);
    return min_complete > 0 ? -LC_ERR_INTR : (lc_sysret)to_submit;
}

static lc_sysret fake_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    _Atomic(bool) *enabled = &fake_enabled[fd - FAKE_FD];
    if (atomic_load(enabled)) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_RESTRICTIONS) {
        const lio_uring_restriction *r = arg;
        uint64_t ops = 0;
        for (uint32_t i = 0; i < nr_args; i++)
            if (r[i].opcode == LIO_IORING_RESTRICTION_SQE_OP) ops |= LIO_RING_OP(r[i].value);
        atomic_store(&fake_allowed_ops, ops);
    }
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) {
        atomic_store(enabled, true);
        atomic_fetch_add(&fake_enabled_rings, 1);
    }
    return 0;
}

static const lio_ring_kernel fake_kernel = {
    .setup = fake_setup, .enter = fake_enter, .register_ring = fake_register,
    .map = fake_map, .unmap = fake_unmap, .close = fake_close,
};

/* lio_run on the suite's kernel, with `options` or the defaults */
static lc_result run(const lio_options *options, lio_task_fn main, void *arg) {
    return lio_run_on(&fake_kernel, options, main, arg);
}

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* ===== The run ===== */

static int32_t main_ran;
static void *main_arg;

static void note_main(void *arg) {
    main_ran++;
    main_arg = arg;
}

static void test_task_run_runs_main_and_returns(void) {
    int32_t token = 7;
    lc_result r = run(NULL, note_main, &token);
    TEST_ASSERT_OK(r);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(main_ran, 1);
    TEST_ASSERT(main_arg == &token);
    /* Its ring: set up, restricted to the core's opcodes, enabled, and
     * closed by the time the run returned */
    TEST_ASSERT_EQ(atomic_load(&fake_setups), 1u);
    TEST_ASSERT_EQ(atomic_load(&fake_enabled_rings), 1u);
    TEST_ASSERT_EQ(atomic_load(&fake_open_rings), 0u);
    TEST_ASSERT_EQ(atomic_load(&fake_allowed_ops), lio_run_ops);
    TEST_ASSERT_EQ(lio_run_ops, LIO_RING_OP(LIO_IORING_OP_ASYNC_CANCEL) | LIO_RING_OP(LIO_IORING_OP_READ));
}

static void test_task_options_have_defaults_and_ranges(void) {
    lio_options d = lio_options_default();
    TEST_ASSERT_EQ(d.max_tasks, 2048u);
    TEST_ASSERT_EQ(d.max_stack_bytes, 128ull * 1024 * 1024);
    TEST_ASSERT_EQ(d.default_stack, 64u * 1024);

    lio_options bad[9];
    for (int32_t i = 0; i < 9; i++) bad[i] = d;
    bad[0].max_tasks = 0;
    bad[1].max_tasks = LIO_MAX_TASKS_LIMIT + 1;
    bad[2].max_stack_bytes = 0;
    bad[3].default_stack = 0;
    bad[4].default_stack = 1000;
    bad[5].default_stack = 32 * 1024;
    bad[6].default_stack = 2 * 1024 * 1024;
    bad[7].default_stack = LIO_STACK_16K + 1;
    bad[8].max_tasks = UINT32_MAX;
    uint32_t setups = atomic_load(&fake_setups);
    for (int32_t i = 0; i < 9; i++) TEST_ASSERT_EQ(run(&bad[i], note_main, NULL).error, LC_ERR_INVAL);
    TEST_ASSERT_EQ(run(&d, NULL, NULL).error, LC_ERR_INVAL);
    TEST_ASSERT_EQ(main_ran, 0);
    TEST_ASSERT_EQ(atomic_load(&fake_setups), setups);   /* nothing made */

    /* Each class, and the ends of the ranges, are taken */
    uint32_t classes[4] = { LIO_STACK_16K, LIO_STACK_64K, LIO_STACK_256K, LIO_STACK_1M };
    for (int32_t i = 0; i < 4; i++) {
        lio_options o = d;
        o.default_stack = classes[i];
        o.max_tasks = 1;
        TEST_ASSERT_OK(run(&o, note_main, NULL));
    }
    TEST_ASSERT_EQ(main_ran, 4);

    /* Stack bytes too few for the first task: it cannot be had */
    lio_options few = d;
    few.max_stack_bytes = 1;
    TEST_ASSERT_EQ(run(&few, note_main, NULL).error, LC_ERR_AGAIN);
    TEST_ASSERT_EQ(main_ran, 4);
    TEST_ASSERT_EQ(atomic_load(&fake_open_rings), 0u);
}

static void test_task_feature_macro(void) {
    TEST_ASSERT_EQ(LIO_HAS_TASKS, 20099);
}

static void test_task_deadlines_saturate(void) {
    int64_t before = lio_now().ns;
    TEST_ASSERT(before > 0);
    TEST_ASSERT_EQ(lio_after_ms(INT64_MAX).ns, INT64_MAX);
    TEST_ASSERT_EQ(lio_after_ns(INT64_MAX).ns, INT64_MAX);
    TEST_ASSERT_EQ(lio_after_ms(INT64_MAX / 1000000 - 1).ns, INT64_MAX);
    TEST_ASSERT_EQ(lio_after_ms(INT64_MIN).ns, 0);
    TEST_ASSERT_EQ(lio_after_ns(INT64_MIN).ns, 0);
    lio_deadline soon = lio_after_ms(1000);
    TEST_ASSERT(soon.ns >= before + 1000000000LL);
    TEST_ASSERT(soon.ns < lio_now().ns + 1001000000LL);
    TEST_ASSERT(lio_after_ms(-5).ns < lio_now().ns);
    TEST_ASSERT_EQ(LIO_NO_DEADLINE.ns, INT64_MAX);
}

/* ===== Spawning, and the order of a pass ===== */

#define LOG_MAX 64
static uint32_t order[LOG_MAX];
static uint32_t order_len;
static uint64_t order_pass[LOG_MAX];

static void logged(uint32_t id) {
    if (order_len < LOG_MAX) {
        order_pass[order_len] = lio_run_counts_now().passes;
        order[order_len++] = id;
    }
}

static void yielder(void *arg) {
    uint32_t id = (uint32_t)(uintptr_t)arg;
    for (int32_t i = 0; i < 3; i++) {
        logged(id);
        TEST_ASSERT_OK(lio_yield());
    }
}

static void three_yielders(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t id = 1; id <= 3; id++) TEST_ASSERT_OK(lio_spawn(&scope, yielder, (void *)(uintptr_t)id));
    /* Spawned, and not run yet: each runs from the next pass */
    TEST_ASSERT_EQ(order_len, 0u);
    TEST_ASSERT_EQ(lio_run_counts_now().live, 4u);
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_OK(closed);
    TEST_ASSERT_EQ(closed.value, 0);
    TEST_ASSERT_EQ(lio_run_counts_now().live, 1u);
}

/* A pass runs each task that was ready as it began once, in the order
 * they became ready: 1 2 3, then 1 2 3 again in the next pass, and so on. */
static void test_task_a_pass_runs_each_ready_task_once(void) {
    TEST_REQUIRE_OK(run(NULL, three_yielders, NULL));
    TEST_ASSERT_EQ(order_len, 9u);
    for (uint32_t i = 0; i < order_len && i < 9; i++) {
        TEST_ASSERT_EQ(order[i], i % 3 + 1);
        TEST_ASSERT_EQ(order_pass[i], order_pass[i - i % 3]);   /* the three of a round in one pass */
        if (i >= 3) TEST_ASSERT_EQ(order_pass[i], order_pass[i - 3] + 1);
    }
}

/* A task that never waits on anything but lio_yield holds the others back
 * by one pass, not for ever */
static _Atomic(int32_t) hog_rounds, other_rounds;

static void hog(void *arg) {
    (void)arg;
    while (atomic_load(&other_rounds) < 100) {
        atomic_fetch_add(&hog_rounds, 1);
        TEST_ASSERT_OK(lio_yield());
    }
}

static void other(void *arg) {
    (void)arg;
    for (int32_t i = 0; i < 100; i++) {
        /* Since the last round of this task, the hog ran once */
        int32_t before = atomic_load(&hog_rounds);
        TEST_ASSERT_OK(lio_yield());
        TEST_ASSERT(atomic_load(&hog_rounds) - before <= 1);
        atomic_fetch_add(&other_rounds, 1);
    }
}

static void hog_and_other(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, hog, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, other, NULL));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static void test_task_a_task_that_never_waits_holds_the_others_one_pass(void) {
    TEST_REQUIRE_OK(run(NULL, hog_and_other, NULL));
    TEST_ASSERT_EQ(atomic_load(&other_rounds), 100);
    TEST_ASSERT(atomic_load(&hog_rounds) >= 100 && atomic_load(&hog_rounds) <= 102);
}

/* ===== Scopes leave no task behind ===== */

#define WIDE 100
static bool ended[WIDE];

static void ends_after_its_yields(void *arg) {
    uint32_t i = (uint32_t)(uintptr_t)arg;
    for (uint32_t n = 0; n < i % 7; n++) TEST_ASSERT_OK(lio_yield());
    ended[i] = true;
}

static void spawns_wide(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t i = 0; i < WIDE; i++) TEST_ASSERT_OK(lio_spawn(&scope, ends_after_its_yields, (void *)(uintptr_t)i));
    lc_result closed = lio_scope_close(&scope, lio_after_ms(10000));
    TEST_ASSERT_OK(closed);
    TEST_ASSERT_EQ(closed.value, 0);
    for (uint32_t i = 0; i < WIDE; i++) TEST_ASSERT(ended[i]);
    lio_run_counts c = lio_run_counts_now();
    TEST_ASSERT_EQ(c.live, 1u);
    TEST_ASSERT_EQ(c.spawned, WIDE + 1u);
    TEST_ASSERT_EQ(c.ended, (uint64_t)WIDE);
    TEST_ASSERT_EQ(c.stack_bytes, (uint64_t)LIO_STACK_64K);
    TEST_ASSERT_EQ(c.deadlines, 0u);   /* its deadline left the heap with it */

    /* The scope may be opened again once closed */
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, ends_after_its_yields, (void *)(uintptr_t)0));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    /* And a close of an empty scope returns at once */
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_scope_close(&scope, lio_after_ms(-1)));
}

static void test_task_a_scope_closes_once_every_task_has_ended(void) {
    TEST_REQUIRE_OK(run(NULL, spawns_wide, NULL));
}

/* Tasks that run until cancelled: a close's deadline cancels them, the
 * close returns once they have ended, and says how many it cancelled. */
static _Atomic(int32_t) stubborn_alive, stubborn_saw_cancel;

static void until_cancelled(void *arg) {
    (void)arg;
    atomic_fetch_add(&stubborn_alive, 1);
    while (lio_yield().error == 0) { }
    /* Cancelled: every later yield says so too, and still lets the others run */
    TEST_ASSERT_EQ(lio_yield().error, LC_ERR_CANCELED);
    atomic_fetch_add(&stubborn_saw_cancel, 1);
    atomic_fetch_sub(&stubborn_alive, 1);
}

#define STUBBORN 50

static void closes_by_a_deadline(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < STUBBORN; i++) TEST_ASSERT_OK(lio_spawn(&scope, until_cancelled, NULL));
    int64_t began = lio_now().ns;
    lc_result closed = lio_scope_close(&scope, lio_after_ms(30));
    int64_t took = lio_now().ns - began;
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, STUBBORN);
    TEST_ASSERT(took >= 30 * 1000000LL);   /* never before its deadline */
    TEST_ASSERT(took < 3000 * 1000000LL);
    TEST_ASSERT_EQ(atomic_load(&stubborn_alive), 0);
    TEST_ASSERT_EQ(atomic_load(&stubborn_saw_cancel), STUBBORN);
    TEST_ASSERT_EQ(lio_run_counts_now().live, 1u);

    /* A deadline already passed cancels at once */
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, until_cancelled, NULL));
    closed = lio_scope_close(&scope, lio_after_ms(-1));
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, 1);
    TEST_ASSERT_EQ(lio_run_counts_now().live, 1u);
}

static void test_task_a_close_cancels_what_is_left_at_its_deadline(void) {
    TEST_REQUIRE_OK(run(NULL, closes_by_a_deadline, NULL));
}

/* A cancel reaches the scopes the cancelled tasks opened, and theirs: a
 * tree three deep, each task with its own scope of FAN tasks */
#define FAN 4
static _Atomic(int32_t) tree_alive, tree_cancelled_seen, tree_spawns_refused;

static void tree_node(void *arg) {
    uintptr_t depth = (uintptr_t)arg;
    atomic_fetch_add(&tree_alive, 1);
    lio_scope scope;
    lio_scope_open(&scope);
    if (depth < 2)
        for (int32_t i = 0; i < FAN; i++) TEST_ASSERT_OK(lio_spawn(&scope, tree_node, (void *)(depth + 1)));
    while (lio_yield().error == 0) { }
    atomic_fetch_add(&tree_cancelled_seen, 1);
    /* A cancelled task's scope takes no spawn */
    if (lio_spawn(&scope, tree_node, (void *)(uintptr_t)9).error == LC_ERR_CANCELED)
        atomic_fetch_add(&tree_spawns_refused, 1);
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);   /* the closer was cancelled */
    TEST_ASSERT_EQ(closed.value, depth < 2 ? FAN : 0);
    atomic_fetch_sub(&tree_alive, 1);
}

static void cancels_a_tree(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < FAN; i++) TEST_ASSERT_OK(lio_spawn(&scope, tree_node, (void *)(uintptr_t)0));
    /* Let the tree grow: FAN + FAN^2 + FAN^3 tasks */
    for (int32_t i = 0; i < 5; i++) TEST_ASSERT_OK(lio_yield());
    const int32_t all = FAN + FAN * FAN + FAN * FAN * FAN;
    TEST_ASSERT_EQ(atomic_load(&tree_alive), all);
    lio_scope_cancel(&scope);
    lio_scope_cancel(&scope);   /* again: nothing more */
    TEST_ASSERT_EQ(lio_spawn(&scope, tree_node, NULL).error, LC_ERR_CANCELED);
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, FAN);
    TEST_ASSERT_EQ(atomic_load(&tree_alive), 0);
    TEST_ASSERT_EQ(atomic_load(&tree_cancelled_seen), all);
    TEST_ASSERT_EQ(atomic_load(&tree_spawns_refused), all);
    lio_run_counts c = lio_run_counts_now();
    TEST_ASSERT_EQ(c.live, 1u);
    TEST_ASSERT_EQ(c.ended, (uint64_t)all);
}

static void test_task_a_cancel_reaches_every_scope_below(void) {
    TEST_REQUIRE_OK(run(NULL, cancels_a_tree, NULL));
}

/* A spawn into a scope whose close has begun is refused, from a task of
 * that scope */
static lio_scope *closing_scope;
static int32_t late_spawn_error = -1;

static void nothing(void *arg) {
    (void)arg;
}

static void spawns_late(void *arg) {
    (void)arg;
    TEST_ASSERT_OK(lio_yield());   /* the closer is in its close by now */
    late_spawn_error = lio_spawn(closing_scope, nothing, NULL).error;
}

static void closes_while_spawned_into(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    closing_scope = &scope;
    TEST_ASSERT_OK(lio_spawn(&scope, spawns_late, NULL));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static void test_task_no_spawn_into_a_scope_being_closed(void) {
    TEST_REQUIRE_OK(run(NULL, closes_while_spawned_into, NULL));
    TEST_ASSERT_EQ(late_spawn_error, LC_ERR_CANCELED);
}

/* ===== Caps and classes ===== */

static void spawns_to_the_caps(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    /* max_tasks 4: the first task and three more */
    for (int32_t i = 0; i < 3; i++) TEST_ASSERT_OK(lio_spawn_sized(&scope, ends_after_its_yields, (void *)(uintptr_t)1, 1));
    lio_run_counts before = lio_run_counts_now();
    TEST_ASSERT_EQ(lio_spawn_sized(&scope, nothing, NULL, 1).error, LC_ERR_AGAIN);
    lio_run_counts after = lio_run_counts_now();
    TEST_ASSERT_EQ(after.live, before.live);           /* nothing made */
    TEST_ASSERT_EQ(after.mapped_bytes, before.mapped_bytes);
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    /* Once they have ended, a spawn succeeds again; and the stack bytes'
     * cap: of 120 KiB, 64 KiB are the first task's, so a 64 KiB stack
     * does not fit, and two of 16 KiB do, but not a 64 KiB one then */
    lio_scope_open(&scope);
    TEST_ASSERT_EQ(lio_spawn(&scope, nothing, NULL).error, LC_ERR_AGAIN);
    TEST_ASSERT_OK(lio_spawn_sized(&scope, nothing, NULL, LIO_STACK_16K));
    TEST_ASSERT_OK(lio_spawn_sized(&scope, nothing, NULL, LIO_STACK_16K));
    TEST_ASSERT_EQ(lio_spawn_sized(&scope, nothing, NULL, LIO_STACK_64K).error, LC_ERR_AGAIN);
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    /* The arguments */
    lio_scope_open(&scope);
    TEST_ASSERT_EQ(lio_spawn_sized(&scope, nothing, NULL, 0).error, LC_ERR_INVAL);
    TEST_ASSERT_EQ(lio_spawn_sized(&scope, nothing, NULL, LIO_STACK_1M + 1).error, LC_ERR_INVAL);
    TEST_ASSERT_EQ(lio_spawn(&scope, NULL, NULL).error, LC_ERR_INVAL);
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_EQ(lio_run_counts_now().spawned, 6u);
}

static void test_task_spawn_refuses_at_each_cap(void) {
    lio_options o = lio_options_default();
    o.max_tasks = 4;
    o.max_stack_bytes = LIO_STACK_64K + 3 * LIO_STACK_16K + 8 * 1024;
    TEST_REQUIRE_OK(run(&o, spawns_to_the_caps, NULL));
}

static size_t seen_usable[8];
static uintptr_t seen_low[8], seen_local[8];

static void notes_its_stack(void *arg) {
    uint32_t i = (uint32_t)(uintptr_t)arg;
    void *low;
    size_t usable;
    lio_task_stack(&low, &usable);
    int32_t local = 0;
    seen_usable[i] = usable;
    seen_low[i] = (uintptr_t)low;
    seen_local[i] = (uintptr_t)&local;
}

static void spawns_each_class(void *arg) {
    (void)arg;
    static const size_t asked[7] = { 1, LIO_STACK_16K, LIO_STACK_16K + 1, LIO_STACK_64K, 100000,
                                     LIO_STACK_256K + 1, LIO_STACK_1M };
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t i = 0; i < 7; i++) TEST_ASSERT_OK(lio_spawn_sized(&scope, notes_its_stack, (void *)(uintptr_t)i, asked[i]));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static void test_task_stacks_come_in_classes(void) {
    TEST_REQUIRE_OK(run(NULL, spawns_each_class, NULL));
    size_t page = lc_runtime_page_size();
    const size_t want[7] = { LIO_STACK_16K, LIO_STACK_16K, LIO_STACK_64K, LIO_STACK_64K, LIO_STACK_256K,
                             LIO_STACK_1M, LIO_STACK_1M };
    for (int32_t i = 0; i < 7; i++) {
        TEST_ASSERT_EQ(seen_usable[i], (want[i] + page - 1) / page * page);
        TEST_ASSERT(seen_local[i] > seen_low[i] && seen_local[i] < seen_low[i] + seen_usable[i]);
    }
}

/* The guard: 64 KiB below each stack, where any access faults */
static uintptr_t guard_offset;

static void touches_its_guard(void *arg) {
    (void)arg;
    void *low;
    size_t usable;
    lio_task_stack(&low, &usable);
    TEST_EXPECT_SIGNAL(LC_SIGSEGV);
    *(volatile uint8_t *)((uintptr_t)low - guard_offset) = 1;
}

static void spawns_a_toucher(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn_sized(&scope, touches_its_guard, NULL, LIO_STACK_16K));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_task_the_byte_below_a_stack_faults(void) {
    guard_offset = 1;
    (void)run(NULL, spawns_a_toucher, NULL);
}

static void test_task_the_bottom_of_the_guard_faults(void) {
    guard_offset = LIO_STACK_GUARD;
    (void)run(NULL, spawns_a_toucher, NULL);
}

/* An overflow faults on the guard, as the frames grow, whatever their size */
/* Frames the compiler cannot fold away: each is written through a pointer
 * it must assume escapes */
static volatile uint8_t *volatile escaped;

[[gnu::noinline]] static void touch(volatile uint8_t *frame, size_t size) {
    frame[0] = 1;
    frame[size - 1] = 1;
    escaped = frame;
}

[[gnu::noinline]] static uint64_t recurse(uint64_t n) {
    volatile uint8_t frame[1024];
    touch(frame, sizeof frame);
    return n == 0 ? frame[0] : recurse(n - 1) + frame[1023];
}

[[gnu::noinline]] static uint64_t big_frame(void) {
    volatile uint8_t frame[96 * 1024];
    touch(frame, sizeof frame);
    return frame[0];
}

static void overflows(void *arg) {
    TEST_EXPECT_SIGNAL(LC_SIGSEGV);
    if (arg) (void)big_frame();
    else (void)recurse(1000000);
}

static void spawns_an_overflow(void *arg) {
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn_sized(&scope, overflows, arg, LIO_STACK_16K));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_task_a_deep_recursion_faults_on_the_guard(void) {
    (void)run(NULL, spawns_an_overflow, NULL);
}

static void test_task_a_frame_larger_than_the_guard_faults(void) {
    (void)run(NULL, spawns_an_overflow, (void *)1);
}

/* A build without NDEBUG measures how deep each stack went */
static void goes_40k_deep(void *arg) {
    (void)arg;
    volatile uint8_t frame[40000];
    for (size_t i = 0; i < sizeof frame; i += 64) frame[i] = 1;
    frame[0] = 1;
}

static uint64_t deepest_seen[LIO_STACK_CLASSES];

static void measures_depth(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, goes_40k_deep, NULL));
    TEST_ASSERT_OK(lio_spawn_sized(&scope, nothing, NULL, LIO_STACK_16K));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    for (int32_t c = 0; c < LIO_STACK_CLASSES; c++) deepest_seen[c] = lio_run_counts_now().deepest[c];
}

static void test_task_a_debug_build_measures_how_deep_each_stack_went(void) {
    TEST_REQUIRE_OK(run(NULL, measures_depth, NULL));
#ifndef NDEBUG
    TEST_ASSERT(deepest_seen[1] >= 40000 && deepest_seen[1] < LIO_STACK_64K);
    TEST_ASSERT(deepest_seen[0] > 0 && deepest_seen[0] < 4096);
#else
    for (int32_t c = 0; c < LIO_STACK_CLASSES; c++) TEST_ASSERT_EQ(deepest_seen[c], 0u);
#endif
    say("  deepest: 16 KiB class ");
    lc_print_unsigned(TEST_FD, deepest_seen[0]);
    say(", 64 KiB class ");
    lc_print_unsigned(TEST_FD, deepest_seen[1]);
    say("\n");
}

/* ===== 100,000 tasks, no growth ===== */

/* The process's mappings and their size in pages, from /proc/self/maps,
 * and its resident pages, from /proc/self/statm. An emulator of another
 * machine, as qemu-aarch64, gives the program's own maps, but statm is
 * its own, with its translations: `native` says statm's size is that of
 * the maps, and so that its resident count is the program's. */
typedef struct {
    uint64_t size, resident, mappings;
    bool native;
} footprint;

static uint64_t read_hex(const char *text, size_t *at, size_t len) {
    uint64_t n = 0;
    for (; *at < len; (*at)++) {
        char c = text[*at];
        if (c >= '0' && c <= '9') n = n * 16 + (uint64_t)(c - '0');
        else if (c >= 'a' && c <= 'f') n = n * 16 + (uint64_t)(c - 'a' + 10);
        else break;
    }
    if (*at < len) (*at)++;
    return n;
}

static uint64_t read_number(const char *text, size_t *at, size_t len) {
    uint64_t n = 0;
    while (*at < len && text[*at] >= '0' && text[*at] <= '9') n = n * 10 + (uint64_t)(text[(*at)++] - '0');
    if (*at < len) (*at)++;
    return n;
}

static footprint measure(void) {
    footprint f = { 0, 0, 0, false };
    static char buf[1 << 16];
    uint64_t statm_size = 0;
    lc_sysret fd = lc_kernel_open_file("/proc/self/statm", O_RDONLY | O_CLOEXEC, 0);
    if (fd >= 0) {
        lc_sysret n = lc_kernel_read_bytes((int32_t)fd, buf, sizeof buf);
        size_t at = 0, len = n > 0 ? (size_t)n : 0;
        statm_size = read_number(buf, &at, len);
        f.resident = read_number(buf, &at, len);
        lc_kernel_close_file((int32_t)fd);
    }
    /* All of maps in one buffer, then each line's "start-end" */
    size_t len = 0;
    fd = lc_kernel_open_file("/proc/self/maps", O_RDONLY | O_CLOEXEC, 0);
    if (fd >= 0) {
        for (;;) {
            lc_sysret n = lc_kernel_read_bytes((int32_t)fd, buf + len, sizeof buf - len);
            if (n <= 0) break;
            len += (size_t)n;
        }
        lc_kernel_close_file((int32_t)fd);
    }
    TEST_ASSERT(len < sizeof buf);
    uint64_t bytes = 0;
    for (size_t at = 0; at < len;) {
        uint64_t start = read_hex(buf, &at, len), end = read_hex(buf, &at, len);
        bytes += end - start;
        f.mappings++;
        while (at < len && buf[at] != '\n') at++;
        at++;
    }
    f.size = bytes / lc_runtime_page_size();
    f.native = statm_size <= f.size && f.size - statm_size <= 1;   /* x86_64's [vsyscall] is in maps only */
    return f;
}

#define CHURN_ROUNDS 100
#define CHURN_WIDE   1000
static footprint churn_first, churn_last;
static lio_run_counts churn_counts_first, churn_counts_last;

static void yields_once(void *arg) {
    (void)arg;
    TEST_ASSERT_OK(lio_yield());
}

static void churns(void *arg) {
    (void)arg;
    for (int32_t round = 0; round < CHURN_ROUNDS; round++) {
        lio_scope scope;
        lio_scope_open(&scope);
        for (int32_t i = 0; i < CHURN_WIDE; i++) TEST_ASSERT_OK(lio_spawn(&scope, yields_once, NULL));
        TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
        if (round == 0) {
            churn_first = measure();
            churn_counts_first = lio_run_counts_now();
        }
    }
    churn_last = measure();
    churn_counts_last = lio_run_counts_now();
}

static void say_footprint(const char *what, footprint f) {
    say(what);
    say(": size ");
    lc_print_unsigned(TEST_FD, f.size);
    say(" pages, resident ");
    lc_print_unsigned(TEST_FD, f.resident);
    say(" pages, mappings ");
    lc_print_unsigned(TEST_FD, f.mappings);
    say("\n");
}

static void test_task_100000_tasks_spawn_and_end_with_no_growth(void) {
    /* A run first, so that lightc's heap has the blocks a run takes, and
     * keeps them as it does what it frees */
    TEST_REQUIRE_OK(run(NULL, yields_once, NULL));
    footprint before = measure();
    TEST_REQUIRE_OK(run(NULL, churns, NULL));
    footprint after = measure();
    say_footprint("  before the run", before);
    say_footprint("  after 1,000 tasks", churn_first);
    say_footprint("  after 100,000 tasks", churn_last);
    say_footprint("  after the run", after);
    TEST_ASSERT_EQ(churn_counts_last.spawned, (uint64_t)CHURN_ROUNDS * CHURN_WIDE + 1);
    TEST_ASSERT_EQ(churn_counts_last.ended, (uint64_t)CHURN_ROUNDS * CHURN_WIDE);
    TEST_ASSERT_EQ(churn_counts_last.live, 1u);
    /* The records reused: never more taken than were alive at once */
    TEST_ASSERT_EQ(churn_counts_last.records_used, CHURN_WIDE + 1u);
    TEST_ASSERT_EQ(churn_counts_last.most_live, CHURN_WIDE + 1u);
    TEST_ASSERT_EQ(churn_counts_last.mapped_bytes, churn_counts_first.mapped_bytes);
    TEST_ASSERT_EQ(churn_counts_last.stack_bytes, (uint64_t)LIO_STACK_64K);
    /* The process: as large after 100,000 tasks as after the first 1,000,
     * with as many mappings, and as large after the run as before it */
    TEST_ASSERT_EQ(churn_last.size, churn_first.size);
    TEST_ASSERT_EQ(churn_last.mappings, churn_first.mappings);
    if (churn_first.native && churn_last.native) TEST_ASSERT(churn_last.resident <= churn_first.resident + 4);
    else say("  resident pages not the program's (an emulator's statm): not compared\n");
    TEST_ASSERT_EQ(after.size, before.size);
    TEST_ASSERT_EQ(after.mappings, before.mappings);
}

/* ===== A pass costs the same with 10 idle tasks and with 10,000 =====
 *
 * The idle tasks are a chain: each opens a scope, spawns the next into it,
 * and waits in its close; the last spawns the pacer, the one task that is
 * ready, which yields PACES times in each of three windows. Each yield is
 * a pass: by the run's counts, each pass of a window switched into one
 * task, the pacer, and the time of a pass is the least of the three. */

#define PACES 200000
static uint32_t chain_idle;
static int64_t pass_ns;
static uint64_t window_passes, window_ran, idle_seen;

static void pacer(void *arg) {
    (void)arg;
    for (int32_t i = 0; i < 1000; i++) TEST_ASSERT_OK(lio_yield());
    pass_ns = INT64_MAX;
    idle_seen = lio_run_counts_now().live - 1;
    for (int32_t w = 0; w < 3; w++) {
        lio_run_counts a = lio_run_counts_now();
        int64_t began = lio_now().ns;
        for (int32_t i = 0; i < PACES; i++) (void)lio_yield();
        int64_t took = lio_now().ns - began;
        lio_run_counts b = lio_run_counts_now();
        if (took < pass_ns) pass_ns = took;
        window_passes = b.passes - a.passes;
        window_ran = b.ran - a.ran;
    }
}

static void chain_link(void *arg) {
    uint32_t level = (uint32_t)(uintptr_t)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    if (level + 1 < chain_idle)
        TEST_ASSERT_OK(lio_spawn_sized(&scope, chain_link, (void *)(uintptr_t)(level + 1), LIO_STACK_16K));
    else
        TEST_ASSERT_OK(lio_spawn_sized(&scope, pacer, NULL, LIO_STACK_16K));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static int64_t pass_cost_with(uint32_t idle) {
    chain_idle = idle;   /* the first task is the chain's first link */
    lio_options o = lio_options_default();
    o.max_tasks = idle + 8;
    o.max_stack_bytes = (uint64_t)(idle + 8) * LIO_STACK_64K;
    o.default_stack = LIO_STACK_16K;
    lc_result r = run(&o, chain_link, (void *)(uintptr_t)0);
    TEST_ASSERT_OK(r);
    TEST_ASSERT_EQ(idle_seen, (uint64_t)idle);
    TEST_ASSERT_EQ(window_passes, (uint64_t)PACES);
    TEST_ASSERT_EQ(window_ran, (uint64_t)PACES);   /* the pacer alone, each pass */
    say("  ");
    lc_print_unsigned(TEST_FD, idle);
    say(" idle tasks: ");
    lc_print_unsigned(TEST_FD, (uint64_t)pass_ns / (PACES / 1000));
    say(" ps a pass\n");
    return pass_ns;
}

static void test_task_a_pass_costs_the_same_with_10_or_10000_idle_tasks(void) {
    int64_t few = pass_cost_with(10);
    int64_t many = pass_cost_with(10000);
    TEST_ASSERT(many < 2 * few);
}

/* ===== Runs on two threads at once ===== */

static _Atomic(int32_t) thread_tasks_ended;

static void counts_end(void *arg) {
    (void)arg;
    for (int32_t i = 0; i < 10; i++) TEST_ASSERT_OK(lio_yield());
    atomic_fetch_add(&thread_tasks_ended, 1);
}

static void spawns_200(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < 200; i++) TEST_ASSERT_OK(lio_spawn_sized(&scope, counts_end, NULL, LIO_STACK_16K));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static int32_t runs_on_a_thread(void *arg) {
    (void)arg;
    return (int32_t)run(NULL, spawns_200, NULL).error;
}

static void test_task_two_threads_run_a_loop_each(void) {
    lc_thread a, b;
    TEST_REQUIRE_OK(lc_thread_create(&a, runs_on_a_thread, NULL));
    TEST_REQUIRE_OK(lc_thread_create(&b, runs_on_a_thread, NULL));
    lc_thread_join(&a);
    lc_thread_join(&b);
    TEST_ASSERT_EQ(atomic_load(&thread_tasks_ended), 400);
    TEST_ASSERT_EQ(atomic_load(&fake_open_rings), 0u);
}

/* ===== On Linux ===== */

static int32_t linux_ran;

static void linux_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, yields_once, NULL));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    /* A.7: a sleep, which waits in the kernel with its deadline as the
     * wait's timeout (IORING_ENTER_EXT_ARG) */
    lio_deadline by = lio_after_ms(5);
    TEST_ASSERT_OK(lio_sleep_until(by));
    TEST_ASSERT(lc_time_now_monotonic() >= by.ns);
    TEST_ASSERT(lio_run_counts_now().enters >= 1);
    linux_ran = 1;
}

/* lio_run on the kernel's own io_uring: it runs, or says why it cannot */
static void test_task_run_on_linux_runs_or_says_why_not(void) {
    lc_result r = lio_run(NULL, linux_main, NULL);
    if (r.error == 0) {
        TEST_ASSERT_EQ(linux_ran, 1);
    } else {
        say("  lio_run on Linux: ");
        lc_print_signed(TEST_FD, r.error);
        say("\n");
        TEST_ASSERT(r.error == LC_ERR_NOSYS || r.error == LC_ERR_PERM || r.error == LC_ERR_OPNOTSUPP);
        TEST_ASSERT_EQ(linux_ran, 0);
    }
}

/* ===== Misuse: each a death test, by lc_panic's SIGABRT ===== */

static void dies(void) {
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
}

static lio_scope misuse_scope;

static void test_task_spawn_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_spawn(&misuse_scope, nothing, NULL);
}

static void test_task_scope_open_outside_a_task_stops_the_program(void) {
    dies();
    lio_scope_open(&misuse_scope);
}

static void test_task_scope_close_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_scope_close(&misuse_scope, LIO_NO_DEADLINE);
}

static void test_task_scope_cancel_outside_a_task_stops_the_program(void) {
    dies();
    lio_scope_cancel(&misuse_scope);
}

static void test_task_yield_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_yield();
}

/* From another thread, while the run goes */
static int32_t yields_from_a_thread(void *arg) {
    (void)arg;
    (void)lio_yield();
    return 0;
}

static void starts_a_thread_that_yields(void *arg) {
    (void)arg;
    lc_thread thread;
    TEST_ASSERT_OK(lc_thread_create(&thread, yields_from_a_thread, NULL));
    lc_thread_join(&thread);
}

static void test_task_yield_from_another_thread_stops_the_program(void) {
    dies();
    (void)run(NULL, starts_a_thread_that_yields, NULL);
}

/* After the run, with a scope a task opened in it */
static void opens_and_closes_misuse_scope(void *arg) {
    (void)arg;
    lio_scope_open(&misuse_scope);
    TEST_ASSERT_OK(lio_scope_close(&misuse_scope, LIO_NO_DEADLINE));
}

static void test_task_spawn_after_the_run_stops_the_program(void) {
    TEST_REQUIRE_OK(run(NULL, opens_and_closes_misuse_scope, NULL));
    dies();
    (void)lio_spawn(&misuse_scope, nothing, NULL);
}

static void runs_again(void *arg) {
    (void)arg;
    (void)run(NULL, nothing, NULL);
}

static void test_task_run_inside_a_task_stops_the_program(void) {
    dies();
    (void)run(NULL, runs_again, NULL);
}

static void leaves_a_scope_open(void *arg) {
    (void)arg;
    lio_scope_open(&misuse_scope);
}

static void test_task_a_task_that_ends_with_a_scope_open_stops_the_program(void) {
    dies();
    (void)run(NULL, leaves_a_scope_open, NULL);
}

static void closes_out_of_order(void *arg) {
    (void)arg;
    lio_scope outer, inner;
    lio_scope_open(&outer);
    lio_scope_open(&inner);
    (void)lio_scope_close(&outer, LIO_NO_DEADLINE);
}

static void test_task_a_scope_closed_out_of_order_stops_the_program(void) {
    dies();
    (void)run(NULL, closes_out_of_order, NULL);
}

static void closes_its_parents_scope(void *arg) {
    (void)lio_scope_close(arg, LIO_NO_DEADLINE);
}

static void lets_a_child_close(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, closes_its_parents_scope, &scope));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_task_a_scope_closed_by_another_task_stops_the_program(void) {
    dies();
    (void)run(NULL, lets_a_child_close, NULL);
}

static void spawns_into_a_zeroed_scope(void *arg) {
    (void)arg;
    lio_scope scope = { { 0, 0, 0, 0 } };
    (void)lio_spawn(&scope, nothing, NULL);
}

static void test_task_a_scope_never_opened_stops_the_program(void) {
    dies();
    (void)run(NULL, spawns_into_a_zeroed_scope, NULL);
}

static void spawns_after_the_close(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    (void)lio_spawn(&scope, nothing, NULL);
}

static void test_task_a_scope_used_after_its_close_stops_the_program(void) {
    dies();
    (void)run(NULL, spawns_after_the_close, NULL);
}

static void closes_twice(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_task_a_scope_closed_twice_stops_the_program(void) {
    dies();
    (void)run(NULL, closes_twice, NULL);
}

static void opens_twice(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    lio_scope_open(&scope);
}

static void test_task_a_scope_opened_twice_stops_the_program(void) {
    dies();
    (void)run(NULL, opens_twice, NULL);
}

/* A scope copied elsewhere is not the scope: its check word names its
 * address */
static void spawns_into_a_copy(void *arg) {
    (void)arg;
    lio_scope scope, copy;
    lio_scope_open(&scope);
    lc_bytes_copy(&copy, &scope, sizeof copy);
    (void)lio_spawn(&copy, nothing, NULL);
}

static void test_task_a_copied_scope_stops_the_program(void) {
    dies();
    (void)run(NULL, spawns_into_a_copy, NULL);
}

/* A scope whose frame returned while it was open: its tasks would end
 * into another frame's memory */
static lio_scope *returned_scope;

[[gnu::noinline]] static void opens_in_a_frame_that_returns(void) {
    lio_scope scope;
    lio_scope_open(&scope);
    lio_scope *kept = &scope;
    __asm__("" : "+r"(kept));   /* kept past the frame, on purpose */
    returned_scope = kept;
}

[[gnu::noinline]] static void spawns_into_the_returned_frame(void) {
    (void)lio_spawn(returned_scope, nothing, NULL);
}

static void uses_a_returned_frame(void *arg) {
    (void)arg;
    opens_in_a_frame_that_returns();
    spawns_into_the_returned_frame();
}

static void test_task_a_scope_in_a_frame_that_returned_stops_the_program(void) {
    dies();
    (void)run(NULL, uses_a_returned_frame, NULL);
}

/* The same once the frames of later calls have written over the scope:
 * where a scope lies tells that its frame returned, not what is left of
 * it. The frame that returns is some 2 kB down the stack, further than
 * the frames of lio_spawn reach, so that the scope's first word, where
 * its check word is, stays as it was; the other words are written here,
 * in a frame above, with no call, whose own frame would lie over them. A
 * spawn that returns took the scope for an open one, and the test then
 * ends otherwise than by the panic it is to end by, which a task that
 * ends with a scope open would raise too. */
[[gnu::noinline]] static void opens_far_down_in_a_frame_that_returns(void) {
    volatile uint8_t gap[2048];
    gap[0] = 1;
    opens_in_a_frame_that_returns();
    gap[sizeof gap - 1] = gap[0];   /* after the call, which is then no tail call */
}

static void uses_a_returned_frame_written_over(void *arg) {
    (void)arg;
    opens_far_down_in_a_frame_that_returns();
    volatile uint64_t *words = (volatile uint64_t *)returned_scope;
    for (size_t i = 1; i < sizeof(lio_scope) / sizeof(uint64_t); i++) words[i] = ~(uint64_t)0;
    (void)lio_spawn(returned_scope, nothing, NULL);
    lc_kernel_exit(1);
}

static void test_task_a_scope_in_a_returned_frame_that_was_written_over_stops_the_program(void) {
    dies();
    (void)run(NULL, uses_a_returned_frame_written_over, NULL);
}

/* ===== The record of a task's operation: invariants 2.1, 2.3 and 6.4 =====
 *
 * These give a task a record of the run's table by hand, as a module may,
 * and move it on with the table's own calls, as the run's completions do
 * (lio_task_wait_op, below, submits one). */

static uint32_t a_record(lio_ops *ops, uint32_t owner) {
    lio_op_ask ask = { .kind = LIO_OP_TASK, .owner = owner, .opcode = LIO_IORING_OP_READ, .shape = LIO_OP_ONCE,
                       .asked = 8, .deadline = INT64_MAX };
    uint32_t index = lio_ops_alloc(ops, &ask);
    lio_ops_submitted(ops, index);
    return index;
}

static void completes(lio_ops *ops, uint32_t index, bool last) {
    lio_uring_cqe cqe = { .user_data = lio_ops_user_data(ops, index), .res = 4, .flags = 0 };
    lio_op_event e = lio_ops_complete(ops, &cqe);
    TEST_ASSERT_EQ(e.last, last);
}

static void holds_until_done(void *arg) {
    (void)arg;
    lio_ops *ops = lio_run_table();
    uint32_t index = a_record(ops, lio_task_index());
    lio_task_hold(index);
    completes(ops, index, true);
    TEST_ASSERT_OK(lio_yield());   /* DONE, nothing due: it may resume */
    TEST_ASSERT_EQ(lio_task_let_go(), index);
    TEST_ASSERT_EQ(lio_ops_record(ops, index)->result, 4);
    lio_ops_free(ops, index);
}

static lio_task_fn holder;

static void spawns_holder(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, holder, NULL));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_task_a_task_resumes_once_its_operation_is_done(void) {
    holder = holds_until_done;
    TEST_REQUIRE_OK(run(NULL, spawns_holder, NULL));
}

static void resumes_in_flight(void *arg) {
    (void)arg;
    lio_ops *ops = lio_run_table();
    lio_task_hold(a_record(ops, lio_task_index()));
    dies();
    (void)lio_yield();
}

static void test_task_a_resume_with_a_completion_due_stops_the_program(void) {
    holder = resumes_in_flight;
    (void)run(NULL, spawns_holder, NULL);
}

static void resumes_with_a_cancel_due(void *arg) {
    (void)arg;
    lio_ops *ops = lio_run_table();
    uint32_t index = a_record(ops, lio_task_index());
    lio_task_hold(index);
    lio_ops_cancelled(ops, index);
    completes(ops, index, false);   /* its own, with the cancel's still due */
    dies();
    (void)lio_yield();
}

static void test_task_a_resume_with_a_cancel_due_stops_the_program(void) {
    holder = resumes_with_a_cancel_due;
    (void)run(NULL, spawns_holder, NULL);
}

static void holds_two(void *arg) {
    (void)arg;
    lio_ops *ops = lio_run_table();
    lio_task_hold(a_record(ops, lio_task_index()));
    dies();
    lio_task_hold(a_record(ops, lio_task_index()));
}

static void test_task_a_second_operation_of_a_task_stops_the_program(void) {
    holder = holds_two;
    (void)run(NULL, spawns_holder, NULL);
}

static void holds_anothers(void *arg) {
    (void)arg;
    lio_ops *ops = lio_run_table();
    dies();
    lio_task_hold(a_record(ops, lio_task_index() + 1));
}

static void test_task_a_record_of_another_task_stops_the_program(void) {
    holder = holds_anothers;
    (void)run(NULL, spawns_holder, NULL);
}

static void ends_holding(void *arg) {
    (void)arg;
    lio_ops *ops = lio_run_table();
    lio_task_hold(a_record(ops, lio_task_index()));
    dies();
}

static void test_task_a_task_that_ends_with_an_operation_stops_the_program(void) {
    holder = ends_holding;
    (void)run(NULL, spawns_holder, NULL);
}

/* ===== Deadlines and timers (A.7) =====
 *
 * A second kernel of the suite's own, the timed kernel: one ring at a time,
 * its queues and SQEs in the suite's memory, and a clock of its own, which
 * moves only as the run waits in the kernel, by `drift` at most as it is
 * read, or as a test moves it. It takes the enter with a timeout
 * (IORING_ENTER_EXT_ARG, through the seam's enter_timed), reads, and
 * cancels:
 *   - a read on fd TK_FD + k completes as plan k says: at its time `at`,
 *     with `res`, or never; posted when its time comes as an enter waits
 *     or submits it, else held as deferred work (IORING_SQ_TASKRUN set)
 *     until an enter runs it;
 *   - a cancel of a pending read cuts it, -ECANCELED, and gives 0, in an
 *     order of the seed's; or, as its plan's `on_cancel` says, the read
 *     completes as the cancel comes: held, the cancel giving -EALREADY, or
 *     with `res`, a count it moved or an error of its own. A cancel of a
 *     read held gives -EALREADY, of one posted -ENOENT;
 *   - a wait ends at the first of the next read's time and the timeout's
 *     end, which may be late by `late` at most, as a kernel's timer may be,
 *     never early; at one instant, the completion or the timeout first, as
 *     `tie` says, and a completion due as the timeout ended it is held.
 * It records what it saw: each read's submission and its cancel's, with
 * the clock as each came, the order of the cancels, and each wait. */

#define TK_RING_FD 2999
#define TK_FD      3000            /* a read's fd: TK_FD + its plan */
#define TK_PLANS   1100
#define TK_SQ      512             /* the most entries of a run's queues (A.10: its max_tasks gives them) */
#define TK_CQ      65536
#define TK_START   1000000000000LL  /* the clock as each run begins: 1,000 s */
#define TK_NEVER   INT64_MAX

enum { TK_CUT = 0, TK_HELD, TK_PARTIAL };                         /* a plan's on_cancel */
/* A.6: a read that its cancel cannot stop: -EALREADY, and the read goes on,
 * to its time, or for ever */
#define TK_IGNORED 3
enum { TK_NONE = 0, TK_PENDING, TK_HELD_NOW, TK_POSTED };         /* where a read is */
enum { TK_TIE_RANDOM = 0, TK_COMPLETION_FIRST, TK_TIMEOUT_FIRST };

typedef struct {
    int64_t  at;
    int32_t  res;
    uint8_t  on_cancel;
    uint8_t  where;
    uint64_t user_data;
    int64_t  submitted_at, cancelled_at;
    int32_t  cancel_res;
} tk_plan;

static struct {
    lio_uring_params report;
    bool             open, enabled, clock_fails, no_ext_arg;
    uint8_t          tie;
    int64_t          now, late, drift;
    uint64_t         rng;
    int32_t          eintr_left;    /* waits that end at once with -EINTR, the clock unmoved */
    int32_t          wait_error;    /* a wait's -errno, other than those, when not 0 */
    uint32_t         sq, cq;        /* A.10: the ring's entries, as the run asked */
    tk_plan          plan[TK_PLANS];
    uint32_t         pending, timed_pending;
    lio_uring_cqe    held[2 * TK_PLANS];
    uint32_t         held_count;
    uint32_t         cancel_order[TK_PLANS];
    uint32_t         cancels;
    uint64_t         sqes, enters, timed_enters, waits, forever, enoent, ealready, closes;
    int64_t          last_timeout;
    const char      *failed;
} tk;

static _Alignas(64) uint8_t tk_queues[64 + TK_CQ * 16 + TK_SQ * 4];
static lio_uring_sqe tk_sqes[TK_SQ];

static void tk_fail(const char *why) {
    if (tk.failed == NULL) tk.failed = why;
}

static uint64_t tk_random(void) {
    uint64_t z = (tk.rng += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static uint32_t *tk_field(uint32_t offset) {
    return (uint32_t *)(tk_queues + offset);
}

static void tk_reset(uint64_t seed) {
    lc_bytes_fill(&tk, 0, sizeof tk);
    tk.now = TK_START;
    tk.rng = seed;
    for (uint32_t k = 0; k < TK_PLANS; k++) tk.plan[k].at = TK_NEVER;
}

static void tk_post(uint64_t user_data, int32_t res) {
    uint32_t *tail = tk_field(tk.report.cq_off.tail);
    uint32_t head = __atomic_load_n(tk_field(tk.report.cq_off.head), __ATOMIC_ACQUIRE);
    if (*tail - head >= tk.cq) {
        tk_fail("the completion queue overflowed");
        return;
    }
    lio_uring_cqe *cqes = (lio_uring_cqe *)(tk_queues + tk.report.cq_off.cqes);
    cqes[*tail & (tk.cq - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(tail, *tail + 1, __ATOMIC_RELEASE);
}

static bool tk_waiting(void) {
    return __atomic_load_n(tk_field(tk.report.cq_off.tail), __ATOMIC_ACQUIRE) !=
           __atomic_load_n(tk_field(tk.report.cq_off.head), __ATOMIC_ACQUIRE);
}

/* A completion held as deferred work, which the next enter runs */
static void tk_hold(uint64_t user_data, int32_t res) {
    tk.held[tk.held_count++] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_or_fetch(tk_field(tk.report.sq_off.flags), LIO_IORING_SQ_TASKRUN, __ATOMIC_RELEASE);
}

static void tk_run_held(void) {
    for (uint32_t i = 0; i < tk.held_count; i++) tk_post(tk.held[i].user_data, tk.held[i].res);
    for (uint32_t k = 0; k < TK_PLANS; k++)
        if (tk.held_count > 0 && tk.plan[k].where == TK_HELD_NOW) tk.plan[k].where = TK_POSTED;
    tk.held_count = 0;
    __atomic_and_fetch(tk_field(tk.report.sq_off.flags), ~LIO_IORING_SQ_TASKRUN, __ATOMIC_RELEASE);
}

/* The read of plan k completes with `res`: posted, or held */
static void tk_complete(uint32_t k, int32_t res, bool held) {
    tk_plan *p = &tk.plan[k];
    if (p->at != TK_NEVER) tk.timed_pending--;
    tk.pending--;
    p->where = held ? TK_HELD_NOW : TK_POSTED;
    if (held) tk_hold(p->user_data, res);
    else tk_post(p->user_data, res);
}

/* Each pending read whose time has come */
static void tk_due(bool held) {
    if (tk.timed_pending == 0) return;
    for (uint32_t k = 0; k < TK_PLANS; k++)
        if (tk.plan[k].where == TK_PENDING && tk.plan[k].at <= tk.now) tk_complete(k, tk.plan[k].res, held);
}

static int64_t tk_next(void) {
    int64_t next = TK_NEVER;
    if (tk.timed_pending == 0) return next;
    for (uint32_t k = 0; k < TK_PLANS; k++)
        if (tk.plan[k].where == TK_PENDING && tk.plan[k].at < next) next = tk.plan[k].at;
    return next;
}

/* The clock: moved on by a drift of the seed's, as time passes between
 * two readings; what comes due meanwhile is held, as no enter runs it */
static lc_sysret tk_clock(lc_timespec *ts) {
    if (tk.clock_fails) return -LC_ERR_PERM;
    if (tk.drift > 0) tk.now += (int64_t)(tk_random() % (uint64_t)(tk.drift + 1));
    tk_due(true);
    ts->seconds = tk.now / 1000000000LL;
    ts->nanoseconds = tk.now % 1000000000LL;
    return 0;
}

/* A test moves the clock to `at`, as a task that ran that long would */
static void tk_advance_to(int64_t at) {
    if (at > tk.now) tk.now = at;
    tk_due(true);
}

static void tk_submit(const lio_uring_sqe *sqe) {
    tk.sqes++;
    if (sqe->opcode == LIO_IORING_OP_READ) {
        int32_t k = sqe->fd - TK_FD;
        if (k < 0 || k >= TK_PLANS || tk.plan[k].where != TK_NONE) {
            tk_fail("a read on no plan, or a second on one");
            tk_post(sqe->user_data, -LC_ERR_BADF);
            return;
        }
        tk_plan *p = &tk.plan[k];
        p->user_data = sqe->user_data;
        p->where = TK_PENDING;
        p->submitted_at = tk.now;
        tk.pending++;
        if (p->at != TK_NEVER) tk.timed_pending++;
        if (p->at <= tk.now) tk_complete((uint32_t)k, p->res, false);
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL) {
        tk_fail("an opcode the timed kernel does not take");
        tk_post(sqe->user_data, -LC_ERR_INVAL);
        return;
    }
    uint32_t k = 0;
    while (k < TK_PLANS && !(tk.plan[k].where != TK_NONE && tk.plan[k].user_data == sqe->addr)) k++;
    if (k == TK_PLANS) {
        tk_fail("a cancel of an operation the kernel never had");
        tk_post(sqe->user_data, -LC_ERR_NOENT);
        return;
    }
    tk_plan *p = &tk.plan[k];
    p->cancelled_at = tk.now;
    tk.cancel_order[tk.cancels++] = k;
    int32_t res;
    if (p->where == TK_PENDING && p->on_cancel == TK_IGNORED) {   /* A.6 */
        tk.ealready++;
        p->cancel_res = -LC_ERR_ALREADY;
        tk_post(sqe->user_data, -LC_ERR_ALREADY);
        return;
    }
    if (p->where == TK_PENDING && p->on_cancel == TK_HELD) {
        tk_complete(k, p->res, true);
        res = -LC_ERR_ALREADY;
    } else if (p->where == TK_PENDING) {
        bool cancel_first = tk_random() % 2 == 0;
        res = 0;
        if (cancel_first) tk_post(sqe->user_data, res);
        tk_complete(k, p->on_cancel == TK_PARTIAL ? p->res : -LC_ERR_CANCELED, false);
        if (!cancel_first) tk_post(sqe->user_data, res);
        p->cancel_res = res;
        return;
    } else {
        res = p->where == TK_HELD_NOW ? -LC_ERR_ALREADY : -LC_ERR_NOENT;
    }
    if (res == -LC_ERR_ALREADY) tk.ealready++;
    else tk.enoent++;
    p->cancel_res = res;
    tk_post(sqe->user_data, res);
}

static lc_sysret tk_enter_with(uint32_t to_submit, uint32_t min_complete, uint32_t flags, const lio_timespec *timeout) {
    tk.enters++;
    uint32_t *head = tk_field(tk.report.sq_off.head);
    uint32_t tail = __atomic_load_n(tk_field(tk.report.sq_off.tail), __ATOMIC_ACQUIRE);
    if (tail - *head < to_submit) tk_fail("an enter offered more than is staged");
    for (uint32_t i = 0; i < to_submit; i++) tk_submit(&tk_sqes[(*head + i) & (tk.sq - 1)]);
    __atomic_store_n(head, *head + to_submit, __ATOMIC_RELEASE);
    if (!(flags & LIO_IORING_ENTER_GETEVENTS)) return (lc_sysret)to_submit;
    tk_run_held();
    tk_due(false);
    if (min_complete == 0 || tk_waiting()) return (lc_sysret)to_submit;

    /* It waits */
    tk.waits++;
    if (tk.eintr_left > 0) {
        tk.eintr_left--;
        return -LC_ERR_INTR;
    }
    if (tk.wait_error != 0) return tk.wait_error;
    int64_t end = TK_NEVER;
    if (timeout != NULL) {
        int64_t ns = timeout->tv_sec * 1000000000LL + timeout->tv_nsec;
        end = tk.now + ns;
        if (ns > 0 && tk.late > 0) end += (int64_t)(tk_random() % (uint64_t)(tk.late + 1));
    }
    int64_t next = tk_next();
    if (next == TK_NEVER && end == TK_NEVER) {
        /* Nothing could end it: the run waits for ever */
        if (++tk.forever > 100) lc_panic("the timed kernel: a run waits on nothing that could end its wait");
        return -LC_ERR_INTR;
    }
    bool timeout_first = tk.tie == TK_TIMEOUT_FIRST || (tk.tie == TK_TIE_RANDOM && tk_random() % 2 == 0);
    if (next < end || (next == end && !timeout_first)) {
        tk.now = next;
        tk_due(false);
        return (lc_sysret)to_submit;
    }
    tk.now = end;
    tk_due(true);
    return to_submit > 0 ? (lc_sysret)to_submit : -LC_ERR_TIME;
}

static lc_sysret tk_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    if (fd != TK_RING_FD) tk_fail("an enter on another ring");
    return tk_enter_with(to_submit, min_complete, flags, NULL);
}

static lc_sysret tk_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                const lio_timespec *timeout) {
    if (fd != TK_RING_FD) tk_fail("an enter on another ring");
    if (timeout == NULL || timeout->tv_sec < 0 || timeout->tv_nsec < 0 || timeout->tv_nsec >= 1000000000LL)
        tk_fail("a timeout out of its range");
    tk.timed_enters++;
    tk.last_timeout = timeout->tv_sec * 1000000000LL + timeout->tv_nsec;
    return tk_enter_with(to_submit, min_complete, flags, timeout);
}

static lc_sysret tk_setup(uint32_t entries, lio_uring_params *params) {
    uint32_t flags = params->flags;
    uint32_t cq = params->cq_entries;
    if (tk.open || entries > TK_SQ || cq > TK_CQ || cq < entries) {
        tk_fail("a second ring, or one of sizes too large");
        return -LC_ERR_NOMEM;
    }
    tk.sq = entries;
    tk.cq = cq;
    lc_bytes_fill(&tk.report, 0, sizeof tk.report);
    tk.report.sq_entries = entries;
    tk.report.cq_entries = cq;
    tk.report.features = tk.no_ext_arg ? 0xffff & ~LIO_IORING_FEAT_EXT_ARG : 0xffff;
    tk.report.sq_off = (typeof(tk.report.sq_off)){ .head = 0, .tail = 4, .ring_mask = 16, .ring_entries = 24,
                                                    .flags = 36, .dropped = 32, .array = 64 + cq * 16 };
    tk.report.cq_off = (typeof(tk.report.cq_off)){ .head = 8, .tail = 12, .ring_mask = 20, .ring_entries = 28,
                                                    .overflow = 44, .cqes = 64, .flags = 40 };
    *params = tk.report;
    params->flags = flags;
    tk.open = true;
    tk.enabled = false;
    return TK_RING_FD;
}

static lc_sysret tk_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    (void)arg;
    (void)nr_args;
    if (tk.enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) tk.enabled = true;
    return 0;
}

static lc_result_ptr tk_map(int32_t fd, size_t length, uint64_t offset) {
    (void)fd;
    if (offset == LIO_IORING_OFF_SQES) return lc_ok_ptr(tk_sqes);
    if (length > sizeof tk_queues) return lc_err_ptr(LC_ERR_NOMEM);
    lc_bytes_fill(tk_queues, 0, length);
    *tk_field(tk.report.sq_off.ring_mask) = tk.sq - 1;
    *tk_field(tk.report.sq_off.ring_entries) = tk.sq;
    *tk_field(tk.report.cq_off.ring_mask) = tk.cq - 1;
    *tk_field(tk.report.cq_off.ring_entries) = tk.cq;
    return lc_ok_ptr(tk_queues);
}

static void tk_unmap(void *address, size_t length) {
    (void)address;
    (void)length;
}

static void tk_close(int32_t fd) {
    (void)fd;
    tk.open = false;
    tk.closes++;
}

static const lio_ring_kernel tk_kernel = {
    .setup = tk_setup, .enter = tk_enter, .register_ring = tk_register, .map = tk_map,
    .unmap = tk_unmap, .close = tk_close, .clock = tk_clock, .enter_timed = tk_enter_timed,
};

static lc_result tk_run(const lio_options *options, lio_task_fn main, void *arg) {
    lc_result r = lio_run_on(&tk_kernel, options, main, arg);
    if (tk.failed != NULL) {
        say("  the timed kernel: ");
        say(tk.failed);
        say("\n");
    }
    TEST_ASSERT(tk.failed == NULL);
    TEST_ASSERT(!tk.open);
    return r;
}

/* A read of plan k into a buffer of the suite's, until `by` */
static uint8_t tk_buffer[TK_PLANS][8];

static lc_result tk_read(uint32_t k, lio_deadline by) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .fd = TK_FD + (int32_t)k,
                       .addr = (uint64_t)(uintptr_t)tk_buffer[k], .len = 8, .op_flags = 0, .asked = 8 };
    return lio_task_wait_op(&op, by);
}

/* --- lio_sleep_until --- */

static void test_task_sleep_until_has_its_feature_macro(void) {
    TEST_ASSERT_EQ(LIO_HAS_SLEEP_UNTIL, 20099);
}

/* Design.md's invariant 5.1: each call that suspends a task takes a
 * deadline, by its type (lio_yield, which only lets the others run, has
 * none) */
static void test_task_every_wait_takes_a_deadline(void) {
    lc_result (*sleep)(lio_deadline) = lio_sleep_until;
    lc_result (*close)(lio_scope *, lio_deadline) = lio_scope_close;
    lc_result (*op)(const lio_task_op *, lio_deadline) = lio_task_wait_op;
    TEST_ASSERT(sleep != NULL && close != NULL && op != NULL);
}

static void sleeps_once(void *arg) {
    (void)arg;
    lio_run_counts before = lio_run_counts_now();
    lio_deadline by = { lio_now().ns + 1000000 };
    TEST_ASSERT_OK(lio_sleep_until(by));
    /* Woken at its deadline, to the ns, as the clock neither drifts nor is
     * late here: the kernel waited for the deadline itself, one enter with
     * its timeout, and was given no operation for it */
    TEST_ASSERT_EQ(lio_now().ns, by.ns);
    lio_run_counts after = lio_run_counts_now();
    TEST_ASSERT_EQ(after.sleeps - before.sleeps, 1u);
    TEST_ASSERT_EQ(after.fired - before.fired, 1u);
    TEST_ASSERT_EQ(after.last_fired, by.ns);
    TEST_ASSERT_EQ(after.deadlines, 0u);
    TEST_ASSERT_EQ(tk.timed_enters, 1u);
    TEST_ASSERT_EQ(tk.last_timeout, 1000000);
    TEST_ASSERT_EQ(tk.sqes, 0u);
    /* One that has passed, or is now: 0 at once, without a pass */
    TEST_ASSERT_OK(lio_sleep_until(by));
    TEST_ASSERT_OK(lio_sleep_until(lio_now()));
    TEST_ASSERT_OK(lio_sleep_until((lio_deadline){ 0 }));
    TEST_ASSERT_OK(lio_sleep_until((lio_deadline){ INT64_MIN }));
    TEST_ASSERT_EQ(lio_run_counts_now().passes, after.passes);
    TEST_ASSERT_EQ(lio_run_counts_now().sleeps, after.sleeps);
    TEST_ASSERT_EQ(tk.enters, 1u);
}

static void test_task_sleep_until_waits_in_the_kernel_until_its_deadline(void) {
    tk_reset(1);
    TEST_REQUIRE_OK(tk_run(NULL, sleeps_once, NULL));
}

/* Six sleepers, three of one deadline: nearest first, and those of one
 * deadline in the order they began to wait */
static uint32_t woke_order[8], woke_count;
static int64_t sleep_base;

static void sleeps_by_its_number(void *arg) {
    static const int64_t after_us[6] = { 30, 10, 20, 10, 30, 10 };
    uint32_t id = (uint32_t)(uintptr_t)arg;
    lio_deadline by = { sleep_base + after_us[id] * 1000 };
    TEST_ASSERT_OK(lio_sleep_until(by));
    TEST_ASSERT(lio_now().ns >= by.ns);
    woke_order[woke_count++] = id;
}

static void six_sleepers(void *arg) {
    (void)arg;
    sleep_base = lio_now().ns;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t id = 0; id < 6; id++) TEST_ASSERT_OK(lio_spawn(&scope, sleeps_by_its_number, (void *)(uintptr_t)id));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static void test_task_sleepers_wake_nearest_first_ties_in_order(void) {
    tk_reset(2);
    TEST_REQUIRE_OK(tk_run(NULL, six_sleepers, NULL));
    static const uint32_t expect[6] = { 1, 3, 5, 2, 0, 4 };
    TEST_ASSERT_EQ(woke_count, 6u);
    for (uint32_t i = 0; i < 6; i++) TEST_ASSERT_EQ(woke_order[i], expect[i]);
}

/* A cancel ends a sleep at once, LC_ERR_CANCELED; a sleep of a task
 * cancelled already ends at once; and a close's deadline, in the one heap
 * with the sleeps', cancels the sleepers it outlives */
static _Atomic(int32_t) sleepers_cancelled;

static void sleeps_long(void *arg) {
    int64_t by = arg != NULL ? lio_now().ns + 10 * 1000000000LL : INT64_MAX;
    lc_result r = lio_sleep_until((lio_deadline){ by });
    TEST_ASSERT_EQ(r.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, LC_ERR_CANCELED);   /* at once */
    atomic_fetch_add(&sleepers_cancelled, 1);
}

static void cancels_sleepers(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_long, NULL));             /* LIO_NO_DEADLINE: not in the heap */
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_long, (void *)1));
    TEST_ASSERT_OK(lio_yield());
    TEST_ASSERT_EQ(lio_run_counts_now().deadlines, 1u);
    int64_t before = lio_now().ns;
    lio_scope_cancel(&scope);
    TEST_ASSERT_EQ(lio_run_counts_now().deadlines, 0u);
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, 2);
    TEST_ASSERT_EQ(lio_now().ns, before);   /* no wait for a deadline */
    TEST_ASSERT_EQ(atomic_load(&sleepers_cancelled), 2);

    /* A close by 5 ms, its sleepers' deadlines 10 s: the close's fires
     * first, of the three in the heap, and cancels them */
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_long, (void *)1));
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_long, (void *)1));
    TEST_ASSERT_OK(lio_yield());
    lio_deadline by = lio_after_ms(5);
    closed = lio_scope_close(&scope, by);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, 2);
    TEST_ASSERT_EQ(lio_now().ns, by.ns);
    TEST_ASSERT_EQ(lio_run_counts_now().last_fired, by.ns);
    TEST_ASSERT_EQ(atomic_load(&sleepers_cancelled), 4);
}

static void test_task_a_cancel_ends_a_sleep(void) {
    tk_reset(3);
    TEST_REQUIRE_OK(tk_run(NULL, cancels_sleepers, NULL));
}

/* A wait the kernel ends early, -EINTR as for a signal, is waited out: the
 * sleep still ends at its deadline, never before */
static void sleeps_through_signals(void *arg) {
    (void)arg;
    lio_deadline by = lio_after_ms(3);
    TEST_ASSERT_OK(lio_sleep_until(by));
    TEST_ASSERT_EQ(lio_now().ns, by.ns);
    TEST_ASSERT_EQ(tk.timed_enters, 6u);
}

static void test_task_a_wait_cut_by_a_signal_is_waited_out(void) {
    tk_reset(4);
    tk.eintr_left = 5;
    TEST_REQUIRE_OK(tk_run(NULL, sleeps_through_signals, NULL));
}

/* On the kernel's own clock, through the suite's first kernel, which has
 * no wait with a timeout: the run enters without waiting until the
 * deadline has passed */
static void sleeps_20_ms(void *arg) {
    (void)arg;
    int64_t began = lc_time_now_monotonic();
    lio_deadline by = lio_after_ms(20);
    TEST_ASSERT_OK(lio_sleep_until(by));
    int64_t woke = lc_time_now_monotonic();
    TEST_ASSERT(woke >= by.ns);
    TEST_ASSERT(woke - began < 2000 * 1000000LL);
}

static void test_task_sleep_until_on_the_real_clock(void) {
    TEST_REQUIRE_OK(run(NULL, sleeps_20_ms, NULL));
}

/* --- Done when: 10,000 deadlines in random order fire in order, never early --- */

#define MANY     10000
#define MANY_OPS 1000   /* every tenth waits on a read that never completes */
#define PASSES   65536

static int64_t many_deadline[MANY], many_woke_at[MANY];
static int32_t many_error[MANY];
static int64_t many_value[MANY];
static uint64_t many_fired_in[MANY];
static uint32_t many_woke[MANY], many_woke_count;
static lio_run_counts many_counts;
static int64_t pass_least[PASSES], pass_most[PASSES];

static void waits_for_its_deadline(void *arg) {
    uint32_t i = (uint32_t)(uintptr_t)arg;
    lio_deadline by = { many_deadline[i] };
    lc_result r = i % 10 == 0 ? tk_read(i / 10, by) : lio_sleep_until(by);
    many_woke_at[i] = lio_now().ns;
    many_error[i] = r.error;
    many_value[i] = r.value;
    /* Fired in the pass before the one that resumed it: a sleep's makes it
     * ready there, and a read's cancel completes in that pass's enter */
    many_fired_in[i] = lio_run_counts_now().passes - 1;
    many_woke[many_woke_count++] = i;
}

static void spawns_many_waiters(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t i = 0; i < MANY; i++)
        TEST_ASSERT_OK(lio_spawn_sized(&scope, waits_for_its_deadline, (void *)(uintptr_t)i, LIO_STACK_16K));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    many_counts = lio_run_counts_now();
}

static void test_task_10000_deadlines_in_random_order_fire_in_order_never_early(void) {
    uint64_t seed = 0xA7DEAD11E5ULL ^ (uint64_t)lc_time_now_monotonic();
    say("  seed ");
    lc_print_unsigned(TEST_FD, seed);
    say("\n");
    tk_reset(seed);
    tk.late = 2000;   /* a wait may end 2 us late */
    tk.drift = 20;    /* and the clock moves 20 ns at most as it is read */
    /* 10,000 deadlines in 1 s, from 5 ms on, in 50,000 steps of 20 us,
     * so that many fall on one instant */
    int64_t most = 0;
    for (uint32_t i = 0; i < MANY; i++) {
        many_deadline[i] = TK_START + 5000000 + (int64_t)(tk_random() % 50000) * 20000;
        if (many_deadline[i] > most) most = many_deadline[i];
    }
    lio_options o = lio_options_default();
    o.max_tasks = MANY + 1;
    o.max_stack_bytes = (uint64_t)(MANY + 1) * LIO_STACK_64K;
    TEST_REQUIRE_OK(tk_run(&o, spawns_many_waiters, NULL));

    /* Each ended by its deadline, and never before it: a sleep with 0, a
     * read with LC_ERR_TIMEDOUT and nothing moved, its cancel submitted at
     * or after the deadline */
    TEST_REQUIRE_EQ(many_woke_count, (uint32_t)MANY);
    uint32_t early = 0, wrong = 0;
    for (uint32_t i = 0; i < MANY; i++) {
        if (many_woke_at[i] < many_deadline[i]) early++;
        if (i % 10 == 0) {
            if (many_error[i] != LC_ERR_TIMEDOUT || many_value[i] != 0) wrong++;
            if (tk.plan[i / 10].cancelled_at < many_deadline[i]) early++;
        } else if (many_error[i] != 0 || many_value[i] != 0) {
            wrong++;
        }
    }
    TEST_ASSERT_EQ(early, 0u);
    TEST_ASSERT_EQ(wrong, 0u);

    /* In order: the sleepers woke nearest first, those of one deadline in
     * the order they began to wait, their spawn's; the kernel was given
     * the cancels in the same order */
    uint32_t disorder = 0;
    int64_t last = INT64_MIN;
    uint32_t last_i = 0;
    for (uint32_t n = 0; n < MANY; n++) {
        uint32_t i = many_woke[n];
        if (i % 10 == 0) continue;
        if (many_deadline[i] < last || (many_deadline[i] == last && i < last_i)) disorder++;
        last = many_deadline[i];
        last_i = i;
    }
    TEST_ASSERT_EQ(disorder, 0u);
    TEST_REQUIRE_EQ(tk.cancels, (uint32_t)MANY_OPS);
    last = INT64_MIN;
    for (uint32_t n = 0; n < tk.cancels; n++) {
        uint32_t i = tk.cancel_order[n] * 10;
        if (many_deadline[i] < last || (many_deadline[i] == last && i < last_i)) disorder++;
        last = many_deadline[i];
        last_i = i;
    }
    TEST_ASSERT_EQ(disorder, 0u);
    /* And across the two kinds: each deadline fired in a pass after those
     * of every nearer one, or in the same pass */
    for (uint32_t p = 0; p < PASSES; p++) {
        pass_least[p] = INT64_MAX;
        pass_most[p] = INT64_MIN;
    }
    for (uint32_t i = 0; i < MANY; i++) {
        uint64_t p = many_fired_in[i];
        TEST_REQUIRE(p < PASSES);
        if (many_deadline[i] < pass_least[p]) pass_least[p] = many_deadline[i];
        if (many_deadline[i] > pass_most[p]) pass_most[p] = many_deadline[i];
    }
    int64_t before = INT64_MIN;
    for (uint32_t p = 0; p < PASSES; p++) {
        if (pass_least[p] == INT64_MAX) continue;
        if (pass_least[p] < before) disorder++;
        if (pass_most[p] > before) before = pass_most[p];
    }
    TEST_ASSERT_EQ(disorder, 0u);

    /* The run's own counts: every deadline fired, the last the latest; a
     * cancel and two completions for each read; none a wait for ever */
    TEST_ASSERT_EQ(many_counts.fired, (uint64_t)MANY);
    TEST_ASSERT_EQ(many_counts.last_fired, most);
    TEST_ASSERT_EQ(many_counts.sleeps, (uint64_t)(MANY - MANY_OPS));
    TEST_ASSERT_EQ(many_counts.waits, (uint64_t)MANY_OPS);
    TEST_ASSERT_EQ(many_counts.cancels, (uint64_t)MANY_OPS);
    TEST_ASSERT_EQ(many_counts.timed_out, (uint64_t)MANY_OPS);
    TEST_ASSERT_EQ(many_counts.completions, 2u * MANY_OPS);
    TEST_ASSERT_EQ(many_counts.deadlines, 0u);
    TEST_ASSERT_EQ(tk.forever, 0u);
    TEST_ASSERT(tk.timed_enters > 0);
    say("  ");
    lc_print_unsigned(TEST_FD, many_counts.passes);
    say(" passes, ");
    lc_print_unsigned(TEST_FD, tk.timed_enters);
    say(" waits with a timeout, ");
    lc_print_unsigned(TEST_FD, tk.sqes);
    say(" SQEs: the reads and their cancels\n");
}

/* --- A completion that races its own deadline gives one result (5.3) --- */

typedef struct {
    const char *name;
    int64_t     at;          /* the read's time, after its deadline; TK_NEVER for never */
    int32_t     res;
    uint8_t     on_cancel;
    uint8_t     tie;
    bool        advancer;    /* a second task moves the clock past both, as the run ran */
    int32_t     error;       /* the one result expected */
    int64_t     value;
    uint32_t    cancels;     /* cancels the kernel was given */
} race_case;

static const race_case *racing;
static int64_t race_deadline;
static lc_result race_result;
static lio_run_counts race_counts;
static uint32_t race_live;

static void races(void *arg) {
    (void)arg;
    race_result = tk_read(0, (lio_deadline){ race_deadline });
    race_live = lio_run_table()->live;
    race_counts = lio_run_counts_now();
}

/* The read's completion is posted, waiting to be taken, as its deadline
 * fires: the clock moved to the deadline in one pass, and past the read's
 * time in the next, with no enter between to run it */
static void moves_the_clock(void *arg) {
    (void)arg;
    while (tk.plan[0].where == TK_NONE) TEST_ASSERT_OK(lio_yield());
    tk_advance_to(race_deadline);
    TEST_ASSERT_OK(lio_yield());
    tk_advance_to(race_deadline + 3);
}

static void races_in_a_scope(void *arg) {
    (void)arg;
    race_deadline = lio_now().ns + 1000000;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, races, NULL));
    if (racing->advancer) TEST_ASSERT_OK(lio_spawn(&scope, moves_the_clock, NULL));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static void test_task_a_completion_that_races_its_deadline_gives_one_result(void) {
    static const race_case cases[] = {
        { "completes before its deadline", -1, 8, TK_CUT, TK_TIE_RANDOM, false, 0, 8, 0 },
        { "completes at its deadline's instant, first", 0, 8, TK_CUT, TK_COMPLETION_FIRST, false, 0, 8, 0 },
        { "completes at its deadline's instant, the timeout first", 0, 8, TK_CUT, TK_TIMEOUT_FIRST, false, 0, 8, 0 },
        { "completes 1 ns after its deadline", 1, 8, TK_CUT, TK_TIE_RANDOM, false, LC_ERR_TIMEDOUT, 0, 1 },
        { "never completes", TK_NEVER, 8, TK_CUT, TK_TIE_RANDOM, false, LC_ERR_TIMEDOUT, 0, 1 },
        { "completes as its cancel comes, held", TK_NEVER, 8, TK_HELD, TK_TIE_RANDOM, false, 0, 8, 1 },
        { "moved 3 bytes as its cancel cut it", TK_NEVER, 3, TK_PARTIAL, TK_TIE_RANDOM, false, 0, 3, 1 },
        { "failed on its own as its cancel came", TK_NEVER, -LC_ERR_CONNRESET, TK_PARTIAL, TK_TIE_RANDOM, false,
          LC_ERR_CONNRESET, 0, 1 },
        { "completed, its completion not yet taken, as its deadline fired", 2, 8, TK_CUT, TK_TIE_RANDOM, true, 0, 8, 1 },
        { "reaches the end of its file at its deadline's instant", 0, 0, TK_CUT, TK_COMPLETION_FIRST, false, 0, 0, 0 },
    };
    for (uint32_t c = 0; c < sizeof cases / sizeof cases[0]; c++) {
        for (uint64_t seed = 1; seed <= 8; seed++) {
            racing = &cases[c];
            tk_reset(seed * 977 + c);
            tk.tie = racing->tie;
            tk.plan[0].res = racing->res;
            tk.plan[0].on_cancel = racing->on_cancel;
            /* Its time, as an offset from the deadline the task will take:
             * the run's clock starts at TK_START, and the deadline is 1 ms
             * from the first task's first reading of it */
            int64_t deadline = TK_START + 1000000;
            tk.plan[0].at = racing->at == TK_NEVER ? TK_NEVER : deadline + racing->at;
            race_result = (lc_result){ .value = -1, .error = -1 };
            lc_result r = tk_run(NULL, races_in_a_scope, NULL);
            /* One result, the one expected; the record freed; each
             * completion of the read and of its cancel taken, once */
            bool one = r.error == 0 && race_deadline == deadline && race_result.error == racing->error &&
                       race_result.value == racing->value && tk.cancels == racing->cancels && race_live == 0 &&
                       race_counts.completions == 1u + racing->cancels && race_counts.waits == 1u &&
                       race_counts.timed_out == (racing->error == LC_ERR_TIMEDOUT ? 1u : 0u) &&
                       tk.pending == 0 && tk.held_count == 0 && !tk_waiting();
            /* Its cancel, if any, never before the deadline */
            if (racing->cancels > 0 && tk.plan[0].cancelled_at < deadline) one = false;
            if (!one) {
                say("  ");
                say(racing->name);
                say(": error ");
                lc_print_signed(TEST_FD, race_result.error);
                say(", value ");
                lc_print_signed(TEST_FD, race_result.value);
                say(", cancels ");
                lc_print_unsigned(TEST_FD, tk.cancels);
                say("\n");
            }
            TEST_ASSERT(one);
        }
    }
}

/* Its cancel finds the read's completion taken by the kernel already, as
 * the last case above does: the kernel says so, -ENOENT */
static void test_task_a_cancel_that_finds_its_read_done_changes_nothing(void) {
    static const race_case late_cancel = { "", 2, 8, TK_CUT, TK_TIE_RANDOM, true, 0, 8, 1 };
    racing = &late_cancel;
    tk_reset(5);
    tk.plan[0].at = TK_START + 1000000 + 2;
    tk.plan[0].res = 8;
    TEST_REQUIRE_OK(tk_run(NULL, races_in_a_scope, NULL));
    TEST_ASSERT_EQ(race_result.error, 0);
    TEST_ASSERT_EQ(race_result.value, 8);
    TEST_ASSERT_EQ(tk.enoent, 1u);
    TEST_ASSERT_EQ(tk.plan[0].cancel_res, -LC_ERR_NOENT);
}

/* --- Passes: a sleep's deadline fires in the first pass after its time,
 * an operation's within two (design.md, 5.2), the second running the
 * kernel's held work first --- */

static uint64_t sleep_passes, read_passes;

static void counts_its_passes(void *arg) {
    (void)arg;
    uint64_t began = lio_run_counts_now().passes;
    TEST_ASSERT_OK(lio_sleep_until(lio_after_ms(1)));
    sleep_passes = lio_run_counts_now().passes - began;
    began = lio_run_counts_now().passes;
    lc_result r = tk_read(0, lio_after_ms(1));
    read_passes = lio_run_counts_now().passes - began;
    TEST_ASSERT_EQ(r.error, LC_ERR_TIMEDOUT);
}

static void test_task_a_deadline_fires_within_two_passes_of_its_time(void) {
    tk_reset(6);
    TEST_REQUIRE_OK(tk_run(NULL, counts_its_passes, NULL));
    /* The pass that waited to the deadline, the one that fired it, and the
     * one that resumed the task */
    TEST_ASSERT_EQ(sleep_passes, 2u);
    /* The pass that waited, the first after the deadline, whose wait in
     * the kernel, with a timeout of 0, runs what it holds, the second,
     * which fires the deadline and submits its cancel, and the one that
     * resumed the task */
    TEST_ASSERT_EQ(read_passes, 3u);
}

/* --- An operation's wait: a cancel, a deadline passed, a cancelled task --- */

static _Atomic(int32_t) readers_cancelled;

static void reads_until_cancelled(void *arg) {
    lio_deadline by = arg != NULL ? lio_after_ms(10000) : LIO_NO_DEADLINE;
    lc_result r = tk_read((uint32_t)(uintptr_t)arg, by);
    TEST_ASSERT_EQ(r.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(r.value, 0);
    /* A cancelled task's next wait fails at once, with nothing submitted */
    uint64_t sqes = tk.sqes;
    TEST_ASSERT_EQ(tk_read(10 + (uint32_t)(uintptr_t)arg, LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(tk.sqes, sqes);
    atomic_fetch_add(&readers_cancelled, 1);
}

static void cancels_readers(void *arg) {
    (void)arg;
    /* A deadline passed: LC_ERR_TIMEDOUT at once, nothing submitted */
    TEST_ASSERT_EQ(tk_read(20, lio_after_ms(-1)).error, LC_ERR_TIMEDOUT);
    TEST_ASSERT_EQ(tk_read(20, (lio_deadline){ 0 }).error, LC_ERR_TIMEDOUT);
    TEST_ASSERT_EQ(tk.sqes, 0u);

    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, reads_until_cancelled, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, reads_until_cancelled, (void *)1));
    for (int32_t i = 0; i < 3; i++) TEST_ASSERT_OK(lio_yield());
    TEST_ASSERT_EQ(tk.pending, 2u);
    lio_scope_cancel(&scope);
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, 2);
    TEST_ASSERT_EQ(atomic_load(&readers_cancelled), 2);
    TEST_ASSERT_EQ(tk.cancels, 2u);

    /* A close's deadline cancels the reads it outlives */
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, reads_until_cancelled, (void *)2));
    TEST_ASSERT_OK(lio_spawn(&scope, reads_until_cancelled, (void *)3));
    lio_deadline by = lio_after_ms(5);
    closed = lio_scope_close(&scope, by);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, 2);
    TEST_ASSERT(tk.plan[2].cancelled_at >= by.ns);
    TEST_ASSERT(tk.plan[3].cancelled_at >= by.ns);
    TEST_ASSERT_EQ(atomic_load(&readers_cancelled), 4);
    lio_run_counts c = lio_run_counts_now();
    TEST_ASSERT_EQ(c.cancels, 4u);
    TEST_ASSERT_EQ(c.timed_out, 0u);
    TEST_ASSERT_EQ(lio_run_table()->live, 0u);
}

static void test_task_a_cancel_ends_an_operations_wait(void) {
    tk_reset(7);
    TEST_REQUIRE_OK(tk_run(NULL, cancels_readers, NULL));
}

/* --- The clock, and what the kernel lacks --- */

static void test_task_a_run_without_a_clock_fails_before_it_starts(void) {
    tk_reset(8);
    tk.clock_fails = true;
    TEST_ASSERT_EQ(tk_run(NULL, note_main, NULL).error, LC_ERR_PERM);
    TEST_ASSERT_EQ(main_ran, 0);
    TEST_ASSERT_EQ(tk.closes, 1u);
    tk_reset(8);
    tk.no_ext_arg = true;
    TEST_ASSERT_EQ(tk_run(NULL, note_main, NULL).error, LC_ERR_OPNOTSUPP);
    TEST_ASSERT_EQ(main_ran, 0);
    TEST_ASSERT_EQ(tk.closes, 1u);
}

static void loses_the_clock(void *arg) {
    (void)arg;
    tk.clock_fails = true;
    dies();
    (void)lio_sleep_until(lio_after_ms(1));
}

static void test_task_a_clock_lost_in_a_run_stops_the_program(void) {
    tk_reset(9);
    (void)tk_run(NULL, loses_the_clock, NULL);
}

static void sleeps_for_ever(void *arg) {
    (void)arg;
    dies();
    (void)lio_sleep_until(LIO_NO_DEADLINE);
}

/* Nothing could end the wait: no task ready, nothing in flight, no
 * deadline */
static void test_task_a_sleep_nothing_can_end_stops_the_program(void) {
    tk_reset(10);
    (void)tk_run(NULL, sleeps_for_ever, NULL);
}

/* ===== Cancellation, the grace, and the end of a run (A.6) =====
 *
 * On the timed kernel, whose clock moves only as the run waits or a task
 * moves it, so that each bound is met to the ns. What A.6's "Done when"
 * asks of this suite: a task cancelled at each of its waits, by its
 * scope's cancel, its scope's close at a deadline, or the end of the run,
 * resumes, with LC_ERR_CANCELED, only once what it waited for in the
 * kernel is reaped, and gives back its lock and its memory (a count of
 * each the suite keeps); test_handle.c does the same with a handle, on its
 * kernel and on Linux. And: each later wait fails at once, but within the
 * grace; the end of the run gives up a task that does not end within its
 * bound, and the stack stays mapped; a ring that fails ends the run with
 * its errno, as no panic; the EINTR rule (src/task.h). */

static int32_t cl_locks, cl_blocks;   /* locks held, and blocks of memory not given back */

static void *cl_take(void) {
    cl_locks++;
    lc_result_ptr m = lc_heap_allocate(256);
    TEST_ASSERT(lc_ptr_is_ok(m));
    if (lc_ptr_is_err(m)) return NULL;
    cl_blocks++;
    return m.value;
}

static void cl_give_back(void *m) {
    if (m != NULL) {
        lc_heap_free(m);
        cl_blocks--;
    }
    cl_locks--;
}

/* Whether the page of `at` is mapped: MAP_FIXED_NOREPLACE (Linux 4.17)
 * maps a page there only where none is */
static bool page_mapped(uintptr_t at) {
    size_t page = lc_runtime_page_size();
    void *base = (void *)(at & ~(uintptr_t)(page - 1));
    void *got = lc_kernel_map_memory(base, page, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | 0x100000, -1, 0);
    if (got == MAP_FAILED) return true;
    lc_kernel_unmap_memory(got, page);
    return got != base;
}

static void test_task_grace_has_its_feature_macro(void) {
    TEST_ASSERT_EQ(LIO_HAS_GRACE, 20099);
}

/* --- Each wait, by each cancel: the task resumes, gives back what it holds, and ends --- */

enum { AT_SLEEP, AT_SLEEP_FOR_EVER, AT_READ, AT_READ_BY, AT_YIELD, AT_CLOSE, AT_WAITS };
enum { BY_SCOPE_CANCEL, BY_CLOSE_DEADLINE, BY_RUN_END, BY_HOW };

static uint32_t cl_how, cl_waiting, cl_ended;
static lc_result cl_result[AT_WAITS];
static int32_t cl_later[AT_WAITS];
static int64_t cl_resumed_at[AT_WAITS];
static uint64_t cl_reads_in_flight[AT_WAITS];

static void cl_sleeps_for_ever(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
}

static void cl_holds_then_waits(void *arg) {
    uint32_t k = (uint32_t)(uintptr_t)arg;
    void *m = cl_take();
    cl_waiting++;
    lc_result r = { 0 };
    switch (k) {
    case AT_SLEEP: r = lio_sleep_until(lio_after_ms(60000)); break;
    case AT_SLEEP_FOR_EVER: r = lio_sleep_until(LIO_NO_DEADLINE); break;
    case AT_READ: r = tk_read(k, LIO_NO_DEADLINE); break;
    case AT_READ_BY: r = tk_read(k, lio_after_ms(60000)); break;
    case AT_YIELD:
        /* a task that runs, and so moves the clock, 100 us a turn */
        do {
            tk_advance_to(tk.now + 100000);
            r = lio_yield();
        } while (lc_is_ok(r));
        break;
    case AT_CLOSE: {
        lio_scope inner;
        lio_scope_open(&inner);
        TEST_ASSERT_OK(lio_spawn(&inner, cl_sleeps_for_ever, NULL));
        r = lio_scope_close(&inner, LIO_NO_DEADLINE);
        TEST_ASSERT_EQ(r.value, 1);
        r.value = 0;
        break;
    }
    }
    cl_result[k] = r;
    cl_resumed_at[k] = lio_now().ns;
    /* Nothing of the task's is in the kernel as it resumes (2.1) */
    cl_reads_in_flight[k] = tk.pending;
    /* A later wait fails at once, with nothing submitted */
    uint64_t sqes = tk.sqes;
    cl_later[k] = k == AT_READ || k == AT_READ_BY ? tk_read(10 + k, lio_after_ms(1)).error
                                                  : lio_sleep_until(lio_after_ms(1)).error;
    TEST_ASSERT_EQ(tk.sqes, sqes);
    cl_give_back(m);
    cl_ended++;
}

static int64_t cl_cancelled_at;

static void cl_ends_the_run(void *arg) {
    (void)arg;
    TEST_ASSERT_OK(lio_sleep_until(lio_after_ms(5)));
    cl_cancelled_at = lio_now().ns;
    lio_run_end_now();
    lio_run_end_now();   /* once: nothing more */
    TEST_ASSERT_EQ(lio_yield().error, LC_ERR_CANCELED);
}

static void cl_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t k = 0; k < AT_WAITS; k++) TEST_ASSERT_OK(lio_spawn(&scope, cl_holds_then_waits, (void *)(uintptr_t)k));
    lc_result closed;
    if (cl_how == BY_RUN_END) {
        TEST_ASSERT_OK(lio_spawn(&scope, cl_ends_the_run, NULL));
        closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
        /* A spawn of the cancelled main, into a scope of its own */
        lio_scope late;
        lio_scope_open(&late);
        TEST_ASSERT_EQ(lio_spawn(&late, cl_sleeps_for_ever, NULL).error, LC_ERR_CANCELED);
        TEST_ASSERT_EQ(lio_scope_close(&late, LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
        TEST_ASSERT_EQ(closed.value, AT_WAITS + 1);
    } else if (cl_how == BY_CLOSE_DEADLINE) {
        lio_deadline by = lio_after_ms(5);
        cl_cancelled_at = by.ns;
        closed = lio_scope_close(&scope, by);
        TEST_ASSERT_EQ(closed.value, AT_WAITS);
    } else {
        while (cl_waiting < AT_WAITS || tk.pending < 2) {
            tk_advance_to(tk.now + 100000);
            TEST_ASSERT_OK(lio_yield());
        }
        cl_cancelled_at = lio_now().ns;
        lio_scope_cancel(&scope);
        closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
        TEST_ASSERT_EQ(closed.value, AT_WAITS);
    }
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_run_table()->live, 0u);
}

static void test_task_a_task_cancelled_at_each_wait_resumes_and_gives_back_what_it_holds(void) {
    for (cl_how = 0; cl_how < BY_HOW; cl_how++) {
        tk_reset(40 + cl_how);
        cl_waiting = cl_ended = 0;
        cl_locks = cl_blocks = 0;
        lc_bytes_fill(cl_result, 0xff, sizeof cl_result);
        lc_result r = tk_run(NULL, cl_main, NULL);
        /* Every task ended: none given up, and the run's own error none */
        TEST_ASSERT_EQ(r.error, 0);
        TEST_ASSERT_EQ(r.value, 0);
        TEST_ASSERT_EQ(cl_ended, (uint32_t)AT_WAITS);
        TEST_ASSERT_EQ(cl_locks, 0);
        TEST_ASSERT_EQ(cl_blocks, 0);
        for (uint32_t k = 0; k < AT_WAITS; k++) {
            TEST_ASSERT_EQ(cl_result[k].error, LC_ERR_CANCELED);
            TEST_ASSERT_EQ(cl_result[k].value, 0);
            TEST_ASSERT_EQ(cl_later[k], LC_ERR_CANCELED);
            TEST_ASSERT(cl_resumed_at[k] >= cl_cancelled_at);
            /* the two reads': each cut, and reaped, before its task resumed */
            if (k == AT_READ || k == AT_READ_BY) TEST_ASSERT_EQ(cl_reads_in_flight[k], 0u);
        }
        /* The reads were cancelled, once each, at or after the cancel */
        TEST_ASSERT_EQ(tk.cancels, 2u);
        TEST_ASSERT(tk.plan[AT_READ].cancelled_at >= cl_cancelled_at);
        TEST_ASSERT(tk.plan[AT_READ_BY].cancelled_at >= cl_cancelled_at);
        TEST_ASSERT_EQ(tk.pending, 0u);
    }
}

/* --- The grace --- */

static void asks_grace_uncancelled(void *arg) {
    (void)arg;
    TEST_ASSERT_OK(lio_grace());
    TEST_ASSERT_OK(lio_grace());
    TEST_ASSERT_EQ(lio_run_counts_now().graces, 0u);
    TEST_ASSERT_OK(lio_sleep_until(lio_after_ms(1)));
    TEST_ASSERT_OK(lio_yield());
}

static void test_task_grace_does_nothing_for_a_task_not_cancelled(void) {
    tk_reset(50);
    TEST_REQUIRE_OK(tk_run(NULL, asks_grace_uncancelled, NULL));
}

#define GRACE_NS (250 * 1000000LL)   /* design.md's default, which src/task.c takes */

static int64_t grace_from;
static uint32_t grace_steps;

/* Cancelled in a sleep, it asks for its grace: its waits run again, a
 * sleep, a read that completes, a read whose own deadline comes first;
 * then a read that its grace's end cuts. After, every wait fails at once */
static void reads_in_its_grace(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_yield().error, LC_ERR_CANCELED);
    uint64_t sqes = tk.sqes;
    TEST_ASSERT_EQ(tk_read(9, LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(tk.sqes, sqes);

    grace_from = lio_now().ns;
    uint64_t graces = lio_run_counts_now().graces;
    TEST_ASSERT_OK(lio_grace());
    TEST_ASSERT_EQ(lio_grace().error, LC_ERR_CANCELED);   /* once */
    lio_run_counts c = lio_run_counts_now();
    TEST_ASSERT_EQ(c.graces - graces, 1u);
    TEST_ASSERT_OK(lio_yield());
    lio_deadline by = lio_after_ms(10);
    TEST_ASSERT_OK(lio_sleep_until(by));
    TEST_ASSERT_EQ(lio_now().ns, by.ns);
    tk.plan[0].at = lio_now().ns + 5000000;
    tk.plan[0].res = 8;
    lc_result r = tk_read(0, LIO_NO_DEADLINE);   /* the last message's reply */
    TEST_ASSERT_OK(r);
    TEST_ASSERT_EQ(r.value, 8);
    r = tk_read(1, lio_after_ms(2));             /* its own deadline, nearer */
    TEST_ASSERT_EQ(r.error, LC_ERR_TIMEDOUT);
    r = tk_read(2, lio_after_ms(60000));         /* the grace's end, nearer */
    TEST_ASSERT_EQ(r.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT(lio_now().ns >= grace_from + GRACE_NS);
    TEST_ASSERT(tk.plan[2].cancelled_at >= grace_from + GRACE_NS);
    lio_run_counts after = lio_run_counts_now();
    TEST_ASSERT(after.grace_ended > c.grace_ended);
    TEST_ASSERT_EQ(after.timed_out - c.timed_out, 1u);

    /* The grace has ended: each wait fails at once, without a pass */
    uint64_t passes = after.passes;
    sqes = tk.sqes;
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(tk_read(3, LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_grace().error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_run_counts_now().passes, passes);
    TEST_ASSERT_EQ(tk.sqes, sqes);
    TEST_ASSERT_EQ(lio_yield().error, LC_ERR_CANCELED);
    grace_steps++;
}

/* The same with a sleep: the grace's end ends it, LC_ERR_CANCELED, at
 * that very instant */
static void sleeps_in_its_grace(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    int64_t from = lio_now().ns;
    TEST_ASSERT_OK(lio_grace());
    TEST_ASSERT_EQ(lio_sleep_until(LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_now().ns, from + GRACE_NS);
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, LC_ERR_CANCELED);
    grace_steps++;
}

static void cancels_into_a_grace(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, reads_in_its_grace, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_in_its_grace, NULL));
    TEST_ASSERT_OK(lio_yield());
    lio_scope_cancel(&scope);
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, 2);
    TEST_ASSERT_EQ(lio_run_counts_now().grace_ended, 2u);
}

static void test_task_a_cancelled_task_waits_again_only_within_its_grace(void) {
    tk_reset(51);
    grace_steps = 0;
    TEST_REQUIRE_OK(tk_run(NULL, cancels_into_a_grace, NULL));
    TEST_ASSERT_EQ(grace_steps, 2u);
}

/* The end of the run is the same cancel: a task asks for its grace there
 * too, to send its last message */
static uint32_t last_messages;

static void says_goodbye(void *arg) {
    uint32_t k = (uint32_t)(uintptr_t)arg;
    TEST_ASSERT_EQ(tk_read(k, LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_OK(lio_grace());
    tk.plan[10 + k].at = lio_now().ns + 1000000;
    tk.plan[10 + k].res = 2;
    lc_result r = tk_read(10 + k, lio_after_ms(100));
    TEST_ASSERT_OK(r);
    TEST_ASSERT_EQ(r.value, 2);
    last_messages++;
}

static void ends_with_goodbyes(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t k = 0; k < 3; k++) TEST_ASSERT_OK(lio_spawn(&scope, says_goodbye, (void *)(uintptr_t)k));
    TEST_ASSERT_OK(lio_spawn(&scope, cl_ends_the_run, NULL));
    TEST_ASSERT_EQ(lio_scope_close(&scope, LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
}

static void test_task_the_end_of_a_run_grants_a_grace_too(void) {
    tk_reset(52);
    last_messages = 0;
    TEST_REQUIRE_OK(tk_run(NULL, ends_with_goodbyes, NULL));
    TEST_ASSERT_EQ(last_messages, 3u);
    TEST_ASSERT_EQ(tk.cancels, 3u);
}

/* --- Given up at the bound --- */

#define STOP_NS (1000 * 1000000LL)   /* design.md's default, which src/task.c takes */

static uintptr_t stubborn_stack;
static uint32_t stubborn_turns;
static bool polite_ended;

/* It ignores its cancel, and runs on, 1 ms a turn */
static void ignores_its_cancel(void *arg) {
    (void)arg;
    uint8_t here = 0;
    stubborn_stack = (uintptr_t)&here;
    for (;;) {
        tk_advance_to(tk.now + 1000000);
        if (lc_is_err(lio_yield())) stubborn_turns++;
    }
}

static void polite(void *arg) {
    (void)arg;
    void *m = cl_take();
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(60000)).error, LC_ERR_CANCELED);
    cl_give_back(m);
    polite_ended = true;
}

static void spawns_a_stubborn_task(void *arg) {
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, polite, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, arg != NULL ? ignores_its_cancel : cl_holds_then_waits, (void *)AT_READ));
    TEST_ASSERT_OK(lio_spawn(&scope, cl_ends_the_run, NULL));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    say("  the first task resumed after the run gave it up\n");
    TEST_ASSERT(false);
}

/* A task that never returns, and one whose read its cancel cannot stop:
 * each, with the first task, which waits for it, is given up at the
 * run's bound, 1 s after its end began, not before; the polite one ended
 * long before; the stack of each stays mapped */
static void test_task_a_task_that_does_not_end_is_given_up_at_the_bound(void) {
    tk_reset(53);
    cl_locks = cl_blocks = 0;
    polite_ended = false;
    stubborn_turns = 0;
    lc_result r = tk_run(NULL, spawns_a_stubborn_task, (void *)1);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 2);
    TEST_ASSERT(polite_ended);
    TEST_ASSERT_EQ(cl_locks, 0);
    TEST_ASSERT_EQ(cl_blocks, 0);
    TEST_ASSERT(tk.now >= cl_cancelled_at + STOP_NS);
    TEST_ASSERT(tk.now <= cl_cancelled_at + STOP_NS + 1000000);
    TEST_ASSERT(stubborn_turns >= 999);
    TEST_ASSERT(page_mapped(stubborn_stack));

    /* The read the kernel will not give back: the run waits in the kernel
     * for it, its wait bounded by the end's bound, then gives up */
    tk_reset(54);
    cl_locks = cl_blocks = 0;
    cl_ended = 0;
    polite_ended = false;
    tk.plan[AT_READ].on_cancel = TK_IGNORED;
    lc_bytes_fill(cl_result, 0xff, sizeof cl_result);
    r = tk_run(NULL, spawns_a_stubborn_task, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 2);
    TEST_ASSERT(polite_ended);
    TEST_ASSERT_EQ(cl_ended, 0u);                 /* never resumed */
    TEST_ASSERT_EQ(cl_result[AT_READ].error, -1);
    TEST_ASSERT_EQ(cl_locks, 1);                  /* what it held stays held */
    TEST_ASSERT_EQ(tk.now, cl_cancelled_at + STOP_NS);
    TEST_ASSERT_EQ(tk.ealready, 1u);
    TEST_ASSERT_EQ(tk.pending, 1u);
    TEST_ASSERT(tk.last_timeout <= STOP_NS);
}

/* --- A ring that fails: no panic; the run ends with its errno --- */

static uint64_t enters_at_failure;
static int64_t failed_at;
static uintptr_t reader_stack;
static bool reader_resumed, yielder_ended, holder_ended, graced_woken;

static void reads_on_a_ring_that_fails(void *arg) {
    (void)arg;
    uint8_t here = 0;
    reader_stack = (uintptr_t)&here;
    (void)cl_take();
    (void)tk_read(0, LIO_NO_DEADLINE);
    reader_resumed = true;
}

static void holds_and_sleeps(void *arg) {
    (void)arg;
    void *m = cl_take();
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(60000)).error, LC_ERR_CANCELED);
    /* No wait can run any more: no grace either */
    TEST_ASSERT_EQ(lio_grace().error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, LC_ERR_CANCELED);
    cl_give_back(m);
    holder_ended = true;
}

static void yields_until_cancelled(void *arg) {
    (void)arg;
    while (lc_is_ok(lio_yield())) {
    }
    yielder_ended = true;
}

/* Cancelled, it asks for its grace and sleeps in it as the ring fails:
 * no deadline can be waited for any more, and its sleep ends at once */
static void sleeps_in_its_grace_as_the_ring_fails(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
    TEST_ASSERT_OK(lio_grace());
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(60000)).error, LC_ERR_CANCELED);
    graced_woken = true;
}

static void breaks_the_ring(void *arg) {
    (void)arg;
    lio_scope inner;
    lio_scope_open(&inner);
    TEST_ASSERT_OK(lio_spawn(&inner, sleeps_in_its_grace_as_the_ring_fails, NULL));
    TEST_ASSERT_OK(lio_yield());   /* the read is submitted, the sleeper sleeps */
    lio_scope_cancel(&inner);
    TEST_ASSERT_OK(lio_yield());   /* it asks for its grace, and sleeps in it */
    TEST_ASSERT_EQ(tk.pending, 1u);
    failed_at = lio_now().ns;
    tk.wait_error = -LC_ERR_BADF;
    enters_at_failure = tk.enters;
    (void)lio_scope_close(&inner, LIO_NO_DEADLINE);
    TEST_ASSERT(graced_woken);
}

static void waits_on_a_ring_that_fails(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, reads_on_a_ring_that_fails, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, holds_and_sleeps, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, yields_until_cancelled, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, breaks_the_ring, NULL));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    say("  the first task resumed after the run gave it up\n");
    TEST_ASSERT(false);
}

/* An enter that fails, as no signal does (EBADF): the tasks that can still
 * run, the sleeper woken by the end's cancel, the one in its grace, the
 * yielder and the closer, clean up and end; the reader, whose read can
 * never be reaped, and the first task,
 * which waits for it, are given up at once, with no enter after the one
 * that failed and no wait for the bound; lio_run gives the errno and 2 */
static void test_task_a_ring_that_fails_ends_the_run_with_its_errno(void) {
    tk_reset(11);
    cl_locks = cl_blocks = 0;
    reader_resumed = yielder_ended = holder_ended = graced_woken = false;
    lc_result r = tk_run(NULL, waits_on_a_ring_that_fails, NULL);
    TEST_ASSERT_EQ(r.error, LC_ERR_BADF);
    TEST_ASSERT_EQ(r.value, 2);
    TEST_ASSERT(holder_ended);
    TEST_ASSERT(yielder_ended);
    TEST_ASSERT(graced_woken);
    TEST_ASSERT(!reader_resumed);
    TEST_ASSERT_EQ(cl_locks, 1);       /* the reader's, never given back */
    TEST_ASSERT_EQ(cl_blocks, 1);
    TEST_ASSERT_EQ(tk.enters, enters_at_failure + 1);
    TEST_ASSERT_EQ(tk.now, failed_at);
    TEST_ASSERT_EQ(tk.pending, 1u);    /* the read, which nothing reaped */
    TEST_ASSERT(page_mapped(reader_stack));
}

/* --- The EINTR rule (src/task.h) --- */

#if LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT
#define CUT_BY_CANCEL LC_ERR_CANCELED
#define CUT_BY_DEADLINE LC_ERR_TIMEDOUT
#else
#define CUT_BY_CANCEL LC_ERR_INTR
#define CUT_BY_DEADLINE LC_ERR_INTR
#endif

static lc_result eintr_result[4];

static void reads_for_eintr(void *arg) {
    uint32_t k = (uint32_t)(uintptr_t)arg;
    eintr_result[k] = tk_read(k, k == 1 ? lio_after_ms(1) : LIO_NO_DEADLINE);
}

static void cuts_with_eintr(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t k = 0; k < 4; k++) TEST_ASSERT_OK(lio_spawn(&scope, reads_for_eintr, (void *)(uintptr_t)k));
    TEST_ASSERT_OK(lio_sleep_until(lio_after_ms(5)));
    lio_scope_cancel(&scope);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    lio_run_counts c = lio_run_counts_now();
    TEST_ASSERT_EQ(c.eintr_cut, LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT ? 2u : 0u);
}

/* A cancel that finds its read running, -EALREADY, and the read then ends
 * with -EINTR, as Linux ends a kernel worker's that it interrupts: the
 * wait gives its reason, the scope's cancel or its deadline; a read that
 * ends with -EINTR on its own, with no cancel of the loop's, gives
 * LC_ERR_INTR; and one that moved bytes as its cancel came, its count */
static void test_task_the_eintr_of_a_cut_read_gives_the_waits_reason(void) {
    tk_reset(55);
    for (uint32_t k = 0; k < 2; k++) {
        tk.plan[k].on_cancel = TK_HELD;
        tk.plan[k].res = -LC_ERR_INTR;
    }
    tk.plan[2].at = TK_START + 2000000;   /* before the cancel */
    tk.plan[2].res = -LC_ERR_INTR;
    tk.plan[3].on_cancel = TK_HELD;
    tk.plan[3].res = 3;
    TEST_REQUIRE_OK(tk_run(NULL, cuts_with_eintr, NULL));
    TEST_ASSERT_EQ(eintr_result[0].error, CUT_BY_CANCEL);
    TEST_ASSERT_EQ(eintr_result[0].value, 0);
    TEST_ASSERT_EQ(eintr_result[1].error, CUT_BY_DEADLINE);
    TEST_ASSERT_EQ(eintr_result[1].value, 0);
    TEST_ASSERT_EQ(eintr_result[2].error, LC_ERR_INTR);
    TEST_ASSERT_OK(eintr_result[3]);
    TEST_ASSERT_EQ(eintr_result[3].value, 3);
    TEST_ASSERT_EQ(tk.ealready, 3u);
}

static void test_task_grace_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_grace();
}

static void test_task_run_end_outside_a_task_stops_the_program(void) {
    dies();
    lio_run_end_now();
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    TEST_RUN(test_task_run_runs_main_and_returns);
    TEST_RUN(test_task_options_have_defaults_and_ranges);
    TEST_RUN(test_task_feature_macro);
    TEST_RUN(test_task_deadlines_saturate);
    TEST_RUN(test_task_a_pass_runs_each_ready_task_once);
    TEST_RUN(test_task_a_task_that_never_waits_holds_the_others_one_pass);
    TEST_RUN(test_task_a_scope_closes_once_every_task_has_ended);
    TEST_RUN(test_task_a_close_cancels_what_is_left_at_its_deadline);
    TEST_RUN(test_task_a_cancel_reaches_every_scope_below);
    TEST_RUN(test_task_no_spawn_into_a_scope_being_closed);
    TEST_RUN(test_task_spawn_refuses_at_each_cap);
    TEST_RUN(test_task_stacks_come_in_classes);
    TEST_RUN(test_task_the_byte_below_a_stack_faults);
    TEST_RUN(test_task_the_bottom_of_the_guard_faults);
    TEST_RUN(test_task_a_deep_recursion_faults_on_the_guard);
    TEST_RUN(test_task_a_frame_larger_than_the_guard_faults);
    TEST_RUN(test_task_a_debug_build_measures_how_deep_each_stack_went);
    /* 100,000 stacks mapped and unmapped: 5 s of a debug build on a laptop,
     * which is too near the 10 s of the others for a runner that is busy */
    TEST_RUN_TIMEOUT(test_task_100000_tasks_spawn_and_end_with_no_growth, 60000);
    TEST_RUN_TIMEOUT(test_task_a_pass_costs_the_same_with_10_or_10000_idle_tasks, 60000);
    TEST_RUN(test_task_two_threads_run_a_loop_each);
    TEST_RUN(test_task_run_on_linux_runs_or_says_why_not);

    TEST_RUN(test_task_spawn_outside_a_task_stops_the_program);
    TEST_RUN(test_task_scope_open_outside_a_task_stops_the_program);
    TEST_RUN(test_task_scope_close_outside_a_task_stops_the_program);
    TEST_RUN(test_task_scope_cancel_outside_a_task_stops_the_program);
    TEST_RUN(test_task_yield_outside_a_task_stops_the_program);
    TEST_RUN(test_task_yield_from_another_thread_stops_the_program);
    TEST_RUN(test_task_spawn_after_the_run_stops_the_program);
    TEST_RUN(test_task_run_inside_a_task_stops_the_program);
    TEST_RUN(test_task_a_task_that_ends_with_a_scope_open_stops_the_program);
    TEST_RUN(test_task_a_scope_closed_out_of_order_stops_the_program);
    TEST_RUN(test_task_a_scope_closed_by_another_task_stops_the_program);
    TEST_RUN(test_task_a_scope_never_opened_stops_the_program);
    TEST_RUN(test_task_a_scope_used_after_its_close_stops_the_program);
    TEST_RUN(test_task_a_scope_closed_twice_stops_the_program);
    TEST_RUN(test_task_a_scope_opened_twice_stops_the_program);
    TEST_RUN(test_task_a_copied_scope_stops_the_program);
    TEST_RUN(test_task_a_scope_in_a_frame_that_returned_stops_the_program);
    TEST_RUN(test_task_a_scope_in_a_returned_frame_that_was_written_over_stops_the_program);

    TEST_RUN(test_task_a_task_resumes_once_its_operation_is_done);
    TEST_RUN(test_task_a_resume_with_a_completion_due_stops_the_program);
    TEST_RUN(test_task_a_resume_with_a_cancel_due_stops_the_program);
    TEST_RUN(test_task_a_second_operation_of_a_task_stops_the_program);
    TEST_RUN(test_task_a_record_of_another_task_stops_the_program);
    TEST_RUN(test_task_a_task_that_ends_with_an_operation_stops_the_program);

    TEST_RUN(test_task_sleep_until_has_its_feature_macro);
    TEST_RUN(test_task_every_wait_takes_a_deadline);
    TEST_RUN(test_task_sleep_until_waits_in_the_kernel_until_its_deadline);
    TEST_RUN(test_task_sleepers_wake_nearest_first_ties_in_order);
    TEST_RUN(test_task_a_cancel_ends_a_sleep);
    TEST_RUN(test_task_a_wait_cut_by_a_signal_is_waited_out);
    TEST_RUN(test_task_sleep_until_on_the_real_clock);
    TEST_RUN_TIMEOUT(test_task_10000_deadlines_in_random_order_fire_in_order_never_early, 60000);
    TEST_RUN(test_task_a_completion_that_races_its_deadline_gives_one_result);
    TEST_RUN(test_task_a_cancel_that_finds_its_read_done_changes_nothing);
    TEST_RUN(test_task_a_deadline_fires_within_two_passes_of_its_time);
    TEST_RUN(test_task_a_cancel_ends_an_operations_wait);
    TEST_RUN(test_task_a_run_without_a_clock_fails_before_it_starts);
    TEST_RUN(test_task_a_clock_lost_in_a_run_stops_the_program);
    TEST_RUN(test_task_a_sleep_nothing_can_end_stops_the_program);

    /* A.6 */
    TEST_RUN(test_task_grace_has_its_feature_macro);
    TEST_RUN(test_task_a_task_cancelled_at_each_wait_resumes_and_gives_back_what_it_holds);
    TEST_RUN(test_task_grace_does_nothing_for_a_task_not_cancelled);
    TEST_RUN(test_task_a_cancelled_task_waits_again_only_within_its_grace);
    TEST_RUN(test_task_the_end_of_a_run_grants_a_grace_too);
    TEST_RUN(test_task_a_task_that_does_not_end_is_given_up_at_the_bound);
    TEST_RUN(test_task_a_ring_that_fails_ends_the_run_with_its_errno);
    TEST_RUN(test_task_the_eintr_of_a_cut_read_gives_the_waits_reason);
    TEST_RUN(test_task_grace_outside_a_task_stops_the_program);
    TEST_RUN(test_task_run_end_outside_a_task_stops_the_program);

    return test_main();
}
