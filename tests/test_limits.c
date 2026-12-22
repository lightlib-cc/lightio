/*
 * test_limits.c — the options and limits of lio_run (A.10): every cap of
 * design.md's rule 6 in lio_options, its default, its range, and its count
 * (lio_caps_met); and a run's table of operations and ring sized from its
 * max_tasks (src/task.c, lio_run_sizes).
 *
 * Each run is on a kernel of the suite's own, through the ring's seam, as
 * test_task's and test_handle's are, so the suite needs no io_uring. It
 * holds Linux's rules for the sizes of a ring's queues (IORING_MAX_ENTRIES,
 * IORING_MAX_CQ_ENTRIES: a larger one is EINVAL), maps the queues in memory
 * of the process's, so that they count in its mappings, and has a clock of
 * its own, which moves only as the run waits with a timeout. It takes
 * reads, on its fd LK_FD alone, and holds each until a cancel cuts it, or,
 * as a test asks, completes every read it holds at once as the run waits.
 * Every completion it posts is checked to have room in the completion
 * queue (design.md, 6.4), and it keeps the most that ever waited there.
 *
 * What it checks, as A.10's "Done when" asks, "a test meets each cap, and
 * finds the documented error, no growth, and recovery":
 *   - tasks (max_tasks): lio_spawn's LC_ERR_AGAIN, 1,000 times, with the
 *     run's tasks, stacks and records and the process's mappings and size
 *     unchanged, the count, and a spawn that succeeds once a task ends, for
 *     several rounds;
 *   - stack bytes (max_stack_bytes): the same, below max_tasks, by class;
 *   - handles (max_handles): lio_adopt's LC_ERR_MFILE, with the process's
 *     fds, mappings and the table's counts unchanged, and an adopt that
 *     succeeds once a handle is closed, or released;
 *   - operations (max_tasks again): every task waiting on a read at once,
 *     the table holding a record for each, a task more refused, and the
 *     completion queue room for each read and its cancel's at once, all of
 *     them posted together, with max_tasks + 1 a power of two so that the
 *     queue is no larger than that needs, for several rounds with no
 *     growth;
 *   - each field of lio_options at 0, at its range's ends and past them
 *     (design.md, 6.1): LC_ERR_INVAL before anything is made, or a run;
 *   - the sizes of a run's table and ring for max_tasks across its range;
 *   - tables too large for the memory the process may have: LC_ERR_NOMEM
 *     at the run's start, with nothing left, then a run that fits;
 *   - the counts: each of a cap, monotonic, read with no system call.
 * The caps of later releases (connections, buffers, kernel workers, the
 * idle limit, grace and stop) are carried and checked in their ranges
 * here; meeting each is their item's (N.2, P.5, F.5, N.3, A.6).
 */

#include "test.h"
#include "../src/handle.h"
#include "../src/ops.h"
#include "../src/task.h"
#include <lightc/print.h>
#include <lightc/signal.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightio/version.h>

/* ===== A kernel of the suite's own ===== */

#define LK_RING_FD   4999
#define LK_FD        5000                     /* the reads' fd: none of the process's */
#define LK_SQ_MAX    32768u                   /* Linux's IORING_MAX_ENTRIES */
#define LK_CQ_MAX    65536u                   /* Linux's IORING_MAX_CQ_ENTRIES */
#define LK_RECORDS   (LIO_MAX_TASKS_LIMIT + 1)
#define LK_START     1000000000000LL          /* the clock as each run begins: 1,000 s */

static struct {
    bool          open, enabled;
    bool          complete_on_wait;   /* complete every read held, at once, as the run waits */
    bool          refuse_setup;       /* io_uring_setup gives ENOSYS: a run that gets past its options */
    uint32_t      sq, cq;
    uint8_t      *queues;
    size_t        queues_size;
    lio_uring_sqe *sqes;
    size_t        sqes_size;
    int64_t       now;
    uint32_t      held;
    uint32_t      stuck;
    uint64_t      setups, closes, einval, reads, cancels, overflows, most_waiting, most_held;
    const char   *failed;
} lk;

static uint64_t lk_held[LK_RECORDS];   /* by the record's index: the read's user_data, or 0 */

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static void lk_fail(const char *why) {
    if (lk.failed == NULL) lk.failed = why;
}

static uint32_t *lk_word(uint32_t offset) {
    return (uint32_t *)(lk.queues + offset);
}

static uint32_t lk_waiting(void) {
    return __atomic_load_n(lk_word(12), __ATOMIC_ACQUIRE) - __atomic_load_n(lk_word(8), __ATOMIC_ACQUIRE);
}

/* Post a completion, which must have room in the queue (6.4) */
static void lk_post(uint64_t user_data, int32_t res) {
    uint32_t tail = __atomic_load_n(lk_word(12), __ATOMIC_RELAXED);
    if (tail - __atomic_load_n(lk_word(8), __ATOMIC_ACQUIRE) >= lk.cq) {
        lk.overflows++;
        lk_fail("the completion queue overflows");
        return;
    }
    lio_uring_cqe *cqes = (lio_uring_cqe *)(lk.queues + 64);
    cqes[tail & (lk.cq - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(lk_word(12), tail + 1, __ATOMIC_RELEASE);
    if (tail + 1 - __atomic_load_n(lk_word(8), __ATOMIC_ACQUIRE) > lk.most_waiting)
        lk.most_waiting = tail + 1 - __atomic_load_n(lk_word(8), __ATOMIC_ACQUIRE);
}

static void lk_reset(void) {
    lc_bytes_fill(&lk, 0, sizeof lk);
    lc_bytes_fill(lk_held, 0, sizeof lk_held);
    lk.now = LK_START;
}

static bool lk_power_of_two(uint32_t n) {
    return n != 0 && (n & (n - 1)) == 0;
}

static lc_sysret lk_setup(uint32_t entries, lio_uring_params *params) {
    uint32_t flags = params->flags, cq = params->cq_entries;
    lk.setups++;
    if (lk.refuse_setup) return -LC_ERR_NOSYS;
    if (lk.open) {
        lk_fail("a second ring at once");
        return -LC_ERR_NOMEM;
    }
    /* Linux's rules (io_uring_setup(2), io_uring/io_uring.c): an SQ of 1
     * to IORING_MAX_ENTRIES, and, with IORING_SETUP_CQSIZE, a CQ of no
     * more than IORING_MAX_CQ_ENTRIES and no fewer than the SQ's */
    if (!(flags & LIO_IORING_SETUP_CQSIZE) || entries == 0 || entries > LK_SQ_MAX || cq == 0 || cq > LK_CQ_MAX ||
        cq < entries) {
        lk.einval++;
        return -LC_ERR_INVAL;
    }
    if (!lk_power_of_two(entries) || !lk_power_of_two(cq)) lk_fail("a queue of entries not a power of two");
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
    lk.sq = entries;
    lk.cq = cq;
    lk.open = true;
    lk.enabled = false;
    return LK_RING_FD;
}

static lc_result_ptr lk_map(int32_t fd, size_t length, uint64_t offset) {
    if (fd != LK_RING_FD || !lk.open) return lc_err_ptr(LC_ERR_BADF);
    void *at = lc_kernel_map_memory(NULL, length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (at == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    if (offset == LIO_IORING_OFF_SQES) {
        lk.sqes = at;
        lk.sqes_size = length;
    } else {
        lk.queues = at;
        lk.queues_size = length;
        *lk_word(16) = lk.sq - 1;
        *lk_word(20) = lk.cq - 1;
        *lk_word(24) = lk.sq;
        *lk_word(28) = lk.cq;
    }
    return lc_ok_ptr(at);
}

static void lk_unmap(void *address, size_t length) {
    if (address == lk.queues) lk.queues = NULL;
    if (address == (void *)lk.sqes) lk.sqes = NULL;
    (void)lc_kernel_unmap_memory(address, length);
}

static void lk_close(int32_t fd) {
    if (fd != LK_RING_FD) lk_fail("a close of another ring");
    lk.open = false;
    lk.closes++;
}

static lc_sysret lk_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    (void)arg;
    (void)nr_args;
    if (lk.enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) lk.enabled = true;
    return 0;
}

/* A read is held, by its record's index; a cancel cuts the read it names
 * (-ECANCELED), then gives its own 0, or -ENOENT for one not held */
static void lk_take(const lio_uring_sqe *sqe) {
    if (sqe->opcode == LIO_IORING_OP_READ) {
        uint32_t index = lio_ops_index_of(sqe->user_data);
        if (sqe->fd != LK_FD || index >= LK_RECORDS || lk_held[index] != 0) {
            lk_fail("a read of another fd, or a second of one record");
            lk_post(sqe->user_data, -LC_ERR_BADF);
            return;
        }
        lk_held[index] = sqe->user_data;
        lk.reads++;
        if (++lk.held > lk.most_held) lk.most_held = lk.held;
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL) {
        lk_fail("an opcode the run's ring does not allow");
        lk_post(sqe->user_data, -LC_ERR_ACCES);
        return;
    }
    lk.cancels++;
    uint32_t index = lio_ops_index_of(sqe->addr);
    if (index < LK_RECORDS && lk_held[index] == sqe->addr) {
        lk_held[index] = 0;
        lk.held--;
        lk_post(sqe->addr, -LC_ERR_CANCELED);
        lk_post(sqe->user_data, 0);
        return;
    }
    lk_post(sqe->user_data, -LC_ERR_NOENT);
}

static void lk_complete_all(void) {
    for (uint32_t i = 0; i < LK_RECORDS && lk.held > 0; i++) {
        if (lk_held[i] == 0) continue;
        uint64_t user_data = lk_held[i];
        lk_held[i] = 0;
        lk.held--;
        lk_post(user_data, 8);
    }
}

static lc_sysret lk_enter_with(uint32_t to_submit, uint32_t min_complete, uint32_t flags, const lio_timespec *timeout) {
    uint32_t *head = lk_word(0);
    uint32_t tail = __atomic_load_n(lk_word(4), __ATOMIC_ACQUIRE);
    if (tail - *head < to_submit) lk_fail("an enter offered more than is staged");
    const uint32_t *array = (const uint32_t *)(lk.queues + 64 + lk.cq * sizeof(lio_uring_cqe));
    for (uint32_t i = 0; i < to_submit; i++) lk_take(&lk.sqes[array[(*head + i) & (lk.sq - 1)] & (lk.sq - 1)]);
    __atomic_store_n(head, *head + to_submit, __ATOMIC_RELEASE);
    if (!(flags & LIO_IORING_ENTER_GETEVENTS) || min_complete == 0 || lk_waiting() > 0) return (lc_sysret)to_submit;

    /* It waits */
    if (lk.complete_on_wait && lk.held > 0) {
        lk_complete_all();
        lk.stuck = 0;
        return (lc_sysret)to_submit;
    }
    if (timeout != NULL) {
        lk.now += timeout->tv_sec * 1000000000LL + timeout->tv_nsec;
        lk.stuck = 0;
        return to_submit > 0 ? (lc_sysret)to_submit : -LC_ERR_TIME;
    }
    if (++lk.stuck > 100) {
        say("  the suite's kernel: the run waits for what nothing will complete\n");
        lc_kernel_exit(97);
    }
    return -LC_ERR_INTR;
}

static lc_sysret lk_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    if (fd != LK_RING_FD) lk_fail("an enter on another ring");
    return lk_enter_with(to_submit, min_complete, flags, NULL);
}

static lc_sysret lk_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                const lio_timespec *timeout) {
    if (fd != LK_RING_FD) lk_fail("an enter on another ring");
    return lk_enter_with(to_submit, min_complete, flags, timeout);
}

static lc_sysret lk_clock(lc_timespec *now) {
    now->seconds = lk.now / 1000000000LL;
    now->nanoseconds = lk.now % 1000000000LL;
    return 0;
}

static const lio_ring_kernel lk_kernel = {
    .setup = lk_setup, .enter = lk_enter, .register_ring = lk_register, .map = lk_map, .unmap = lk_unmap,
    .close = lk_close, .clock = lk_clock, .enter_timed = lk_enter_timed,
};

static lc_result lk_run(const lio_options *options, lio_task_fn main, void *arg) {
    return lio_run_on(&lk_kernel, options, main, arg);
}

/* ===== The process's footprint ===== */

/* The process's mappings, and their size in pages, from /proc/self/maps;
 * whether statm agrees, as it does but under an emulator of another
 * machine, as qemu-aarch64, whose statm is its own (test_task's measure) */
typedef struct {
    uint64_t size, mappings;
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

static footprint measure(void) {
    footprint f = { 0, 0, false };
    static char buf[1 << 16];
    uint64_t statm_size = 0;
    lc_sysret fd = lc_kernel_open_file("/proc/self/statm", O_RDONLY | O_CLOEXEC, 0);
    if (fd >= 0) {
        lc_sysret n = lc_kernel_read_bytes((int32_t)fd, buf, sizeof buf);
        for (lc_sysret i = 0; i < n && buf[i] >= '0' && buf[i] <= '9'; i++)
            statm_size = statm_size * 10 + (uint64_t)(buf[i] - '0');
        lc_kernel_close_file((int32_t)fd);
    }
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

/* The fds the process has open, of the first 4,096 */
static uint32_t open_fds(void) {
    uint32_t n = 0;
    for (int32_t fd = 0; fd < 4096; fd++) n += lc_kernel_fcntl(fd, F_GETFD, 0) >= 0;
    return n;
}

static void say_number(const char *what, uint64_t n) {
    say(what);
    lc_print_unsigned(TEST_FD, n);
}

static void dies(void) {
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
}

static int32_t main_ran;

static void note_main(void *arg) {
    (void)arg;
    main_ran++;
}

/* ===== Every cap has a default ===== */

static void test_limits_every_cap_has_its_default(void) {
    lio_options d = lio_options_default();
    TEST_ASSERT_EQ(d.max_tasks, 2048u);
    TEST_ASSERT_EQ(d.max_stack_bytes, 128ull * 1024 * 1024);
    TEST_ASSERT_EQ(d.default_stack, 64u * 1024);
    TEST_ASSERT_EQ(d.max_handles, 4096u);
    TEST_ASSERT_EQ(d.max_connections, 1024u);
    TEST_ASSERT_EQ(d.max_per_peer, 64u);
    TEST_ASSERT_EQ(d.buffers, 1024u);
    TEST_ASSERT_EQ(d.buffer_size, 16u * 1024);
    TEST_ASSERT_EQ(d.kernel_workers, 4u);
    TEST_ASSERT_EQ(d.idle_ms, 30000);
    TEST_ASSERT_EQ(d.grace_ms, 250);
    TEST_ASSERT_EQ(d.stop_ms, 1000);
    TEST_ASSERT_EQ(d.modules, 0u);
    TEST_ASSERT_EQ(LIO_HAS_LIMITS, 20099);
    /* The limits, as <lightio/lightio.h> documents them */
    TEST_ASSERT_EQ(LIO_MAX_TASKS_LIMIT, 32767u);
    TEST_ASSERT_EQ(LIO_MAX_STACK_BYTES_LIMIT, 32767ull * 1024 * 1024);
    TEST_ASSERT_EQ(LIO_BUFFERS_LIMIT, 32768u);
    TEST_ASSERT_EQ(LIO_BUFFER_SIZE_LIMIT, 1024u * 1024);
    TEST_ASSERT_EQ(LIO_KERNEL_WORKERS_LIMIT, 1024u);
    TEST_ASSERT_EQ(LIO_GRACE_MS_LIMIT, 86400000);
    TEST_ASSERT_EQ(LIO_STOP_MS_LIMIT, 86400000);
}

/* ===== Each field at 0, at its range's ends, and past them (6.1) =====
 *
 * On a kernel whose io_uring_setup gives ENOSYS: an options in its ranges
 * gets that far, and the run fails with ENOSYS; one out of them fails with
 * LC_ERR_INVAL first, with nothing made, not even a setup asked for. */

typedef enum {
    F_MAX_TASKS, F_MAX_STACK_BYTES, F_DEFAULT_STACK, F_MAX_HANDLES, F_MAX_CONNECTIONS, F_MAX_PER_PEER,
    F_BUFFERS, F_BUFFER_SIZE, F_KERNEL_WORKERS, F_IDLE_MS, F_GRACE_MS, F_STOP_MS, F_MODULES,
} field_id;

typedef struct {
    field_id field;
    int64_t  value;        /* as the field's type takes it */
    uint64_t wide;         /* for max_stack_bytes, a uint64_t */
    bool     in_range;
} option_case;

static lio_options with(const option_case *c) {
    lio_options o = lio_options_default();
    switch (c->field) {
    case F_MAX_TASKS: o.max_tasks = (uint32_t)c->value; break;
    case F_MAX_STACK_BYTES: o.max_stack_bytes = c->wide; break;
    case F_DEFAULT_STACK: o.default_stack = (uint32_t)c->value; break;
    case F_MAX_HANDLES: o.max_handles = (uint32_t)c->value; break;
    case F_MAX_CONNECTIONS: o.max_connections = (uint32_t)c->value; break;
    case F_MAX_PER_PEER: o.max_per_peer = (uint32_t)c->value; break;
    case F_BUFFERS: o.buffers = (uint32_t)c->value; break;
    case F_BUFFER_SIZE: o.buffer_size = (uint32_t)c->value; break;
    case F_KERNEL_WORKERS: o.kernel_workers = (uint32_t)c->value; break;
    case F_IDLE_MS: o.idle_ms = c->value; break;
    case F_GRACE_MS: o.grace_ms = c->value; break;
    case F_STOP_MS: o.stop_ms = c->value; break;
    case F_MODULES: o.modules = (uint32_t)c->value; break;
    }
    return o;
}

#define U32MAX ((int64_t)UINT32_MAX)
#define DAY    86400000LL

static const option_case option_cases[] = {
    { F_MAX_TASKS, 0, 0, false },
    { F_MAX_TASKS, 1, 0, true },
    { F_MAX_TASKS, LIO_MAX_TASKS_LIMIT, 0, true },
    { F_MAX_TASKS, LIO_MAX_TASKS_LIMIT + 1, 0, false },
    { F_MAX_TASKS, (1 << 24) - 1, 0, false },
    { F_MAX_TASKS, U32MAX, 0, false },
    { F_MAX_STACK_BYTES, 0, 0, false },
    { F_MAX_STACK_BYTES, 0, 1, true },
    { F_MAX_STACK_BYTES, 0, LIO_MAX_STACK_BYTES_LIMIT, true },
    { F_MAX_STACK_BYTES, 0, LIO_MAX_STACK_BYTES_LIMIT + 1, false },
    { F_MAX_STACK_BYTES, 0, UINT64_MAX, false },
    { F_DEFAULT_STACK, 0, 0, false },
    { F_DEFAULT_STACK, 1, 0, false },
    { F_DEFAULT_STACK, LIO_STACK_16K - 1, 0, false },
    { F_DEFAULT_STACK, LIO_STACK_16K, 0, true },
    { F_DEFAULT_STACK, LIO_STACK_16K + 1, 0, false },
    { F_DEFAULT_STACK, LIO_STACK_64K, 0, true },
    { F_DEFAULT_STACK, LIO_STACK_256K, 0, true },
    { F_DEFAULT_STACK, LIO_STACK_1M, 0, true },
    { F_DEFAULT_STACK, LIO_STACK_1M + 1, 0, false },
    { F_DEFAULT_STACK, U32MAX, 0, false },
    { F_MAX_HANDLES, 0, 0, false },
    { F_MAX_HANDLES, 1, 0, true },
    { F_MAX_HANDLES, LIO_MAX_HANDLES_LIMIT, 0, true },
    { F_MAX_HANDLES, LIO_MAX_HANDLES_LIMIT + 1, 0, false },
    { F_MAX_HANDLES, U32MAX, 0, false },
    { F_MAX_CONNECTIONS, 0, 0, false },
    { F_MAX_CONNECTIONS, 1, 0, true },
    { F_MAX_CONNECTIONS, LIO_MAX_CONNECTIONS_LIMIT, 0, true },
    { F_MAX_CONNECTIONS, LIO_MAX_CONNECTIONS_LIMIT + 1, 0, false },
    { F_MAX_CONNECTIONS, U32MAX, 0, false },
    { F_MAX_PER_PEER, 0, 0, false },
    { F_MAX_PER_PEER, 1, 0, true },
    { F_MAX_PER_PEER, LIO_MAX_PER_PEER_LIMIT, 0, true },
    { F_MAX_PER_PEER, LIO_MAX_PER_PEER_LIMIT + 1, 0, false },
    { F_MAX_PER_PEER, U32MAX, 0, false },
    { F_BUFFERS, 0, 0, false },
    { F_BUFFERS, 1, 0, true },
    { F_BUFFERS, LIO_BUFFERS_LIMIT, 0, true },
    { F_BUFFERS, LIO_BUFFERS_LIMIT + 1, 0, false },
    { F_BUFFERS, U32MAX, 0, false },
    { F_BUFFER_SIZE, 0, 0, false },
    { F_BUFFER_SIZE, 1, 0, true },
    { F_BUFFER_SIZE, LIO_BUFFER_SIZE_LIMIT, 0, true },
    { F_BUFFER_SIZE, LIO_BUFFER_SIZE_LIMIT + 1, 0, false },
    { F_BUFFER_SIZE, U32MAX, 0, false },
    { F_KERNEL_WORKERS, 0, 0, false },
    { F_KERNEL_WORKERS, 1, 0, true },
    { F_KERNEL_WORKERS, LIO_KERNEL_WORKERS_LIMIT, 0, true },
    { F_KERNEL_WORKERS, LIO_KERNEL_WORKERS_LIMIT + 1, 0, false },
    { F_KERNEL_WORKERS, U32MAX, 0, false },
    /* Only the idle limit can be turned off, and by name */
    { F_IDLE_MS, 0, 0, false },
    { F_IDLE_MS, 1, 0, true },
    { F_IDLE_MS, LIO_IDLE_LIMIT_MAX_MS, 0, true },
    { F_IDLE_MS, LIO_IDLE_LIMIT_MAX_MS + 1LL, 0, false },
    { F_IDLE_MS, LIO_NO_IDLE_LIMIT, 0, true },
    { F_IDLE_MS, INT64_MAX - 1, 0, false },
    { F_IDLE_MS, -1, 0, false },
    { F_IDLE_MS, INT64_MIN, 0, false },
    { F_GRACE_MS, 0, 0, false },
    { F_GRACE_MS, 1, 0, true },
    { F_GRACE_MS, DAY, 0, true },
    { F_GRACE_MS, DAY + 1, 0, false },
    { F_GRACE_MS, INT64_MAX, 0, false },
    { F_GRACE_MS, -1, 0, false },
    { F_GRACE_MS, INT64_MIN, 0, false },
    { F_STOP_MS, 0, 0, false },
    { F_STOP_MS, 1, 0, true },
    { F_STOP_MS, DAY, 0, true },
    { F_STOP_MS, DAY + 1, 0, false },
    { F_STOP_MS, INT64_MAX, 0, false },
    { F_STOP_MS, -1, 0, false },
    { F_STOP_MS, INT64_MIN, 0, false },
    { F_MODULES, 0, 0, true },
    { F_MODULES, 1, 0, false },
    { F_MODULES, 1LL << 31, 0, false },
    { F_MODULES, U32MAX, 0, false },
};

#define OPTION_CASES (sizeof option_cases / sizeof option_cases[0])

static void test_limits_each_option_at_0_at_its_ends_and_past_them(void) {
    lk_reset();
    lk.refuse_setup = true;
    /* Every case twice: the first round leaves the heap the blocks such
     * runs take, which it keeps for the next (lightc's large block cache);
     * the second must take nothing more */
    footprint before = { 0, 0, false };
    uint32_t in = 0, out = 0;
    for (uint32_t round = 0; round < 2; round++) {
        if (round == 1) before = measure();
        for (uint32_t i = 0; i < OPTION_CASES; i++) {
            const option_case *c = &option_cases[i];
            lio_options o = with(c);
            uint64_t setups = lk.setups;
            lc_result r = lk_run(&o, note_main, NULL);
            if (c->in_range) {
                in += round == 0;
                TEST_ASSERT_EQ(r.error, LC_ERR_NOSYS);   /* past its options, to the ring */
                TEST_ASSERT_EQ(lk.setups, setups + 1);
            } else {
                out += round == 0;
                TEST_ASSERT_EQ(r.error, LC_ERR_INVAL);
                TEST_ASSERT_EQ(lk.setups, setups);       /* nothing made */
            }
            if (r.error != (c->in_range ? LC_ERR_NOSYS : LC_ERR_INVAL)) {
                say_number("  the case that failed: ", i);
                say("\n");
            }
        }
        /* The all-zero options, as a program that forgot
         * lio_options_default has: every cap 0, so LC_ERR_INVAL */
        lio_options zero;
        lc_bytes_fill(&zero, 0, sizeof zero);
        TEST_ASSERT_EQ(lk_run(&zero, note_main, NULL).error, LC_ERR_INVAL);
        /* NULL: the defaults */
        TEST_ASSERT_EQ(lk_run(NULL, note_main, NULL).error, LC_ERR_NOSYS);
    }
    TEST_ASSERT_EQ(main_ran, 0);
    TEST_ASSERT(!lk.open);
    footprint after = measure();
    TEST_ASSERT_EQ(after.mappings, before.mappings);
    TEST_ASSERT_EQ(after.size, before.size);
    say_number("  options in their ranges: ", in);
    say_number(", out of them: ", out);
    say("\n");
    TEST_ASSERT(in >= 25 && out >= 45);
}

/* The ends of the ranges that size what the run makes, on the suite's
 * working kernel: a run of each, which must start and end */
static void test_limits_the_ends_of_each_range_run(void) {
    lk_reset();
    static const field_id fields[] = { F_MAX_TASKS, F_MAX_STACK_BYTES, F_MAX_HANDLES, F_MAX_CONNECTIONS,
                                       F_MAX_PER_PEER, F_BUFFERS, F_BUFFER_SIZE, F_KERNEL_WORKERS,
                                       F_IDLE_MS, F_GRACE_MS, F_STOP_MS };
    for (uint32_t f = 0; f < sizeof fields / sizeof fields[0]; f++) {
        for (uint32_t i = 0; i < OPTION_CASES; i++) {
            const option_case *c = &option_cases[i];
            if (c->field != fields[f] || !c->in_range) continue;
            /* max_handles at its limit takes a table of 640 MiB: its
             * allocation is the next test's */
            if (c->field == F_MAX_HANDLES && c->value == LIO_MAX_HANDLES_LIMIT) continue;
            lio_options o = with(c);
            /* max_stack_bytes of 1: no stack fits, not even main's */
            int32_t expect = c->field == F_MAX_STACK_BYTES && c->wide == 1 ? LC_ERR_AGAIN : 0;
            int32_t ran = main_ran;
            TEST_ASSERT_EQ(lk_run(&o, note_main, NULL).error, expect);
            TEST_ASSERT_EQ(main_ran, ran + (expect == 0));
            TEST_ASSERT(!lk.open);
        }
    }
    TEST_ASSERT_EQ(lk.overflows, 0u);
    TEST_ASSERT(lk.failed == NULL);
}

/* ===== The table and the ring, sized from max_tasks ===== */

static uint32_t seen_records, seen_sq, seen_cq;

static void notes_its_sizes(void *arg) {
    (void)arg;
    seen_records = lio_run_table()->capacity;
    seen_sq = lio_run_ring()->sq_entries;
    seen_cq = lio_run_ring()->cq_entries;
    TEST_ASSERT_EQ(lio_run_table()->live, 0u);
}

static uint32_t power_at_least(uint32_t n) {
    uint32_t p = 1;
    while (p < n) p <<= 1;
    return p;
}

static void test_limits_the_table_and_the_ring_are_sized_from_max_tasks(void) {
    static const uint32_t counts[] = { 1, 2, 3, 255, 256, 511, 1023, 2047, 2048, 4096, 16383, 16384, 32766,
                                       LIO_MAX_TASKS_LIMIT };
    lk_reset();
    for (uint32_t i = 0; i < sizeof counts / sizeof counts[0]; i++) {
        lio_options o = lio_options_default();
        o.max_tasks = counts[i];
        TEST_REQUIRE_OK(lk_run(&o, notes_its_sizes, NULL));
        /* A record for each task's operation, and one for the loop's own */
        TEST_ASSERT_EQ(seen_records, counts[i] + 1);
        /* The completion queue: room for an operation's completion and its
         * cancel's, for each record, and no more than the power of two
         * that takes */
        TEST_ASSERT(seen_cq >= 2 * seen_records);
        TEST_ASSERT_EQ(seen_cq, power_at_least(2 * seen_records));
        TEST_ASSERT(seen_cq <= LK_CQ_MAX);
        /* The submission queue: the records' power of two, 512 at most */
        TEST_ASSERT_EQ(seen_sq, power_at_least(seen_records) < 512 ? power_at_least(seen_records) : 512u);
        TEST_ASSERT(seen_sq <= seen_cq);
        TEST_ASSERT_EQ(lk.sq, seen_sq);
        TEST_ASSERT_EQ(lk.cq, seen_cq);
    }
    /* The defaults: 2,048 tasks, 2,049 records, 512 SQEs, 8,192 completions */
    TEST_REQUIRE_OK(lk_run(NULL, notes_its_sizes, NULL));
    TEST_ASSERT_EQ(seen_records, 2049u);
    TEST_ASSERT_EQ(seen_sq, 512u);
    TEST_ASSERT_EQ(seen_cq, 8192u);
    /* The limit: Linux's largest completion queue, filled */
    lio_options o = lio_options_default();
    o.max_tasks = LIO_MAX_TASKS_LIMIT;
    TEST_REQUIRE_OK(lk_run(&o, notes_its_sizes, NULL));
    TEST_ASSERT_EQ(seen_cq, LK_CQ_MAX);
    TEST_ASSERT_EQ(2 * seen_records, LK_CQ_MAX);
    TEST_ASSERT_EQ(lk.einval, 0u);
    TEST_ASSERT(lk.failed == NULL);
}

/* ===== The cap on tasks ===== */

#define CAP_TASKS 16
#define REFUSALS  1000
#define ROUNDS    5

static volatile bool done_flag[CAP_TASKS];
static volatile uint32_t ended_count;

static void spins_until_done(void *arg) {
    uint32_t i = (uint32_t)(uintptr_t)arg;
    while (!done_flag[i]) (void)lio_yield();
    ended_count++;
}

static bool counts_same(lio_run_counts a, lio_run_counts b) {
    return a.live == b.live && a.records_used == b.records_used && a.stack_bytes == b.stack_bytes &&
           a.mapped_bytes == b.mapped_bytes && a.spawned == b.spawned;
}

/* End the spinner of index i, and wait for it to have ended */
static void ends_one(uint32_t i) {
    uint32_t before = ended_count;
    done_flag[i] = true;
    while (ended_count == before) TEST_REQUIRE_OK(lio_yield());
    done_flag[i] = false;
}

static footprint task_cap_first, task_cap_last;

static void meets_the_task_cap(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t i = 1; i < CAP_TASKS; i++) TEST_ASSERT_OK(lio_spawn(&scope, spins_until_done, (void *)(uintptr_t)i));
    for (uint32_t round = 0; round < ROUNDS; round++) {
        lio_caps m0 = lio_caps_met();
        lio_run_counts c0 = lio_run_counts_now();
        footprint f0 = measure();
        if (round == 0) task_cap_first = f0;
        TEST_ASSERT_EQ(c0.live, (uint32_t)CAP_TASKS);
        /* At the cap: refused, nothing made, each counted */
        for (uint32_t k = 0; k < REFUSALS; k++)
            TEST_ASSERT_EQ(lio_spawn(&scope, spins_until_done, NULL).error, LC_ERR_AGAIN);
        TEST_ASSERT_EQ(lio_spawn_sized(&scope, spins_until_done, NULL, LIO_STACK_16K).error, LC_ERR_AGAIN);
        lio_caps m1 = lio_caps_met();
        lio_run_counts c1 = lio_run_counts_now();
        footprint f1 = measure();
        TEST_ASSERT_EQ(m1.tasks, m0.tasks + REFUSALS + 1);
        TEST_ASSERT_EQ(m1.stack_bytes, m0.stack_bytes);
        TEST_ASSERT(counts_same(c0, c1));
        TEST_ASSERT_EQ(f1.mappings, f0.mappings);
        TEST_ASSERT_EQ(f1.size, f0.size);
        /* Recovery: once a task has ended, a spawn succeeds, and the cap is
         * met again */
        uint32_t i = 1 + round % (CAP_TASKS - 1);
        ends_one(i);
        TEST_ASSERT_OK(lio_spawn(&scope, spins_until_done, (void *)(uintptr_t)i));
        TEST_ASSERT_EQ(lio_spawn(&scope, spins_until_done, NULL).error, LC_ERR_AGAIN);
        TEST_ASSERT_EQ(lio_caps_met().tasks, m1.tasks + 1);
        TEST_ASSERT_EQ(lio_run_counts_now().live, (uint32_t)CAP_TASKS);
    }
    task_cap_last = measure();
    for (uint32_t i = 1; i < CAP_TASKS; i++) done_flag[i] = true;
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    lio_caps m = lio_caps_met();
    TEST_ASSERT_EQ(m.tasks, (uint64_t)ROUNDS * (REFUSALS + 2));
    TEST_ASSERT_EQ(m.stack_bytes + m.operations + m.handles + m.connections + m.per_peer + m.buffers + m.idle +
                       m.grace, 0u);
}

static void test_limits_the_task_cap(void) {
    lk_reset();
    lio_options o = lio_options_default();
    o.max_tasks = CAP_TASKS;
    TEST_REQUIRE_OK(lk_run(&o, meets_the_task_cap, NULL));
    TEST_ASSERT_EQ(task_cap_last.mappings, task_cap_first.mappings);
    TEST_ASSERT_EQ(task_cap_last.size, task_cap_first.size);
}

/* ===== The cap on stack bytes ===== */

static void meets_the_stack_cap(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    /* main's 64 KiB and four more: the cap */
    for (uint32_t i = 1; i <= 4; i++) TEST_ASSERT_OK(lio_spawn(&scope, spins_until_done, (void *)(uintptr_t)i));
    for (uint32_t round = 0; round < ROUNDS; round++) {
        lio_caps m0 = lio_caps_met();
        lio_run_counts c0 = lio_run_counts_now();
        footprint f0 = measure();
        TEST_ASSERT_EQ(c0.stack_bytes, 5ull * LIO_STACK_64K);
        for (uint32_t k = 0; k < REFUSALS; k++)
            TEST_ASSERT_EQ(lio_spawn_sized(&scope, spins_until_done, NULL, LIO_STACK_16K).error, LC_ERR_AGAIN);
        TEST_ASSERT_EQ(lio_spawn(&scope, spins_until_done, NULL).error, LC_ERR_AGAIN);
        lio_caps m1 = lio_caps_met();
        footprint f1 = measure();
        TEST_ASSERT_EQ(m1.stack_bytes, m0.stack_bytes + REFUSALS + 1);
        TEST_ASSERT_EQ(m1.tasks, 0u);   /* far below max_tasks */
        TEST_ASSERT(counts_same(c0, lio_run_counts_now()));
        TEST_ASSERT_EQ(f1.mappings, f0.mappings);
        TEST_ASSERT_EQ(f1.size, f0.size);
        /* Recovery, by class: once a 64 KiB task has ended, four of 16 KiB
         * fit, and no fifth; a 256 KiB one never does */
        uint32_t i = 1 + round % 4;
        ends_one(i);
        TEST_ASSERT_EQ(lio_spawn_sized(&scope, spins_until_done, NULL, LIO_STACK_256K).error, LC_ERR_AGAIN);
        for (uint32_t k = 0; k < 4; k++)
            TEST_ASSERT_OK(lio_spawn_sized(&scope, spins_until_done, (void *)(uintptr_t)(5 + k), LIO_STACK_16K));
        TEST_ASSERT_EQ(lio_spawn_sized(&scope, spins_until_done, NULL, LIO_STACK_16K).error, LC_ERR_AGAIN);
        TEST_ASSERT_EQ(lio_run_counts_now().stack_bytes, 5ull * LIO_STACK_64K);
        /* And back: the four small ones end, and the 64 KiB one comes back */
        for (uint32_t k = 0; k < 4; k++) ends_one(5 + k);
        TEST_ASSERT_OK(lio_spawn(&scope, spins_until_done, (void *)(uintptr_t)i));
        TEST_ASSERT_EQ(lio_caps_met().stack_bytes, m1.stack_bytes + 2);
    }
    for (uint32_t i = 1; i < CAP_TASKS; i++) done_flag[i] = true;
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
}

static void test_limits_the_stack_bytes_cap(void) {
    lk_reset();
    lio_options o = lio_options_default();
    o.max_stack_bytes = 5ull * LIO_STACK_64K;
    TEST_REQUIRE_OK(lk_run(&o, meets_the_stack_cap, NULL));
}

/* ===== The cap on handles ===== */

#define CAP_HANDLES 8

static int32_t handle_pipes[CAP_HANDLES + 2][2];

static void meets_the_handle_cap(void *arg) {
    (void)arg;
    lio_handle h[CAP_HANDLES];
    for (uint32_t i = 0; i < CAP_HANDLES; i++) {
        lio_handle_result r = lio_adopt(handle_pipes[i][0]);
        TEST_REQUIRE_EQ(r.error, 0);
        h[i] = r.value;
    }
    int32_t extra = handle_pipes[CAP_HANDLES][0], spare = handle_pipes[CAP_HANDLES + 1][0];
    for (uint32_t round = 0; round < ROUNDS; round++) {
        lio_caps m0 = lio_caps_met();
        lio_handle_counts t0 = lio_handles_counts_now();
        uint32_t fds0 = open_fds();
        footprint f0 = measure();
        for (uint32_t k = 0; k < REFUSALS; k++) {
            lio_handle_result r = lio_adopt(extra);
            TEST_ASSERT_EQ(r.error, LC_ERR_MFILE);
            TEST_ASSERT_EQ(r.value.bits, 0u);
        }
        lio_caps m1 = lio_caps_met();
        lio_handle_counts t1 = lio_handles_counts_now();
        footprint f1 = measure();
        TEST_ASSERT_EQ(m1.handles, m0.handles + REFUSALS);
        TEST_ASSERT_EQ(t1.met_cap, t0.met_cap + REFUSALS);
        TEST_ASSERT_EQ(t1.adopted, t0.adopted);
        TEST_ASSERT_EQ(open_fds(), fds0);                         /* the fd is still the program's */
        TEST_ASSERT(lc_kernel_fcntl(extra, F_GETFD, 0) >= 0);
        TEST_ASSERT_EQ(f1.mappings, f0.mappings);
        TEST_ASSERT_EQ(f1.size, f0.size);
        /* Recovery: a close makes room, and the cap is met again; then a
         * release does */
        uint32_t i = round % CAP_HANDLES;
        TEST_ASSERT_OK(lio_close(h[i]));
        lio_handle_result r = lio_adopt(extra);
        TEST_REQUIRE_EQ(r.error, 0);
        h[i] = r.value;
        TEST_ASSERT_EQ(lio_adopt(spare).error, LC_ERR_MFILE);
        lc_result given = lio_release(h[i]);
        TEST_ASSERT_OK(given);
        TEST_ASSERT_EQ(given.value, extra);
        r = lio_adopt(spare);
        TEST_REQUIRE_EQ(r.error, 0);
        TEST_ASSERT_EQ(lio_adopt(extra).error, LC_ERR_MFILE);
        TEST_ASSERT_OK(lio_release(r.value));
        r = lio_adopt(extra);
        TEST_REQUIRE_EQ(r.error, 0);
        h[i] = r.value;
        TEST_ASSERT_EQ(lio_caps_met().handles, m1.handles + 2);
        /* The closed one's fd is gone: a new pipe in its place, for the next
         * round's extra, the one just adopted being the loop's now */
        extra = handle_pipes[i][0];
        TEST_REQUIRE(lc_kernel_create_pipe(handle_pipes[i], O_NONBLOCK | O_CLOEXEC) == 0);
        extra = handle_pipes[i][0];
    }
}

static void test_limits_the_handle_cap(void) {
    lk_reset();
    for (uint32_t i = 0; i < CAP_HANDLES + 2; i++)
        TEST_REQUIRE(lc_kernel_create_pipe(handle_pipes[i], O_NONBLOCK | O_CLOEXEC) == 0);
    lio_options o = lio_options_default();
    o.max_handles = CAP_HANDLES;
    TEST_REQUIRE_OK(lk_run(&o, meets_the_handle_cap, NULL));
}

/* ===== The cap on operations: every task waiting on the kernel at once =====
 *
 * max_tasks is OPS_TASKS, 1,023, so that its records, with the loop's own,
 * are 1,024, and the completion queue 2,048, twice that, no more. main
 * spawns a reader for each task but itself, and reads too: every task's
 * read in flight, a record each. Then either the suite's kernel completes
 * every read at once, or their deadline passes, and the run cancels each:
 * a read and its cancel's completion for each task, all waiting at once,
 * 2,046, which must fit. */

#define OPS_TASKS  1023
#define OPS_ROUNDS 4

static lio_deadline ops_by;
static uint32_t ops_ok, ops_timed_out;
static footprint ops_first, ops_last;

static lc_result reads(lio_deadline by) {
    uint64_t word = 0;
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .fd = LK_FD, .addr = (uint64_t)(uintptr_t)&word, .len = 8,
                       .asked = 8 };
    return lio_task_wait_op(&op, by);
}

static void reads_once(void *arg) {
    (void)arg;
    lc_result r = reads(ops_by);
    if (r.error == 0 && r.value == 8) ops_ok++;
    else if (r.error == LC_ERR_TIMEDOUT) ops_timed_out++;
}

static void meets_the_operations_cap(void *arg) {
    bool by_deadline = arg != NULL;
    const lio_ops *table = lio_run_table();
    TEST_ASSERT_EQ(table->capacity, OPS_TASKS + 1u);
    TEST_ASSERT_EQ(lio_run_ring()->cq_entries, 2u * (OPS_TASKS + 1));
    for (uint32_t round = 0; round < OPS_ROUNDS; round++) {
        if (round == 1) ops_first = measure();
        lio_caps m0 = lio_caps_met();
        ops_by = by_deadline ? lio_after_ms(1000) : LIO_NO_DEADLINE;
        lio_scope scope;
        lio_scope_open(&scope);
        for (uint32_t i = 1; i < OPS_TASKS; i++) TEST_ASSERT_OK(lio_spawn(&scope, reads_once, NULL));
        TEST_ASSERT_EQ(lio_spawn(&scope, reads_once, NULL).error, LC_ERR_AGAIN);
        /* One pass: each reader stages its read, and waits */
        TEST_ASSERT_OK(lio_yield());
        TEST_ASSERT_EQ(table->live, OPS_TASKS - 1u);
        TEST_ASSERT_EQ(lio_caps_met().operations, m0.operations);
        /* main's own: every task waits on the kernel; the cap is met */
        lc_result r = reads(ops_by);
        lio_caps m1 = lio_caps_met();
        TEST_ASSERT_EQ(m1.operations, m0.operations + 1);
        TEST_ASSERT_EQ(m1.tasks, m0.tasks + 1);
        if (by_deadline) TEST_ASSERT_EQ(r.error, LC_ERR_TIMEDOUT);
        else TEST_ASSERT_EQ(r.value, 8);
        TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
        /* Recovery: every record free again */
        TEST_ASSERT_EQ(table->live, 0u);
        TEST_ASSERT_EQ(lio_run_counts_now().live, 1u);
    }
    ops_last = measure();
}

static void operations_cap(bool by_deadline) {
    lk_reset();
    lk.complete_on_wait = !by_deadline;
    ops_ok = ops_timed_out = 0;
    lio_options o = lio_options_default();
    o.max_tasks = OPS_TASKS;
    o.default_stack = LIO_STACK_16K;
    TEST_REQUIRE_OK(lk_run(&o, meets_the_operations_cap, by_deadline ? &o : NULL));
    uint32_t readers = OPS_ROUNDS * (OPS_TASKS - 1);
    if (by_deadline) {
        TEST_ASSERT_EQ(ops_timed_out, readers);
        TEST_ASSERT_EQ(lk.cancels, (uint64_t)OPS_ROUNDS * OPS_TASKS);
        /* Every read and its cancel's completion waited at once */
        TEST_ASSERT_EQ(lk.most_waiting, 2u * OPS_TASKS);
    } else {
        TEST_ASSERT_EQ(ops_ok, readers);
        TEST_ASSERT_EQ(lk.cancels, 0u);
        TEST_ASSERT_EQ(lk.most_waiting, (uint64_t)OPS_TASKS);
    }
    TEST_ASSERT_EQ(lk.most_held, (uint64_t)OPS_TASKS);
    TEST_ASSERT_EQ(lk.reads, (uint64_t)OPS_ROUNDS * OPS_TASKS);
    TEST_ASSERT_EQ(lk.overflows, 0u);
    TEST_ASSERT(lk.most_waiting <= lk.cq);
    TEST_ASSERT(lk.failed == NULL);
    if (lk.failed != NULL) {
        say("  the suite's kernel: ");
        say(lk.failed);
        say("\n");
    }
    TEST_ASSERT_EQ(ops_last.mappings, ops_first.mappings);
    TEST_ASSERT_EQ(ops_last.size, ops_first.size);
    say_number("  most completions waiting at once: ", lk.most_waiting);
    say_number(" of ", lk.cq);
    say("\n");
}

static void test_limits_the_operations_cap_completed_at_once(void) {
    operations_cap(false);
}

static void test_limits_the_operations_cap_cancelled_at_once(void) {
    operations_cap(true);
}

/* ===== Tables too large: LC_ERR_NOMEM at the start, and nothing left =====
 *
 * The test's process may map only a little more than it has
 * (RLIMIT_AS): a run whose tables need more fails with LC_ERR_NOMEM before
 * main runs, and leaves no mapping and no ring; one that fits then runs.
 * Under an emulator, which maps for itself too, the limit would be its
 * own: the test is skipped there. */

typedef struct {
    uint64_t current, maximum;
} rlimit64;

#define RLIMIT_AS_ID 9   /* RLIMIT_AS, the same on x86_64 and aarch64 */

static lc_sysret limit_address_space(uint64_t bytes) {
    rlimit64 limit = { bytes, bytes };
    return lc_syscall4(SYS_prlimit64, 0, RLIMIT_AS_ID, (int64_t)(uintptr_t)&limit, 0);
}

static void test_limits_tables_too_large_fail_the_run_at_its_start(void) {
    footprint start = measure();
    if (!start.native) TEST_SKIP("the process's mappings are an emulator's: RLIMIT_AS would be its own");
    lk_reset();
    lio_options large = lio_options_default();
    large.max_tasks = LIO_MAX_TASKS_LIMIT;
    lio_options handles = lio_options_default();
    handles.max_handles = LIO_MAX_HANDLES_LIMIT;
    lio_options small = lio_options_default();
    small.max_handles = 64;
    /* Once without a limit, so that the heap holds the blocks such a run
     * leaves it, as it keeps a freed mapping for the next (lightc's large
     * block cache); the limit then leaves 1 MiB, less than the records of
     * the largest table of operations, 32,768 of 40 bytes */
    TEST_REQUIRE_OK(lk_run(&small, note_main, NULL));
    footprint before = measure();
    uint64_t page = lc_runtime_page_size();
    TEST_REQUIRE(limit_address_space(before.size * page + 1024 * 1024) == 0);

    int32_t ran = main_ran;
    uint64_t setups = lk.setups, closes = lk.closes;
    /* max_tasks at its limit: its table's records alone are more than
     * 1 MiB; nothing is made, not even the ring */
    TEST_ASSERT_EQ(lk_run(&large, note_main, NULL).error, LC_ERR_NOMEM);
    TEST_ASSERT_EQ(lk.setups, setups);
    /* max_handles at its limit: hundreds of MiB of table, asked for once
     * the ring is made, which is closed again */
    TEST_ASSERT_EQ(lk_run(&handles, note_main, NULL).error, LC_ERR_NOMEM);
    TEST_ASSERT_EQ(lk.setups, setups + 1);
    TEST_ASSERT_EQ(lk.closes, closes + 1);
    TEST_ASSERT(!lk.open && lk.queues == NULL && lk.sqes == NULL);
    TEST_ASSERT_EQ(main_ran, ran);
    footprint after = measure();
    TEST_ASSERT_EQ(after.mappings, before.mappings);
    TEST_ASSERT_EQ(after.size, before.size);
    /* Recovery: a run that fits, under the same limit */
    TEST_ASSERT_OK(lk_run(&small, note_main, NULL));
    TEST_ASSERT_EQ(main_ran, ran + 1);
    TEST_ASSERT(lk.failed == NULL);
}

/* ===== The counts: each cap's, monotonic, cheap ===== */

static void reads_its_counts(void *arg) {
    (void)arg;
    lio_caps a = lio_caps_met();
    uint64_t enters = lio_run_counts_now().enters;
    for (uint32_t i = 0; i < 100000; i++) {
        lio_caps b = lio_caps_met();
        TEST_REQUIRE(lc_bytes_compare(&a, &b, sizeof a) == 0);
    }
    TEST_ASSERT_EQ(lio_run_counts_now().enters, enters);   /* no system call */
    /* Each count grows as its cap is met, and only then */
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, spins_until_done, (void *)(uintptr_t)1));
    uint64_t last = 0;
    for (uint32_t k = 0; k < 10; k++) {
        TEST_ASSERT_EQ(lio_spawn(&scope, spins_until_done, NULL).error, LC_ERR_AGAIN);
        lio_caps c = lio_caps_met();
        TEST_ASSERT_EQ(c.tasks, last + 1);
        TEST_ASSERT(c.tasks > last);
        last = c.tasks;
    }
    done_flag[1] = true;
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_EQ(lio_caps_met().tasks, last);
}

static void test_limits_the_counts_are_monotonic_and_cheap(void) {
    lk_reset();
    lio_options o = lio_options_default();
    o.max_tasks = 2;
    TEST_REQUIRE_OK(lk_run(&o, reads_its_counts, NULL));
    /* A run starts from 0 */
    TEST_REQUIRE_OK(lk_run(&o, reads_its_counts, NULL));
}

/* ===== Misuse ===== */

static void test_limits_counts_outside_a_task_stop_the_program(void) {
    dies();
    (void)lio_caps_met();
}

/* A table with no record free for a task's operation can only be a
 * defect, as it holds one for each task: made here by taking every record
 * as no task would */
static void empties_the_table(void *arg) {
    (void)arg;
    lio_ops *table = lio_run_table();
    lio_op_ask ask = { .kind = LIO_OP_TASK, .owner = lio_task_index(), .opcode = LIO_IORING_OP_READ,
                       .shape = LIO_OP_ONCE, .asked = 8, .deadline = INT64_MAX };
    while (lio_ops_alloc(table, &ask) != LIO_OPS_NIL) {}
    dies();
    (void)reads(LIO_NO_DEADLINE);
}

static void test_limits_a_table_with_no_record_free_stops_the_program(void) {
    lk_reset();
    lio_options o = lio_options_default();
    o.max_tasks = 4;
    (void)lk_run(&o, empties_the_table, NULL);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    TEST_RUN(test_limits_every_cap_has_its_default);
    TEST_RUN(test_limits_each_option_at_0_at_its_ends_and_past_them);
    TEST_RUN_TIMEOUT(test_limits_the_ends_of_each_range_run, 60000);
    TEST_RUN_TIMEOUT(test_limits_the_table_and_the_ring_are_sized_from_max_tasks, 60000);
    TEST_RUN_TIMEOUT(test_limits_the_task_cap, 60000);
    TEST_RUN_TIMEOUT(test_limits_the_stack_bytes_cap, 60000);
    TEST_RUN_TIMEOUT(test_limits_the_handle_cap, 60000);
    TEST_RUN_TIMEOUT(test_limits_the_operations_cap_completed_at_once, 120000);
    TEST_RUN_TIMEOUT(test_limits_the_operations_cap_cancelled_at_once, 120000);
    TEST_RUN(test_limits_tables_too_large_fail_the_run_at_its_start);
    TEST_RUN(test_limits_the_counts_are_monotonic_and_cheap);
    TEST_RUN(test_limits_counts_outside_a_task_stop_the_program);
    TEST_RUN(test_limits_a_table_with_no_record_free_stops_the_program);

    return test_main();
}
