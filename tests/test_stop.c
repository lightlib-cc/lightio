/*
 * test_stop.c — stopping a run from outside it: lio_stop, the stopper and
 * the run's eventfd (A.9, src/task.c's "A.9: stopping").
 *
 * The runs are on a kernel of the tests' own (tests/regress/lio-stop-
 * kernel.h), which waits on the reads it holds, the run's eventfd's among
 * them, in ppoll(2), so that a real lio_stop, from another thread or a
 * signal's handler, wakes a run that waits, with no io_uring.
 *
 * What it checks:
 *   - the protocol, as a model: each interleaving of a run's steps (take,
 *     publish, a look at the stop, unpublish, the wait for the stops in
 *     their write, close, give back) with two stops' (mark, write, leave),
 *     the second stop also as a signal's handler on the run's thread, which
 *     runs to its end once begun, and with the wait's give-up taken or
 *     not, on the stopper's real steps, over an fd table of the model's,
 *     where a closed fd's number is another file's at once: no write ever
 *     names a closed fd, or another file's; a stop marked before the run
 *     takes the eventfd out is seen by the run, by the publish, its look,
 *     or a write into its eventfd while it is open; the wait never waits
 *     for a stop that cannot move; and the stopper is clear after;
 *   - the same race with real threads: stops on several threads against
 *     the run's steps, each eventfd closed, its number taken at once by a
 *     decoy, which must never be written; and many whole runs on threads,
 *     stopped at random moments by threads of their own, each stop ending
 *     its run, and no write into the decoys opened right after each run;
 *   - whole runs: a stop from a task, from another thread, from a signal's
 *     handler on the run's thread, in the middle of its enter, and on
 *     another thread; a stop before the run, kept for it and used once; a
 *     write into the eventfd that no stop made, which changes nothing; a
 *     read of the eventfd that fails, which ends the run with its errno;
 *     lio_run_end_now with a stopper; the eventfd not counted against
 *     max_handles, and refused by lio_adopt; max_tasks tasks in the kernel
 *     with the eventfd's read beside them, the reserved record and the
 *     completion queue fitting all; no eventfd and no read without a
 *     stopper; lio_stop after the run, which marks a stop for the next;
 *   - misuse, each a death test: a stopper never set up (zero, or NULL) in
 *     lio_stop and in lio_run; a stopper of two runs at once; and a stop
 *     through a copy of a stopper a run holds.
 */

#include "test.h"
#include "regress/lio-stop-kernel.h"
#include <lightc/print.h>
#include <lightc/signal.h>
#include <lightc/thread.h>

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* ===== The model ===== */

#define M_FDS       8
#define M_RUN_FD    5      /* the run's eventfd's number */
#define M_FILE_NONE 0
#define M_FILE_EFD  1      /* the run's eventfd */
#define M_FILE_DECOY 2     /* another file, which took the number once it was closed */

enum { R_TAKE, R_PUBLISH, R_LOOK, R_UNPUBLISH, R_WAIT, R_CLOSE, R_GIVE_BACK, R_DONE };
enum { S_ENTER, S_WRITE, S_LEAVE, S_DONE };

typedef struct {
    lio_stopper     stopper;   /* its bytes; the object is m_stopper, in place */
    int32_t         run;
    bool            published_stop, looked_stop, gave_up;
    int32_t         stop[2];
    lio_stop_window window[2];
    bool            entered[2];
    bool            marked_before_unpublish[2];
    bool            late;        /* the first stop marked after the run gave the stopper back */
    int32_t         file[M_FDS];
    uint32_t        efd_count;   /* writes into the eventfd while it was open */
} m_state;

static lio_stopper m_stopper = LIO_STOPPER_INIT;
static m_state M;
static bool m_handler;       /* the second stop is a handler on the run's thread */
static bool m_may_give_up;   /* the wait may give up */
static uint64_t m_paths, m_bad_writes, m_lost, m_deadlocks, m_unclear, m_gave_up_paths;

static lc_sysret m_event_write(int32_t fd) {
    if (fd < 0 || fd >= M_FDS || M.file[fd] != M_FILE_EFD) {
        m_bad_writes++;
        return -LC_ERR_BADF;
    }
    M.efd_count++;
    return 0;
}

static const lio_ring_kernel m_kernel = { .event_write = m_event_write };

static bool m_run_can(void) {
    if (M.run == R_DONE) return false;
    if (M.run == R_WAIT && lio_stopper_writing(&m_stopper) > 0 && !m_may_give_up) return false;
    /* a handler on the run's thread, once begun, runs to its end */
    if (m_handler && M.stop[1] != S_ENTER && M.stop[1] != S_DONE) return false;
    return true;
}

static bool m_stop_can(int32_t i) {
    if (M.stop[i] == S_DONE) return false;
    return true;
}

static void m_run_step(void) {
    switch (M.run) {
    case R_TAKE:
        lio_stopper_take(&m_stopper, &m_kernel);
        M.run = R_PUBLISH;
        break;
    case R_PUBLISH:
        M.file[M_RUN_FD] = M_FILE_EFD;
        M.published_stop = lio_stopper_publish(&m_stopper, M_RUN_FD);
        M.run = R_LOOK;
        break;
    case R_LOOK:
        M.looked_stop = lio_stopper_stopped(&m_stopper);
        M.run = R_UNPUBLISH;
        break;
    case R_UNPUBLISH:
        lio_stopper_unpublish(&m_stopper);
        M.run = R_WAIT;
        break;
    case R_WAIT:
        if (lio_stopper_writing(&m_stopper) > 0) {
            M.gave_up = true;   /* past the wait's bound: the eventfd left open */
            M.run = R_GIVE_BACK;
        } else {
            M.run = R_CLOSE;
        }
        break;
    case R_CLOSE:
        M.file[M_RUN_FD] = M_FILE_DECOY;   /* closed, and its number at once another file's */
        M.run = R_GIVE_BACK;
        break;
    case R_GIVE_BACK:
        lio_stopper_give_back(&m_stopper);
        M.run = R_DONE;
        break;
    default:
        break;
    }
}

static void m_stop_step(int32_t i) {
    switch (M.stop[i]) {
    case S_ENTER:
        if (M.run <= R_UNPUBLISH) M.marked_before_unpublish[i] = true;
        if (M.run == R_DONE && (M.stopper.opaque[1] & (1ULL << 32)) == 0) M.late = true;
        M.entered[i] = lio_stop_enter(&m_stopper, &M.window[i]);
        M.stop[i] = M.entered[i] ? S_WRITE : S_DONE;
        break;
    case S_WRITE:
        lio_stop_write(&M.window[i]);
        M.stop[i] = S_LEAVE;
        break;
    case S_LEAVE:
        lio_stop_leave(&m_stopper);
        M.stop[i] = S_DONE;
        break;
    default:
        break;
    }
}

static void m_check_end(void) {
    m_paths++;
    if (M.gave_up) m_gave_up_paths++;
    for (int32_t i = 0; i < 2; i++) {
        /* a stop marked before the eventfd was taken out is seen: by the
         * publish, the look, or its write into the open eventfd */
        if (M.marked_before_unpublish[i] && !M.published_stop && !M.looked_stop && M.efd_count == 0) m_lost++;
    }
    /* the stopper is clear after the run, but for a stop made after it,
     * which stays marked for the next run; and the eventfd took one write
     * at most, so that its counter cannot overflow */
    uint64_t word = M.stopper.opaque[1];
    if (word != (M.late ? (1ULL << 32) : 0)) m_unclear++;
    if (M.efd_count > 1) m_unclear++;
}

static void m_explore(void) {
    M.stopper = m_stopper;
    bool any = false;
    m_state saved = M;
    /* At R_WAIT with a stop in its write, the run's step is the give-up
     * (when allowed); its other branch, waiting, is the stops' steps */
    if (m_run_can()) {
        any = true;
        m_run_step();
        m_explore();
        M = saved;
        m_stopper = M.stopper;
    }
    for (int32_t i = 0; i < 2; i++) {
        if (!m_stop_can(i)) continue;
        any = true;
        m_stop_step(i);
        m_explore();
        M = saved;
        m_stopper = M.stopper;
    }
    if (!any) {
        if (M.run != R_DONE || M.stop[0] != S_DONE || M.stop[1] != S_DONE) m_deadlocks++;
        else m_check_end();
    }
}

/* The wait that waits for a stop in its write, without giving up: a path
 * where it is at R_WAIT with writing > 0 must find the stop able to move */
static void m_run_model(bool handler, bool may_give_up) {
    m_handler = handler;
    m_may_give_up = may_give_up;
    m_paths = m_bad_writes = m_lost = m_deadlocks = m_unclear = m_gave_up_paths = 0;
    m_stopper = (lio_stopper)LIO_STOPPER_INIT;
    lc_bytes_fill(&M, 0, sizeof M);
    M.stopper = m_stopper;
    m_explore();
    say("  model, the second stop ");
    say(handler ? "a handler on the run's thread" : "on a thread of its own");
    say(may_give_up ? ", the wait giving up or not: " : ", the wait never giving up: ");
    lc_print_unsigned(TEST_FD, m_paths);
    say(" paths, ");
    lc_print_unsigned(TEST_FD, m_gave_up_paths);
    say(" of them given up\n");
    TEST_ASSERT(m_paths > 100);
    TEST_ASSERT_EQ(m_bad_writes, 0);
    TEST_ASSERT_EQ(m_lost, 0);
    TEST_ASSERT_EQ(m_deadlocks, 0);
    TEST_ASSERT_EQ(m_unclear, 0);
    if (may_give_up) TEST_ASSERT(m_gave_up_paths > 0);
    else TEST_ASSERT_EQ(m_gave_up_paths, 0);
}

static void test_stop_model_of_every_interleaving(void) {
    m_run_model(false, false);
    m_run_model(false, true);
    m_run_model(true, false);
    m_run_model(true, true);
}

/* The model's defects, each found: the proof that the model can see them */
static uint64_t m_explore_with_close_first(void) {
    /* close before unpublish: R_UNPUBLISH and R_CLOSE swapped, by hand */
    uint64_t bad = 0;
    for (int32_t order = 0; order < 3; order++) {
        m_stopper = (lio_stopper)LIO_STOPPER_INIT;
        lc_bytes_fill(&M, 0, sizeof M);
        lio_stopper_take(&m_stopper, &m_kernel);
        M.file[M_RUN_FD] = M_FILE_EFD;
        (void)lio_stopper_publish(&m_stopper, M_RUN_FD);
        if (order == 0) M.file[M_RUN_FD] = M_FILE_DECOY;   /* the close, first */
        lio_stop_window w;
        bool in = lio_stop_enter(&m_stopper, &w);
        if (order == 1) M.file[M_RUN_FD] = M_FILE_DECOY;   /* the close, with no wait for the write */
        if (in) {
            lio_stop_write(&w);
            lio_stop_leave(&m_stopper);
        }
        if (order == 2) M.file[M_RUN_FD] = M_FILE_DECOY;
        lio_stopper_unpublish(&m_stopper);
        lio_stopper_give_back(&m_stopper);
        bad += m_bad_writes;
        m_bad_writes = 0;
    }
    return bad;
}

static void test_stop_model_sees_a_close_out_of_order(void) {
    m_bad_writes = 0;
    TEST_ASSERT_EQ(m_explore_with_close_first(), 2);   /* orders 0 and 1 write into the decoy */
}

/* ===== The race with real threads ===== */

#define RACE_ROUNDS  4000
#define RACE_STOPS   3

static lio_stopper race_stopper = LIO_STOPPER_INIT;
static _Atomic(uint32_t) race_round, race_done;
static _Atomic(bool) race_over;

static int32_t race_stop_thread(void *arg) {
    (void)arg;
    uint32_t seen = 0;
    while (!atomic_load(&race_over)) {
        uint32_t round = atomic_load(&race_round);
        if (round == seen) continue;
        seen = round;
        lio_stop(&race_stopper);
        atomic_fetch_add(&race_done, 1);
    }
    return 0;
}

static void test_stop_race_with_real_threads_never_writes_a_closed_fd(void) {
    lc_thread stops[RACE_STOPS];
    for (int32_t i = 0; i < RACE_STOPS; i++) TEST_ASSERT_OK(lc_thread_create(&stops[i], race_stop_thread, NULL));
    uint64_t decoy_writes = 0, seen = 0, kept = 0;
    for (uint32_t round = 1; round <= RACE_ROUNDS; round++) {
        lc_sysret fd = lc_kernel_create_event_fd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        TEST_ASSERT(fd >= 0);
        lio_stopper_take(&race_stopper, NULL);
        bool stopped = lio_stopper_publish(&race_stopper, (int32_t)fd);
        atomic_store(&race_round, round);   /* the stops go */
        for (uint32_t spin = 0; spin < (round % 64) * 16; spin++) __asm__ volatile("" ::: "memory");
        stopped = stopped || lio_stopper_stopped(&race_stopper);
        lio_stopper_unpublish(&race_stopper);
        while (lio_stopper_writing(&race_stopper) > 0) {
        }
        uint64_t count = 0;
        bool written = lc_kernel_read_bytes((int32_t)fd, &count, sizeof count) == (lc_sysret)sizeof count;
        (void)lc_kernel_close_file((int32_t)fd);
        /* the number, at once another file's */
        lc_sysret decoy = lc_kernel_create_event_fd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        TEST_ASSERT(decoy >= 0);
        if (lio_stopper_stopped(&race_stopper)) stopped = true;
        lio_stopper_give_back(&race_stopper);
        /* the stops of the round, all past their step, then the decoy read */
        while (atomic_load(&race_done) < round * RACE_STOPS) {
        }
        uint64_t got = 0;
        if (lc_kernel_read_bytes((int32_t)decoy, &got, sizeof got) == (lc_sysret)sizeof got) decoy_writes++;
        (void)lc_kernel_close_file((int32_t)decoy);
        if (written) seen++;
        if (stopped && !written) kept++;
        if (count > 1) decoy_writes += 1000000;   /* more than one write into a run's eventfd */
    }
    atomic_store(&race_over, true);
    for (int32_t i = 0; i < RACE_STOPS; i++) lc_thread_join(&stops[i]);
    say("  ");
    lc_print_unsigned(TEST_FD, RACE_ROUNDS);
    say(" rounds: ");
    lc_print_unsigned(TEST_FD, seen);
    say(" stops written into the eventfd, ");
    lc_print_unsigned(TEST_FD, kept);
    say(" seen by the run's look alone\n");
    TEST_ASSERT_EQ(decoy_writes, 0);
    TEST_ASSERT_EQ(lio_stopper_writing(&race_stopper), 0);
}

/* ===== Whole runs ===== */

static lio_stopper run_stopper = LIO_STOPPER_INIT;
static _Atomic(int32_t) run_main_error = -1;
static _Atomic(int32_t) run_task_error = -1;
static lio_run_counts run_counts;

static void sleeps_for_ever(void *arg) {
    (void)arg;
    atomic_store(&run_task_error, lio_sleep_until(LIO_NO_DEADLINE).error);
}

static _Atomic(int32_t) run_spawn_error = -1;

/* main: a task, and main, sleep until a cancel; the run's counts kept. In
 * a run stopped before it began, main runs cancelled, and its spawn gives
 * LC_ERR_CANCELED, as into any scope of a cancelled task */
static void idle_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    atomic_store(&run_spawn_error, lio_spawn(&scope, sleeps_for_ever, NULL).error);
    atomic_store(&run_main_error, lio_sleep_until(LIO_NO_DEADLINE).error);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    run_counts = lio_run_counts_now();
}

static lc_result run_on_sk(lio_task_fn main_fn, void *arg) {
    lio_options options = lio_options_default();
    options.stopper = &run_stopper;
    return lio_run_on(&sk_kernel, &options, main_fn, arg);
}

static void assert_stopped(lc_result r) {
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(atomic_load(&run_main_error), LC_ERR_CANCELED);
    if (atomic_load(&run_spawn_error) == LC_ERR_CANCELED) TEST_ASSERT_EQ(atomic_load(&run_task_error), -1);
    else TEST_ASSERT_EQ(atomic_load(&run_task_error), LC_ERR_CANCELED);
    TEST_ASSERT_EQ(run_counts.stops, 1);
}

static void stops_its_run(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(2)).error, 0);
    lio_stop(&run_stopper);
    lio_stop(&run_stopper);   /* idempotent */
}

static void task_stopper_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_for_ever, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, stops_its_run, NULL));
    atomic_store(&run_main_error, lio_sleep_until(LIO_NO_DEADLINE).error);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    run_counts = lio_run_counts_now();
}

static void test_stop_from_a_task_ends_the_run(void) {
    assert_stopped(run_on_sk(task_stopper_main, NULL));
}

static int32_t stops_later(void *arg) {
    lc_time_sleep_milliseconds((int64_t)(intptr_t)arg);
    lio_stop(&run_stopper);
    return 0;
}

static void test_stop_from_another_thread_wakes_the_run(void) {
    lc_thread t;
    TEST_ASSERT_OK(lc_thread_create(&t, stops_later, (void *)(intptr_t)20));
    int64_t start = lc_time_now_monotonic();
    lc_result r = run_on_sk(idle_main, NULL);
    int64_t took = lc_time_now_monotonic() - start;
    lc_thread_join(&t);
    assert_stopped(r);
    TEST_ASSERT(took < 1000000000LL);   /* not the end's bound: woken */
    TEST_ASSERT(run_counts.wakes >= 1);
}

static _Atomic(int32_t) handler_tid;

static void stop_handler(int signo) {
    (void)signo;
    atomic_store(&handler_tid, lc_kernel_get_thread_id());
    lio_stop(&run_stopper);
}

static _Atomic(uint32_t) hook_enters;
static uint32_t hook_at;
static int32_t hook_kind;   /* 0: lio_stop directly, 1: a signal to the run's thread */

static _Atomic(bool) hook_fired;

/* At the hook_at-th enter, or the first that waits, whichever comes first:
 * a run whose tasks all sleep for ever waits in its first waiting enter
 * until the stop */
static void enter_hook(uint32_t min_complete) {
    uint32_t nth = atomic_fetch_add(&hook_enters, 1) + 1;
    if (atomic_load(&hook_fired) || (nth != hook_at && min_complete == 0)) return;
    atomic_store(&hook_fired, true);
    if (hook_kind == 0) stop_handler(0);
    else (void)lc_kernel_send_thread_signal(lc_kernel_get_process_id(), lc_kernel_get_thread_id(), LC_SIGUSR1);
}

static void test_stop_from_a_handler_on_the_runs_thread(void) {
    TEST_ASSERT_OK(lc_signal_handle(LC_SIGUSR1, stop_handler));
    for (hook_kind = 0; hook_kind < 2; hook_kind++) {
        for (hook_at = 1; hook_at <= 4; hook_at++) {
            atomic_store(&hook_enters, 0);
            atomic_store(&hook_fired, false);
            atomic_store(&handler_tid, 0);
            atomic_store(&run_main_error, -1);
            atomic_store(&run_task_error, -1);
            sk_enter_hook = enter_hook;
            int32_t me = lc_kernel_get_thread_id();
            assert_stopped(run_on_sk(idle_main, NULL));
            sk_enter_hook = NULL;
            TEST_ASSERT_EQ(atomic_load(&handler_tid), me);
        }
    }
}

static int32_t runs_idle(void *arg) {
    (void)arg;
    lc_result r = run_on_sk(idle_main, NULL);
    return r.error == 0 && r.value == 0 ? 0 : 1;
}

static void test_stop_from_a_handler_on_another_thread(void) {
    TEST_ASSERT_OK(lc_signal_handle(LC_SIGUSR1, stop_handler));
    lc_thread runner;
    TEST_ASSERT_OK(lc_thread_create(&runner, runs_idle, NULL));
    lc_time_sleep_milliseconds(20);
    (void)lc_kernel_send_thread_signal(lc_kernel_get_process_id(), lc_kernel_get_thread_id(), LC_SIGUSR1);
    lc_thread_join(&runner);
    TEST_ASSERT_EQ(atomic_load(&handler_tid), lc_kernel_get_thread_id());
    TEST_ASSERT_EQ(atomic_load(&run_main_error), LC_ERR_CANCELED);
}

static void second_main(void *arg) {
    (void)arg;
    atomic_store(&run_main_error, lio_sleep_until(lio_after_ms(5)).error);
}

static void test_stop_before_the_run_is_kept_and_used_once(void) {
    lio_stop(&run_stopper);
    lio_stop(&run_stopper);
    int64_t start = lc_time_now_monotonic();
    assert_stopped(run_on_sk(idle_main, NULL));
    TEST_ASSERT_EQ(atomic_load(&run_spawn_error), LC_ERR_CANCELED);   /* main ran cancelled from its start */
    TEST_ASSERT(lc_time_now_monotonic() - start < 100000000LL);
    TEST_ASSERT_EQ(run_counts.wakes, 0);   /* no write: the stop was in the word before the eventfd */
    /* the second run is not stopped */
    atomic_store(&run_main_error, -1);
    lc_result r = run_on_sk(second_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(atomic_load(&run_main_error), 0);
}

/* The run's eventfd, the fd of the one read the kernel holds, in a run
 * that has no other read in flight */
static int32_t the_eventfd(void) {
    for (uint32_t i = 0; i < SK_RINGS; i++)
        if (atomic_load(&sk_rings[i].used) && sk_rings[i].held_count == 1) return sk_rings[i].held[0].fd;
    return -1;
}

static void spurious_main(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(2)).error, 0);
    int32_t fd = the_eventfd();
    TEST_ASSERT(fd >= 0);
    uint64_t one = 1;
    TEST_ASSERT_EQ(lc_kernel_write_bytes(fd, &one, sizeof one), (lc_sysret)sizeof one);
    /* not stopped: the sleep runs to its deadline */
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(10)).error, 0);
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, 0);
    run_counts = lio_run_counts_now();
    /* and a stop after works still: the read was armed again */
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_for_ever, NULL));
    lc_thread t;
    TEST_ASSERT_OK(lc_thread_create(&t, stops_later, (void *)(intptr_t)5));
    atomic_store(&run_main_error, lio_sleep_until(LIO_NO_DEADLINE).error);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    lc_thread_join(&t);
}

static void test_stop_a_write_no_stop_made_changes_nothing(void) {
    lc_result r = run_on_sk(spurious_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT(run_counts.wakes >= 1);
    TEST_ASSERT_EQ(run_counts.stops, 0);
    TEST_ASSERT_EQ(atomic_load(&run_main_error), LC_ERR_CANCELED);
    TEST_ASSERT_EQ(atomic_load(&run_task_error), LC_ERR_CANCELED);
}

static void test_stop_a_failed_read_of_the_eventfd_ends_the_run(void) {
    atomic_store(&sk_read_error, -LC_ERR_IO);
    lc_result r = run_on_sk(idle_main, NULL);
    TEST_ASSERT_EQ(r.error, LC_ERR_IO);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(atomic_load(&run_main_error), LC_ERR_CANCELED);
    TEST_ASSERT_EQ(atomic_load(&run_task_error), LC_ERR_CANCELED);
    /* the stopper is free for the next run */
    atomic_store(&run_main_error, -1);
    atomic_store(&run_task_error, -1);
    lio_stop(&run_stopper);
    assert_stopped(run_on_sk(idle_main, NULL));
}

static void ends_the_run(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(2)).error, 0);
    lio_run_end_now();
}

static void ender_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, sleeps_for_ever, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, ends_the_run, NULL));
    atomic_store(&run_main_error, lio_sleep_until(LIO_NO_DEADLINE).error);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    run_counts = lio_run_counts_now();
}

static void test_stop_the_end_of_a_run_from_a_task_works_with_a_stopper(void) {
    lc_result r = run_on_sk(ender_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(atomic_load(&run_main_error), LC_ERR_CANCELED);
    TEST_ASSERT_EQ(run_counts.stops, 0);
    /* not marked: the next run is not stopped */
    atomic_store(&run_main_error, -1);
    TEST_ASSERT_EQ(run_on_sk(second_main, NULL).error, 0);
    TEST_ASSERT_EQ(atomic_load(&run_main_error), 0);
}

static int32_t adopt_pipe[2];

static void handles_main(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(1)).error, 0);
    int32_t efd = the_eventfd();
    TEST_ASSERT(efd >= 0);
    TEST_ASSERT_EQ(lio_adopt(efd).error, LC_ERR_EXIST);   /* the run's own */
    lio_handle_result h = lio_adopt(adopt_pipe[0]);       /* the one handle max_handles allows */
    TEST_ASSERT_EQ(h.error, 0);
    TEST_ASSERT_EQ(lio_adopt(adopt_pipe[1]).error, LC_ERR_MFILE);
    TEST_ASSERT_EQ(lio_close(h.value).error, 0);
}

static void test_stop_the_eventfd_is_no_handle(void) {
    TEST_ASSERT_EQ(lc_kernel_create_pipe(adopt_pipe, O_CLOEXEC), 0);
    lio_options options = lio_options_default();
    options.stopper = &run_stopper;
    options.max_handles = 1;
    lc_result r = lio_run_on(&sk_kernel, &options, handles_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    (void)lc_kernel_close_file(adopt_pipe[1]);
}

#define FULL_TASKS 8
static int32_t full_pipes[FULL_TASKS][2];
static _Atomic(int32_t) full_cancelled;

static void reads_its_pipe(void *arg) {
    intptr_t i = (intptr_t)arg;
    lio_handle_result h = lio_adopt(full_pipes[i][0]);
    TEST_ASSERT_EQ(h.error, 0);
    uint8_t buf[8];
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = sizeof buf,
                       .asked = sizeof buf, .on_handle = true, .handle = h.value };
    if (lio_task_wait_op(&op, LIO_NO_DEADLINE).error == LC_ERR_CANCELED) atomic_fetch_add(&full_cancelled, 1);
    (void)lio_close(h.value);
}

static void full_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (intptr_t i = 0; i + 1 < FULL_TASKS; i++) TEST_ASSERT_OK(lio_spawn(&scope, reads_its_pipe, (void *)i));
    TEST_ASSERT_EQ(lio_spawn(&scope, reads_its_pipe, (void *)0).error, LC_ERR_AGAIN);   /* at max_tasks */
    lc_thread t;
    TEST_ASSERT_OK(lc_thread_create(&t, stops_later, (void *)(intptr_t)10));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    lc_thread_join(&t);
}

static void test_stop_max_tasks_in_the_kernel_and_the_eventfds_read_fit(void) {
    for (int32_t i = 0; i < FULL_TASKS; i++) TEST_ASSERT_EQ(lc_kernel_create_pipe(full_pipes[i], O_CLOEXEC), 0);
    lio_options options = lio_options_default();
    options.stopper = &run_stopper;
    options.max_tasks = FULL_TASKS;   /* main and 7 readers */
    lc_result r = lio_run_on(&sk_kernel, &options, full_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(atomic_load(&full_cancelled), FULL_TASKS - 1);
}

static void short_main(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(lio_after_ms(2)).error, 0);
}

static void test_stop_no_stopper_no_eventfd(void) {
    lio_options options = lio_options_default();
    TEST_ASSERT_NULL(options.stopper);
    lc_result r = lio_run_on(&sk_kernel, &options, short_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    uint64_t reads = 0, cancels = 0;
    for (uint32_t i = 0; i < SK_RINGS; i++) {
        reads += sk_rings[i].reads;
        cancels += sk_rings[i].cancels;
        TEST_ASSERT_EQ(sk_rings[i].held_count, 0);
    }
    TEST_ASSERT_EQ(reads, 0);
    TEST_ASSERT_EQ(cancels, 0);
}

static void test_stop_after_the_run_marks_the_next(void) {
    TEST_ASSERT_EQ(run_on_sk(second_main, NULL).error, 0);
    lio_stop(&run_stopper);   /* harmless: no eventfd; kept for the next run */
    assert_stopped(run_on_sk(idle_main, NULL));
}

static void test_stop_feature_macro(void) {
#if !defined(LIO_HAS_STOPPER) || LIO_HAS_STOPPER < 20099
    TEST_ASSERT(false);
#endif
    lio_stopper s = LIO_STOPPER_INIT;
    TEST_ASSERT_EQ(s.opaque[0], LIO_STOPPER_MARK);
    TEST_ASSERT_EQ(sizeof(lio_stopper), 32);
}

/* ===== Many runs on threads, stopped at random moments ===== */

#define MANY_THREADS 4
#define MANY_RUNS    150

static lio_stopper many_stoppers[MANY_THREADS] = { LIO_STOPPER_INIT, LIO_STOPPER_INIT, LIO_STOPPER_INIT,
                                                   LIO_STOPPER_INIT };
static _Atomic(uint32_t) many_failures, many_decoy_writes;

static void sleeps_a_little(void *arg) {
    (void)arg;
    (void)lio_sleep_until(lio_after_ms(1));
}

static void many_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    (void)lio_spawn(&scope, sleeps_a_little, NULL);
    (void)lio_sleep_until(LIO_NO_DEADLINE);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

typedef struct {
    int32_t  index;
    uint64_t seed;
} many_arg;

static int32_t many_stopper_thread(void *arg) {
    many_arg *a = arg;
    lc_time_sleep_until(lc_time_now_monotonic() + (int64_t)(a->seed % 3000000));
    lio_stop(&many_stoppers[a->index]);
    return 0;
}

static int32_t many_runner(void *arg) {
    int32_t index = (int32_t)(intptr_t)arg;
    uint64_t seed = 0x9e3779b97f4a7c15ULL * (uint64_t)(index + 1);
    for (int32_t k = 0; k < MANY_RUNS; k++) {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        many_arg a = { index, seed };
        lc_thread t;
        if (lc_is_err(lc_thread_create(&t, many_stopper_thread, &a))) {
            atomic_fetch_add(&many_failures, 1);
            continue;
        }
        lio_options options = lio_options_default();
        options.stopper = &many_stoppers[index];
        lc_result r = lio_run_on(&sk_kernel, &options, many_main, NULL);
        /* the number of the eventfd just closed, likely, taken at once */
        lc_sysret decoy = lc_kernel_create_event_fd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        lc_thread_join(&t);
        if (r.error != 0 || r.value != 0) atomic_fetch_add(&many_failures, 1);
        if (decoy >= 0) {
            uint64_t got;
            if (lc_kernel_read_bytes((int32_t)decoy, &got, sizeof got) > 0) atomic_fetch_add(&many_decoy_writes, 1);
            (void)lc_kernel_close_file((int32_t)decoy);
        }
    }
    return 0;
}

static void test_stop_many_runs_on_threads_stopped_at_random(void) {
    lc_thread runners[MANY_THREADS];
    for (intptr_t i = 0; i < MANY_THREADS; i++)
        TEST_ASSERT_OK(lc_thread_create(&runners[i], many_runner, (void *)i));
    for (int32_t i = 0; i < MANY_THREADS; i++) lc_thread_join(&runners[i]);
    TEST_ASSERT_EQ(atomic_load(&many_failures), 0);
    TEST_ASSERT_EQ(atomic_load(&many_decoy_writes), 0);
}

/* ===== Misuse ===== */

static void dies(void) {
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
}

static lio_stopper zero_stopper;

static void test_stop_a_stopper_never_set_up_stops_the_program(void) {
    dies();
    lio_stop(&zero_stopper);
}

static void test_stop_a_null_stopper_stops_the_program(void) {
    dies();
    lio_stop(NULL);
}

static void test_stop_a_run_with_a_stopper_never_set_up_stops_the_program(void) {
    dies();
    lio_options options = lio_options_default();
    options.stopper = &zero_stopper;
    (void)lio_run_on(&sk_kernel, &options, short_main, NULL);
}

static int32_t runs_on_the_same_stopper(void *arg) {
    (void)arg;
    (void)run_on_sk(short_main, NULL);   /* panics: the stopper is the first run's */
    return 0;
}

static void starts_a_second_run(void *arg) {
    (void)arg;
    lc_thread t;
    TEST_ASSERT_OK(lc_thread_create(&t, runs_on_the_same_stopper, NULL));
    lc_thread_join(&t);
}

static void test_stop_a_stopper_of_two_runs_at_once_stops_the_program(void) {
    dies();
    (void)run_on_sk(starts_a_second_run, NULL);
}

static void test_stop_a_copy_of_a_held_stopper_stops_the_program(void) {
    static lio_stopper held = LIO_STOPPER_INIT;
    static lio_stopper copy;
    lio_stopper_take(&held, &m_kernel);
    (void)lio_stopper_publish(&held, M_RUN_FD);
    copy = held;
    dies();
    lio_stop(&copy);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    TEST_RUN(test_stop_feature_macro);
    TEST_RUN(test_stop_model_of_every_interleaving);
    TEST_RUN(test_stop_model_sees_a_close_out_of_order);
    TEST_RUN(test_stop_race_with_real_threads_never_writes_a_closed_fd);
    TEST_RUN(test_stop_from_a_task_ends_the_run);
    TEST_RUN(test_stop_from_another_thread_wakes_the_run);
    TEST_RUN(test_stop_from_a_handler_on_the_runs_thread);
    TEST_RUN(test_stop_from_a_handler_on_another_thread);
    TEST_RUN(test_stop_before_the_run_is_kept_and_used_once);
    TEST_RUN(test_stop_a_write_no_stop_made_changes_nothing);
    TEST_RUN(test_stop_a_failed_read_of_the_eventfd_ends_the_run);
    TEST_RUN(test_stop_the_end_of_a_run_from_a_task_works_with_a_stopper);
    TEST_RUN(test_stop_the_eventfd_is_no_handle);
    TEST_RUN(test_stop_max_tasks_in_the_kernel_and_the_eventfds_read_fit);
    TEST_RUN(test_stop_no_stopper_no_eventfd);
    TEST_RUN(test_stop_after_the_run_marks_the_next);
    TEST_RUN_TIMEOUT(test_stop_many_runs_on_threads_stopped_at_random, 60000);
    TEST_RUN(test_stop_a_stopper_never_set_up_stops_the_program);
    TEST_RUN(test_stop_a_null_stopper_stops_the_program);
    TEST_RUN(test_stop_a_run_with_a_stopper_never_set_up_stops_the_program);
    TEST_RUN(test_stop_a_stopper_of_two_runs_at_once_stops_the_program);
    TEST_RUN(test_stop_a_copy_of_a_held_stopper_stops_the_program);
    return test_main();
}
