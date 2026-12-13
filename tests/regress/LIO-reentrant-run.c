/*
 * LIO-reentrant-run — a run of a loop whose run is going must stop the
 * program with lc_panic.
 *
 * lio_loop_run took any loop. Called from one of the loop's own handlers,
 * it saved the inner run's context over the outer's, in the loop's
 * main_context, and once the inner run had switched into a coroutine the
 * outer run's context was gone: the outer went on in a dead frame. From
 * another thread, two threads ran one loop and its ring at once. A loop now
 * says whether a run of it, of lio_loop_run or lio_loop_run_threaded, is
 * going, and each of the two panics, naming itself, on a loop whose run is.
 *
 * Each case runs in a child, as lio-misuse.h says, which must die of
 * SIGABRT within 2 s and name the call: a handler runs its own loop with
 * lio_loop_run, and with lio_loop_run_threaded; another thread runs the
 * loop with lio_loop_run while its run goes on the loop's thread; and
 * another thread runs it with lio_loop_run while lio_loop_run_threaded
 * waits on it. With the defect each second run went on, and its child hung
 * until it was killed.
 */

#include "lio-misuse.h"

#define WORKERS 2

/* ===== A handler runs its own loop ===== */

static bool threaded;

static void run_my_own_loop(lio_stream *stream) {
    (void)stream;
    if (threaded) (void)lio_loop_run_threaded(misuse_loop, WORKERS);
    else lio_loop_run(misuse_loop);
    lc_kernel_exit(MISUSE_WENT_ON);
}

static int32_t run_from_its_handler(void) {
    int32_t failed = misuse_listen(run_my_own_loop);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed != 0) return failed;
    lio_loop_run(misuse_loop);
    return MISUSE_RUN_RETURNED;
}

static void test_run_from_its_handler(void) {
    MISUSE_REQUIRE();
    threaded = false;
    misuse_expect_panic(run_from_its_handler, "lio_loop_run");
}

static void test_run_threaded_from_its_handler(void) {
    MISUSE_REQUIRE();
    threaded = true;
    misuse_expect_panic(run_from_its_handler, "lio_loop_run_threaded");
}

/* ===== Another thread runs the loop ===== */

/* Says the loop runs, and waits in lio_read: its client sends nothing. */
static void say_it_runs(lio_stream *stream) {
    char byte;
    atomic_store(&misuse_step, 1);
    (void)lio_read(stream, &byte, 1);
}

static int32_t run_from_another_thread(void) {
    int32_t failed = misuse_listen(say_it_runs);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed == 0) failed = misuse_run_on_a_thread();
    if (failed != 0) return failed;
    if (!misuse_wait_step(1)) return MISUSE_STEP_TIMEOUT;
    lio_loop_run(misuse_loop);
    return MISUSE_WENT_ON;
}

static void test_run_from_another_thread(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(run_from_another_thread, "lio_loop_run");
}

/* lio_loop_run_threaded waits on the loop, which its workers serve: a
 * worker's handler says so. */
static lc_thread threaded_runner;

static int32_t run_threaded(void *arg) {
    (void)arg;
    (void)lio_loop_run_threaded(misuse_loop, WORKERS);
    return 0;
}

static int32_t run_while_threaded(void) {
    int32_t failed = misuse_listen(say_it_runs);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed != 0) return failed;
    if (lc_is_err(lc_thread_create(&threaded_runner, run_threaded, NULL))) return MISUSE_STEP_THREAD;
    if (!misuse_wait_step(1)) return MISUSE_STEP_TIMEOUT;
    lio_loop_run(misuse_loop);
    return MISUSE_WENT_ON;
}

static void test_run_while_run_threaded_waits(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(run_while_threaded, "lio_loop_run");
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    misuse_init();
    TEST_RUN(test_run_from_its_handler);
    TEST_RUN(test_run_threaded_from_its_handler);
    TEST_RUN(test_run_from_another_thread);
    TEST_RUN(test_run_while_run_threaded_waits);
    return test_main();
}
