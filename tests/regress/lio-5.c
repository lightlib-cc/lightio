/*
 * lio-5 — a stop made before lio_loop_run or lio_loop_run_threaded starts
 * must be kept for it.
 *
 * lio_loop_run set its running flag on entry, and lio_loop_run_threaded
 * once it had started its workers, so each overwrote a lio_loop_stop made
 * before: by a SIGTERM handler during a program's startup, or by a
 * controller that starts the server's thread and stops it at once. The run
 * then served until a second stop. lio_loop_stop now sets a flag of its
 * own, which a run checks on entry and after each wait, and clears only as
 * it returns, so a stop before the run is kept for it, and used once.
 *
 * Each test stops a loop before its run with lio_loop_stop, and with a
 * SIGUSR1 handler that calls it, and the run must return within 100 ms of
 * its start; then it starts the run's thread and stops it right after, with
 * no wait, in 20 trials, and each run must return within 100 ms of its
 * stop. Two tests run lio_loop_run and two lio_loop_run_threaded(loop, 2),
 * on port 0 and in a network namespace of the child's own. The last checks
 * that the kept stop is used once: after the run it made return, a second
 * run on the same loop waits, and returns on a stop of its own. lio-stop.h
 * says how each case runs and what it checks. With the defect, every case's
 * run went on, idle, and its child died of the watchdog's SIGALRM.
 *
 * A.9 ports the cases to lio_run, the new core: a stop made with lio_stop
 * before the run, and by a handler before it, is kept, and the run ends
 * before its tasks wait, its main cancelled from the start; a stop made
 * right after the runner's thread starts, in 20 trials, before the run
 * takes the stopper or after; and the kept stop is used once, a second
 * run waiting for a stop of its own. On Linux, skipped where io_uring is
 * not, and on a kernel of the test's own (lio-stop-kernel.h), with real
 * threads and signals.
 */

#include "lio-stop.h"

static void stop_before_run_is_kept(stop_mode mode, stop_place place) {
    stop_case(mode, STOP_BEFORE_RUN, place);
    stop_case(mode, STOP_IN_A_HANDLER_BEFORE, place);
    stop_case(mode, STOP_AT_START, place);
}

static void test_stop_before_run_is_kept_on_port_0(void) {
    STOP_REQUIRE(STOP_ON_PORT_0);
    stop_before_run_is_kept(STOP_SINGLE, STOP_ON_PORT_0);
}

static void test_stop_before_run_is_kept_in_a_netns(void) {
    STOP_REQUIRE(STOP_IN_A_NETNS);
    stop_before_run_is_kept(STOP_SINGLE, STOP_IN_A_NETNS);
}

static void test_stop_before_threaded_run_is_kept_on_port_0(void) {
    STOP_REQUIRE(STOP_ON_PORT_0);
    stop_before_run_is_kept(STOP_THREADED, STOP_ON_PORT_0);
}

static void test_stop_before_threaded_run_is_kept_in_a_netns(void) {
    STOP_REQUIRE(STOP_IN_A_NETNS);
    stop_before_run_is_kept(STOP_THREADED, STOP_IN_A_NETNS);
}

static void test_kept_stop_is_used_once(void) {
    STOP_REQUIRE(STOP_ON_PORT_0);
    stop_case(STOP_SINGLE, STOP_KEPT_ONCE, STOP_ON_PORT_0);
    stop_case(STOP_THREADED, STOP_KEPT_ONCE, STOP_ON_PORT_0);
}

/* A.9: on lio_run */
static void stop_before_lio_run_is_kept(const lio_ring_kernel *kernel) {
    stop_run_case(kernel, STOP_BEFORE_RUN);
    stop_run_case(kernel, STOP_IN_A_HANDLER_BEFORE);
    stop_run_case(kernel, STOP_AT_START);
    stop_run_case(kernel, STOP_KEPT_ONCE);
}

static void test_stop_before_lio_run_is_kept(void) {
    STOP_REQUIRE_RUN();
    stop_before_lio_run_is_kept(NULL);
}

static void test_stop_before_lio_run_is_kept_on_a_kernel_of_the_tests_own(void) {
    stop_before_lio_run_is_kept(&sk_kernel);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    if (!stop_init()) return 2;

    TEST_RUN(test_stop_before_run_is_kept_on_port_0);
    TEST_RUN(test_stop_before_run_is_kept_in_a_netns);
    TEST_RUN(test_stop_before_threaded_run_is_kept_on_port_0);
    TEST_RUN(test_stop_before_threaded_run_is_kept_in_a_netns);
    TEST_RUN(test_kept_stop_is_used_once);
    TEST_RUN(test_stop_before_lio_run_is_kept);
    TEST_RUN(test_stop_before_lio_run_is_kept_on_a_kernel_of_the_tests_own);
    return test_main();
}
