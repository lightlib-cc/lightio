/*
 * lio-1 — lio_loop_stop must wake an idle loop, whatever thread or signal
 * handler calls it, and lio_loop_run_threaded must stop its workers without
 * connecting to its own listener.
 *
 * lio_loop_stop only cleared a flag. A loop waiting in io_uring_enter with
 * nothing to complete slept on, and saw the flag only once something
 * completed: a stop from another thread waited for the next connection, and
 * so did one from a signal handler that ran on another thread than the
 * loop's, as lc_async_wait_ex returns on a signal only in the thread it
 * interrupts. lio_loop_run_threaded looked at the flag every 100 ms, then
 * woke each worker by connecting to 127.0.0.1 at the port its listener was
 * given: on port 0, which is not the listener's, or in a network namespace
 * whose loopback is down, as in a new container, each connect failed, and
 * it waited for its workers for ever. Now each loop has an eventfd, and
 * lio_loop_run keeps an io_uring read of it in flight: lio_loop_stop sets a
 * flag and writes the eventfd, and lio_loop_run_threaded waits in read(2)
 * of its own, then stops each worker's loop the same way.
 *
 * Each test stops an idle loop 50 ms after its start, from another thread,
 * from a SIGUSR1 handler that runs on the loop's thread, and from one that
 * runs on another thread, and it must return within 100 ms of the stop.
 * Two tests run lio_loop_run and two lio_loop_run_threaded(loop, 2), on
 * port 0 and in a network namespace of the child's own: lio-stop.h says how
 * each case runs and what it checks. With the defect, every case but the
 * handler on lio_loop_run's own thread never returned, and its child died
 * of the watchdog's SIGALRM.
 *
 * A.9 ports the cases to lio_run, the new core: a run with a stopper,
 * whose tasks all sleep for ever, is stopped by lio_stop from another
 * thread, from a handler on its thread and from one on another, 50 ms
 * after its start, and must return within 100 ms of the stop, every task
 * cancelled and none given up. On Linux, where io_uring is (skipped
 * here), and on a kernel of the test's own (lio-stop-kernel.h), which
 * waits on the run's eventfd in ppoll(2) as Linux waits on its read, with
 * real threads and signals, so that the cases' logic runs where io_uring
 * is not. Without the eventfd's read, a stop could not end the run's wait,
 * as with the 0.1.x defect.
 */

#include "lio-stop.h"

static void idle_loop_stops(stop_mode mode, stop_place place) {
    stop_case(mode, STOP_FROM_A_THREAD, place);
    stop_case(mode, STOP_IN_A_HANDLER_ON_RUNNER, place);
    stop_case(mode, STOP_IN_A_HANDLER_ELSEWHERE, place);
}

static void test_idle_loop_stops_on_port_0(void) {
    STOP_REQUIRE(STOP_ON_PORT_0);
    idle_loop_stops(STOP_SINGLE, STOP_ON_PORT_0);
}

static void test_idle_loop_stops_in_a_netns(void) {
    STOP_REQUIRE(STOP_IN_A_NETNS);
    idle_loop_stops(STOP_SINGLE, STOP_IN_A_NETNS);
}

static void test_idle_threaded_loop_stops_on_port_0(void) {
    STOP_REQUIRE(STOP_ON_PORT_0);
    idle_loop_stops(STOP_THREADED, STOP_ON_PORT_0);
}

static void test_idle_threaded_loop_stops_in_a_netns(void) {
    STOP_REQUIRE(STOP_IN_A_NETNS);
    idle_loop_stops(STOP_THREADED, STOP_IN_A_NETNS);
}

/* A.9: on lio_run */
static void idle_run_stops(const lio_ring_kernel *kernel) {
    stop_run_case(kernel, STOP_FROM_A_THREAD);
    stop_run_case(kernel, STOP_IN_A_HANDLER_ON_RUNNER);
    stop_run_case(kernel, STOP_IN_A_HANDLER_ELSEWHERE);
}

static void test_idle_run_stops(void) {
    STOP_REQUIRE_RUN();
    idle_run_stops(NULL);
}

static void test_idle_run_stops_on_a_kernel_of_the_tests_own(void) {
    idle_run_stops(&sk_kernel);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    if (!stop_init()) return 2;

    TEST_RUN(test_idle_loop_stops_on_port_0);
    TEST_RUN(test_idle_loop_stops_in_a_netns);
    TEST_RUN(test_idle_threaded_loop_stops_on_port_0);
    TEST_RUN(test_idle_threaded_loop_stops_in_a_netns);
    TEST_RUN(test_idle_run_stops);
    TEST_RUN(test_idle_run_stops_on_a_kernel_of_the_tests_own);
    return test_main();
}
