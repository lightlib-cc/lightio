/*
 * LIO-destroy-in-handler — a destroy of a loop whose run is going must stop
 * the program with lc_panic.
 *
 * The header allowed lio_loop_destroy "from the loop's thread", which a
 * handler runs on. Called there, the teardown unmapped the stack of the
 * handler that called it, and freed the loop under the run; from another
 * thread, it freed the loop under the run too. lio_loop_destroy now panics,
 * naming itself, on a loop whose run is going: in the process that made
 * the loop, whatever the thread, and in a child of fork when the child was
 * forked from inside the run, which runs on the copy of a stack the
 * teardown would unmap. A child forked by another thread may still destroy
 * its copy, as the header says.
 *
 * Each death case runs in a child, as lio-misuse.h says, which must die of
 * SIGABRT within 2 s and name lio_loop_destroy: a handler destroys its own
 * loop; another thread destroys the loop while its run goes; and a
 * handler forks, and the child destroys the loop, which the child of the
 * scenario waits for, and dies of the same signal. With the defect the
 * first and last died of SIGSEGV, on the unmapped stack, and the second
 * went on. The last test checks that a child forked by a thread that is not
 * the run's destroys its copy and exits.
 */

#include "lio-misuse.h"

/* ===== A handler destroys its loop ===== */

static void destroy_my_own_loop(lio_stream *stream) {
    (void)stream;
    lio_loop_destroy(misuse_loop);
    lc_kernel_exit(MISUSE_WENT_ON);
}

static int32_t destroy_from_its_handler(void) {
    int32_t failed = misuse_listen(destroy_my_own_loop);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed != 0) return failed;
    lio_loop_run(misuse_loop);
    return MISUSE_RUN_RETURNED;
}

static void test_destroy_from_its_handler(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(destroy_from_its_handler, "lio_loop_destroy");
}

/* ===== Another thread destroys it while it runs ===== */

/* Says the loop runs, and waits in lio_read: its client sends nothing. */
static void say_it_runs(lio_stream *stream) {
    char byte;
    atomic_store(&misuse_step, 1);
    (void)lio_read(stream, &byte, 1);
}

static int32_t destroy_from_another_thread(void) {
    int32_t failed = misuse_listen(say_it_runs);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed == 0) failed = misuse_run_on_a_thread();
    if (failed != 0) return failed;
    if (!misuse_wait_step(1)) return MISUSE_STEP_TIMEOUT;
    lc_time_sleep_milliseconds(MISUSE_IDLE_MS);   /* the run waits */
    lio_loop_destroy(misuse_loop);
    return MISUSE_WENT_ON;
}

static void test_destroy_from_another_thread(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(destroy_from_another_thread, "lio_loop_destroy");
}

/* ===== A child forked from a handler destroys it ===== */

/* The child of the fork destroys its copy of the loop, on the copy of the
 * handler's stack. The handler waits for it, 1.5 s at most, and its
 * process ends as the child's did: by the same signal, or with the same
 * status, so that misuse_expect_panic sees how the child ended, and reads
 * what it wrote to the fd 2 they share. */
static void fork_and_destroy(lio_stream *stream) {
    (void)stream;
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        lio_loop_destroy(misuse_loop);
        lc_kernel_exit(MISUSE_WENT_ON);
    }
    if (pid < 0) lc_kernel_exit(MISUSE_STEP_FORK);
    bool killed;
    int32_t status = misuse_wait((int32_t)pid, 1500, &killed);
    if (status == -1 || killed) lc_kernel_exit(MISUSE_STEP_TIMEOUT);
    int32_t signo = status & 0x7f;
    if (signo == 0) lc_kernel_exit((status >> 8) & 0xff);
    (void)lc_signal_reset(signo);
    (void)lc_kernel_send_thread_signal(lc_kernel_get_process_id(), lc_kernel_get_thread_id(), signo);
    lc_kernel_exit(MISUSE_STEP_SIGNAL);
}

static int32_t destroy_in_a_child_of_its_handler(void) {
    int32_t failed = misuse_listen(fork_and_destroy);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed != 0) return failed;
    lio_loop_run(misuse_loop);
    return MISUSE_RUN_RETURNED;
}

static void test_destroy_in_a_child_forked_by_its_handler(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(destroy_in_a_child_of_its_handler, "lio_loop_destroy");
}

/* ===== A child forked by another thread may destroy its copy =====
 *
 * The loop runs on a thread of its own, a handler waiting in lio_read,
 * when the test's thread forks: the child has no run of the loop, though
 * its copy says that one is going, and destroys its copy, which closes its
 * copies of the fds and unmaps its copies of the stacks, then exits 0. It
 * runs under a watchdog of 2 s, and the test checks that it exited 0, then
 * stops the loop's run, which must return. */

static int32_t destroy_the_copy(void) {
    int64_t watchdog[4] = { 0, 0, 2, 0 };   /* struct itimerval: 2 s, once */
    (void)lc_syscall3(SYS_setitimer, 0 /* ITIMER_REAL */, (int64_t)watchdog, 0);
    lio_loop_destroy(misuse_loop);
    return 0;
}

static void test_destroy_in_a_child_forked_by_another_thread(void) {
    MISUSE_REQUIRE();
    TEST_REQUIRE_EQ(misuse_listen(say_it_runs), 0);
    TEST_REQUIRE_EQ(misuse_start_clients(1), 0);
    TEST_REQUIRE_EQ(misuse_run_on_a_thread(), 0);
    TEST_REQUIRE(misuse_wait_step(1));
    lc_time_sleep_milliseconds(MISUSE_IDLE_MS);   /* the run waits */

    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) lc_kernel_exit(destroy_the_copy());
    TEST_REQUIRE(pid > 0);
    bool killed;
    int32_t status = misuse_wait((int32_t)pid, MISUSE_WAIT_MS, &killed);
    misuse_say("  the child ");
    misuse_say_end(status, killed);
    lc_print_newline(TEST_FD);
    TEST_ASSERT(!killed);
    TEST_ASSERT_EQ(status, 0);   /* exited 0: no panic, and no crash */

    lio_loop_stop(misuse_loop);
    lc_thread_join(&misuse_runner);   /* the parent's run is the parent's still */
    lio_loop_destroy(misuse_loop);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    misuse_init();
    TEST_RUN(test_destroy_from_its_handler);
    TEST_RUN(test_destroy_from_another_thread);
    TEST_RUN(test_destroy_in_a_child_forked_by_its_handler);
    TEST_RUN(test_destroy_in_a_child_forked_by_another_thread);
    return test_main();
}
