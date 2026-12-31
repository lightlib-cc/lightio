/*
 * LIO-refused-spin — lio_run must not spin while the kernel refuses to
 * submit, as Linux does, with EAGAIN, while it cannot allocate a request.
 *
 * An io_uring_enter that the kernel refuses with EAGAIN or EBUSY takes no
 * SQE and does not wait. lio_ring_wait then made one more enter, which
 * submits nothing and waits for nothing, and gave 0; the run's next pass
 * entered again at once, with the same SQEs, and was refused again: while
 * the kernel refused, the run's thread spun, two enters a pass, until a
 * deadline or a stop came. Now, when the refusal leaves no completion to
 * reap, lio_ring_wait waits for one, submitting nothing, for 10 ms at most,
 * or the run's nearest deadline if sooner, so the kernel is asked again
 * within that bound and not at once.
 *
 * Each test runs on a kernel of the tests' own, through the ring's seam,
 * so it needs no io_uring (tests/regress/lio-fault-kernel.h): it refuses
 * every enter that offers SQEs, with EAGAIN in the first test and EBUSY in
 * the second. A task waits in a read with a deadline of 10 ms, whose read
 * the kernel never takes, and another ends the run after 100 ms; the run
 * gives the reader up and returns. Its enters must stay under ENTERS_MAX,
 * a few a 10 ms bound and a margin. With the defect, the run made tens of
 * thousands of enters in those 100 ms and the kernel's cap stopped it.
 */

#include "test.h"
#include <lightio/lightio.h>
#include "../../src/task.h"   /* lio_task_op, lio_task_wait_op: the core's wait on a read */
#include "lio-fault-kernel.h"

#define ENTERS_MAX 200      /* 100 ms of rounds of three enters, at most one in 10 ms, and a margin */
#define ENTERS_CAP 100000   /* the kernel's: past it the run spins, and the process exits */

static int32_t pipe_fds[2];
static int32_t read_error;

static void reader(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_fds[0]);
    if (h.error != 0) lc_panic("LIO-refused-spin: adopt");
    char buf[8];
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = sizeof buf,
                       .asked = sizeof buf, .on_handle = true, .handle = h.value };
    read_error = lio_task_wait_op(&op, lio_after_ms(10)).error;
}

static void ender(void *arg) {
    (void)arg;
    (void)lio_sleep_until(lio_after_ms(100));
    lio_run_end_now();
}

static void first(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    if (lio_spawn(&scope, reader, NULL).error != 0) lc_panic("LIO-refused-spin: spawn");
    if (lio_spawn(&scope, ender, NULL).error != 0) lc_panic("LIO-refused-spin: spawn");
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void refused_for_ever(int32_t error) {
    TEST_REQUIRE(lc_kernel_create_pipe(pipe_fds, O_CLOEXEC) == 0);
    fk_reset();
    fk.refusals = UINT32_MAX;
    fk.refuse_error = error;
    fk.spin_cap = ENTERS_CAP;
    read_error = -1;
    lio_options options = lio_options_default();
    options.stop_ms = 50;
    lc_result r = lio_run_on(&fk_kernel, &options, first, NULL);
    lc_print_string(TEST_FD, "  enters: ", 10);
    lc_print_unsigned(TEST_FD, fk.enters);
    lc_print_string(TEST_FD, "\n", 1);
    /* the run's end gave up the reader, whose read the kernel never took,
     * and the first task, which waits for it */
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 2);
    TEST_ASSERT(fk.refused > 0);
    TEST_ASSERT(fk.enters < ENTERS_MAX);
    TEST_ASSERT(!fk.open);
    lc_kernel_close_file(pipe_fds[1]);   /* the read end stays the given-up handle's */
}

static void test_a_kernel_that_refuses_with_eagain_is_not_asked_again_at_once(void) {
    refused_for_ever(LC_ERR_AGAIN);
}

static void test_a_kernel_that_refuses_with_ebusy_is_not_asked_again_at_once(void) {
    refused_for_ever(LC_ERR_BUSY);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_a_kernel_that_refuses_with_eagain_is_not_asked_again_at_once);
    TEST_RUN(test_a_kernel_that_refuses_with_ebusy_is_not_asked_again_at_once);
    return test_main();
}
