/*
 * LIO-cancel-unstaged — a cancel that lio_run could not stage must not
 * wait for a completion that only it could bring.
 *
 * A pass stages the cancels its deadlines and its tasks asked for; one
 * that finds the submission queue full makes room with an enter that
 * submits and waits for nothing, and tries again. When the kernel refused
 * that enter too, as Linux does, with EAGAIN, while it cannot allocate a
 * request, the cancel stayed on the list, for the next pass; but the pass
 * then entered the kernel to wait with no bound, no task being ready and
 * no deadline near: the enter submitted the reads that filled the queue,
 * and waited for one of them to complete, which none would, their cancels
 * not yet asked for. The run hung, every task in its scope waiting. Now a
 * pass that leaves cancels on the list waits 10 ms at most, and the next
 * pass stages them.
 *
 * The test runs on a kernel of the tests' own, through the ring's seam,
 * so it needs no io_uring (tests/regress/lio-fault-kernel.h). It refuses,
 * with EAGAIN, each enter that submits a full queue, 512 SQEs, and waits
 * for nothing, as lightc's tests/uring_fault.h's filter does on Linux;
 * and an enter that would wait with no bound, once the scope is
 * cancelled, while it submits the reads rather than their cancels, it
 * counts, and ends once it has submitted, as a signal would end it.
 * READERS tasks each read an empty pipe, which fills the queue, and their
 * scope is cancelled. Every reader must end LC_ERR_CANCELED, and no enter
 * may have waited with no bound. With the defect, one did, with 512
 * cancels on the list.
 */

#include "test.h"
#include <lightio/lightio.h>
#include "../../src/task.h"   /* lio_task_op, lio_task_wait_op: the core's wait on a read */
#include "lio-fault-kernel.h"

#define READERS 512   /* the default submission queue's entries */

static int32_t pipe_fds[2];
static uint32_t waiting, cancelled, other;
static uint32_t unbounded_waits;
static bool scope_cancelled;

static void reader(void *arg) {
    (void)arg;
    char buf[8];
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .fd = pipe_fds[0], .addr = (uint64_t)(uintptr_t)buf,
                       .len = sizeof buf, .asked = sizeof buf };
    waiting++;
    lc_result r = lio_task_wait_op(&op, LIO_NO_DEADLINE);
    waiting--;
    if (r.error == LC_ERR_CANCELED) cancelled++;
    else other++;
}

static void first(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < READERS; i++)
        if (lio_spawn_sized(&scope, reader, NULL, LIO_STACK_16K).error != 0) other++;
    for (int32_t i = 0; i < 20 && waiting < READERS; i++) (void)lio_yield();
    scope_cancelled = true;
    lio_scope_cancel(&scope);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

/* Whether the first SQE an enter offers is a read */
static bool offers_a_read(uint32_t to_submit) {
    if (to_submit == 0) return false;
    uint32_t head = *fk_word(0);
    const uint32_t *array = (const uint32_t *)(fk.queues + 64 + fk.cq * sizeof(lio_uring_cqe));
    return fk.sqes[array[head & (fk.sq - 1)] & (fk.sq - 1)].opcode == LIO_IORING_OP_READ;
}

static lc_sysret refusing_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    if (min_complete == 0 && to_submit == fk.sq) return -LC_ERR_AGAIN;
    /* a wait with no bound, once the scope is cancelled, that submits the
     * reads, not the cancels: only those cancels could end it. It submits,
     * and ends at once, as a signal would end it */
    if (min_complete > 0 && scope_cancelled && offers_a_read(to_submit)) {
        unbounded_waits++;
        return fk_enter(fd, to_submit, 0, flags);
    }
    return fk_enter(fd, to_submit, min_complete, flags);
}

static void test_cancels_left_unstaged_are_staged_by_the_next_pass(void) {
    TEST_REQUIRE(lc_kernel_create_pipe(pipe_fds, O_CLOEXEC) == 0);
    fk_reset();
    fk.spin_cap = 100000;
    lio_ring_kernel kernel = fk_kernel;
    kernel.enter = refusing_enter;
    lio_options options = lio_options_default();
    options.max_tasks = READERS + 1;
    lc_result r = lio_run_on(&kernel, &options, first, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(cancelled, (uint32_t)READERS);
    TEST_ASSERT_EQ(other, 0u);
    TEST_ASSERT_EQ(unbounded_waits, 0u);
    TEST_ASSERT(!fk.open);
    lc_kernel_close_file(pipe_fds[0]);
    lc_kernel_close_file(pipe_fds[1]);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_cancels_left_unstaged_are_staged_by_the_next_pass);
    return test_main();
}
