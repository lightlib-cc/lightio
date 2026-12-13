/*
 * LIO-current-slot — the loop must know when no handler runs, so that a
 * call with a stream from outside every handler stops the program.
 *
 * A loop's current_slot, which says whose coroutine runs, was set as the
 * loop switched into a coroutine and never set back to -1 as the coroutine
 * switched out, though its comment said so: once a handler had run, the
 * loop's own code ran with the slot that ran last as current, and no check
 * of a call could rest on it. It is now -1 from each switch back to the
 * next switch in, and each lio_* call that takes a stream panics, naming
 * itself, unless the stream is the slot's whose coroutine runs.
 *
 * On the loop's own thread, only a signal handler can call in while the
 * loop's code runs. Here the loop runs on a thread of its own, and its one
 * handler keeps its stream and waits in lio_read; the loop waits, idle,
 * as its thread's state in /proc says, when a SIGUSR1 handler on its
 * thread calls lio_write with that stream.
 * The case runs in a child, as lio-misuse.h says, which must die of
 * SIGABRT within 2 s and name lio_write. With the defect the call went on:
 * it switched into the loop's context from the signal handler's frame, and
 * the child crashed or hung.
 */

#include "lio-misuse.h"
#include <lightc/format.h>

static lio_stream *kept;

static void keep_and_wait(lio_stream *stream) {
    char byte;
    kept = stream;
    atomic_store(&misuse_step, 1);
    (void)lio_read(stream, &byte, 1);   /* its client sends nothing */
}

static void write_from_the_signal_handler(int signo) {
    (void)signo;
    (void)lio_write(kept, "x", 1);
    lc_kernel_exit(MISUSE_WENT_ON);
}

/* Whether the thread tid of this process sleeps, as the loop's thread does
 * only in its wait for completions: the state in /proc/self/task/TID/stat,
 * the field after the ")" that ends the thread's name, is S. A thread that
 * runs a handler, or was preempted in one, is R. */
static bool asleep(int32_t tid) {
    char path[64];
    lc_format f = lc_format_start(path, sizeof path);
    lc_format_add_text(&f, "/proc/self/task/");
    lc_format_add_signed(&f, tid);
    lc_format_add_text(&f, "/stat");
    lc_format_finish(&f);
    lc_sysret fd = lc_kernel_open_file(path, O_RDONLY | O_CLOEXEC, 0);
    if (fd < 0) return false;
    char stat[512];
    lc_sysret got = lc_kernel_read_bytes((int32_t)fd, stat, sizeof stat);
    lc_kernel_close_file((int32_t)fd);
    int64_t end = -1;
    for (int64_t i = 0; i < got; i++)
        if (stat[i] == ')') end = i;
    return end >= 0 && end + 2 < got && stat[end + 2] == 'S';
}

static int32_t call_from_a_signal_handler(void) {
    if (lc_is_err(lc_signal_handle(LC_SIGUSR1, write_from_the_signal_handler))) return MISUSE_STEP_SIGNAL;
    int32_t failed = misuse_listen(keep_and_wait);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed == 0) failed = misuse_run_on_a_thread();
    if (failed != 0) return failed;
    if (!misuse_wait_step(1)) return MISUSE_STEP_TIMEOUT;
    /* The handler waits, and the loop: its thread sleeps in its wait */
    lc_time_sleep_milliseconds(MISUSE_IDLE_MS);
    int32_t tries = 0;
    while (!asleep(misuse_runner_tid) && tries++ < MISUSE_STEP_MS) lc_time_sleep_milliseconds(1);
    if (!asleep(misuse_runner_tid)) return MISUSE_STEP_TIMEOUT;
    (void)lc_kernel_send_thread_signal(lc_kernel_get_process_id(), misuse_runner_tid, LC_SIGUSR1);
    lc_time_sleep_milliseconds(MISUSE_WAIT_MS);
    return MISUSE_STEP_TIMEOUT;
}

static void test_call_while_no_handler_runs(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(call_from_a_signal_handler, "lio_write");
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    misuse_init();
    TEST_RUN(test_call_while_no_handler_runs);
    return test_main();
}
