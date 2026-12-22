/*
 * LIO-foreign-task — each lio_* call of a handler must take the stream its
 * handler was given, while that handler runs, and stop the program with
 * lc_panic otherwise.
 *
 * lio_read, lio_write, lio_sleep, lio_stream_close and lio_stream_fd took any
 * stream and acted on it as their caller's own. A handler that used
 * another handler's stream suspended itself into that handler's slot,
 * saving its context over the one that slot held, and both handlers were
 * lost; a stream kept after its handler had returned named the slot's next
 * connection; and a call from outside every handler switched into the
 * loop's saved context from a frame that was no coroutine's. Each call now
 * checks that the thread's current loop is the stream's and that the
 * stream is the running slot's, and panics, naming itself, if not.
 *
 * Each case runs in a child, as lio-misuse.h says, which must die of
 * SIGABRT within 2 s and name the call: a handler calls each of the five
 * with another handler's stream, while that one waits in lio_read; a
 * handler calls lio_write with the stream of a handler that has returned;
 * another thread calls lio_read with a waiting handler's stream; and the
 * loop's thread calls lio_write with it once the run has returned. With the
 * defect each call went on, and its child exited, crashed or hung.
 */

#include "lio-misuse.h"

/* The call the second handler makes with the first one's stream */
typedef enum { CALL_READ, CALL_WRITE, CALL_SLEEP, CALL_CLOSE, CALL_FD } misuse_call;

static const char *const call_names[] = {
    "lio_read", "lio_write", "lio_sleep", "lio_stream_close", "lio_stream_fd",
};

static misuse_call the_call;
static lio_stream *kept;   /* the first handler's stream */
static _Atomic(int32_t) handlers;   /* handlers started */

static void make_the_call(lio_stream *stream) {
    char byte = 'x';
    switch (the_call) {
    case CALL_READ:  (void)lio_read(stream, &byte, 1); break;
    case CALL_WRITE: (void)lio_write(stream, &byte, 1); break;
    case CALL_SLEEP: (void)lio_sleep(stream, 1); break;
    case CALL_CLOSE: lio_stream_close(stream); break;
    case CALL_FD:    (void)lio_stream_fd(stream); break;
    }
}

/* ===== A handler uses another handler's stream ===== */

/* The first keeps its stream and waits in lio_read; the second, which
 * comes once it does, makes the call with the first's stream. */
static void use_the_first_ones_stream(lio_stream *stream) {
    char byte;
    if (atomic_fetch_add(&handlers, 1) == 0) {
        kept = stream;
        atomic_store(&misuse_step, 1);
        (void)lio_read(stream, &byte, 1);   /* its client sends nothing */
        return;
    }
    make_the_call(kept);
    lc_kernel_exit(MISUSE_WENT_ON);
}

static int32_t another_handlers_stream(void) {
    int32_t failed = misuse_listen(use_the_first_ones_stream);
    if (failed == 0) failed = misuse_start_clients(2);
    if (failed != 0) return failed;
    lio_loop_run(misuse_loop);
    return MISUSE_RUN_RETURNED;
}

/* One test a call, so that each has its own limit of 10 s */
static void another_handlers_stream_in(misuse_call call) {
    the_call = call;
    misuse_expect_panic(another_handlers_stream, call_names[call]);
}

static void test_another_handlers_stream_in_lio_read(void) {
    MISUSE_REQUIRE();
    another_handlers_stream_in(CALL_READ);
}

static void test_another_handlers_stream_in_lio_write(void) {
    MISUSE_REQUIRE();
    another_handlers_stream_in(CALL_WRITE);
}

static void test_another_handlers_stream_in_lio_sleep(void) {
    MISUSE_REQUIRE();
    another_handlers_stream_in(CALL_SLEEP);
}

static void test_another_handlers_stream_in_lio_stream_close(void) {
    MISUSE_REQUIRE();
    another_handlers_stream_in(CALL_CLOSE);
}

static void test_another_handlers_stream_in_lio_stream_fd(void) {
    MISUSE_REQUIRE();
    another_handlers_stream_in(CALL_FD);
}

/* ===== A handler uses the stream of one that has returned ===== */

/* The first waits for a byte; the second keeps its stream and returns, and
 * the loop frees its slot; then the first's client sends, and the first
 * writes to the second's stream. */
static void use_a_returned_ones_stream(lio_stream *stream) {
    char byte;
    if (atomic_fetch_add(&handlers, 1) == 1) {
        kept = stream;
        atomic_store(&misuse_step, 2);
        return;
    }
    atomic_store(&misuse_step, 1);
    if (lio_read(stream, &byte, 1) != 1) lc_kernel_exit(MISUSE_STEP_TIMEOUT);
    (void)lio_write(kept, "x", 1);
    lc_kernel_exit(MISUSE_WENT_ON);
}

static int32_t returned_handlers_stream(void) {
    int32_t failed = misuse_listen(use_a_returned_ones_stream);
    if (failed == 0) failed = misuse_start_clients(2);
    if (failed == 0) failed = misuse_run_on_a_thread();
    if (failed != 0) return failed;
    if (!misuse_wait_step(2)) return MISUSE_STEP_TIMEOUT;
    lc_time_sleep_milliseconds(MISUSE_IDLE_MS);   /* the second's slot is freed */
    lc_thread_join(&misuse_client);
    if (lc_is_err(lc_socket_send(misuse_client_fds[0], "x", 1))) return MISUSE_STEP_TIMEOUT;
    lc_time_sleep_milliseconds(MISUSE_WAIT_MS);
    return MISUSE_STEP_TIMEOUT;
}

static void test_stream_whose_handler_returned(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(returned_handlers_stream, "lio_write");
}

/* ===== Another thread, and the loop's thread after the run ===== */

/* Keeps its stream and waits in lio_read, its client sending nothing; it
 * stops the loop first when stop_first says so. */
static bool stop_first;

static void keep_and_wait(lio_stream *stream) {
    char byte;
    kept = stream;
    if (stop_first) lio_loop_stop(misuse_loop);
    atomic_store(&misuse_step, 1);
    (void)lio_read(stream, &byte, 1);
}

static int32_t stream_from_another_thread(void) {
    int32_t failed = misuse_listen(keep_and_wait);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed == 0) failed = misuse_run_on_a_thread();
    if (failed != 0) return failed;
    if (!misuse_wait_step(1)) return MISUSE_STEP_TIMEOUT;
    lc_time_sleep_milliseconds(MISUSE_IDLE_MS);   /* the handler waits */
    char byte;
    (void)lio_read(kept, &byte, 1);
    return MISUSE_WENT_ON;
}

static void test_stream_from_another_thread(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(stream_from_another_thread, "lio_read");
}

static int32_t stream_after_the_run(void) {
    stop_first = true;
    int32_t failed = misuse_listen(keep_and_wait);
    if (failed == 0) failed = misuse_start_clients(1);
    if (failed != 0) return failed;
    lio_loop_run(misuse_loop);   /* until the handler's stop */
    if (atomic_load(&misuse_step) != 1) return MISUSE_STEP_TIMEOUT;
    (void)lio_write(kept, "x", 1);
    return MISUSE_WENT_ON;
}

static void test_stream_after_the_run(void) {
    MISUSE_REQUIRE();
    misuse_expect_panic(stream_after_the_run, "lio_write");
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    misuse_init();
    TEST_RUN(test_another_handlers_stream_in_lio_read);
    TEST_RUN(test_another_handlers_stream_in_lio_write);
    TEST_RUN(test_another_handlers_stream_in_lio_sleep);
    TEST_RUN(test_another_handlers_stream_in_lio_stream_close);
    TEST_RUN(test_another_handlers_stream_in_lio_stream_fd);
    TEST_RUN(test_stream_whose_handler_returned);
    TEST_RUN(test_stream_from_another_thread);
    TEST_RUN(test_stream_after_the_run);
    return test_main();
}
