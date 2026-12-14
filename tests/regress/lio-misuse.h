/*
 * lio-misuse.h — the death tests of LIO-foreign-task, LIO-reentrant-run,
 * LIO-destroy-in-handler and LIO-current-slot: a misuse of lightio's API
 * that only a mistake of the program can make, and that would corrupt
 * memory if it went on, must stop the program, with an lc_panic that names
 * the call, in every build. tests/test_lightio.c uses it too, for a
 * completion that matches nothing of the loop's, whose panic names the
 * library, "lightio".
 *
 * lc_panic prints "FILE:LINE: MESSAGE" to fd 2 and ends the process by
 * SIGABRT. misuse_expect_panic(scenario, call) runs scenario in a child
 * whose fd 2 is a pipe, waits for the child MISUSE_WAIT_MS at most, then
 * kills it with SIGKILL, and checks that it died of SIGABRT, and that what
 * it wrote holds "CALL: ", the call's name as the panic's message begins
 * with it. A scenario that gets past its misuse exits with MISUSE_WENT_ON;
 * one whose setup fails exits with the step that failed, from 10 up. The
 * child is made not dumpable, with an RLIMIT_CORE of 0, so that its death
 * dumps no core.
 *
 * The scenarios share one loop, misuse_loop, which listens on port 0, so
 * on misuse_port, and clients of misuse_start_clients that connect to it
 * one after another: the i-th once misuse_step, which the scenario's
 * handlers move on, has reached i, so that each handler has done its step
 * before the next connection comes. Each program needs io_uring, which
 * qemu-user lacks, and skips there.
 */

#ifndef LIGHTIO_TESTS_REGRESS_LIO_MISUSE_H
#define LIGHTIO_TESTS_REGRESS_LIO_MISUSE_H

#include "test.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/signal.h>
#include <lightc/socket.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define MISUSE_WAIT_MS      2000   /* for the child, before SIGKILL */
#define MISUSE_STEP_MS      1000   /* for a step of a scenario */
#define MISUSE_IDLE_MS      50     /* for the loop to wait, idle, after a step */
#define MISUSE_MAX_CLIENTS  4
#define MISUSE_DUMPABLE     4      /* PR_SET_DUMPABLE, <linux/prctl.h> */
#define MISUSE_RLIMIT_CORE  4

/* How a scenario's child exits when it does not die */
enum {
    MISUSE_WENT_ON = 3,     /* the misuse returned, and the scenario went on */
    MISUSE_STEP_CREATE = 10,
    MISUSE_STEP_LISTEN,
    MISUSE_STEP_THREAD,
    MISUSE_STEP_TIMEOUT,    /* a step of the scenario did not come */
    MISUSE_STEP_STDERR,
    MISUSE_STEP_FORK,
    MISUSE_STEP_SIGNAL,
    MISUSE_RUN_RETURNED,    /* the loop's run returned, which it was not to */
};

static bool misuse_have_io_uring;
#define MISUSE_NO_IO_URING "io_uring not available"

#define MISUSE_REQUIRE()                                                     \
    do {                                                                     \
        if (!misuse_have_io_uring) TEST_SKIP(MISUSE_NO_IO_URING);            \
    } while (0)

static inline void misuse_init(void) {
    lc_result_ptr ring = lc_async_ring_create(4);
    misuse_have_io_uring = lc_ptr_is_ok(ring);
    if (misuse_have_io_uring) lc_async_ring_destroy(ring.value);
}

static inline void misuse_say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* ===== The scenario's loop, its clients and its runner ===== */

static lio_loop *misuse_loop;
static uint16_t misuse_port;
static _Atomic(int32_t) misuse_step;

/* Waits for misuse_step to reach step, MISUSE_STEP_MS at most. */
static inline bool misuse_wait_step(int32_t step) {
    for (int32_t i = 0; i < MISUSE_STEP_MS && atomic_load(&misuse_step) < step; i++)
        lc_time_sleep_milliseconds(1);
    return atomic_load(&misuse_step) >= step;
}

/* Makes misuse_loop, listening on port 0 with handler, and misuse_port.
 * 0, or the step that failed. */
static inline int32_t misuse_listen(lio_handler handler) {
    misuse_loop = lio_loop_create();
    if (!misuse_loop) return MISUSE_STEP_CREATE;
    lc_sysret listener = lc_kernel_open_file("/dev/null", O_RDONLY, 0);   /* the next fd */
    if (listener < 0) return MISUSE_STEP_LISTEN;
    lc_kernel_close_file((int32_t)listener);
    if (lc_is_err(lio_tcp_serve(misuse_loop, 0, handler))) return MISUSE_STEP_LISTEN;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname((int32_t)listener, &bound, &bound_length) != 0) return MISUSE_STEP_LISTEN;
    misuse_port = lc_network_to_host_16(bound.port);
    return 0;
}

static int32_t misuse_client_count;
static int32_t misuse_client_fds[MISUSE_MAX_CLIENTS];
static lc_thread misuse_client;

static inline int32_t misuse_clients(void *arg) {
    (void)arg;
    for (int32_t i = 0; i < misuse_client_count; i++) {
        if (i > 0 && !misuse_wait_step(i)) return 0;
        lc_result c = lc_socket_connect_to(127, 0, 0, 1, misuse_port);
        misuse_client_fds[i] = lc_is_ok(c) ? (int32_t)c.value : -1;
    }
    return 0;
}

/* Starts a thread that connects count clients, as said above. */
static inline int32_t misuse_start_clients(int32_t count) {
    misuse_client_count = count;
    for (int32_t i = 0; i < MISUSE_MAX_CLIENTS; i++) misuse_client_fds[i] = -1;
    return lc_is_ok(lc_thread_create(&misuse_client, misuse_clients, NULL)) ? 0 : MISUSE_STEP_THREAD;
}

static lc_thread misuse_runner;
static int32_t misuse_runner_tid;

static inline int32_t misuse_run(void *arg) {
    (void)arg;
    lio_loop_run(misuse_loop);
    return 0;
}

/* Runs misuse_loop on a thread of its own, misuse_runner_tid. */
static inline int32_t misuse_run_on_a_thread(void) {
    lc_result started = lc_thread_create(&misuse_runner, misuse_run, NULL);
    if (lc_is_err(started)) return MISUSE_STEP_THREAD;
    misuse_runner_tid = (int32_t)started.value;
    return 0;
}

/* ===== The child, and what it wrote ===== */

/* Waits for the child pid wait_ms at most, then kills it with SIGKILL and
 * reaps it. Its wait status, or -1; *killed says whether it was killed. */
static inline int32_t misuse_wait(int32_t pid, int64_t wait_ms, bool *killed) {
    int64_t start = lc_time_now_monotonic();
    int32_t status = -1;
    *killed = false;
    for (;;) {
        lc_sysret got = lc_kernel_wait_for_child(pid, &status, WNOHANG);
        if (got == pid) return status;
        if (got < 0 && got != -LC_ERR_INTR) return -1;
        if (lc_time_now_monotonic() - start >= wait_ms * 1000000) break;
        lc_time_sleep_milliseconds(1);
    }
    *killed = true;
    (void)lc_kernel_send_signal(pid, SIGKILL);
    (void)lc_kernel_wait_for_child(pid, &status, 0);
    return status;
}

static char misuse_said[1024];

static inline void misuse_say_end(int32_t status, bool killed) {
    if (killed) {
        misuse_say("was still running after 2 s, and was killed: the misuse went on");
    } else if (status == -1) {
        misuse_say("could not be waited for");
    } else if ((status & 0x7f) != 0) {
        misuse_say("was killed by signal ");
        lc_print_signed(TEST_FD, status & 0x7f);
        if ((status & 0x7f) == LC_SIGABRT) misuse_say(", SIGABRT");
        if ((status & 0x7f) == LC_SIGSEGV) misuse_say(", SIGSEGV");
    } else {
        misuse_say("exited with status ");
        lc_print_signed(TEST_FD, (status >> 8) & 0xff);
        if (((status >> 8) & 0xff) == MISUSE_WENT_ON) misuse_say(": the misuse returned");
    }
}

/* Runs scenario in a child, and checks that it ends by lc_panic, which
 * names call. */
static inline void misuse_expect_panic(int32_t (*scenario)(void), const char *call) {
    int32_t pipe[2];
    TEST_REQUIRE(lc_kernel_create_pipe(pipe, O_CLOEXEC | O_NONBLOCK) == 0);
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        lc_kernel_close_file(pipe[0]);
        if (lc_kernel_duplicate_fd(pipe[1], 2, 0) < 0) lc_kernel_exit(MISUSE_STEP_STDERR);
        uint64_t none[2] = { 0, 0 };   /* struct rlimit */
        (void)lc_syscall4(SYS_prlimit64, 0, MISUSE_RLIMIT_CORE, (int64_t)none, 0);
        (void)lc_kernel_prctl(MISUSE_DUMPABLE, 0, 0, 0, 0);
        lc_kernel_exit(scenario());
    }
    lc_kernel_close_file(pipe[1]);
    if (pid < 0) lc_kernel_close_file(pipe[0]);
    TEST_REQUIRE(pid > 0);
    bool killed;
    int32_t status = misuse_wait((int32_t)pid, MISUSE_WAIT_MS, &killed);
    lc_sysret got = lc_kernel_read_bytes(pipe[0], misuse_said, sizeof misuse_said - 1);
    lc_kernel_close_file(pipe[0]);
    size_t said = got > 0 ? (size_t)got : 0;
    misuse_said[said] = 0;

    char needle[64];
    size_t call_length = lc_string_length(call);
    TEST_REQUIRE(call_length + 2 < sizeof needle);
    lc_bytes_copy(needle, call, call_length);
    lc_bytes_copy(needle + call_length, ": ", 2);
    bool named = lc_string_contains(misuse_said, said, needle, call_length + 2);

    misuse_say("  ");
    misuse_say(call);
    misuse_say(": the child ");
    misuse_say_end(status, killed);
    if (said > 0) {
        misuse_say(", and wrote:\n    ");
        lc_print_string(TEST_FD, misuse_said, said);
        if (misuse_said[said - 1] != '\n') lc_print_newline(TEST_FD);
    } else {
        misuse_say(", and wrote nothing\n");
    }
    TEST_ASSERT(!killed);                         /* the misuse went on, for 2 s */
    TEST_ASSERT_EQ(status & 0x7f, LC_SIGABRT);    /* lc_panic's */
    TEST_ASSERT(named);                           /* "CALL: " */
}

#endif /* LIGHTIO_TESTS_REGRESS_LIO_MISUSE_H */
