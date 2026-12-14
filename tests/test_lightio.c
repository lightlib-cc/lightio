/*
 * test_lightio.c — tests for the lightio async event loop.
 *
 * lightio needs io_uring (Linux 6.1 or newer); if it is unavailable every test
 * that runs a loop skips, as in test_async. These exercise the accept -> coroutine ->
 * lio_read/lio_write -> completion -> slot-cleanup path end to end (previously
 * untested), which is exactly the path the H4 submission-handling and
 * slot-rollback fixes touch.
 */

#include "test.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/format.h>
#include <lightc/heap.h>
#include <lightc/socket.h>
#include <lightc/signal.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>
#include "uring_fault.h"          /* in_child and the seccomp filter's parts */
#include "regress/lio-misuse.h"   /* misuse_expect_panic, for completions that match nothing */
#include "../src/ring.h"          /* the ring's seam, lio_loop_create_on, and the loop's counts */

/* Set by main's probe; without io_uring each test skips. */
static bool io_uring_available;
#define NO_IO_URING "io_uring not available (Linux 6.1 or newer required)"

/* ===== Echo handler + server thread ===== */

static void echo_handler(lio_stream *stream) {
    char buf[4096];
    for (;;) {
        int32_t n = lio_read(stream, buf, sizeof(buf));
        if (n <= 0) break;
        int32_t w = lio_write(stream, buf, (uint32_t)n);
        if (w <= 0) break;
    }
}

static int32_t server_thread(void *arg) {
    lio_loop_run((lio_loop *)arg);
    return 0;
}

/* Stop a running loop and join its thread. The loop may be parked in
 * io_uring_enter: the stop's write to the loop's eventfd wakes it, so no
 * connection is needed (tests/regress/lio-1 checks that). */
static void stop_and_join(lio_loop *loop, lc_thread *t) {
    lio_loop_stop(loop);
    lc_thread_join(t);
}

/* One request/response over a fresh connection. Returns true on a correct echo. */
static bool echo_once(uint16_t port, const char *msg, size_t len) {
    lc_result r = lc_socket_connect_to(127, 0, 0, 1, port);
    if (lc_is_err(r)) return false;
    int32_t fd = (int32_t)r.value;

    if (lc_is_err(lc_socket_send(fd, msg, len))) { lc_socket_close(fd); return false; }

    char buf[4096];
    lc_result rr = lc_socket_receive(fd, buf, sizeof(buf));
    lc_socket_close(fd);

    return !lc_is_err(rr) && rr.value == (int64_t)len &&
           lc_string_equal(buf, (size_t)rr.value, msg, len);
}

/* ===== Test: single echo round-trip ===== */

static void test_lightio_echo_roundtrip(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    const uint16_t port = 19910;

    lio_loop *loop = lio_loop_create();
    TEST_ASSERT_NOT_NULL(loop);
    TEST_ASSERT_OK(lio_tcp_serve(loop, port, echo_handler));

    lc_thread t;
    TEST_ASSERT_OK(lc_thread_create(&t, server_thread, loop));
    lc_time_sleep_milliseconds(50);  /* let the server start accepting */

    const char msg[] = "hello lightio";
    TEST_ASSERT(echo_once(port, msg, sizeof(msg) - 1));

    stop_and_join(loop, &t);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);   /* stopped, not failed */
    lio_loop_destroy(loop);
}

/* ===== Test: many sequential connections recycle slots cleanly =====
 *
 * Each connection runs a handler coroutine to completion, which must free its
 * slot (state -> FREE, active_count decremented, stack unmapped). If slots
 * leaked instead of recycling, the server would run out after LIO_MAX_SLOTS and
 * stop echoing; 200 sequential round-trips on a single loop exercise that
 * recycling well past any small-slot boundary.
 */
static void test_lightio_sequential_reuse(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    const uint16_t port = 19911;

    lio_loop *loop = lio_loop_create();
    TEST_ASSERT_NOT_NULL(loop);
    TEST_ASSERT_OK(lio_tcp_serve(loop, port, echo_handler));

    lc_thread t;
    TEST_ASSERT_OK(lc_thread_create(&t, server_thread, loop));
    lc_time_sleep_milliseconds(50);

    char msg[32];
    for (int i = 0; i < 200; i++) {
        /* Vary the payload so a stale buffer can't masquerade as a pass. */
        int32_t len = 0;
        msg[len++] = 'r'; msg[len++] = 'q';
        msg[len++] = (char)('0' + (i / 100) % 10);
        msg[len++] = (char)('0' + (i / 10) % 10);
        msg[len++] = (char)('0' + i % 10);
        TEST_ASSERT(echo_once(port, msg, (size_t)len));
    }

    stop_and_join(loop, &t);
    lio_loop_destroy(loop);
}

/* ===== Test: multiple concurrent clients ===== */

typedef struct { uint16_t port; _Atomic(int32_t) *passed; } client_args;

static int32_t client_thread(void *arg) {
    client_args *a = (client_args *)arg;
    lc_time_sleep_milliseconds(10);  /* stagger connects */
    const char msg[] = "concurrent";
    if (echo_once(a->port, msg, sizeof(msg) - 1)) {
        atomic_fetch_add(a->passed, 1);
    }
    return 0;
}

static void test_lightio_concurrent_clients(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    const uint16_t port = 19912;

    lio_loop *loop = lio_loop_create();
    TEST_ASSERT_NOT_NULL(loop);
    TEST_ASSERT_OK(lio_tcp_serve(loop, port, echo_handler));

    lc_thread server;
    TEST_ASSERT_OK(lc_thread_create(&server, server_thread, loop));
    lc_time_sleep_milliseconds(50);

    #define LIO_TEST_CLIENTS 8
    _Atomic(int32_t) passed = 0;
    client_args ca = { port, &passed };
    lc_thread clients[LIO_TEST_CLIENTS];
    for (int i = 0; i < LIO_TEST_CLIENTS; i++) {
        TEST_ASSERT_OK(lc_thread_create(&clients[i], client_thread, &ca));
    }
    for (int i = 0; i < LIO_TEST_CLIENTS; i++) {
        lc_thread_join(&clients[i]);
    }

    TEST_ASSERT_EQ(atomic_load(&passed), LIO_TEST_CLIENTS);

    stop_and_join(loop, &server);
    lio_loop_destroy(loop);
}

/* ===== Test: a handler's stack is aligned as after a call =====
 *
 * lio_test_entry_sp reads the stack pointer as its first instruction, so as
 * the handler's call left it, as test_coroutine's probe does: the ABI has
 * rsp & 15 == 8 there on x86_64, after the pushed return address, and
 * sp & 15 == 0 on aarch64. A coroutine entered misaligned by 8 runs its
 * whole call tree so, and an aligned SSE spill (movaps) faults. */

#if defined(__x86_64__)
__asm__(".text\n"
        ".globl lio_test_entry_sp\n"
        ".type lio_test_entry_sp, @function\n"
        "lio_test_entry_sp:\n"
        "    mov %rsp, %rax\n"
        "    ret\n"
        ".size lio_test_entry_sp, . - lio_test_entry_sp\n");
#define ENTRY_SP_MOD 8u
#elif defined(__aarch64__)
__asm__(".text\n"
        ".globl lio_test_entry_sp\n"
        ".type lio_test_entry_sp, %function\n"
        "lio_test_entry_sp:\n"
        "    mov x0, sp\n"
        "    ret\n"
        ".size lio_test_entry_sp, . - lio_test_entry_sp\n");
#define ENTRY_SP_MOD 0u
#endif
extern uintptr_t lio_test_entry_sp(void);

static _Atomic(int32_t) probe_ran;
static uintptr_t probe_sp;

static void align_handler(lio_stream *stream) {
    (void)stream;
    probe_sp = lio_test_entry_sp();
    atomic_store(&probe_ran, 1);
}

/* Connects to `port`, and waits up to 5 s for *done. */
static void connect_and_wait(uint16_t port, _Atomic(int32_t) *done) {
    lc_result r = lc_socket_connect_to(127, 0, 0, 1, port);
    for (int i = 0; i < 500 && !atomic_load(done); i++) lc_time_sleep_milliseconds(10);
    if (!lc_is_err(r)) lc_socket_close((int32_t)r.value);
}

static void test_lightio_handler_stack_alignment(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    const uint16_t port = 19913;
    lio_loop *loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    TEST_ASSERT_OK(lio_tcp_serve(loop, port, align_handler));
    lc_thread server;
    TEST_ASSERT_OK(lc_thread_create(&server, server_thread, loop));
    lc_time_sleep_milliseconds(50);

    connect_and_wait(port, &probe_ran);
    stop_and_join(loop, &server);
    lio_loop_destroy(loop);

    TEST_ASSERT_EQ(atomic_load(&probe_ran), 1);
    TEST_ASSERT_EQ((unsigned)(probe_sp & 15), ENTRY_SP_MOD);
}

/* ===== Test: a handler's stack overflow faults =====
 *
 * Each handler's stack has a guard page below it, so a handler that
 * recurses past its 64 KiB dies of SIGSEGV where the overflow starts,
 * instead of running on into the mapping below. A child runs the loop,
 * under a watchdog of 5 s, and must die of SIGSEGV. */

[[gnu::noinline]] static int32_t recurse(int32_t depth) {
    volatile char frame[512];
    frame[0] = (char)depth;
    if (depth == 0) return frame[0];
    int32_t below = recurse(depth - 1);
    __asm__ volatile("" : : "r"(frame) : "memory");   /* keeps each frame */
    return below + frame[0];
}

static volatile int32_t recursed;

static void overflow_handler(lio_stream *stream) {
    (void)stream;
    recursed = recurse(4096);   /* 2 MiB of frames, on a 64 KiB stack */
}

static int32_t connect_once(void *arg) {
    uint16_t port = (uint16_t)(uintptr_t)arg;
    lc_time_sleep_milliseconds(50);
    lc_result r = lc_socket_connect_to(127, 0, 0, 1, port);
    if (!lc_is_err(r)) lc_time_sleep_milliseconds(5000);
    return 0;
}

static void test_lightio_handler_stack_overflow_faults(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    const uint16_t port = 19914;
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        int64_t watchdog[4] = { 0, 0, 5, 0 };   /* struct itimerval: 5 s, once */
        (void)lc_syscall3(SYS_setitimer, 0 /* ITIMER_REAL */, (int64_t)watchdog, 0);
        lio_loop *loop = lio_loop_create();
        if (!loop || lc_is_err(lio_tcp_serve(loop, port, overflow_handler))) lc_kernel_exit(2);
        lc_thread client;
        if (lc_is_err(lc_thread_create(&client, connect_once, (void *)(uintptr_t)port))) lc_kernel_exit(3);
        lio_loop_run(loop);
        lc_kernel_exit(4);   /* the overflow did not fault */
    }
    TEST_REQUIRE(pid > 0);
    int32_t status = 0;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, LC_SIGSEGV);
}

/* ===== lio_loop_create_ex =====
 *
 * It gives the errno that lio_loop_create drops. A child sets RLIMIT_NOFILE
 * to its lowest free fd, so a ring can get no fd: io_uring_setup fails
 * with EMFILE, and lio_loop_create_ex must give the same, where
 * lio_loop_create gives NULL.
 */

#define RLIMIT_NOFILE 7

static int32_t create_ex_at_the_fd_limit(void) {
    lc_sysret probe = lc_kernel_open_file("/dev/null", O_RDONLY, 0);
    if (probe < 0) return 10;
    lc_kernel_close_file((int32_t)probe);
    uint64_t limit[2] = { (uint64_t)probe, (uint64_t)probe };   /* struct rlimit */
    if (lc_syscall4(SYS_prlimit64, 0, RLIMIT_NOFILE, (int64_t)limit, 0) < 0) return 11;
    lc_result_ptr ring = lc_async_ring_create(4);
    if (ring.error != LC_ERR_MFILE) return 12;
    lc_result_ptr loop = lio_loop_create_ex();
    if (loop.error != LC_ERR_MFILE || loop.value != NULL) return 13;
    if (lio_loop_create() != NULL) return 14;
    return 0;
}

static void test_lightio_loop_create_ex(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    lc_result_ptr created = lio_loop_create_ex();
    TEST_REQUIRE_PTR_OK(created);
    TEST_REQUIRE_NOT_NULL(created.value);
    TEST_ASSERT_EQ(lio_loop_error(created.value), 0);
    lio_loop_destroy(created.value);

    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) lc_kernel_exit(create_ex_at_the_fd_limit());
    TEST_REQUIRE(pid > 0);
    int32_t status = -1;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, 0);
    TEST_ASSERT_EQ((status >> 8) & 0xff, 0);   /* 12 to 14 name the check that failed */
}

/* ===== lio_loop_run_threaded counts its workers =====
 *
 * Once stopped, it returns the number of workers that started: as many as
 * asked for, and 4 for 0. It echoes through them first. It returns at once
 * only when none started, which tests/regress/lio-4 and
 * v-lio-noserver-spin check. One stop ends it, and the test waits 5 s at
 * most for it to return, so that the join cannot wait for ever.
 */

typedef struct {
    lio_loop        *loop;
    uint32_t         workers;    /* what it is asked for */
    lc_result        result;
    _Atomic(int32_t) returned;
} threaded_run;

static int32_t threaded_server_thread(void *arg) {
    threaded_run *run = (threaded_run *)arg;
    run->result = lio_loop_run_threaded(run->loop, run->workers);
    atomic_store(&run->returned, 1);
    return 0;
}

static void check_threaded_count(uint16_t port, uint32_t workers, int64_t started) {
    lio_loop *loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    lc_result served = lio_tcp_serve(loop, port, echo_handler);
    TEST_ASSERT_OK(served);
    if (lc_is_err(served)) { lio_loop_destroy(loop); return; }

    /* Static, as a server that never returns goes on to write it. */
    static threaded_run run;
    run.loop = loop;
    run.workers = workers;
    run.result = lc_ok(0);
    atomic_store(&run.returned, 0);
    lc_thread server;
    lc_result made = lc_thread_create(&server, threaded_server_thread, &run);
    TEST_ASSERT_OK(made);
    if (lc_is_err(made)) { lio_loop_destroy(loop); return; }
    lc_time_sleep_milliseconds(50);

    /* Nothing would serve the echo had it returned already. */
    bool running = !atomic_load(&run.returned);
    TEST_ASSERT(running);
    if (running) {
        const char msg[] = "threaded";
        TEST_ASSERT(echo_once(port, msg, sizeof(msg) - 1));
    }

    lio_loop_stop(loop);
    for (int i = 0; i < 500 && !atomic_load(&run.returned); i++) lc_time_sleep_milliseconds(10);
    TEST_REQUIRE(atomic_load(&run.returned));   /* else the join would wait for ever */
    lc_thread_join(&server);

    TEST_ASSERT_OK(run.result);
    TEST_ASSERT_EQ(run.result.value, started);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

static void test_lightio_threaded_counts_its_workers(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    check_threaded_count(19920, 3, 3);
    check_threaded_count(19921, 0, 4);
}

/* ===== A loop's fds =====
 *
 * A loop holds two fds, its ring's and the eventfd by which lio_loop_stop
 * wakes it, and both are close-on-exec. lio_loop_run_threaded closes its
 * workers' fds as it returns, and lio_loop_destroy closes the loop's: the
 * fds open after each are those open before the loop, and its listener.
 */

#define FD_SCAN    1024
#define F_GETFD_OP 1
#define CLOEXEC    1

/* Whether fd is open; when it is, what it is in kind, as readlink of
 * /proc/self/fd gives it, such as "anon_inode:[eventfd]". */
static bool fd_open(int32_t fd, char *kind, size_t size) {
    if (lc_syscall3(SYS_fcntl, fd, F_GETFD_OP, 0) < 0) return false;
    char path[32];
    lc_format f = lc_format_start(path, sizeof path);
    lc_format_add_text(&f, "/proc/self/fd/");
    lc_format_add_signed(&f, fd);
    lc_format_finish(&f);
    lc_sysret len = lc_kernel_readlinkat(AT_FDCWD, path, kind, size - 1);
    kind[len > 0 ? len : 0] = 0;
    return true;
}

static void open_fds(bool open[FD_SCAN]) {
    char kind[64];
    for (int32_t fd = 0; fd < FD_SCAN; fd++) open[fd] = fd_open(fd, kind, sizeof kind);
}

/* The fds open now and not in before: how many, and of them how many are
 * close-on-exec, rings and eventfds. */
typedef struct { int32_t count, close_on_exec, rings, eventfds; } new_fds;

static new_fds fds_since(const bool before[FD_SCAN]) {
    new_fds found = { 0, 0, 0, 0 };
    char kind[64];
    for (int32_t fd = 0; fd < FD_SCAN; fd++) {
        if (before[fd] || !fd_open(fd, kind, sizeof kind)) continue;
        found.count++;
        if (lc_syscall3(SYS_fcntl, fd, F_GETFD_OP, 0) & CLOEXEC) found.close_on_exec++;
        size_t n = lc_string_length(kind);
        if (lc_string_equal(kind, n, "anon_inode:[io_uring]", 21)) found.rings++;
        if (lc_string_equal(kind, n, "anon_inode:[eventfd]", 20)) found.eventfds++;
    }
    return found;
}

static void test_lightio_loop_fds(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    static bool before[FD_SCAN], serving[FD_SCAN];
    open_fds(before);

    lio_loop *loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    new_fds made = fds_since(before);
    TEST_ASSERT_EQ(made.count, 2);
    TEST_ASSERT_EQ(made.rings, 1);
    TEST_ASSERT_EQ(made.eventfds, 1);
    TEST_ASSERT_EQ(made.close_on_exec, 2);

    /* A threaded run, which a stop made before it ends once its workers
     * have started: their rings and eventfds are closed when it returns. */
    lc_result served = lio_tcp_serve(loop, 0, echo_handler);
    TEST_ASSERT_OK(served);
    if (lc_is_ok(served)) {
        open_fds(serving);
        lio_loop_stop(loop);
        lc_result run = lio_loop_run_threaded(loop, 3);
        TEST_ASSERT_OK(run);
        TEST_ASSERT_EQ(run.value, (int64_t)3);
        TEST_ASSERT_EQ(fds_since(serving).count, 0);
    }

    lio_loop_destroy(loop);
    TEST_ASSERT_EQ(fds_since(before).count, 0);
}

/* ===== A loop whose eventfd the program closed =====
 *
 * Closed before the run, the loop's read of its eventfd fails, with EBADF,
 * and the loop stops, with that errno in lio_loop_error, instead of arming
 * the read again at once for ever, at full CPU. Closed while the run waits,
 * with the read in flight, a stop's write fails, but a stop from a handler
 * on the loop's thread still ends the wait by its signal, and the run
 * returns, with 0, without waiting for the read on its way out. Each runs
 * in a child under a watchdog of 5 s, which exits 0 when the run returned
 * as it should.
 */

static lio_loop *closed_loop;

static void stop_closed_loop(int signo) {
    (void)signo;
    lio_loop_stop(closed_loop);
}

static int32_t run_closed_loop(void *arg) {
    (void)arg;
    lio_loop_run(closed_loop);
    return 0;
}

/* A loop listening on port 0, and in *eventfd the fd of its eventfd. */
static lio_loop *loop_and_its_eventfd(int32_t *eventfd) {
    static bool before[FD_SCAN];
    open_fds(before);
    lio_loop *loop = lio_loop_create();
    if (!loop) return NULL;
    char kind[64];
    *eventfd = -1;
    for (int32_t fd = 0; fd < FD_SCAN; fd++) {
        if (before[fd] || !fd_open(fd, kind, sizeof kind)) continue;
        if (lc_string_equal(kind, lc_string_length(kind), "anon_inode:[eventfd]", 20)) *eventfd = fd;
    }
    if (*eventfd < 0 || lc_is_err(lio_tcp_serve(loop, 0, echo_handler))) return NULL;
    return loop;
}

static int32_t eventfd_closed_before_the_run(void) {
    int32_t eventfd;
    lio_loop *loop = loop_and_its_eventfd(&eventfd);
    if (!loop) return 10;
    lc_kernel_close_file(eventfd);
    lio_loop_run(loop);   /* returns, or the watchdog ends the child */
    return lio_loop_error(loop) == LC_ERR_BADF ? 0 : 11;
}

static int32_t eventfd_closed_while_the_run_waits(void) {
    int32_t eventfd;
    closed_loop = loop_and_its_eventfd(&eventfd);
    if (!closed_loop) return 10;
    if (lc_is_err(lc_signal_handle(LC_SIGUSR1, stop_closed_loop))) return 11;
    lc_thread runner;
    lc_result started = lc_thread_create(&runner, run_closed_loop, NULL);
    if (lc_is_err(started)) return 12;
    lc_time_sleep_milliseconds(50);   /* the run waits, its read in flight */
    lc_kernel_close_file(eventfd);
    (void)lc_kernel_send_thread_signal(lc_kernel_get_process_id(), (int32_t)started.value, LC_SIGUSR1);
    lc_thread_join(&runner);   /* returns, or the watchdog ends the child */
    return lio_loop_error(closed_loop) == 0 ? 0 : 13;
}

static void expect_returns_in_child(int32_t (*body)(void)) {
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        int64_t watchdog[4] = { 0, 0, 5, 0 };   /* struct itimerval: 5 s, once */
        (void)lc_syscall3(SYS_setitimer, 0 /* ITIMER_REAL */, (int64_t)watchdog, 0);
        lc_kernel_exit(body());
    }
    TEST_REQUIRE(pid > 0);
    int32_t status = -1;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, 0);          /* 14, SIGALRM: the run did not return */
    TEST_ASSERT_EQ((status >> 8) & 0xff, 0);   /* the run returned with the wrong errno */
}

static void test_lightio_closed_eventfd_stops_the_loop(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(eventfd_closed_before_the_run);
    expect_returns_in_child(eventfd_closed_while_the_run_waits);
}

/* ===== A listener's error is kept until a new listener =====
 *
 * An accept that fails with an error of the listener's, here EBADF, as
 * the program closed it, stops the loop's accepting: a run with no
 * connection returns at once, with that errno for lio_loop_error, and so
 * does the next run of the loop, which does not try the listener again.
 * lio_tcp_serve gives the loop a new listener, and a run then serves it,
 * and returns with 0 once stopped. tests/regress/lio-2 checks the other
 * errors. It runs in a child under a watchdog of 5 s, which exits with 0
 * when each step did as it should, or with the step that did not.
 */

static lio_loop *relisten_loop;

static int32_t run_relisten_loop(void *arg) {
    (void)arg;
    lio_loop_run(relisten_loop);
    return 0;
}

/* The lowest free fd: the next socket's. */
static int32_t next_fd(void) {
    lc_sysret probe = lc_kernel_open_file("/dev/null", O_RDONLY, 0);
    if (probe >= 0) lc_kernel_close_file((int32_t)probe);
    return (int32_t)probe;
}

static int32_t listener_error_kept_until_relisten(void) {
    relisten_loop = lio_loop_create();
    if (!relisten_loop) return 10;
    int32_t listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(relisten_loop, 0, echo_handler))) return 11;
    lc_kernel_close_file(listener);
    for (int32_t run = 0; run < 2; run++) {
        lio_loop_run(relisten_loop);   /* returns at once, or the watchdog ends the child */
        if (lio_loop_error(relisten_loop) != LC_ERR_BADF) return 12 + run;
    }
    listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(relisten_loop, 0, echo_handler))) return 14;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 15;
    lc_thread server;
    if (lc_is_err(lc_thread_create(&server, run_relisten_loop, NULL))) return 16;
    const char msg[] = "again";
    bool echoed = echo_once(lc_network_to_host_16(bound.port), msg, sizeof msg - 1);
    stop_and_join(relisten_loop, &server);
    if (!echoed) return 17;
    return lio_loop_error(relisten_loop) == 0 ? 0 : 18;
}

static void test_lightio_listener_error_kept_until_relisten(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(listener_error_kept_until_relisten);
}

/* ===== A run after a stop accepts again =====
 *
 * A connection that comes as the loop stops completes its accept while the
 * stop is pending. The loop armed no accept after one then, and no run
 * armed one, so a loop run again after such a stop served the connections
 * it had and accepted no more. Each run now arms the accept in its first
 * pass. Here the first client's handler stops the loop, then keeps the
 * loop's thread busy until a second client has connected and 20 ms more,
 * so the second's accept completes with the stop pending. The next run
 * must serve the second, then accept and serve a third. It runs in a child
 * under a watchdog of 5 s, which exits with 0 when each step did as it
 * should, or with the step that did not.
 */

#define AGAIN_WAIT_MS 2000

static lio_loop *again_loop;
static _Atomic(int32_t) again_stopping;    /* the first handler stopped the loop */
static _Atomic(int32_t) again_connected;   /* the second client connected */

static void stop_or_echo(lio_stream *stream) {
    char buf[16];
    int32_t n = lio_read(stream, buf, sizeof buf);
    if (n <= 0) return;
    if (!lc_string_equal(buf, (size_t)n, "stop", 4)) {
        (void)lio_write(stream, buf, (uint32_t)n);
        return;
    }
    lio_loop_stop(again_loop);
    atomic_store(&again_stopping, 1);
    /* Busy on the loop's thread, which so waits for no completion */
    while (!atomic_load(&again_connected)) { }
    int64_t until = lc_time_now_monotonic() + 20 * 1000000;
    while (lc_time_now_monotonic() < until) { }
}

static int32_t run_again_loop(void *arg) {
    (void)arg;
    lio_loop_run(again_loop);
    return 0;
}

/* A client of port whose receives wait AGAIN_WAIT_MS at most, or -1. */
static int32_t again_client(uint16_t port) {
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
    if (lc_is_err(c)) return -1;
    struct { int64_t seconds, microseconds; } wait = { AGAIN_WAIT_MS / 1000, 0 };
    (void)lc_socket_set_option((int32_t)c.value, LC_SOL_SOCKET, 20 /* SO_RCVTIMEO */,
                               &wait, sizeof wait);
    return (int32_t)c.value;
}

/* Whether fd gets the echo of msg back, AGAIN_WAIT_MS at most. The receive
 * starts again after an EINTR: a thread that used a ring is interrupted
 * when the kernel tears that ring down, as the loop's teardown does. */
static bool again_echoed(int32_t fd, const char *msg) {
    char buf[16];
    lc_result got;
    do
        got = lc_socket_receive(fd, buf, sizeof buf);
    while (got.error == LC_ERR_INTR);
    return lc_is_ok(got) && lc_string_equal(buf, (size_t)got.value, msg, lc_string_length(msg));
}

static int32_t accepts_again_after_a_stop(void) {
    again_loop = lio_loop_create();
    if (!again_loop) return 10;
    int32_t listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(again_loop, 0, stop_or_echo))) return 11;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 12;
    uint16_t port = lc_network_to_host_16(bound.port);
    lc_thread server;
    if (lc_is_err(lc_thread_create(&server, run_again_loop, NULL))) return 13;

    int32_t first = again_client(port);
    if (first < 0 || lc_is_err(lc_socket_send(first, "stop", 4))) return 14;
    while (!atomic_load(&again_stopping)) lc_time_sleep_milliseconds(1);
    int32_t second = again_client(port);
    if (second < 0 || lc_is_err(lc_socket_send(second, "two", 3))) return 15;
    atomic_store(&again_connected, 1);
    lc_thread_join(&server);   /* the first run returns, for the stop */
    if (lio_loop_error(again_loop) != 0) return 16;

    if (lc_is_err(lc_thread_create(&server, run_again_loop, NULL))) return 17;
    bool second_served = again_echoed(second, "two");
    int32_t third = again_client(port);
    bool third_served = third >= 0 && lc_is_ok(lc_socket_send(third, "three", 5)) &&
                        again_echoed(third, "three");
    stop_and_join(again_loop, &server);
    if (!second_served) return 18;
    if (!third_served) return 19;   /* no accept was armed */
    return 0;
}

static void test_lightio_accepts_again_after_a_stop(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(accepts_again_after_a_stop);
}

/* ===== A loop's port binds again at once =====
 *
 * Each run, as it returns, cancels the accept in flight on its listener,
 * the loop's own in lio_loop_run and each worker's in
 * lio_loop_run_threaded, and reaps it, before lio_loop_destroy closes the
 * listener: nothing holds the listener then, and a new one binds the port
 * at once. Before, an accept left in flight as its ring was destroyed held
 * the listener, listening, until the kernel's asynchronous teardown of the
 * ring had cancelled it, and the bind failed with EADDRINUSE meanwhile.
 * Each round's connection is closed by the server first, so that it waits
 * in TIME_WAIT on the port, which a bind gets past only with SO_REUSEADDR:
 * lio_tcp_serve sets it, which getsockopt checks. The loop's thread runs
 * it and destroys it, as a program does, and the test binds the port again
 * as soon as that thread has been joined, REBIND_ROUNDS times, single and
 * threaded. It runs in a child under a watchdog of 5 s, which exits with
 * 0, or with the step that failed.
 */

#define REBIND_ROUNDS    5
#define REBIND_WORKERS   2
#define SO_REUSEADDR_OPT 2   /* asm-generic, as on both arches */

static lio_loop *rebind_loop;
static bool rebind_threaded;
static _Atomic(int32_t) rebind_stopped;   /* lio_loop_stop has returned */

/* Echoes once, and returns: the loop closes the connection first. */
static void reply_and_close(lio_stream *stream) {
    char buf[16];
    int32_t n = lio_read(stream, buf, sizeof buf);
    if (n > 0) (void)lio_write(stream, buf, (uint32_t)n);
}

/* The run, then the destroy, once the stop that ended the run has
 * returned, as it reads the loop after its flag ends the run. */
static int32_t run_and_destroy(void *arg) {
    (void)arg;
    if (rebind_threaded) (void)lio_loop_run_threaded(rebind_loop, REBIND_WORKERS);
    else lio_loop_run(rebind_loop);
    while (!atomic_load(&rebind_stopped)) lc_time_sleep_milliseconds(1);
    lio_loop_destroy(rebind_loop);
    return 0;
}

/* A receive of the client's that a signal does not end: the kernel's
 * teardown of a ring interrupts each thread that used it, as one that made
 * it, as a signal would, and a receive with a timeout, SO_RCVTIMEO, then
 * fails with EINTR, where one without restarts. */
static lc_result rebind_receive(int32_t fd, void *buf, size_t size) {
    lc_result got;
    do got = lc_socket_receive(fd, buf, size);
    while (got.error == LC_ERR_INTR);
    return got;
}

/* A loop listening on `port`, and in *listener its listener's fd. */
static lio_loop *rebind_listen(uint16_t port, lio_handler handler, int32_t *listener) {
    lio_loop *loop = lio_loop_create();
    if (!loop) return NULL;
    *listener = next_fd();
    lc_result served = lio_tcp_serve(loop, port, handler);
    if (lc_is_err(served)) {
        lio_loop_destroy(loop);
        return NULL;
    }
    return loop;
}

static int32_t rebind_round(void) {
    int32_t listener;
    rebind_loop = rebind_listen(0, reply_and_close, &listener);
    if (!rebind_loop) return 10;
    int32_t reuse = 0;
    uint32_t reuse_size = sizeof reuse;
    lc_result got = lc_socket_get_option(listener, LC_SOL_SOCKET, SO_REUSEADDR_OPT, &reuse, &reuse_size);
    if (lc_is_err(got) || reuse != 1) return 11;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 12;
    uint16_t port = lc_network_to_host_16(bound.port);

    atomic_store(&rebind_stopped, 0);
    lc_thread server;
    if (lc_is_err(lc_thread_create(&server, run_and_destroy, NULL))) return 13;
    int32_t client = again_client(port);
    if (client < 0 || lc_is_err(lc_socket_send(client, "bye", 3))) return 14;
    char reply[8];
    lc_result echoed = rebind_receive(client, reply, sizeof reply);
    if (lc_is_err(echoed) || !lc_string_equal(reply, (size_t)echoed.value, "bye", 3)) return 15;
    lc_result end = rebind_receive(client, reply, sizeof reply);
    if (lc_is_err(end) || end.value != 0) return 16;   /* the loop closed first */
    lc_socket_close(client);
    lio_loop_stop(rebind_loop);
    atomic_store(&rebind_stopped, 1);
    lc_thread_join(&server);

    lio_loop *again = rebind_listen(port, reply_and_close, &listener);
    if (!again) return 17;   /* EADDRINUSE */
    lio_loop_destroy(again);
    return 0;
}

static int32_t port_binds_again(void) {
    for (int32_t round = 0; round < 2 * REBIND_ROUNDS; round++) {
        rebind_threaded = round >= REBIND_ROUNDS;
        int32_t failed = rebind_round();
        if (failed != 0) {
            lc_print_string(TEST_FD, "  failed in round ", 18);
            lc_print_signed(TEST_FD, round);
            lc_print_newline(TEST_FD);
            return failed + (rebind_threaded ? 20 : 0);
        }
    }
    return 0;
}

static void test_lightio_port_binds_again_after_the_loop(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(port_binds_again);
}

/* ===== One listener a loop =====
 *
 * A second lio_tcp_serve on a loop whose listener accepts fails with
 * LC_ERR_BUSY and makes no socket: its accept may be in flight on the
 * first, as a run leaves it. Once an error of the listener's has stopped
 * the accepting, a new listener replaces it: one that was shut down, as
 * EINVAL says, is the loop's still, and is closed then. One whose number
 * the program closed, as EBADF says, or made another file's, as ENOTSOCK
 * says, is dropped instead, so that neither lio_tcp_serve nor
 * lio_loop_destroy closes the program's file at that number, after
 * lio_loop_run, and after lio_loop_run_threaded, whose workers find it so.
 * It runs in a child under a watchdog of 5 s, which exits with 0, or with
 * the step that failed.
 */

static bool fd_is_open(int32_t fd) {
    return lc_syscall3(SYS_fcntl, fd, F_GETFD_OP, 0) >= 0;
}

static int32_t one_listener_a_loop(void) {
    int32_t first;
    lio_loop *loop = rebind_listen(0, echo_handler, &first);
    if (!loop) return 10;
    int32_t next = next_fd();
    lc_result second = lio_tcp_serve(loop, 0, echo_handler);
    if (second.error != LC_ERR_BUSY) return 11;
    if (next_fd() != next) return 12;   /* it made a socket */

    /* Shut down: EINVAL stops the accepting, and the listener is replaced */
    if (lc_is_err(lc_socket_shutdown(first, LC_SHUT_READ))) return 13;
    lio_loop_run(loop);
    if (lio_loop_error(loop) != LC_ERR_INVAL) return 14;
    int32_t replacement = next_fd();
    if (lc_is_err(lio_tcp_serve(loop, 0, echo_handler))) return 15;
    if (fd_is_open(first) || !fd_is_open(replacement)) return 16;
    lio_loop_destroy(loop);
    if (fd_is_open(replacement)) return 17;
    return 0;
}

static int32_t run_threaded_closed_loop(void *arg) {
    (void)arg;
    (void)lio_loop_run_threaded(closed_loop, REBIND_WORKERS);
    return 0;
}

/* The program's file at the number of the listener it closed, or made
 * /dev/null, before the run: open still after lio_loop_destroy. */
static int32_t lost_listener(bool closed, bool threaded) {
    int32_t listener;
    lio_loop *loop = rebind_listen(0, echo_handler, &listener);
    if (!loop) return 30;
    lc_sysret null = lc_kernel_open_file("/dev/null", O_RDONLY, 0);
    if (null < 0) return 31;
    if (closed) {
        lc_kernel_close_file(listener);
        lc_kernel_close_file((int32_t)null);
    } else {
        if (lc_kernel_duplicate_fd((int32_t)null, listener, 0) < 0) return 32;
        lc_kernel_close_file((int32_t)null);
    }
    if (threaded) {
        closed_loop = loop;
        lc_thread runner;
        if (lc_is_err(lc_thread_create(&runner, run_threaded_closed_loop, NULL))) return 33;
        lc_time_sleep_milliseconds(50);   /* the workers find it so, and end */
        lio_loop_stop(loop);
        lc_thread_join(&runner);
    } else {
        lio_loop_run(loop);
    }
    int32_t expected = closed ? LC_ERR_BADF : LC_ERR_NOTSOCK;
    if (lio_loop_error(loop) != expected) return 34;
    if (closed) {
        /* The program's next file takes the number */
        lc_sysret file = lc_kernel_open_file("/dev/null", O_RDONLY, 0);
        if (file != listener) return 35;
    }
    lio_loop_destroy(loop);
    if (!fd_is_open(listener)) return 36;   /* the loop closed the program's file */
    lc_kernel_close_file(listener);
    return 0;
}

static int32_t lost_listeners_stay_the_programs(void) {
    int32_t failed;
    if ((failed = lost_listener(true, false)) != 0) return failed;
    if ((failed = lost_listener(false, false)) != 0) return failed + 10;
    if ((failed = lost_listener(false, true)) != 0) return failed + 20;
    return 0;
}

static void test_lightio_one_listener_a_loop(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(one_listener_a_loop);
    expect_returns_in_child(lost_listeners_stay_the_programs);
}

/* ===== A handler's FP control state is its own =====
 *
 * Each handler runs in a coroutine, which starts with the FP control state
 * the loop's thread has when it accepts the connection, and keeps its own
 * across the switches that lio_read makes (MXCSR and the x87 control word
 * on x86_64, FPCR on aarch64). The loop's thread sets round up and runs
 * the loop. The first handler sets round toward zero and blocks in
 * lio_read; the second, accepted while the first waits, must start in
 * round up, the loop's, and sets round down and blocks too, as the loop
 * runs on one thread. The client then wakes the first, which must find
 * toward zero, then the second, which must find down, and the loop's
 * thread must have round up after the run. */

#if defined(__x86_64__)
static uint64_t fp_mode(void) {
    uint32_t mxcsr;
    uint16_t x87;
    __asm__ volatile("stmxcsr %0" : "=m"(mxcsr));
    __asm__ volatile("fnstcw %0" : "=m"(x87));
    return (uint64_t)(mxcsr & ~0x3fu) | (uint64_t)x87 << 32;   /* not the flags */
}
static void fp_set_mode(uint64_t word) {
    uint32_t mxcsr = (uint32_t)word;
    uint16_t x87 = (uint16_t)(word >> 32);
    __asm__ volatile("ldmxcsr %0" : : "m"(mxcsr));
    __asm__ volatile("fldcw %0" : : "m"(x87));
}
static int64_t fp_round(double x) {
    int64_t r;
    __asm__ volatile("cvtsd2si %1, %0" : "=r"(r) : "x"(x));
    return r;
}
#define FP_UP          0x00000b7f00005f80ull   /* MXCSR and the x87 control word */
#define FP_TOWARD_ZERO 0x00000f7f00007f80ull
#define FP_DOWN        0x0000077f00003f80ull
#elif defined(__aarch64__)
static uint64_t fp_mode(void) {
    uint64_t word;
    __asm__ volatile("mrs %0, fpcr" : "=r"(word));
    return word;
}
static void fp_set_mode(uint64_t word) {
    __asm__ volatile("msr fpcr, %0" : : "r"(word));
}
static int64_t fp_round(double x) {
    double r;
    __asm__ volatile("frinti %d0, %d1" : "=w"(r) : "w"(x));
    return (int64_t)r;
}
#define FP_UP          0x00400000ull           /* FPCR's RMode */
#define FP_TOWARD_ZERO 0x00c00000ull
#define FP_DOWN        0x00800000ull
#endif

static lio_loop *fp_loop;
static _Atomic(int32_t) fp_handlers;          /* handlers started */
static _Atomic(int32_t) fp_blocked[2];        /* handler i set its mode, and reads */
static _Atomic(int32_t) fp_done[2];           /* handler i resumed */
static uint64_t fp_started[2], fp_resumed[2], fp_loop_after;
static int64_t fp_rounded[2][2];              /* 2.7 and -2.7, rounded on resuming */
static volatile double fp_two_point_seven = 2.7;

static void fp_mode_handler(lio_stream *stream) {
    int32_t i = atomic_fetch_add(&fp_handlers, 1);
    if (i > 1) return;
    fp_started[i] = fp_mode();
    fp_set_mode(i == 0 ? FP_TOWARD_ZERO : FP_DOWN);
    atomic_store(&fp_blocked[i], 1);
    char byte;
    (void)lio_read(stream, &byte, 1);         /* the loop and the other handler run */
    fp_resumed[i] = fp_mode();
    fp_rounded[i][0] = fp_round(fp_two_point_seven);
    fp_rounded[i][1] = fp_round(-fp_two_point_seven);
    atomic_store(&fp_done[i], 1);
}

static int32_t run_fp_loop(void *arg) {
    (void)arg;
    fp_set_mode(FP_UP);
    lio_loop_run(fp_loop);
    fp_loop_after = fp_mode();
    return 0;
}

/* Waits up to 5 s for *flag; whether it was set. */
static bool fp_wait(_Atomic(int32_t) *flag) {
    for (int i = 0; i < 5000 && !atomic_load(flag); i++) lc_time_sleep_milliseconds(1);
    return atomic_load(flag) != 0;
}

/* Connects to port and sends nothing yet; the fd, or -1. */
static int32_t fp_connect(uint16_t port) {
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
    return lc_is_ok(c) ? (int32_t)c.value : -1;
}

static void test_lightio_handler_fp_mode_is_its_own(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    fp_loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(fp_loop);
    int32_t listener = next_fd();
    TEST_REQUIRE(listener >= 0);
    TEST_REQUIRE_OK(lio_tcp_serve(fp_loop, 0, fp_mode_handler));
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    TEST_REQUIRE(lc_kernel_getsockname(listener, &bound, &bound_length) == 0);
    uint16_t port = lc_network_to_host_16(bound.port);
    lc_thread server;
    TEST_REQUIRE_OK(lc_thread_create(&server, run_fp_loop, NULL));

    int32_t first = fp_connect(port);
    bool first_blocked = first >= 0 && fp_wait(&fp_blocked[0]);
    int32_t second = fp_connect(port);
    bool second_blocked = second >= 0 && fp_wait(&fp_blocked[1]);
    bool first_done = first_blocked && lc_is_ok(lc_socket_send(first, "1", 1)) &&
                      fp_wait(&fp_done[0]);
    bool second_done = second_blocked && lc_is_ok(lc_socket_send(second, "2", 1)) &&
                       fp_wait(&fp_done[1]);
    if (first >= 0) lc_socket_close(first);
    if (second >= 0) lc_socket_close(second);
    stop_and_join(fp_loop, &server);
    lio_loop_destroy(fp_loop);

    TEST_ASSERT(first_blocked);
    TEST_ASSERT(second_blocked);
    TEST_ASSERT(first_done);
    TEST_ASSERT(second_done);
    TEST_ASSERT_EQ(fp_started[0], (uint64_t)FP_UP);          /* the loop's */
    TEST_ASSERT_EQ(fp_started[1], (uint64_t)FP_UP);          /* the loop's, not the first's */
    TEST_ASSERT_EQ(fp_resumed[0], (uint64_t)FP_TOWARD_ZERO); /* its own, not the second's */
    TEST_ASSERT_EQ(fp_rounded[0][0], 2);
    TEST_ASSERT_EQ(fp_rounded[0][1], -2);
    TEST_ASSERT_EQ(fp_resumed[1], (uint64_t)FP_DOWN);        /* its own */
    TEST_ASSERT_EQ(fp_rounded[1][0], 2);
    TEST_ASSERT_EQ(fp_rounded[1][1], -3);
    TEST_ASSERT_EQ(fp_loop_after, (uint64_t)FP_UP);          /* the loop's thread's own */
}

/* ===== lightio's TLS key =====
 *
 * lightio keeps each thread's current loop under a TLS key of its own,
 * which the first create of the process makes. With every key taken
 * first, no loop can be made: lio_loop_create returns NULL, and
 * lio_loop_create_ex LC_ERR_AGAIN, every time, before either allocates or
 * opens anything. That needs no io_uring, so it runs under qemu-user too.
 * Each test runs in a child of its own, so taking every key here is safe.
 */

static void test_lightio_loop_create_with_every_key_taken(void) {
    static bool before[FD_SCAN];
    lc_tls_key key;
    int32_t taken = 0;
    while (lc_tls_key_create(&key)) taken++;
    TEST_ASSERT_EQ(taken, LC_TLS_MAX_KEYS);

    open_fds(before);
    lc_heap_stats heap_before, heap_after;
    lc_heap_get_stats(&heap_before);
    for (int round = 0; round < 2; round++) {   /* the second does not try again */
        TEST_ASSERT_NULL(lio_loop_create());
        lc_result_ptr created = lio_loop_create_ex();
        TEST_ASSERT_EQ(created.error, LC_ERR_AGAIN);
        TEST_ASSERT_NULL(created.value);
    }
    lc_heap_get_stats(&heap_after);
    TEST_ASSERT_EQ(fds_since(before).count, 0);
    TEST_ASSERT_EQ(heap_after.total_allocations, heap_before.total_allocations);
    TEST_ASSERT_EQ(heap_after.active_allocations, heap_before.active_allocations);
}

/* A loop made first takes one key, and the program gets every other: the
 * program's values stay its own, as a handler sees them and after the
 * run, which runs on this thread. */
static lc_tls_key program_keys[LC_TLS_MAX_KEYS];
static int32_t program_key_count;
static lio_loop *keys_loop;
static uint16_t keys_port;
static _Atomic(int32_t) keys_seen_by_handler;   /* 1 kept, -1 not */
static _Atomic(int32_t) keys_echoed;            /* 1 echoed, -1 not */

static bool program_keys_kept(void) {
    for (int32_t i = 0; i < program_key_count; i++)
        if (lc_tls_get(program_keys[i]) != &program_keys[i]) return false;
    return true;
}

static void key_checking_echo(lio_stream *stream) {
    atomic_store(&keys_seen_by_handler, program_keys_kept() ? 1 : -1);
    echo_handler(stream);
}

static int32_t keys_client(void *arg) {
    (void)arg;
    atomic_store(&keys_echoed, echo_once(keys_port, "keys", 4) ? 1 : -1);
    lio_loop_stop(keys_loop);
    return 0;
}

static void test_lightio_key_is_not_the_programs(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);

    keys_loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(keys_loop);
    lc_tls_key key;
    while (program_key_count < LC_TLS_MAX_KEYS && lc_tls_key_create(&key)) {
        program_keys[program_key_count] = key;
        lc_tls_set(key, &program_keys[program_key_count]);
        program_key_count++;
    }
    TEST_ASSERT_EQ(program_key_count, LC_TLS_MAX_KEYS - 1);   /* lightio took one */

    int32_t listener = next_fd();
    TEST_REQUIRE(listener >= 0);
    TEST_REQUIRE_OK(lio_tcp_serve(keys_loop, 0, key_checking_echo));
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    TEST_REQUIRE(lc_kernel_getsockname(listener, &bound, &bound_length) == 0);
    keys_port = lc_network_to_host_16(bound.port);

    lc_thread client;
    TEST_REQUIRE_OK(lc_thread_create(&client, keys_client, NULL));
    lio_loop_run(keys_loop);   /* until the client's stop */
    lc_thread_join(&client);

    TEST_ASSERT_EQ(atomic_load(&keys_echoed), 1);
    TEST_ASSERT_EQ(atomic_load(&keys_seen_by_handler), 1);
    TEST_ASSERT(program_keys_kept());
    TEST_ASSERT_EQ(lio_loop_error(keys_loop), 0);
    lio_loop_destroy(keys_loop);
}

/* ===== A loop where io_uring_setup fails =====
 *
 * Moved here from tests/test_probe.c, which checks lc_async_ring_create
 * there. io_uring_setup fails with ENOSYS where the kernel lacks io_uring
 * or a filter takes it away, and with EPERM where kernel.io_uring_disabled
 * forbids it, which a filter stands in for here: lio_loop_create returns
 * NULL, and lio_loop_create_ex that errno, as io_uring_setup gives it.
 * The filter stays for the life of the process, so each runs in a child;
 * qemu-user runs no guest's filter, so there the test skips.
 */

static int32_t refused_setup_error;

static int32_t loop_without_io_uring(void) {
    static uf_bpf_insn filter[6];
    static uf_bpf_program program = { 6, filter };
    uf_bpf_insn f[6] = {
        { UF_BPF_LD_W_ABS, 0, 0, 4 },                                /* arch */
        { UF_BPF_JEQ_K, 0, 3, UF_AUDIT_ARCH },
        { UF_BPF_LD_W_ABS, 0, 0, 0 },                                /* nr */
        { UF_BPF_JEQ_K, 0, 1, (uint32_t)SYS_io_uring_setup },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ERRNO | (uint32_t)refused_setup_error },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ALLOW },
    };
    for (int i = 0; i < 6; i++) filter[i] = f[i];
    (void)lc_kernel_prctl(UF_PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0);
    if (lc_kernel_seccomp(UF_SECCOMP_SET_MODE_FILTER, 0, &program) != 0) return 10;
    if (lio_loop_create() != NULL) return 11;
    lc_result_ptr loop = lio_loop_create_ex();
    if (loop.error != refused_setup_error || loop.value != NULL) return 12;
    return 0;
}

static void test_lightio_loop_create_without_io_uring(void) {
    if (in_child(uf_install_allow_all, 3) != 0)
        TEST_SKIP("seccomp filters do not work here: qemu-user does not implement them");
    static const int32_t errors[2] = { LC_ERR_NOSYS, LC_ERR_PERM };
    for (size_t i = 0; i < 2; i++) {
        refused_setup_error = errors[i];
        TEST_ASSERT_EQ(in_child(loop_without_io_uring, 5), 0);   /* 11 or 12 name the check */
    }
}

/* ===== lio_sleep returns 0 once it has slept =====
 *
 * A sleep of 30 ms returns 0, no sooner than 30 ms after it began, and a
 * sleep of 0 ms returns 0 too. tests/regress/LIO-sleep-silent checks the
 * errors: -EINVAL for a negative time, and the submission's error for a
 * timeout that cannot be queued. It runs in a child under a watchdog of
 * 5 s, which exits with 0, or with the step that failed.
 */

static lio_loop *sleep_loop;
static int32_t slept_result = 1, slept_zero_result = 1;
static int64_t slept_ns;
static _Atomic(int32_t) slept;

static void sleep_then_say(lio_stream *stream) {
    int64_t start = lc_time_now_monotonic();
    slept_result = lio_sleep(stream, 30);
    slept_ns = lc_time_now_monotonic() - start;
    slept_zero_result = lio_sleep(stream, 0);
    atomic_store(&slept, 1);
}

static int32_t run_sleep_loop(void *arg) {
    (void)arg;
    lio_loop_run(sleep_loop);
    return 0;
}

static int32_t sleep_returns_0(void) {
    sleep_loop = lio_loop_create();
    if (!sleep_loop) return 10;
    int32_t listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(sleep_loop, 0, sleep_then_say))) return 11;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 12;
    lc_thread server;
    if (lc_is_err(lc_thread_create(&server, run_sleep_loop, NULL))) return 13;
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, lc_network_to_host_16(bound.port));
    if (lc_is_err(c)) return 14;
    while (!atomic_load(&slept)) lc_time_sleep_milliseconds(1);   /* or the watchdog */
    lc_socket_close((int32_t)c.value);
    stop_and_join(sleep_loop, &server);
    lio_loop_destroy(sleep_loop);
    if (slept_result != 0) return 15;
    if (slept_ns < 30 * 1000000) return 16;   /* it returned early */
    if (slept_zero_result != 0) return 17;
    return 0;
}

static void test_lightio_sleep_returns_0_once_it_has_slept(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(sleep_returns_0);
}

/* ===== lio_write refuses a count above INT32_MAX =====
 *
 * Its return is an int32_t, so a write of more than INT32_MAX bytes that
 * went through would return a negative number, which reads as an errno:
 * lio_write gives -EINVAL for such a count, and sends nothing, whatever
 * the kernel would make of the send. (Linux 6.12's io_uring refuses a send
 * of more than INT_MAX bytes itself, with EINVAL, where send(2) takes it.)
 * A handler writes counts of INT32_MAX + 1 and UINT32_MAX, from a mapping
 * of 4 GiB of zero pages that may only be read, then "ok"; each of the
 * first two must give -EINVAL, and the client, which reads nothing until
 * the handler is done, must get "ok" and nothing else. It runs in a child
 * under a watchdog of 5 s, which exits with 0, or with the step that
 * failed.
 */

#define MAP_NORESERVE_FLAG 0x4000   /* <linux/mman.h>, as on both arches */
#define SO_RCVTIMEO_OPT    20       /* asm-generic, as on both arches */

static lio_loop *big_loop;
static const uint8_t *big_zeros;   /* UINT32_MAX + 1 bytes, read only */
static int32_t big_results[2];
static _Atomic(int32_t) big_done;

static void write_too_much(lio_stream *stream) {
    big_results[0] = lio_write(stream, big_zeros, (uint32_t)INT32_MAX + 1);
    big_results[1] = lio_write(stream, big_zeros, UINT32_MAX);
    (void)lio_write(stream, "ok", 2);
    atomic_store(&big_done, 1);
    char byte;
    (void)lio_read(stream, &byte, 1);   /* until the client closes */
}

static int32_t run_big_loop(void *arg) {
    (void)arg;
    lio_loop_run(big_loop);
    return 0;
}

static int32_t write_above_int32_max(void) {
    void *mapped = lc_kernel_map_memory(NULL, (size_t)UINT32_MAX + 1, PROT_READ,
                                        MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE_FLAG, -1, 0);
    if (mapped == MAP_FAILED) return 10;
    big_zeros = mapped;
    big_loop = lio_loop_create();
    if (!big_loop) return 11;
    int32_t listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(big_loop, 0, write_too_much))) return 12;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 13;
    lc_thread server;
    if (lc_is_err(lc_thread_create(&server, run_big_loop, NULL))) return 14;
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, lc_network_to_host_16(bound.port));
    if (lc_is_err(c)) return 15;
    int32_t client = (int32_t)c.value;
    while (!atomic_load(&big_done)) lc_time_sleep_milliseconds(1);   /* or the watchdog */
    if (big_results[0] != -LC_ERR_INVAL) return 16;
    if (big_results[1] != -LC_ERR_INVAL) return 17;

    /* "ok", and nothing before or after it */
    struct { int64_t seconds, microseconds; } wait = { 0, 200000 };
    if (lc_is_err(lc_socket_set_option(client, LC_SOL_SOCKET, SO_RCVTIMEO_OPT, &wait, sizeof wait)))
        return 18;
    char got[16];
    size_t have = 0;
    for (;;) {
        lc_result r = lc_socket_receive(client, got + have, sizeof got - have);
        if (lc_is_err(r) || r.value == 0) break;   /* EAGAIN once 200 ms pass with nothing */
        have += (size_t)r.value;
        if (have == sizeof got) break;
    }
    if (!lc_string_equal(got, have, "ok", 2)) return 19;
    lc_socket_close(client);
    stop_and_join(big_loop, &server);
    lio_loop_destroy(big_loop);
    return 0;
}

static void test_lightio_write_refuses_a_count_above_int32_max(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(write_above_int32_max);
}

/* ===== A handler may run a loop of its own =====
 *
 * Each call a handler makes with its stream checks that the stream is the
 * one of the handler that runs, on the loop that runs on this thread,
 * which tests/regress/LIO-foreign-task and LIO-current-slot check. A
 * handler that runs another loop, on its own stack, makes that loop the
 * thread's current one until its run returns, and its own loop the current
 * one again then. Here a handler of the outer loop reads a request, makes
 * an inner loop, and runs it until the inner loop's handler, which echoes
 * a client of its own, stops it; then it destroys the inner loop, whose
 * run has returned, and answers its own request. It runs in a child under
 * a watchdog of 5 s, which exits with 0, or with the step that failed.
 */

static lio_loop *outer_loop, *inner_loop;
static uint16_t inner_port;
static _Atomic(int32_t) inner_echoed;   /* 1 echoed, -1 not */
static _Atomic(int32_t) inner_failed;   /* the step of the inner loop that failed */

static void echo_and_stop_inner(lio_stream *stream) {
    char buf[16];
    int32_t n = lio_read(stream, buf, sizeof buf);
    if (n > 0) (void)lio_write(stream, buf, (uint32_t)n);
    lio_loop_stop(inner_loop);
}

static int32_t inner_client(void *arg) {
    (void)arg;
    atomic_store(&inner_echoed, echo_once(inner_port, "inner", 5) ? 1 : -1);
    return 0;
}

static void run_an_inner_loop(lio_stream *stream) {
    char buf[16];
    int32_t n = lio_read(stream, buf, sizeof buf);
    if (n <= 0) return;
    inner_loop = lio_loop_create();
    int32_t listener = next_fd();
    if (!inner_loop || listener < 0 || lc_is_err(lio_tcp_serve(inner_loop, 0, echo_and_stop_inner))) {
        atomic_store(&inner_failed, 20);
        return;
    }
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) {
        atomic_store(&inner_failed, 21);
        return;
    }
    inner_port = lc_network_to_host_16(bound.port);
    static lc_thread client;
    if (lc_is_err(lc_thread_create(&client, inner_client, NULL))) {
        atomic_store(&inner_failed, 22);
        return;
    }
    lio_loop_run(inner_loop);   /* until its handler stops it */
    lc_thread_join(&client);
    if (lio_loop_error(inner_loop) != 0) atomic_store(&inner_failed, 23);
    lio_loop_destroy(inner_loop);
    (void)lio_write(stream, buf, (uint32_t)n);   /* the outer stream is this handler's still */
}

static int32_t run_outer_loop(void *arg) {
    (void)arg;
    lio_loop_run(outer_loop);
    return 0;
}

static int32_t a_loop_of_its_own(void) {
    outer_loop = lio_loop_create();
    if (!outer_loop) return 10;
    int32_t listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(outer_loop, 0, run_an_inner_loop))) return 11;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 12;
    lc_thread server;
    if (lc_is_err(lc_thread_create(&server, run_outer_loop, NULL))) return 13;
    bool echoed = echo_once(lc_network_to_host_16(bound.port), "outer", 5);
    stop_and_join(outer_loop, &server);
    int32_t error = lio_loop_error(outer_loop);
    lio_loop_destroy(outer_loop);
    if (atomic_load(&inner_failed) != 0) return atomic_load(&inner_failed);
    if (atomic_load(&inner_echoed) != 1) return 14;
    if (!echoed) return 15;
    return error == 0 ? 0 : 16;
}

static void test_lightio_handler_runs_a_loop_of_its_own(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    expect_returns_in_child(a_loop_of_its_own);
}

/* ===== The idle limit =====
 *
 * A loop starts with an idle limit of LIO_IDLE_LIMIT_DEFAULT_MS. A program
 * sets it from 1 ms to LIO_IDLE_LIMIT_MAX_MS, or turns it off with
 * LIO_NO_IDLE_LIMIT, and any other value, 0 among them, gets LC_ERR_INVAL
 * and leaves it as it was. tests/regress/LIO-idle-slots checks that 1,024
 * silent clients give their slots back within the limit, and the tests
 * below the rest of its contract.
 */

static void test_lightio_idle_limit_is_set_within_its_range(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    lio_loop *loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    TEST_ASSERT_EQ(lio_loop_idle_limit(loop), (int64_t)30000);
    TEST_ASSERT_EQ(lio_loop_idle_limit(loop), (int64_t)LIO_IDLE_LIMIT_DEFAULT_MS);

    static const int64_t good[] = { 1, 200, 30000, LIO_IDLE_LIMIT_MAX_MS, LIO_NO_IDLE_LIMIT, 1000 };
    for (size_t i = 0; i < sizeof good / sizeof good[0]; i++) {
        TEST_ASSERT_OK(lio_loop_set_idle_limit(loop, good[i]));
        TEST_ASSERT_EQ(lio_loop_idle_limit(loop), good[i]);
    }
    static const int64_t bad[] = { 0, -1, -1000, INT64_MIN, LIO_IDLE_LIMIT_MAX_MS + 1, INT64_MAX - 1 };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        lc_result set = lio_loop_set_idle_limit(loop, bad[i]);
        TEST_ASSERT_EQ(set.error, LC_ERR_INVAL);
        TEST_ASSERT_EQ(lio_loop_idle_limit(loop), (int64_t)1000);   /* as it was */
    }
    lio_loop_destroy(loop);
}

/* A loop with `idle_ms`, listening on port 0 with handler, and run on
 * *server; its port, or 0. */
static uint16_t serve_with_limit(lio_loop **loop, int64_t idle_ms, lio_handler handler, lc_thread *server) {
    *loop = lio_loop_create();
    if (!*loop || lc_is_err(lio_loop_set_idle_limit(*loop, idle_ms))) return 0;
    int32_t listener = next_fd();
    if (listener < 0 || lc_is_err(lio_tcp_serve(*loop, 0, handler))) return 0;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname(listener, &bound, &bound_length) != 0) return 0;
    if (lc_is_err(lc_thread_create(server, server_thread, *loop))) return 0;
    return lc_network_to_host_16(bound.port);
}

/* Waits for *value to reach at_least, wait_ms at most. */
static bool wait_at_most(_Atomic(int32_t) *value, int32_t at_least, int32_t wait_ms) {
    for (int32_t i = 0; i < wait_ms && atomic_load(value) < at_least; i++) lc_time_sleep_milliseconds(1);
    return atomic_load(value) >= at_least;
}

#define IDLE_MS    200
#define IDLE_SLACK 300   /* past the limit, for a timeout to come */
#define NS_PER_MS  1000000

/* ===== A read and a write that wait past the limit time out =====
 *
 * With a limit of IDLE_MS, a handler reads from a client that sends
 * nothing, then writes 64 MiB to it, as it reads nothing, again and again,
 * WRITES times at most, until a write sends nothing. The handler's socket
 * gets a send buffer of a fixed size, SO_SNDBUF, which the kernel then
 * does not grow. The read must give -LC_ERR_TIMEDOUT; the first write the
 * count it sent before the buffers filled, fewer than it was given; and a
 * later one, which sends nothing as the client reads nothing,
 * -LC_ERR_TIMEDOUT. Each call must take IDLE_MS or more, and less than
 * IDLE_MS and IDLE_SLACK more than that.
 */

#define BIG          (64u << 20)
#define WRITES       4
#define SO_SNDBUF_OPT 7   /* asm-generic, as on both arches */

static const uint8_t *idle_big;   /* BIG zero bytes, read only */
static int32_t idle_results[1 + WRITES];
static int64_t idle_took[1 + WRITES];
static int32_t idle_calls;
static _Atomic(int32_t) idle_done;

static void time_out_both_ways(lio_stream *stream) {
    int32_t size = 64 * 1024;
    (void)lc_socket_set_option(lio_stream_fd(stream), LC_SOL_SOCKET, SO_SNDBUF_OPT, &size, sizeof size);
    char byte;
    int64_t began = lc_time_now_monotonic();
    idle_results[0] = lio_read(stream, &byte, 1);
    idle_took[0] = lc_time_now_monotonic() - began;
    idle_calls = 1;
    while (idle_calls < 1 + WRITES) {
        began = lc_time_now_monotonic();
        int32_t wrote = lio_write(stream, idle_big, BIG);
        idle_took[idle_calls] = lc_time_now_monotonic() - began;
        idle_results[idle_calls++] = wrote;
        if (wrote <= 0) break;
    }
    atomic_store(&idle_done, 1);
}

static void test_lightio_idle_read_and_write_time_out(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    void *mapped = lc_kernel_map_memory(NULL, BIG, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    TEST_REQUIRE(mapped != MAP_FAILED);
    idle_big = mapped;
    lio_loop *loop;
    lc_thread server;
    uint16_t port = serve_with_limit(&loop, IDLE_MS, time_out_both_ways, &server);
    TEST_REQUIRE_NEQ(port, 0);
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(c);
    TEST_REQUIRE(wait_at_most(&idle_done, 1, (1 + WRITES) * (IDLE_MS + IDLE_SLACK) + 1000));

    lc_print_string(TEST_FD, "  read: ", 8);
    lc_print_signed(TEST_FD, idle_results[0]);
    lc_print_string(TEST_FD, ", writes:", 9);
    for (int32_t i = 1; i < idle_calls; i++) {
        lc_print_string(TEST_FD, " ", 1);
        lc_print_signed(TEST_FD, idle_results[i]);
    }
    lc_print_newline(TEST_FD);
    TEST_ASSERT_EQ(idle_results[0], -LC_ERR_TIMEDOUT);
    TEST_ASSERT(idle_calls >= 3);   /* a write that sent some, then one that sent none */
    TEST_ASSERT(idle_results[1] > 0 && idle_results[1] < (int32_t)BIG);   /* what went before the timeout */
    TEST_ASSERT_EQ(idle_results[idle_calls - 1], -LC_ERR_TIMEDOUT);
    for (int32_t i = 0; i < idle_calls; i++) {
        TEST_ASSERT(idle_took[i] >= (int64_t)IDLE_MS * NS_PER_MS);                /* never early */
        TEST_ASSERT(idle_took[i] < (int64_t)(IDLE_MS + IDLE_SLACK) * NS_PER_MS);  /* and soon after */
    }
    lc_socket_close((int32_t)c.value);
    stop_and_join(loop, &server);
    lio_loop_destroy(loop);
}

/* ===== The limit does not cut a sleep =====
 *
 * lio_sleep's time is its own bound: with a limit of IDLE_MS, a sleep of
 * twice that returns 0, after its time, and a read after it, from a
 * client that sends nothing, still times out.
 */

static int32_t nap_result = 1, nap_read_result;
static int64_t nap_took;
static _Atomic(int32_t) nap_done;

static void sleep_longer_than_the_limit(lio_stream *stream) {
    int64_t began = lc_time_now_monotonic();
    nap_result = lio_sleep(stream, 2 * IDLE_MS);
    nap_took = lc_time_now_monotonic() - began;
    char byte;
    nap_read_result = lio_read(stream, &byte, 1);
    atomic_store(&nap_done, 1);
}

static void test_lightio_idle_limit_does_not_cut_a_sleep(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    lio_loop *loop;
    lc_thread server;
    uint16_t port = serve_with_limit(&loop, IDLE_MS, sleep_longer_than_the_limit, &server);
    TEST_REQUIRE_NEQ(port, 0);
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(c);
    TEST_REQUIRE(wait_at_most(&nap_done, 1, 3 * IDLE_MS + 2 * IDLE_SLACK));
    TEST_ASSERT_EQ(nap_result, 0);
    TEST_ASSERT(nap_took >= (int64_t)2 * IDLE_MS * NS_PER_MS);
    TEST_ASSERT_EQ(nap_read_result, -LC_ERR_TIMEDOUT);
    lc_socket_close((int32_t)c.value);
    stop_and_join(loop, &server);
    lio_loop_destroy(loop);
}

/* ===== A wait keeps the limit it began with =====
 *
 * A change of the limit applies to the waits that begin after it. Client
 * A's read begins under the loop's first limit; then the test sets
 * IDLE_MS, and client B's read begins: B's must time out after IDLE_MS,
 * while A's still waits, and gets the byte A sends after that. The first
 * limit is LIO_NO_IDLE_LIMIT, under which A's read has no limit at all,
 * then 5 s, which arms the loop's wait for A's deadline: B's, nearer, must
 * end the wait in time all the same.
 */

static int32_t kept_results[2];
static int64_t kept_took[2];
static _Atomic(int32_t) kept_started, kept_done;

static void read_once_timed(lio_stream *stream) {
    int32_t i = atomic_fetch_add(&kept_started, 1);
    int64_t began = lc_time_now_monotonic();
    char byte;
    int32_t got = lio_read(stream, &byte, 1);
    if (i < 2) {
        kept_results[i] = got;
        kept_took[i] = lc_time_now_monotonic() - began;
    }
    atomic_fetch_add(&kept_done, 1);
}

static void check_a_wait_keeps_its_limit(int64_t first_limit) {
    for (int32_t i = 0; i < 2; i++) kept_results[i] = 1;
    atomic_store(&kept_started, 0);
    atomic_store(&kept_done, 0);
    lio_loop *loop;
    lc_thread server;
    uint16_t port = serve_with_limit(&loop, first_limit, read_once_timed, &server);
    TEST_REQUIRE_NEQ(port, 0);
    lc_result a = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(a);
    TEST_REQUIRE(wait_at_most(&kept_started, 1, 2000));
    lc_time_sleep_milliseconds(50);   /* A's read waits, with its deadline, or none */
    TEST_REQUIRE_OK(lio_loop_set_idle_limit(loop, IDLE_MS));
    lc_result b = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(b);
    TEST_REQUIRE(wait_at_most(&kept_started, 2, 2000));

    bool b_done = wait_at_most(&kept_done, 1, IDLE_MS + IDLE_SLACK + 500);
    TEST_ASSERT(b_done);
    TEST_ASSERT_EQ(kept_results[1], -LC_ERR_TIMEDOUT);
    TEST_ASSERT(kept_took[1] >= (int64_t)IDLE_MS * NS_PER_MS);
    TEST_ASSERT(kept_took[1] < (int64_t)(IDLE_MS + IDLE_SLACK) * NS_PER_MS);
    lc_time_sleep_milliseconds(IDLE_MS);   /* A, past the new limit, still waits */
    TEST_ASSERT_EQ(atomic_load(&kept_done), 1);
    TEST_REQUIRE_OK(lc_socket_send((int32_t)a.value, "a", 1));
    TEST_ASSERT(wait_at_most(&kept_done, 2, 2000));
    TEST_ASSERT_EQ(kept_results[0], 1);
    TEST_ASSERT(kept_took[0] >= (int64_t)2 * IDLE_MS * NS_PER_MS);

    lc_socket_close((int32_t)a.value);
    lc_socket_close((int32_t)b.value);
    stop_and_join(loop, &server);
    lio_loop_destroy(loop);
}

static void test_lightio_a_wait_keeps_the_limit_it_began_with(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    check_a_wait_keeps_its_limit(LIO_NO_IDLE_LIMIT);
    check_a_wait_keeps_its_limit(5000);
}

/* ===== lio_loop_run_threaded gives its workers the limit =====
 *
 * The loop's limit, IDLE_MS, is each worker's: a client that connects and
 * sends nothing gets its connection closed soon after it, as its
 * handler's read times out and the handler returns.
 */

static _Atomic(int32_t) worker_read_result = 1;

static void read_once(lio_stream *stream) {
    char byte;
    atomic_store(&worker_read_result, lio_read(stream, &byte, 1));
}

static void test_lightio_threaded_workers_take_the_idle_limit(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    lio_loop *loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    TEST_REQUIRE_OK(lio_loop_set_idle_limit(loop, IDLE_MS));
    int32_t listener = next_fd();
    TEST_REQUIRE_OK(lio_tcp_serve(loop, 0, read_once));
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    TEST_REQUIRE(lc_kernel_getsockname(listener, &bound, &bound_length) == 0);

    static threaded_run run;
    run.loop = loop;
    run.workers = 2;
    atomic_store(&run.returned, 0);
    lc_thread server;
    TEST_REQUIRE_OK(lc_thread_create(&server, threaded_server_thread, &run));
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, lc_network_to_host_16(bound.port));
    TEST_REQUIRE_OK(c);
    int64_t began = lc_time_now_monotonic();
    struct { int64_t seconds, microseconds; } wait = { 2, 0 };
    TEST_REQUIRE_OK(lc_socket_set_option((int32_t)c.value, LC_SOL_SOCKET, SO_RCVTIMEO_OPT, &wait, sizeof wait));
    char byte;
    lc_result end = rebind_receive((int32_t)c.value, &byte, 1);
    int64_t took = lc_time_now_monotonic() - began;
    TEST_ASSERT_OK(end);
    TEST_ASSERT_EQ(end.value, (int64_t)0);   /* closed, not timed out here */
    TEST_ASSERT(took >= (int64_t)IDLE_MS * NS_PER_MS);
    TEST_ASSERT(took < (int64_t)(IDLE_MS + IDLE_SLACK) * NS_PER_MS);
    TEST_ASSERT_EQ(atomic_load(&worker_read_result), -LC_ERR_TIMEDOUT);

    lc_socket_close((int32_t)c.value);
    lio_loop_stop(loop);
    for (int i = 0; i < 500 && !atomic_load(&run.returned); i++) lc_time_sleep_milliseconds(10);
    TEST_REQUIRE(atomic_load(&run.returned));
    lc_thread_join(&server);
    TEST_ASSERT_OK(run.result);
    lio_loop_destroy(loop);
}

/* ===== A late cancel does not touch the next request =====
 *
 * The loop cancels a request past its limit by the request's tag, its
 * slot and its generation, and takes a cancel's completion as its
 * request's only while the slot waits for that request. Here the cancels
 * come late, after their requests completed: LATE_READERS handlers each
 * wait in lio_read, under a limit of LATE_IDLE_MS, and one more handler,
 * the blocker, busies the loop's thread from before the first deadline to
 * after the last. Meanwhile each reader's client sends a byte, which the
 * kernel completes the reader's read with, and the loop does not reap.
 * Once the blocker returns, the loop finds every read past its deadline,
 * still waiting by its own account, and cancels each: each cancel finds
 * its request completed, and as a wait reaps 64 completions at most, many
 * cancels' completions, about half here, come after their reader has
 * resumed and begun its next read. Each reader's first read must give its byte, not a timeout.
 * Its next read must be untouched by the late cancel: for the even
 * readers, whose clients send a second byte LATE_IDLE_MS / 2 later, it
 * gives that byte; for the odd, whose clients send nothing more, it times
 * out, after LATE_IDLE_MS or more.
 */

#define LATE_READERS  200
#define LATE_IDLE_MS  1000
#define LATE_BLOCKER  0xFF   /* the blocker's byte; a reader's is its index */

static _Atomic(int32_t) late_started, late_first_done, late_second_done, late_strays;
static _Atomic(int32_t) late_blocking, late_release;
static _Atomic(int64_t) late_first_began;
static int32_t late_first[LATE_READERS], late_second[LATE_READERS];
static int64_t late_second_took[LATE_READERS];

static void late_reader(lio_stream *stream) {
    int64_t began = lc_time_now_monotonic();
    if (atomic_fetch_add(&late_started, 1) == 0) atomic_store(&late_first_began, began);
    uint8_t byte;
    int32_t got = lio_read(stream, &byte, 1);
    if (got == 1 && byte == LATE_BLOCKER) {
        atomic_store(&late_blocking, 1);
        int64_t until = lc_time_now_monotonic() + 3000 * (int64_t)NS_PER_MS;
        while (!atomic_load(&late_release) && lc_time_now_monotonic() < until) { }
        return;
    }
    if (got != 1 || byte >= LATE_READERS) {
        atomic_fetch_add(&late_strays, 1);
        return;
    }
    late_first[byte] = got;
    atomic_fetch_add(&late_first_done, 1);
    began = lc_time_now_monotonic();
    uint8_t second;
    late_second[byte] = lio_read(stream, &second, 1);
    late_second_took[byte] = lc_time_now_monotonic() - began;
    atomic_fetch_add(&late_second_done, 1);
}

static int32_t late_clients[LATE_READERS];

static void test_lightio_a_late_cancel_does_not_touch_the_next_request(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    lio_loop *loop;
    lc_thread server;
    uint16_t port = serve_with_limit(&loop, LATE_IDLE_MS, late_reader, &server);
    TEST_REQUIRE_NEQ(port, 0);
    for (int32_t i = 0; i < LATE_READERS; i++) {
        lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
        TEST_REQUIRE_OK(c);
        late_clients[i] = (int32_t)c.value;
        if (i % 64 == 63) TEST_REQUIRE(wait_at_most(&late_started, i + 1, 2000));
    }
    lc_result blocker = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(blocker);
    TEST_REQUIRE(wait_at_most(&late_started, LATE_READERS + 1, 2000));
    int64_t all_began = lc_time_now_monotonic();

    /* The blocker busies the loop's thread before the first deadline */
    uint8_t byte = LATE_BLOCKER;
    TEST_REQUIRE_OK(lc_socket_send((int32_t)blocker.value, &byte, 1));
    TEST_REQUIRE(wait_at_most(&late_blocking, 1, 1000));
    int64_t blocked_after = lc_time_now_monotonic() - atomic_load(&late_first_began);
    TEST_REQUIRE(blocked_after < (int64_t)LATE_IDLE_MS / 2 * NS_PER_MS);   /* else too slow to test */

    /* Past the last deadline, each reader's byte, then the loop goes on */
    int64_t past = all_began + (int64_t)(LATE_IDLE_MS + 100) * NS_PER_MS - lc_time_now_monotonic();
    if (past > 0) lc_time_sleep_milliseconds(past / NS_PER_MS + 1);
    for (int32_t i = 0; i < LATE_READERS; i++) {
        byte = (uint8_t)i;
        TEST_REQUIRE_OK(lc_socket_send(late_clients[i], &byte, 1));
    }
    lc_time_sleep_milliseconds(50);
    atomic_store(&late_release, 1);
    TEST_REQUIRE(wait_at_most(&late_first_done, LATE_READERS, 2000));

    /* The second read: a byte for the even readers, nothing for the odd */
    lc_time_sleep_milliseconds(LATE_IDLE_MS / 2);
    for (int32_t i = 0; i < LATE_READERS; i += 2) {
        byte = (uint8_t)i;
        TEST_REQUIRE_OK(lc_socket_send(late_clients[i], &byte, 1));
    }
    bool all = wait_at_most(&late_second_done, LATE_READERS, LATE_IDLE_MS + 2000);

    int32_t first_wrong = 0, even_wrong = 0, odd_wrong = 0, odd_early = 0;
    for (int32_t i = 0; i < LATE_READERS; i++) {
        if (late_first[i] != 1) first_wrong++;
        if (i % 2 == 0 && late_second[i] != 1) even_wrong++;
        if (i % 2 == 1 && late_second[i] != -LC_ERR_TIMEDOUT) odd_wrong++;
        if (i % 2 == 1 && late_second_took[i] < (int64_t)LATE_IDLE_MS * NS_PER_MS) odd_early++;
    }
    lc_print_string(TEST_FD, "  first reads not their byte: ", 30);
    lc_print_signed(TEST_FD, first_wrong);
    lc_print_string(TEST_FD, ", second reads wrong: ", 22);
    lc_print_signed(TEST_FD, even_wrong + odd_wrong);
    lc_print_string(TEST_FD, ", timed out early: ", 19);
    lc_print_signed(TEST_FD, odd_early);
    lc_print_newline(TEST_FD);
    TEST_ASSERT(all);
    TEST_ASSERT_EQ(atomic_load(&late_strays), 0);
    TEST_ASSERT_EQ(first_wrong, 0);
    TEST_ASSERT_EQ(even_wrong, 0);
    TEST_ASSERT_EQ(odd_wrong, 0);
    TEST_ASSERT_EQ(odd_early, 0);

    stop_and_join(loop, &server);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

/* ===== A completion that matches nothing stops the program =====
 *
 * Each completion the loop reaps must be for an operation of its own: one
 * of the loop's, by its tag, or the request a slot waits for, by the
 * slot's index and the request's generation, or a cancel the loop made of
 * one. Any other means the loop's state is broken, and the program stops
 * with lc_panic, which names the case. The tests forge completions: a ring
 * of the test's own sends the loop's ring one, with IORING_OP_MSG_RING
 * (Linux 5.18), whose tag and result the test chooses, while a handler of
 * a new loop waits in lio_read. That handler's is the loop's first
 * connection, in slot 0, and its read is the slot's first request, of
 * generation 1; the tags are laid out as src/lightio.c's LIO_KIND_* and
 * LIO_SLOT_BITS say, which these tests follow.
 *
 * The cancel of an earlier request of the slot, of generation 0, is a
 * late cancel, and touches nothing: the read goes on, and gets the byte
 * its client sends after it, even for a result of -EALREADY, which the
 * loop takes from a cancel of the request in flight as the kernel being in
 * the middle of it. Each of these is a panic, in a child: a request's
 * completion of generation 0, which is no request the slot waits for; a
 * cancel's of generation 1, which the loop never made; one naming slot
 * 65,535, beyond the loop's 1,024; and tags of no kind the loop makes.
 */

#define MSG_RING_OPCODE 40   /* IORING_OP_MSG_RING, <linux/io_uring.h> */
#define FORGED_WAIT_MS  300  /* past the 100 ms src/lightio.c gives a request once its cancel completed */
#define FORGED_REQUEST  (1ULL << 62)
#define FORGED_CANCEL   (2ULL << 62)
#define FORGED_GENERATION(g) ((uint64_t)(g) << 16)

static int32_t forge_ring;   /* the loop's ring's fd */

/* Posts a completion with tag and result into the ring forge_ring, by a
 * ring of its own: 0 once posted, or the errno. */
static int32_t forge(uint64_t tag, int32_t result) {
    lc_result_ptr made = lc_async_ring_create(4);
    if (lc_ptr_is_err(made)) return made.error;
    lc_result staged = lc_async_submit_raw(made.value, MSG_RING_OPCODE, forge_ring, 0, (uint32_t)result,
                                           tag, 0, 1);
    int32_t error = staged.error;
    if (error == 0) {
        lc_async_result done = { 0, 0 };
        lc_result waited = lc_async_wait_ex(made.value, &done, 1);
        if (waited.error != 0) error = waited.error;
        else if (waited.value != 1) error = LC_ERR_AGAIN;
        else if (done.result < 0) error = -done.result;
    }
    lc_async_ring_destroy(made.value);
    return error;
}

/* Whether IORING_OP_MSG_RING works here: a ring sends another one. */
static bool msg_ring_works(void) {
    lc_result_ptr target = lc_async_ring_create(4);
    if (lc_ptr_is_err(target)) return false;
    forge_ring = lc_async_ring_fd(target.value);
    bool works = forge(7, 0) == 0;
    lc_async_result got = { 0, 0 };
    works = works && lc_async_peek(target.value, &got, 1) == 1 && got.tag == 7;
    lc_async_ring_destroy(target.value);
    return works;
}

static _Atomic(int32_t) forged_read_result = 1;

static void read_while_forged(lio_stream *stream) {
    atomic_store(&misuse_step, 1);
    char byte;
    atomic_store(&forged_read_result, lio_read(stream, &byte, 1) + 1000);   /* 1001 for its byte */
}

/* misuse_loop, waiting in read_while_forged for its client, and forge_ring
 * its ring's fd: 0, or the step that failed. */
static int32_t a_loop_that_waits(void) {
    forge_ring = next_fd();   /* the ring is the first fd a loop makes */
    int32_t failed = misuse_listen(read_while_forged);
    if (failed != 0) return failed;
    char kind[64];
    if (!fd_open(forge_ring, kind, sizeof kind) ||
        !lc_string_equal(kind, lc_string_length(kind), "anon_inode:[io_uring]", 21))
        return MISUSE_STEP_CREATE;
    if ((failed = misuse_run_on_a_thread()) != 0) return failed;
    if ((failed = misuse_start_clients(1)) != 0) return failed;
    if (!misuse_wait_step(1)) return MISUSE_STEP_TIMEOUT;
    lc_time_sleep_milliseconds(MISUSE_IDLE_MS);   /* the read is in flight, the loop waits */
    return 0;
}

static uint64_t forged_tag;
static int32_t forged_result;

static int32_t forge_into_a_loop_that_waits(void) {
    int32_t failed = a_loop_that_waits();
    if (failed != 0) return failed;
    if (forge(forged_tag, forged_result) != 0) return MISUSE_STEP_SIGNAL;
    lc_time_sleep_milliseconds(MISUSE_STEP_MS);   /* the loop takes it, and stops the program */
    return MISUSE_WENT_ON;
}

static void expect_forged_panic(uint64_t tag, int32_t result, const char *case_text) {
    forged_tag = tag;
    forged_result = result;
    misuse_expect_panic(forge_into_a_loop_that_waits, "lightio");
    TEST_ASSERT(lc_string_contains(misuse_said, lc_string_length(misuse_said), case_text,
                                   lc_string_length(case_text)));
}

static void test_lightio_completions_that_match_nothing_stop_the_program(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    if (!msg_ring_works()) TEST_SKIP("IORING_OP_MSG_RING not available: Linux 5.18 or newer");

    /* A late cancel: the read goes on, and gets its byte */
    TEST_REQUIRE_EQ(a_loop_that_waits(), 0);
    TEST_ASSERT_EQ(forge(FORGED_CANCEL | FORGED_GENERATION(0) | 0, -LC_ERR_ALREADY), 0);
    TEST_ASSERT_EQ(forge(FORGED_CANCEL | FORGED_GENERATION(0) | 0, 0), 0);
    lc_time_sleep_milliseconds(FORGED_WAIT_MS);
    TEST_ASSERT_EQ(atomic_load(&forged_read_result), 1);   /* not resumed */
    TEST_REQUIRE(misuse_client_fds[0] >= 0);
    TEST_REQUIRE_OK(lc_socket_send(misuse_client_fds[0], "x", 1));
    for (int i = 0; i < 2000 && atomic_load(&forged_read_result) == 1; i++) lc_time_sleep_milliseconds(1);
    TEST_ASSERT_EQ(atomic_load(&forged_read_result), 1001);
    lio_loop_stop(misuse_loop);
    lc_thread_join(&misuse_runner);
    lio_loop_destroy(misuse_loop);

    expect_forged_panic(FORGED_REQUEST | FORGED_GENERATION(0) | 0, 1, "an earlier request's");
    expect_forged_panic(FORGED_CANCEL | FORGED_GENERATION(1) | 0, -LC_ERR_ALREADY, "has not cancelled");
    expect_forged_panic(FORGED_REQUEST | FORGED_GENERATION(1) | 0xFFFF, 1, "names a slot beyond");
    expect_forged_panic(0x1234, 0, "names no operation");
    expect_forged_panic(3ULL << 62, 0, "names no operation");
}

/* ===== The loop enters the kernel once a pass =====
 *
 * Each pass of the loop submits what its handlers asked for and waits for
 * a completion in one io_uring_enter, and makes none when completions wait
 * already. An echo of one connection then takes two enters a round trip:
 * one that submits the read and waits for the client's bytes, and one that
 * submits the echo's send, which completes as it is submitted, and so
 * waits for nothing. The loop runs on Linux through a kernel table of the
 * test's that counts the enters; the loop's own counts say that no pass
 * made more than one.
 */

#define ONCE_ROUNDS 2000
#define ONCE_BYTES  64

static _Atomic(uint64_t) counted_enters;
static lio_ring_kernel counting_kernel;

static lc_sysret counting_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    atomic_fetch_add(&counted_enters, 1);
    return lio_ring_linux.enter(fd, to_submit, min_complete, flags);
}

/* One round trip of ONCE_BYTES on fd: whether they all came back */
static bool once_round_trip(int32_t fd, const char *message) {
    if (lc_is_err(lc_socket_send(fd, message, ONCE_BYTES))) return false;
    char back[ONCE_BYTES];
    size_t have = 0;
    while (have < ONCE_BYTES) {
        lc_result got = lc_socket_receive(fd, back + have, ONCE_BYTES - have);
        if (lc_is_err(got) || got.value <= 0) return false;
        have += (size_t)got.value;
    }
    return lc_string_equal(back, ONCE_BYTES, message, ONCE_BYTES);
}

static void test_lightio_enters_the_kernel_once_a_pass(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    counting_kernel = lio_ring_linux;
    counting_kernel.enter = counting_enter;
    lc_result_ptr made = lio_loop_create_on(&counting_kernel);
    TEST_REQUIRE_PTR_OK(made);
    lio_loop *loop = made.value;
    int32_t listener = next_fd();
    TEST_REQUIRE_OK(lio_tcp_serve(loop, 0, echo_handler));
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    TEST_REQUIRE_EQ(lc_kernel_getsockname(listener, &bound, &bound_length), 0);
    lc_thread server;
    TEST_REQUIRE_OK(lc_thread_create(&server, server_thread, loop));
    lc_result client = lc_socket_connect_to(127, 0, 0, 1, lc_network_to_host_16(bound.port));
    TEST_REQUIRE_OK(client);
    int32_t fd = (int32_t)client.value;

    char message[ONCE_BYTES];
    for (int32_t i = 0; i < ONCE_BYTES; i++) message[i] = (char)('a' + i % 26);
    TEST_REQUIRE(once_round_trip(fd, message));   /* the accept's, and the handler's start */
    uint64_t before = atomic_load(&counted_enters);
    int32_t echoed = 0;
    for (int32_t i = 0; i < ONCE_ROUNDS && once_round_trip(fd, message); i++) echoed++;
    uint64_t enters = atomic_load(&counted_enters) - before;
    lc_socket_close(fd);
    stop_and_join(loop, &server);
    lio_loop_counts counts = lio_loop_counts_of(loop);

    lc_print_string(TEST_FD, "  enters a round trip: ", 23);
    lc_print_unsigned(TEST_FD, enters / ONCE_ROUNDS);
    lc_print_string(TEST_FD, ".", 1);
    lc_print_unsigned(TEST_FD, enters * 100 / ONCE_ROUNDS % 100 / 10);
    lc_print_unsigned(TEST_FD, enters * 100 / ONCE_ROUNDS % 10);
    lc_print_string(TEST_FD, "; passes ", 9);
    lc_print_unsigned(TEST_FD, counts.passes);
    lc_print_string(TEST_FD, ", the most enters in one ", 25);
    lc_print_unsigned(TEST_FD, counts.most_enters_in_a_pass);
    lc_print_newline(TEST_FD);
    TEST_ASSERT_EQ(echoed, ONCE_ROUNDS);
    TEST_ASSERT(enters <= 2 * ONCE_ROUNDS + 2);
    TEST_ASSERT_EQ(counts.most_enters_in_a_pass, 1u);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

/* ===== The ring allows what the loop submits, and no more =====
 *
 * The loop's ring is restricted to lio_loop_ops (src/lightio.c), and the
 * loop stops the program before it stages any other opcode, so every
 * opcode it stages is on the list. A run that goes through each kind of
 * the loop's requests stages every opcode on the list, so the list holds
 * none that the loop does not submit: a handler reads the client's bytes,
 * writes them back, sleeps, then reads again from a client that sends
 * nothing more, a read that the idle limit cancels; the run's tick waits
 * for its deadline; and the stop's drain cancels the accept and the read
 * of the loop's eventfd. The restriction holds as the loop runs: a read,
 * a write and a sleep give what they would on a ring without it.
 */

#define OPS_IDLE_MS 100

static _Atomic(int32_t) ops_done;
static int32_t ops_results[4];

static void use_every_op(lio_stream *stream) {
    uint8_t bytes[8];
    ops_results[0] = lio_read(stream, bytes, sizeof bytes);
    ops_results[1] = lio_write(stream, bytes, ops_results[0] > 0 ? (uint32_t)ops_results[0] : 1);
    ops_results[2] = lio_sleep(stream, 1);
    ops_results[3] = lio_read(stream, bytes, sizeof bytes);
    atomic_store(&ops_done, 1);
}

static void test_lightio_its_ring_allows_what_it_submits(void) {
    if (!io_uring_available) TEST_SKIP(NO_IO_URING);
    lio_loop *loop;
    lc_thread server;
    uint16_t port = serve_with_limit(&loop, OPS_IDLE_MS, use_every_op, &server);
    TEST_REQUIRE_NEQ(port, 0);
    lc_result client = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(client);
    int32_t fd = (int32_t)client.value;
    TEST_REQUIRE_OK(lc_socket_send(fd, "ops", 3));
    char back[3];
    size_t have = 0;
    while (have < sizeof back) {
        lc_result got = lc_socket_receive(fd, back + have, sizeof back - have);
        TEST_REQUIRE(lc_is_ok(got) && got.value > 0);
        have += (size_t)got.value;
    }
    TEST_ASSERT(lc_string_equal(back, 3, "ops", 3));
    bool done = wait_at_most(&ops_done, 1, 10 * OPS_IDLE_MS + 2000);
    stop_and_join(loop, &server);
    lc_socket_close(fd);
    lio_loop_counts counts = lio_loop_counts_of(loop);
    TEST_ASSERT(done);
    TEST_ASSERT_EQ(ops_results[0], 3);
    TEST_ASSERT_EQ(ops_results[1], 3);
    TEST_ASSERT_EQ(ops_results[2], 0);
    TEST_ASSERT_EQ(ops_results[3], -LC_ERR_TIMEDOUT);
    TEST_ASSERT_EQ(counts.ops_staged, lio_loop_ops);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

/* ===== <lightio/version.h>: the version and the feature macros =====
 *
 * lio_version() is the three version macros as one number. Each feature
 * macro of 0.1.0 is defined, as 0.1.0's number, 10099, and what it covers
 * is there, with the types it has here, so that a program that tests the
 * macro can use it: the names and types are checked as this file compiles,
 * the values as it runs. A macro keeps its value once its release is out.
 */

#if !defined(LIO_HAS_LOOP_ERROR) || !defined(LIO_HAS_LOOP_CREATE_EX) || \
    !defined(LIO_HAS_IDLE_LIMIT) || !defined(LIO_HAS_SLEEP_RESULT) ||   \
    !defined(LIO_HAS_WRITE_PARTIAL)
#error "<lightio/version.h> lacks a feature macro of lightio 0.1.0"
#endif

_Static_assert(__builtin_types_compatible_p(typeof(&lio_loop_error), int32_t (*)(const lio_loop *)),
               "LIO_HAS_LOOP_ERROR covers lio_loop_error");
_Static_assert(__builtin_types_compatible_p(typeof(&lio_loop_create_ex), lc_result_ptr (*)(void)),
               "LIO_HAS_LOOP_CREATE_EX covers lio_loop_create_ex");
_Static_assert(__builtin_types_compatible_p(typeof(&lio_loop_set_idle_limit), lc_result (*)(lio_loop *, int64_t)),
               "LIO_HAS_IDLE_LIMIT covers lio_loop_set_idle_limit");
_Static_assert(__builtin_types_compatible_p(typeof(&lio_loop_idle_limit), int64_t (*)(const lio_loop *)),
               "LIO_HAS_IDLE_LIMIT covers lio_loop_idle_limit");
_Static_assert(LIO_IDLE_LIMIT_DEFAULT_MS == 30000 && LIO_IDLE_LIMIT_MAX_MS == 86400000 &&
               LIO_NO_IDLE_LIMIT == INT64_MAX,
               "LIO_HAS_IDLE_LIMIT covers the idle limit's macros");
_Static_assert(__builtin_types_compatible_p(typeof(&lio_sleep), int32_t (*)(lio_stream *, int64_t)),
               "LIO_HAS_SLEEP_RESULT covers lio_sleep's int32_t");
_Static_assert(__builtin_types_compatible_p(typeof(&lio_write), int32_t (*)(lio_stream *, const void *, uint32_t)),
               "LIO_HAS_WRITE_PARTIAL covers lio_write");

static void test_lightio_version_and_feature_macros(void) {
    TEST_ASSERT_EQ(lio_version(), LIO_VERSION_MAJOR * 10000 + LIO_VERSION_MINOR * 100 + LIO_VERSION_PATCH);
    TEST_ASSERT_EQ(LIO_HAS_LOOP_ERROR, 10099);
    TEST_ASSERT_EQ(LIO_HAS_LOOP_CREATE_EX, 10099);
    TEST_ASSERT_EQ(LIO_HAS_IDLE_LIMIT, 10099);
    TEST_ASSERT_EQ(LIO_HAS_SLEEP_RESULT, 10099);
    TEST_ASSERT_EQ(LIO_HAS_WRITE_PARTIAL, 10099);
}

/* ===== main ===== */

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    lc_result_ptr probe = lc_async_ring_create(4);
    io_uring_available = lc_ptr_is_ok(probe);
    if (io_uring_available) lc_async_ring_destroy(probe.value);

    TEST_RUN(test_lightio_echo_roundtrip);
    TEST_RUN(test_lightio_sequential_reuse);
    TEST_RUN(test_lightio_concurrent_clients);
    TEST_RUN(test_lightio_handler_stack_alignment);
    TEST_RUN(test_lightio_handler_stack_overflow_faults);
    TEST_RUN(test_lightio_loop_create_ex);
    TEST_RUN(test_lightio_threaded_counts_its_workers);
    TEST_RUN(test_lightio_loop_fds);
    TEST_RUN(test_lightio_closed_eventfd_stops_the_loop);
    TEST_RUN(test_lightio_listener_error_kept_until_relisten);
    TEST_RUN(test_lightio_accepts_again_after_a_stop);
    TEST_RUN(test_lightio_port_binds_again_after_the_loop);
    TEST_RUN(test_lightio_one_listener_a_loop);
    TEST_RUN(test_lightio_handler_fp_mode_is_its_own);
    TEST_RUN(test_lightio_loop_create_with_every_key_taken);
    TEST_RUN(test_lightio_key_is_not_the_programs);
    TEST_RUN(test_lightio_loop_create_without_io_uring);
    TEST_RUN(test_lightio_sleep_returns_0_once_it_has_slept);
    TEST_RUN(test_lightio_write_refuses_a_count_above_int32_max);
    TEST_RUN(test_lightio_handler_runs_a_loop_of_its_own);
    TEST_RUN(test_lightio_idle_limit_is_set_within_its_range);
    TEST_RUN(test_lightio_idle_read_and_write_time_out);
    TEST_RUN(test_lightio_idle_limit_does_not_cut_a_sleep);
    TEST_RUN(test_lightio_a_wait_keeps_the_limit_it_began_with);
    TEST_RUN(test_lightio_threaded_workers_take_the_idle_limit);
    TEST_RUN(test_lightio_a_late_cancel_does_not_touch_the_next_request);
    TEST_RUN(test_lightio_completions_that_match_nothing_stop_the_program);
    TEST_RUN(test_lightio_enters_the_kernel_once_a_pass);
    TEST_RUN(test_lightio_its_ring_allows_what_it_submits);
    TEST_RUN(test_lightio_version_and_feature_macros);

    return test_main();
}
