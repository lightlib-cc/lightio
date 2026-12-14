/*
 * LIO-accept-at-full — a loop with every slot taken must leave a new
 * connection waiting in the listener's backlog, and serve it once a slot
 * frees.
 *
 * A loop serves 1,024 connections at once, a slot each, and kept an
 * accept in flight whatever it held: with every slot taken, the accept
 * still took the next connection, found no slot for it, and closed it,
 * unserved, as many times as connections came. A loop now arms its accept
 * only while it has a slot free, so a connection that comes while none is
 * waits in the backlog, which the kernel keeps for the listener, and the
 * pass after a slot frees accepts it.
 *
 * The test fills a loop: 1,024 clients connect, in batches the backlog of
 * 128 holds, and each handler waits in lio_read for its client. One more
 * client connects and sends a request. For WAIT_MS it must get nothing,
 * neither an answer nor the end of its connection, and no handler may have
 * started for it. Then one of the first clients sends the byte that ends
 * its handler, and the last client must get its answer within ANSWER_MS.
 * The loop's idle limit is the default, 30 s, which nothing here reaches.
 * With the defect, the last client's connection was closed at once,
 * unserved, with its request unread, and its receive got a reset. The
 * test needs 2,100 fds, a socket at each end of each connection and a
 * few, and raises RLIMIT_NOFILE's soft limit to that, up to the hard
 * limit, and skips where the hard limit is lower; it needs io_uring, which
 * qemu-user lacks, and skips there too.
 */

#include "test.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/socket.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define SLOTS             1024    /* a loop's connections, as <lightio/lightio.h> says */
#define BATCH             64      /* connections at a time, within the backlog of 128 */
#define FDS_NEEDED        2100
#define STARTED_MS        2000    /* for each batch's handlers to start */
#define WAIT_MS           300     /* the last client gets nothing for this long */
#define ANSWER_MS         2000    /* and then its answer within this */
#define RLIMIT_NOFILE_RES 7
#define SO_RCVTIMEO_OPT   20      /* asm-generic, as on both arches */

static bool have_io_uring;
#define NO_IO_URING "io_uring not available"

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* Raises RLIMIT_NOFILE's soft limit to FDS_NEEDED; false if the hard limit
 * is lower. */
static bool room_for_the_fds(void) {
    uint64_t limit[2];   /* struct rlimit: the soft limit, then the hard */
    if (lc_syscall4(SYS_prlimit64, 0, RLIMIT_NOFILE_RES, 0, (int64_t)limit) != 0) return false;
    if (limit[0] >= FDS_NEEDED) return true;
    if (limit[1] < FDS_NEEDED) return false;
    limit[0] = FDS_NEEDED;
    return lc_syscall4(SYS_prlimit64, 0, RLIMIT_NOFILE_RES, (int64_t)limit, 0) == 0;
}

static lio_loop *loop;
static _Atomic(int32_t) started;    /* handlers started */
static _Atomic(int32_t) answered;   /* requests answered */

/* Waits for its client's first bytes: "x" ends it, anything else gets
 * "ok". */
static void hold_or_answer(lio_stream *stream) {
    atomic_fetch_add(&started, 1);
    char buf[16];
    int32_t n = lio_read(stream, buf, sizeof buf);
    if (n <= 0 || lc_string_equal(buf, (size_t)n, "x", 1)) return;
    if (lio_write(stream, "ok", 2) == 2) atomic_fetch_add(&answered, 1);
}

static int32_t run_loop(void *arg) {
    (void)arg;
    lio_loop_run(loop);
    return 0;
}

/* Waits for *value to reach at_least, STARTED_MS at most. */
static bool wait_for(_Atomic(int32_t) *value, int32_t at_least) {
    for (int32_t i = 0; i < STARTED_MS && atomic_load(value) < at_least; i++)
        lc_time_sleep_milliseconds(1);
    return atomic_load(value) >= at_least;
}

/* A receive on fd that waits wait_ms at most: its bytes, 0 for the end of
 * the connection, or the error, negative, -EAGAIN when nothing came. */
static int64_t receive_within(int32_t fd, char *buf, size_t size, int64_t wait_ms) {
    struct { int64_t seconds, microseconds; } wait = { wait_ms / 1000, (wait_ms % 1000) * 1000 };
    if (lc_is_err(lc_socket_set_option(fd, LC_SOL_SOCKET, SO_RCVTIMEO_OPT, &wait, sizeof wait)))
        return -LC_ERR_INVAL;
    lc_result got;
    do got = lc_socket_receive(fd, buf, size);
    while (got.error == LC_ERR_INTR);
    return lc_is_ok(got) ? got.value : -(int64_t)got.error;
}

static void say_received(const char *what, int64_t got) {
    say(what);
    if (got == 0) say("the end of the connection, unserved");
    else if (got == -LC_ERR_AGAIN) say("nothing");
    else if (got < 0) say(lc_error_name((int32_t)-got));
    else { lc_print_signed(TEST_FD, got); say(" bytes"); }
    lc_print_newline(TEST_FD);
}

static int32_t holders[SLOTS];

static void test_a_connection_at_the_cap_waits_and_is_served(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    if (!room_for_the_fds()) TEST_SKIP("RLIMIT_NOFILE's hard limit is below the 2,100 fds the test needs");

    loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    lc_sysret listener = lc_kernel_open_file("/dev/null", O_RDONLY, 0);   /* the next fd */
    TEST_REQUIRE(listener >= 0);
    lc_kernel_close_file((int32_t)listener);
    TEST_REQUIRE_OK(lio_tcp_serve(loop, 0, hold_or_answer));
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    TEST_REQUIRE(lc_kernel_getsockname((int32_t)listener, &bound, &bound_length) == 0);
    uint16_t port = lc_network_to_host_16(bound.port);
    lc_thread runner;
    TEST_REQUIRE_OK(lc_thread_create(&runner, run_loop, NULL));

    /* Every slot, each handler waiting for its client */
    for (int32_t i = 0; i < SLOTS; i++) {
        lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
        TEST_REQUIRE_OK(c);
        holders[i] = (int32_t)c.value;
        if (i % BATCH == BATCH - 1) TEST_REQUIRE(wait_for(&started, i + 1));
    }

    /* One more, which the backlog holds */
    lc_result last = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(last);
    int32_t fd = (int32_t)last.value;
    TEST_REQUIRE_OK(lc_socket_send(fd, "hi", 2));
    char reply[16];
    int64_t early = receive_within(fd, reply, sizeof reply, WAIT_MS);
    int32_t started_then = atomic_load(&started);
    say_received("  at the cap, for 300 ms the last client got ", early);
    TEST_ASSERT_EQ(early, -LC_ERR_AGAIN);         /* neither an answer nor the end */
    TEST_ASSERT_EQ(started_then, SLOTS);          /* and no handler for it */

    /* A slot frees, and the last client is served */
    TEST_REQUIRE_OK(lc_socket_send(holders[0], "x", 1));
    int64_t got = receive_within(fd, reply, sizeof reply, ANSWER_MS);
    say_received("  once a slot freed, it got ", got);
    TEST_ASSERT_EQ(got, 2);
    TEST_ASSERT(got == 2 && lc_string_equal(reply, 2, "ok", 2));
    /* The handler counts its answer once lio_write returns, in a pass of
     * the loop after the one whose send the client has already read: wait
     * for the count, as for started */
    TEST_ASSERT(wait_for(&answered, 1));
    TEST_ASSERT_EQ(atomic_load(&answered), 1);
    TEST_ASSERT_EQ(atomic_load(&started), SLOTS + 1);

    lio_loop_stop(loop);
    lc_thread_join(&runner);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    lc_result_ptr ring = lc_async_ring_create(4);
    have_io_uring = lc_ptr_is_ok(ring);
    if (have_io_uring) lc_async_ring_destroy(ring.value);
    TEST_RUN(test_a_connection_at_the_cap_waits_and_is_served);
    return test_main();
}
