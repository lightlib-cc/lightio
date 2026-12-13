/*
 * LIO-idle-slots — a connection whose peer sends and receives nothing must
 * give its slot back within the loop's idle limit.
 *
 * No wait of a handler had a bound: a peer that connected and sent
 * nothing held its slot for as long as it liked, and 1,024 such peers held
 * every slot of a loop, which then served nobody else. Each lio_read, and
 * each send of lio_write, now waits for its peer within the loop's idle
 * limit, 30 s unless the program sets another: past it, the loop cancels
 * the request, and the call gives -LC_ERR_TIMEDOUT.
 *
 * The first test sets a limit of IDLE_MS and fills the loop: 1,024
 * clients connect, in batches the backlog of 128 holds, and send nothing,
 * and each handler waits in lio_read. One more client connects and sends
 * a request, which the backlog holds as no slot is free. Its answer must
 * come within IDLE_MS and SLACK_MS of the request, and no sooner than
 * IDLE_MS after the first handler began to wait. Each silent handler's
 * read must then have given -LC_ERR_TIMEDOUT, after IDLE_MS or more, and
 * its client must see its connection closed. With the defect, the last
 * client's connection was closed at once, unserved, which its client saw
 * as a reset, and no silent handler ever returned.
 *
 * The second checks that a loop so full costs nothing while it waits: the
 * CPU time of the loop's thread over CPU_MS, with 1,024 silent clients and
 * one more in the backlog, and a limit far enough off, must be no more than
 * CPU_MARGIN_NS above that of the same loop, idle, with no connection,
 * over CPU_MS before.
 *
 * Each test needs 2,100 fds, a socket at each end of each connection and a
 * few, and raises RLIMIT_NOFILE's soft limit to that, up to the hard
 * limit, and skips where the hard limit is lower; each needs io_uring,
 * which qemu-user lacks, and skips there too. Each wait is bounded.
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
#define IDLE_MS           500     /* the first test's idle limit */
#define SLACK_MS          500     /* past it, for the last client's answer */
#define CPU_IDLE_MS       5000    /* the second test's, beyond what it waits */
#define CPU_MS            1000
#define CPU_MARGIN_NS     10000000   /* 10 ms of CPU in CPU_MS */
#define RLIMIT_NOFILE_RES 7
#define SO_RCVTIMEO_OPT   20      /* asm-generic, as on both arches */
#define MS                1000000

static bool have_io_uring;
#define NO_IO_URING "io_uring not available"
#define NO_ROOM "RLIMIT_NOFILE's hard limit is below the 2,100 fds the test needs"

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static void say_number(const char *text, int64_t value) {
    say(text);
    lc_print_signed(TEST_FD, value);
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

/* ===== The loop, its handler and its clients ===== */

static lio_loop *loop;
static lc_thread runner;
static int32_t runner_tid;
static _Atomic(int32_t) started;    /* handlers started */
static _Atomic(int32_t) returned;   /* handlers returned */
static int32_t results[SLOTS + 1];  /* each handler's read, in the order they started */
static int64_t waited[SLOTS + 1];   /* and how long it took, in ns */
static _Atomic(int64_t) first_began; /* when the first began to wait */

/* Reads its client's request, and answers it with "ok". */
static void answer_or_time_out(lio_stream *stream) {
    int32_t i = atomic_fetch_add(&started, 1);
    int64_t began = lc_time_now_monotonic();
    if (i == 0) atomic_store(&first_began, began);
    char buf[16];
    int32_t n = lio_read(stream, buf, sizeof buf);
    if (i <= SLOTS) {
        results[i] = n;
        waited[i] = lc_time_now_monotonic() - began;
    }
    if (n > 0) (void)lio_write(stream, "ok", 2);
    atomic_fetch_add(&returned, 1);
}

static int32_t run_loop(void *arg) {
    (void)arg;
    lio_loop_run(loop);
    return 0;
}

/* A loop with idle_ms, listening on port 0 and run on runner; its port, or
 * 0. */
static uint16_t serve(int64_t idle_ms) {
    loop = lio_loop_create();
    if (!loop) return 0;
    if (lc_is_err(lio_loop_set_idle_limit(loop, idle_ms))) return 0;
    lc_sysret listener = lc_kernel_open_file("/dev/null", O_RDONLY, 0);   /* the next fd */
    if (listener < 0) return 0;
    lc_kernel_close_file((int32_t)listener);
    if (lc_is_err(lio_tcp_serve(loop, 0, answer_or_time_out))) return 0;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname((int32_t)listener, &bound, &bound_length) != 0) return 0;
    lc_result made = lc_thread_create(&runner, run_loop, NULL);
    if (lc_is_err(made)) return 0;
    runner_tid = (int32_t)made.value;
    return lc_network_to_host_16(bound.port);
}

/* Waits for *value to reach at_least, wait_ms at most. */
static bool wait_for(_Atomic(int32_t) *value, int32_t at_least, int32_t wait_ms) {
    for (int32_t i = 0; i < wait_ms && atomic_load(value) < at_least; i++)
        lc_time_sleep_milliseconds(1);
    return atomic_load(value) >= at_least;
}

static int32_t silent[SLOTS];

/* Connects SLOTS clients that send nothing, and waits for each handler to
 * start. */
static bool fill(uint16_t port) {
    for (int32_t i = 0; i < SLOTS; i++) {
        lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
        if (lc_is_err(c)) return false;
        silent[i] = (int32_t)c.value;
        if (i % BATCH == BATCH - 1 && !wait_for(&started, i + 1, STARTED_MS)) return false;
    }
    return true;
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

/* ===== The next client is answered within the idle limit ===== */

static void test_the_next_client_is_answered_within_the_idle_limit(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    if (!room_for_the_fds()) TEST_SKIP(NO_ROOM);
    uint16_t port = serve(IDLE_MS);
    TEST_REQUIRE_NEQ(port, 0);
    TEST_REQUIRE(fill(port));

    lc_result last = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(last);
    int32_t fd = (int32_t)last.value;
    int64_t asked = lc_time_now_monotonic();
    TEST_REQUIRE_OK(lc_socket_send(fd, "hi", 2));
    char reply[16];
    int64_t got = receive_within(fd, reply, sizeof reply, IDLE_MS + 2000);
    int64_t answered = lc_time_now_monotonic();
    if (got > 0) say_number("  the next client was answered after ", (answered - asked) / MS);
    else if (got == 0) say("  the next client's connection was closed, unserved, after ");
    else say("  the next client got no answer after ");
    if (got <= 0) lc_print_signed(TEST_FD, (answered - asked) / MS);
    say_number(" ms, and ", (answered - atomic_load(&first_began)) / MS);
    say(" ms after the first silent client's wait began\n");
    TEST_ASSERT_EQ(got, 2);
    TEST_ASSERT(got == 2 && lc_string_equal(reply, 2, "ok", 2));
    TEST_ASSERT(answered - asked <= (int64_t)(IDLE_MS + SLACK_MS) * MS);   /* within the limit */
    TEST_ASSERT(answered - atomic_load(&first_began) >= (int64_t)IDLE_MS * MS);          /* and none was cut early */

    /* Every silent handler timed out, none early, and its client sees the
     * end of its connection */
    bool all = wait_for(&returned, SLOTS + 1, IDLE_MS + 2000);
    int32_t timed_out = 0, early = 0;
    for (int32_t i = 0; i < SLOTS; i++) {
        if (results[i] != -LC_ERR_TIMEDOUT) continue;
        timed_out++;
        if (waited[i] < (int64_t)IDLE_MS * MS) early++;
    }
    say_number("  ", atomic_load(&returned));
    say_number(" handlers returned; of the 1,024 silent ones, ", timed_out);
    say_number(" timed out, ", early);
    say(" of them early\n");
    TEST_ASSERT(all);
    TEST_ASSERT_EQ(timed_out, SLOTS);
    TEST_ASSERT_EQ(early, 0);
    TEST_ASSERT_EQ(results[SLOTS], 2);   /* the next client's request */
    TEST_ASSERT_EQ(receive_within(silent[0], reply, sizeof reply, 1000), 0);
    TEST_ASSERT_EQ(receive_within(silent[SLOTS - 1], reply, sizeof reply, 1000), 0);

    lio_loop_stop(loop);
    lc_thread_join(&runner);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

/* ===== A full loop waits as an idle one does ===== */

/* The CPU time of the thread tid, in ns, by its CPU-time clock: the one
 * glibc's pthread_getcpuclockid makes, ~tid << 3 with CPUCLOCK_SCHED (2)
 * and CPUCLOCK_PERTHREAD (4). -1 when it cannot be read. */
static int64_t thread_cpu_ns(int32_t tid) {
    int32_t clock = (int32_t)(~(uint32_t)tid << 3 | 6u);
    lc_timespec ts;
    if (lc_kernel_get_clock(clock, &ts) != 0) return -1;
    return ts.seconds * 1000000000 + ts.nanoseconds;
}

/* The loop's thread's CPU time over CPU_MS, or -1. */
static int64_t cpu_over_a_while(void) {
    int64_t before = thread_cpu_ns(runner_tid);
    lc_time_sleep_milliseconds(CPU_MS);
    int64_t after = thread_cpu_ns(runner_tid);
    return before < 0 || after < 0 ? -1 : after - before;
}

static void test_a_full_loop_waits_as_an_idle_one_does(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    if (!room_for_the_fds()) TEST_SKIP(NO_ROOM);
    uint16_t port = serve(CPU_IDLE_MS);
    TEST_REQUIRE_NEQ(port, 0);
    lc_time_sleep_milliseconds(100);   /* the loop waits, idle */
    int64_t idle = cpu_over_a_while();
    TEST_REQUIRE(idle >= 0);

    int64_t filled_at = lc_time_now_monotonic();
    TEST_REQUIRE(fill(port));
    lc_result last = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(last);
    TEST_REQUIRE_OK(lc_socket_send((int32_t)last.value, "hi", 2));
    lc_time_sleep_milliseconds(100);   /* the loop waits, full */
    int64_t full = cpu_over_a_while();
    bool in_time = lc_time_now_monotonic() - filled_at < (int64_t)CPU_IDLE_MS * MS;
    TEST_REQUIRE(full >= 0);

    say_number("  the loop's thread used ", idle / 1000);
    say_number(" us of CPU in 1 s idle, and ", full / 1000);
    say(" us full, with one more client waiting\n");
    TEST_ASSERT(in_time);                            /* no deadline came meanwhile */
    TEST_ASSERT_EQ(atomic_load(&started), SLOTS);    /* the last client was not taken */
    TEST_ASSERT(full <= idle + CPU_MARGIN_NS);

    lio_loop_stop(loop);
    lc_thread_join(&runner);
    lio_loop_destroy(loop);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    lc_result_ptr ring = lc_async_ring_create(4);
    have_io_uring = lc_ptr_is_ok(ring);
    if (have_io_uring) lc_async_ring_destroy(ring.value);
    TEST_RUN(test_the_next_client_is_answered_within_the_idle_limit);
    TEST_RUN(test_a_full_loop_waits_as_an_idle_one_does);
    return test_main();
}
