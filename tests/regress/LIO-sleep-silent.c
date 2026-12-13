/*
 * LIO-sleep-silent — lio_sleep must say when it has not slept.
 *
 * lio_sleep returned nothing. A negative time made a timespec the kernel
 * refused, and a timeout that could not be queued, the ring's submission
 * queue being full after a flush, was not queued at all: either way it
 * returned at once, as if it had slept, and a loop that slept until
 * something changed went round at full CPU. It now returns 0 once the time
 * has passed, -EINVAL for a negative time, before it queues anything, and
 * the error of the submission for a timeout it could not queue.
 *
 * The first test sleeps for negative times, from -1 ms down to INT64_MIN,
 * and each must give -EINVAL. The second fills the submission queue: 520
 * handlers, more than its 512 entries, wait in lio_read, and the last one
 * to start installs a seccomp filter on the loop's thread that fails each
 * io_uring_enter that submits with EAGAIN, as the kernel does when it
 * cannot take more. Then each client sends a byte, and each handler that
 * wakes sleeps: the first sleeps' timeouts fill the queue, which no flush
 * empties, and each later sleep must give -EAGAIN at once. The filter
 * needs 1,100 fds, and seccomp, which qemu-user lacks, as it lacks
 * io_uring; the second test skips where either is missing. Each test waits
 * for its handlers 2 s at most. With the defect, which returned nothing,
 * no sleep said it had not slept.
 */

#include "test.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/socket.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>
#include "uring_fault.h"   /* in_child, uf_install_allow_all, and the filter's parts */

#define WAIT_MS        2000
#define CONNECTIONS    520     /* more than the 512 entries of lightio's ring */
#define BATCH          64      /* connections at a time, within the backlog of 128 */
#define FDS_NEEDED     1100    /* a socket at each end of each connection, and a few */
#define RLIMIT_NOFILE_RES 7

static bool have_io_uring;
#define NO_IO_URING "io_uring not available"

static lio_loop *loop;

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static int32_t run_loop(void *arg) {
    (void)arg;
    lio_loop_run(loop);
    return 0;
}

/* A loop listening on port 0 with handler, run on *runner; its port, or 0. */
static uint16_t serve_on_a_thread(lio_handler handler, lc_thread *runner) {
    loop = lio_loop_create();
    if (!loop) return 0;
    lc_sysret listener = lc_kernel_open_file("/dev/null", O_RDONLY, 0);   /* the next fd */
    if (listener < 0) return 0;
    lc_kernel_close_file((int32_t)listener);
    if (lc_is_err(lio_tcp_serve(loop, 0, handler))) return 0;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname((int32_t)listener, &bound, &bound_length) != 0) return 0;
    if (lc_is_err(lc_thread_create(runner, run_loop, NULL))) return 0;
    return lc_network_to_host_16(bound.port);
}

/* Waits for *value to reach at_least, WAIT_MS at most. */
static bool wait_for(_Atomic(int32_t) *value, int32_t at_least) {
    for (int32_t i = 0; i < WAIT_MS && atomic_load(value) < at_least; i++)
        lc_time_sleep_milliseconds(1);
    return atomic_load(value) >= at_least;
}

/* ===== A negative time ===== */

static const int64_t negative[] = { -1, -999, -1000, -1500, INT64_MIN };
#define NEGATIVE_COUNT (int32_t)(sizeof negative / sizeof negative[0])

static int32_t negative_results[NEGATIVE_COUNT];
static _Atomic(int32_t) negative_done;

static void sleep_for_negative_times(lio_stream *stream) {
    for (int32_t i = 0; i < NEGATIVE_COUNT; i++) negative_results[i] = lio_sleep(stream, negative[i]);
    atomic_store(&negative_done, 1);
}

static void test_negative_time(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    lc_thread runner;
    uint16_t port = serve_on_a_thread(sleep_for_negative_times, &runner);
    TEST_REQUIRE_NEQ(port, 0);
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
    TEST_REQUIRE_OK(c);
    TEST_REQUIRE(wait_for(&negative_done, 1));
    for (int32_t i = 0; i < NEGATIVE_COUNT; i++) {
        say("  lio_sleep of ");
        lc_print_signed(TEST_FD, negative[i]);
        say(" ms gave ");
        lc_print_signed(TEST_FD, negative_results[i]);
        lc_print_newline(TEST_FD);
        TEST_ASSERT_EQ(negative_results[i], -LC_ERR_INVAL);
    }
    lc_socket_close((int32_t)c.value);
    lio_loop_stop(loop);
    lc_thread_join(&runner);
    lio_loop_destroy(loop);
}

/* ===== A timeout that cannot be queued ===== */

/* Fails with EAGAIN each io_uring_enter of the calling thread that submits
 * SQEs, its to_submit, the low half of args[1], at offset 24 of struct
 * seccomp_data, being other than 0: every flush, and every wait that
 * offers SQEs the kernel has not taken. A wait that offers none passes,
 * but the loop's always does once the filter is on. True if installed. */
static bool refuse_every_submission(void) {
    static uf_bpf_insn filter[8];
    static uf_bpf_program program = { 8, filter };
    uf_bpf_insn f[8] = {
        { UF_BPF_LD_W_ABS, 0, 0, 4 },                               /* arch */
        { UF_BPF_JEQ_K, 0, 5, UF_AUDIT_ARCH },
        { UF_BPF_LD_W_ABS, 0, 0, 0 },                               /* nr */
        { UF_BPF_JEQ_K, 0, 3, (uint32_t)SYS_io_uring_enter },
        { UF_BPF_LD_W_ABS, 0, 0, 24 },                              /* to_submit */
        { UF_BPF_JEQ_K, 1, 0, 0 },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ERRNO | LC_ERR_AGAIN },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ALLOW },
    };
    for (int i = 0; i < 8; i++) filter[i] = f[i];
    (void)lc_kernel_prctl(UF_PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0);
    return lc_kernel_seccomp(UF_SECCOMP_SET_MODE_FILTER, 0, &program) == 0;
}

static _Atomic(int32_t) started;    /* handlers started */
static _Atomic(int32_t) filtered;   /* 1 once the filter is on, -1 if it could not be */
static _Atomic(int32_t) returned;   /* sleeps that returned */
static int32_t sleep_results[CONNECTIONS];

/* Each waits for its client's byte, then sleeps 10 s, which only a sleep
 * that has not slept returns from here. The last to start installs the
 * filter, on the loop's thread, which runs every handler: each read before
 * it has gone to the kernel, as the loop flushes each pass. */
static void sleep_after_a_byte(lio_stream *stream) {
    if (atomic_fetch_add(&started, 1) == CONNECTIONS - 1)
        atomic_store(&filtered, refuse_every_submission() ? 1 : -1);
    char byte;
    if (lio_read(stream, &byte, 1) != 1) return;
    int32_t result = lio_sleep(stream, 10000);
    int32_t at = atomic_load(&returned);
    sleep_results[at] = result;
    atomic_store(&returned, at + 1);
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

static int32_t clients[CONNECTIONS];

static void test_timeout_that_cannot_be_queued(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    if (in_child(uf_install_allow_all, 3) != 0)
        TEST_SKIP("seccomp filters do not work here: qemu-user does not implement them");
    if (!room_for_the_fds()) TEST_SKIP("RLIMIT_NOFILE's hard limit is below the 1,100 fds the test needs");

    lc_thread runner;
    uint16_t port = serve_on_a_thread(sleep_after_a_byte, &runner);
    TEST_REQUIRE_NEQ(port, 0);
    for (int32_t i = 0; i < CONNECTIONS; i++) {
        lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
        TEST_REQUIRE_OK(c);
        clients[i] = (int32_t)c.value;
        if (i % BATCH == BATCH - 1) TEST_REQUIRE(wait_for(&started, i + 1));
    }
    for (int32_t i = 0; i < WAIT_MS && atomic_load(&filtered) == 0; i++) lc_time_sleep_milliseconds(1);
    TEST_REQUIRE_EQ(atomic_load(&filtered), 1);   /* the filter is on */

    for (int32_t i = 0; i < CONNECTIONS - 1; i++) TEST_REQUIRE_OK(lc_socket_send(clients[i], "x", 1));
    bool any = wait_for(&returned, 1);
    lc_time_sleep_milliseconds(200);   /* for the rest that return */
    int32_t count = atomic_load(&returned);
    int32_t refused = 0;
    for (int32_t i = 0; i < count; i++)
        if (sleep_results[i] == -LC_ERR_AGAIN) refused++;
    say("  ");
    lc_print_signed(TEST_FD, count);
    say(" of ");
    lc_print_signed(TEST_FD, CONNECTIONS - 1);
    say(" sleeps returned at once, ");
    lc_print_signed(TEST_FD, refused);
    say(" of them with -EAGAIN\n");
    TEST_ASSERT(any);                   /* the queue did fill */
    TEST_ASSERT_EQ(refused, count);     /* each said it had not slept */
    /* The loop spins on its refused enters until the test's process ends */
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    lc_result_ptr ring = lc_async_ring_create(4);
    have_io_uring = lc_ptr_is_ok(ring);
    if (have_io_uring) lc_async_ring_destroy(ring.value);
    TEST_RUN(test_negative_time);
    TEST_RUN(test_timeout_that_cannot_be_queued);
    return test_main();
}
