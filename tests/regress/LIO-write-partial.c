/*
 * LIO-write-partial — a write whose send fails after some bytes went must
 * report how many went.
 *
 * lio_write sends until every byte has gone, a send at a time, and a send
 * that failed returned its error, though earlier sends of the same write
 * had sent bytes: the caller lost their count, where a send that could not
 * be queued returned it. A send that fails, or takes nothing, after some
 * bytes went now ends the write with their count, and the header says so.
 *
 * A handler writes INT32_MAX bytes, the most a write takes, from a mapping
 * of zero pages that may only be read, to a client that reads nothing: the
 * sockets' buffers take a few MiB and the next send waits. Once the
 * client's socket holds bytes it resets the connection, closing with
 * unread bytes and SO_LINGER 0, and the waiting send fails. The write must
 * give the count of the bytes sent before, more than 0 and fewer than
 * INT32_MAX. The loop runs on a thread of its own, and the test waits for
 * each step 2 s at most. With the defect the write gave -ECONNRESET or
 * -EPIPE. The program needs io_uring, which qemu-user lacks, and skips
 * there.
 */

#include "test.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/socket.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define WAIT_MS           2000
#define MAP_NORESERVE_OPT 0x4000   /* <linux/mman.h>, as on both arches */
#define SO_LINGER_OPT     13       /* asm-generic, as on both arches */
#define FIONREAD_OPT      0x541B   /* SIOCINQ, the bytes a socket holds to read */

static bool have_io_uring;
#define NO_IO_URING "io_uring not available"

static const uint8_t *zeros;   /* INT32_MAX bytes, read only */
static lio_loop *loop;
static int32_t written;
static _Atomic(int32_t) done;

static void write_until_reset(lio_stream *stream) {
    written = lio_write(stream, zeros, INT32_MAX);
    atomic_store(&done, 1);
}

static int32_t run_loop(void *arg) {
    (void)arg;
    lio_loop_run(loop);
    return 0;
}

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* The bytes the client's socket holds to read, or -1 */
static int32_t unread(int32_t fd) {
    int32_t count = 0;
    return lc_kernel_device_control(fd, FIONREAD_OPT, &count) == 0 ? count : -1;
}

static void test_count_sent_before_a_reset(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    void *mapped = lc_kernel_map_memory(NULL, INT32_MAX, PROT_READ,
                                        MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE_OPT, -1, 0);
    TEST_REQUIRE(mapped != MAP_FAILED);
    zeros = mapped;

    loop = lio_loop_create();
    TEST_REQUIRE_NOT_NULL(loop);
    lc_sysret listener = lc_kernel_open_file("/dev/null", O_RDONLY, 0);   /* the next fd */
    TEST_REQUIRE(listener >= 0);
    lc_kernel_close_file((int32_t)listener);
    TEST_REQUIRE_OK(lio_tcp_serve(loop, 0, write_until_reset));
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    TEST_REQUIRE(lc_kernel_getsockname((int32_t)listener, &bound, &bound_length) == 0);
    lc_thread runner;
    TEST_REQUIRE_OK(lc_thread_create(&runner, run_loop, NULL));

    lc_result c = lc_socket_connect_to(127, 0, 0, 1, lc_network_to_host_16(bound.port));
    TEST_REQUIRE_OK(c);
    int32_t client = (int32_t)c.value;
    int32_t held = 0;
    for (int32_t i = 0; i < WAIT_MS && (held = unread(client)) <= 0; i++) lc_time_sleep_milliseconds(1);
    say("  the client holds ");
    lc_print_signed(TEST_FD, held);
    say(" bytes, and resets the connection\n");
    TEST_REQUIRE(held > 0);
    TEST_REQUIRE(!atomic_load(&done));   /* the write waits for room */

    struct { int32_t onoff, seconds; } linger = { 1, 0 };
    TEST_ASSERT_OK(lc_socket_set_option(client, LC_SOL_SOCKET, SO_LINGER_OPT, &linger, sizeof linger));
    lc_socket_close(client);
    for (int32_t i = 0; i < WAIT_MS && !atomic_load(&done); i++) lc_time_sleep_milliseconds(1);
    TEST_REQUIRE(atomic_load(&done));

    say("  lio_write gave ");
    if (written < 0) {
        say("-");
        say(lc_error_name(-written));
    } else {
        lc_print_signed(TEST_FD, written);
    }
    lc_print_newline(TEST_FD);
    TEST_ASSERT(written > 0);          /* the bytes that went, not the error */
    TEST_ASSERT(written < INT32_MAX);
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
    TEST_RUN(test_count_sent_before_a_reset);
    return test_main();
}
