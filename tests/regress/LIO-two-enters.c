/*
 * LIO-two-enters — a pass of the loop must enter the kernel once, to
 * submit and wait together.
 *
 * Each pass of the loop entered the kernel twice: once with io_uring_enter
 * to submit what its handlers had asked for, waiting for nothing, and once
 * more to wait for a completion. An echo of one connection made four
 * enters a round trip, two passes of two. Now a pass submits and waits in
 * one enter, with IORING_ENTER_GETEVENTS, and makes none when completions
 * are waiting already: the same echo makes two, one that submits the read
 * and waits for the client's bytes, and one that submits the echo's send,
 * which completes as it is submitted.
 *
 * The first test serves an echo whose handler installs a seccomp filter on
 * the loop's thread that refuses, with EPERM, each io_uring_enter that
 * does not wait or reap, whose flags lack IORING_ENTER_GETEVENTS, as an
 * enter only to submit has; then the client makes ROUND_TRIPS round trips.
 * Each must come back, within 2 s, and the loop must have no error once
 * stopped. With the defect, the loop's first enter to submit was refused,
 * and the run stopped with EPERM. It needs seccomp, which qemu-user lacks,
 * as it lacks io_uring, and skips where either is missing.
 *
 * The faultinject build adds a test that counts the io_uring_enter calls
 * of COUNTED_TRIPS round trips, with lightc's fault rules: a rule made to
 * fail the nth call fails one, and counts it, only once more than n - 1
 * calls have been made since it was armed, so rules past a quarter of
 * COUNTED_TRIPS calls, past a half, and so on up to six times it, each
 * failing one call with EINTR, which the loop waits out, bracket the
 * count. More than two and a quarter enters a round trip fails the test.
 * With the defect there were four.
 */

#include "test.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#ifdef LC_FAULTINJECT
#include <lightc/fault.h>
#endif
#include <lightc/socket.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>
#include "uring_fault.h"   /* uring_fault_works, and the filter's parts */

#define ROUND_TRIPS       200
#define COUNTED_TRIPS     1000
#define MESSAGE_BYTES     64
#define SO_RCVTIMEO_OPT   20      /* asm-generic, as on both arches */
#define UF_BPF_JSET_K     0x45    /* BPF_JMP | BPF_JSET | BPF_K */

static bool have_io_uring, have_filters;
#define NO_IO_URING "io_uring not available"
#define NO_FILTERS  "seccomp filters or io_uring not available"

static lio_loop *loop;
static bool filter_the_loop;               /* the first handler installs the filter */
static _Atomic(int32_t) filter_installed;  /* 1 installed, -1 refused */

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* Refuses with EPERM each io_uring_enter of the calling thread whose flags,
 * args[3], at 40 in struct seccomp_data, lack IORING_ENTER_GETEVENTS: one
 * that neither waits nor reaps. True if installed. */
static bool refuse_enters_that_do_not_wait(void) {
    static uf_bpf_insn filter[8];
    static uf_bpf_program program = { 8, filter };
    uf_bpf_insn f[8] = {
        { UF_BPF_LD_W_ABS, 0, 0, 4 },
        { UF_BPF_JEQ_K, 0, 5, UF_AUDIT_ARCH },
        { UF_BPF_LD_W_ABS, 0, 0, 0 },
        { UF_BPF_JEQ_K, 0, 3, (uint32_t)SYS_io_uring_enter },
        { UF_BPF_LD_W_ABS, 0, 0, 40 },
        { UF_BPF_JSET_K, 1, 0, 1 },          /* IORING_ENTER_GETEVENTS */
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ERRNO | LC_ERR_PERM },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ALLOW },
    };
    for (int i = 0; i < 8; i++) filter[i] = f[i];
    (void)lc_kernel_prctl(UF_PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0);
    return lc_kernel_seccomp(UF_SECCOMP_SET_MODE_FILTER, 0, &program) == 0;
}

static void echo(lio_stream *stream) {
    if (filter_the_loop && atomic_load(&filter_installed) == 0)
        atomic_store(&filter_installed, refuse_enters_that_do_not_wait() ? 1 : -1);
    char buf[4096];
    for (;;) {
        int32_t n = lio_read(stream, buf, sizeof buf);
        if (n <= 0) break;
        if (lio_write(stream, buf, (uint32_t)n) <= 0) break;
    }
}

static int32_t run_loop(void *arg) {
    (void)arg;
    lio_loop_run(loop);
    return 0;
}

/* The echo, listening on port 0 and run on *runner, and a client of it
 * whose receives wait 2 s at most: the client's socket, or -1. */
static int32_t echo_and_client(lc_thread *runner) {
    loop = lio_loop_create();
    if (!loop) return -1;
    lc_sysret listener = lc_kernel_open_file("/dev/null", O_RDONLY, 0);   /* the next fd */
    if (listener < 0) return -1;
    lc_kernel_close_file((int32_t)listener);
    if (lc_is_err(lio_tcp_serve(loop, 0, echo))) return -1;
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    if (lc_kernel_getsockname((int32_t)listener, &bound, &bound_length) != 0) return -1;
    if (lc_is_err(lc_thread_create(runner, run_loop, NULL))) return -1;
    lc_result client = lc_socket_connect_to(127, 0, 0, 1, lc_network_to_host_16(bound.port));
    if (lc_is_err(client)) return -1;
    struct { int64_t seconds, microseconds; } wait = { 2, 0 };
    if (lc_is_err(lc_socket_set_option((int32_t)client.value, LC_SOL_SOCKET, SO_RCVTIMEO_OPT, &wait,
                                       sizeof wait)))
        return -1;
    return (int32_t)client.value;
}

/* One round trip of MESSAGE_BYTES: whether they all came back */
static bool round_trip(int32_t fd) {
    static const char message[MESSAGE_BYTES] =
        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!";
    if (lc_is_err(lc_socket_send(fd, message, MESSAGE_BYTES))) return false;
    char back[MESSAGE_BYTES];
    size_t have = 0;
    while (have < MESSAGE_BYTES) {
        lc_result got = lc_socket_receive(fd, back + have, MESSAGE_BYTES - have);
        if (lc_is_err(got) || got.value <= 0) return false;
        have += (size_t)got.value;
    }
    return lc_string_equal(back, MESSAGE_BYTES, message, MESSAGE_BYTES);
}

static void stop_and_join(lc_thread *runner) {
    lio_loop_stop(loop);
    lc_thread_join(runner);
}

/* ===== Every enter of the loop's waits or reaps ===== */

static void test_every_enter_waits_too(void) {
    if (!have_filters) TEST_SKIP(NO_FILTERS);
    filter_the_loop = true;
    lc_thread runner;
    int32_t fd = echo_and_client(&runner);
    TEST_REQUIRE(fd >= 0);
    int32_t echoed = 0;
    for (int32_t i = 0; i < ROUND_TRIPS && round_trip(fd); i++) echoed++;
    lc_socket_close(fd);
    stop_and_join(&runner);
    int32_t error = lio_loop_error(loop);

    say("  ");
    lc_print_signed(TEST_FD, echoed);
    say(" round trips of ");
    lc_print_signed(TEST_FD, ROUND_TRIPS);
    say(" came back; the loop's error: ");
    say(error == 0 ? "none" : lc_error_name(error));
    lc_print_newline(TEST_FD);
    TEST_ASSERT_EQ(atomic_load(&filter_installed), 1);
    TEST_ASSERT_EQ(echoed, ROUND_TRIPS);
    TEST_ASSERT_EQ(error, 0);
    lio_loop_destroy(loop);
}

#ifdef LC_FAULTINJECT

/* ===== The enters of a round trip, counted ===== */

#define QUARTERS      24                  /* rules at 1/4 to 6 enters a round trip */
#define AT_MOST       9                   /* 2 1/4 enters a round trip */

static void test_two_enters_a_round_trip(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    lc_thread runner;
    int32_t fd = echo_and_client(&runner);
    TEST_REQUIRE(fd >= 0);
    TEST_REQUIRE(round_trip(fd));   /* the accept's, and the handler's start */

    int64_t rules[QUARTERS + 1];
    for (int32_t q = 1; q <= QUARTERS; q++) {
        lc_fault_rule past = { .nr = SYS_io_uring_enter, .nth = (uint32_t)(q * COUNTED_TRIPS / 4 + 1),
                               .count = 1, .error = LC_ERR_INTR };
        lc_result armed = lc_fault_arm(&past);
        TEST_REQUIRE_OK(armed);
        rules[q] = armed.value;
    }
    int32_t echoed = 0;
    for (int32_t i = 0; i < COUNTED_TRIPS && round_trip(fd); i++) echoed++;
    int32_t passed = 0;   /* the quarters of an enter a round trip that were reached */
    for (int32_t q = 1; q <= QUARTERS; q++) {
        if (lc_fault_hits(rules[q]) > 0) passed = q;
        lc_fault_disarm(rules[q]);
    }
    lc_socket_close(fd);
    stop_and_join(&runner);

    say("  ");
    lc_print_signed(TEST_FD, echoed);
    say(" round trips took more than ");
    lc_print_signed(TEST_FD, passed / 4);
    say(passed % 4 == 0 ? "" : passed % 4 == 1 ? " 1/4" : passed % 4 == 2 ? " 1/2" : " 3/4");
    say(" io_uring_enter a round trip");
    if (passed < QUARTERS) {
        say(", and no more than ");
        lc_print_signed(TEST_FD, (passed + 1) / 4);
        say((passed + 1) % 4 == 0 ? "" : (passed + 1) % 4 == 1 ? " 1/4" : (passed + 1) % 4 == 2 ? " 1/2" : " 3/4");
    }
    lc_print_newline(TEST_FD);
    TEST_ASSERT_EQ(echoed, COUNTED_TRIPS);
    TEST_ASSERT(passed < AT_MOST);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);
}

#endif /* LC_FAULTINJECT */

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    lc_result_ptr ring = lc_async_ring_create(4);
    have_io_uring = lc_ptr_is_ok(ring);
    if (have_io_uring) lc_async_ring_destroy(ring.value);
    have_filters = have_io_uring && uring_fault_works();

    TEST_RUN(test_every_enter_waits_too);
#ifdef LC_FAULTINJECT
    TEST_RUN(test_two_enters_a_round_trip);
#endif
    return test_main();
}
