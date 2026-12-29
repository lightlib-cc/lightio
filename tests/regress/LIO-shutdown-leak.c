/*
 * LIO-shutdown-leak — the end of a loop must release every connection it
 * still holds.
 *
 * lio_loop_run_threaded freed each worker's loop after the join with no
 * thought for its connections: the socket and the 64 KiB stack of every
 * slot still open stayed, for the life of the process, and lio_loop_destroy
 * unmapped the stacks of the loop's own but never closed their sockets. Now
 * both end a loop with one teardown, which closes the socket of every slot
 * that is not free and unmaps its stack, once nothing is in flight: the
 * run's end cancels and reaps what is, and the teardown what it left.
 *
 * Each test serves CLIENTS connections on port 0, each echoed once, so that
 * the loop has taken it, and then waiting in lio_read, and stops the loop
 * with all of them open: one runs lio_loop_run_threaded(loop, WORKERS),
 * then lio_loop_destroy, and the other lio_loop_run, then lio_loop_destroy.
 * Each client must then see its connection closed, within CLOSED_MS, and
 * the process must hold the fds it held before the loop was made, by
 * /proc/self/fd, and its VmSize, by /proc/self/status; and, as lw1.c, the
 * review's repro, checked, the same once lio_loop_run_threaded has returned
 * as before the call. The heap keeps up to 16 freed large blocks for
 * reuse, a loop's among them, so a first round of the same calls fills it,
 * and the counts are those around the second. With the defect, every
 * connection stayed open, its socket and, for the threaded loop, its stack
 * kept. The program needs io_uring, which qemu-user lacks, and skips there.
 *
 * A.6: the same two in lio_run's API, which has no listener of its own yet:
 * the test accepts the CLIENTS connections, and the tasks of WORKERS runs,
 * each on a thread of its own, or of one run, adopt them; each task reads
 * its client's ping, then waits in a second read, and a task of each run
 * ends the run (src/task.h's lio_run_end_now, A.9's stop to come) once the
 * test says so. Each reader must resume with LC_ERR_CANCELED, its read cut
 * and reaped, close its handle and end; each run return 0, with no task
 * given up; each client see its connection closed within CLOSED_MS; and
 * the process hold the fds and the VmSize it held before, around a second
 * round. These need lio_run's io_uring (Linux 6.1), and skip without it.
 *
 * These two measure the process once lightc's heap has given back what it
 * keeps for reuse (lc_heap_collect, then lc_heap_trim(0)). A first round
 * does not settle that for them as it does above: WORKERS runs free their
 * tables at once, on a thread each, and which of those mappings the
 * large-block cache then holds, and which of them a later, smaller request
 * took and cut, depends on the order the threads came in. A round with no
 * leak left the process up to 768 kB larger than the one before it, or
 * 288 kB smaller. With the heap's own share given back, what is left is
 * what the runs still have mapped, and that must be nothing.
 */

#include "test.h"
#include "../../src/task.h"
#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/heap.h>
#include <lightc/io.h>
#include <lightc/socket.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define WORKERS          4
#define CLIENTS          8
#define SO_RCVTIMEO_OPT  20       /* asm-generic, as on both arches */
#define MSG_DONTWAIT_OPT 0x40
#define REPLY_WAIT_MS    2000
#define CLOSED_MS        500

static bool have_io_uring;
#define NO_IO_URING "io_uring not available"

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static void say_number(const char *text, int64_t value) {
    say(text);
    lc_print_signed(TEST_FD, value);
}

/* ===== What the process holds ===== */

typedef struct {
    int32_t fds;      /* entries of /proc/self/fd, less the listing's own */
    int64_t vm_kb;    /* VmSize, in kB */
} held;

static int32_t count_fds(void) {
    lc_directory dir;
    if (lc_is_err(lc_directory_open(&dir, "/proc/self/fd"))) return -1;
    int32_t count = 0;
    lc_directory_entry entry;
    while (lc_directory_next(&dir, &entry))
        if (entry.name[0] != '.') count++;
    int32_t error = dir.error;
    lc_directory_close(&dir);
    return error == 0 ? count - 1 : -1;
}

static int64_t vm_size_kb(void) {
    static char text[8192];
    lc_sysret fd = lc_kernel_open_file("/proc/self/status", O_RDONLY, 0);
    if (fd < 0) return -1;
    lc_sysret n = lc_kernel_read_all((int32_t)fd, text, sizeof text - 1);
    lc_kernel_close_file((int32_t)fd);
    for (lc_sysret i = 0; i + 7 < n; i++) {
        if ((i > 0 && text[i - 1] != '\n') || !lc_string_equal(text + i, 7, "VmSize:", 7)) continue;
        int64_t kb = 0;
        lc_sysret j = i + 7;
        while (j < n && (text[j] == ' ' || text[j] == '\t')) j++;
        while (j < n && text[j] >= '0' && text[j] <= '9') kb = kb * 10 + (text[j++] - '0');
        return kb;
    }
    return -1;
}

static held measure(void) {
    held now = { count_fds(), vm_size_kb() };
    return now;
}

/* The same, once the heap has given back what it keeps for reuse: the
 * calling thread's empty pages, those of the threads that have exited, and
 * the whole of the large-block cache. */
static held settled(void) {
    (void)lc_heap_collect();
    (void)lc_heap_trim(0);
    return measure();
}

static void say_held(const char *when, held h) {
    say(when);
    say_number(": fds ", h.fds);
    say_number(", VmSize ", h.vm_kb);
    say(" kB\n");
}

/* ===== The loop and its clients ===== */

static void echo(lio_stream *stream) {
    char buf[64];
    int32_t n;
    while ((n = lio_read(stream, buf, sizeof buf)) > 0) {
        if (lio_write(stream, buf, (uint32_t)n) <= 0) break;
    }
}

static lio_loop *loop;
static bool threaded;
static lc_result run_result;

static int32_t run_loop(void *arg) {
    (void)arg;
    if (threaded) run_result = lio_loop_run_threaded(loop, WORKERS);
    else lio_loop_run(loop);
    return 0;
}

/* The loop, listening on port 0: its port, or 0. The loop's ring takes the
 * lowest free fd and its eventfd the next, and the listener the one after. */
static uint16_t listening_loop(void) {
    lc_result_ptr made = lio_loop_create_ex();
    if (lc_ptr_is_err(made)) return 0;
    loop = made.value;
    lc_sysret probe = lc_kernel_open_file("/dev/null", O_RDONLY, 0);
    if (probe < 0) return 0;
    lc_kernel_close_file((int32_t)probe);
    if (lc_is_err(lio_tcp_serve(loop, 0, echo))) return 0;
    lc_socket_address bound;
    uint32_t length = sizeof bound;
    if (lc_kernel_getsockname((int32_t)probe, &bound, &length) != 0) return 0;
    return lc_network_to_host_16(bound.port);
}

/* A client that the loop has served once, or -1. */
static int32_t served_client(uint16_t port) {
    lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
    if (lc_is_err(c)) return -1;
    int32_t fd = (int32_t)c.value;
    struct { int64_t seconds, microseconds; } wait = { REPLY_WAIT_MS / 1000, 0 };
    (void)lc_socket_set_option(fd, LC_SOL_SOCKET, SO_RCVTIMEO_OPT, &wait, sizeof wait);
    char reply[8];
    lc_result got = lc_err(LC_ERR_IO);
    if (lc_is_ok(lc_socket_send(fd, "ping", 4))) {
        /* A receive that has a timeout answers EINTR, where one without
         * would start again unseen, when the kernel has work for this
         * thread to run on its way out of the call. The end of a ring is
         * such work: the kernel does it a moment after the ring's last
         * close, and tells the thread that made the ring, whichever one
         * closed it. This thread made the loop's ring in the round before,
         * and closed it at that round's end, in lio_loop_destroy. So the
         * receive is made again; a ring ends once. */
        do got = lc_socket_receive(fd, reply, sizeof reply);
        while (got.error == LC_ERR_INTR);
    }
    if (lc_is_err(got) || got.value != 4 || !lc_string_equal(reply, 4, "ping", 4)) {
        lc_socket_close(fd);
        return -1;
    }
    return fd;
}

/* How many of the clients see their connection closed, by an end of file
 * or a reset, within CLOSED_MS. */
static int32_t closed_clients(const int32_t *clients) {
    bool closed[CLIENTS] = { false };
    int32_t count = 0;
    for (int32_t ms = 0; ms <= CLOSED_MS && count < CLIENTS; ms += 5) {
        for (int32_t i = 0; i < CLIENTS; i++) {
            if (closed[i] || clients[i] < 0) continue;
            char byte;
            lc_sysret got = lc_syscall6(SYS_recvfrom, clients[i], (int64_t)&byte, 1,
                                        MSG_DONTWAIT_OPT, 0, 0);
            if (got == 0 || (got < 0 && got != -LC_ERR_AGAIN)) {
                closed[i] = true;
                count++;
            }
        }
        if (count < CLIENTS) lc_time_sleep_milliseconds(5);
    }
    return count;
}

/* One round: the loop, its clients, its run, stopped with them open, and
 * its destroy. What a round saw: */
typedef struct {
    bool    ok;           /* each step of its setup worked */
    int32_t served;       /* the clients served before the stop */
    int32_t closed;       /* of them, those that saw their connection closed */
    held    serving;      /* before the run, the loop listening */
    held    returned;     /* once the run returned and the clients closed */
    int32_t run_error;    /* lio_loop_run_threaded's .error */
    int64_t run_value;    /* its .value */
} round_seen;

static round_seen run_round(void) {
    round_seen seen = { false, 0, 0, { -1, -1 }, { -1, -1 }, -1, -1 };
    uint16_t port = listening_loop();
    if (port == 0) return seen;
    seen.serving = measure();
    lc_thread runner;
    if (lc_is_err(lc_thread_create(&runner, run_loop, NULL))) return seen;
    int32_t clients[CLIENTS];
    for (int32_t i = 0; i < CLIENTS; i++) {
        clients[i] = served_client(port);
        if (clients[i] >= 0) seen.served++;
    }
    lio_loop_stop(loop);
    lc_thread_join(&runner);
    seen.run_error = run_result.error;
    seen.run_value = run_result.value;
    /* lio_loop_run_threaded's workers end their connections as it
     * returns; lio_loop_run leaves its own to lio_loop_destroy. */
    if (!threaded) lio_loop_destroy(loop);
    seen.closed = closed_clients(clients);
    for (int32_t i = 0; i < CLIENTS; i++)
        if (clients[i] >= 0) lc_socket_close(clients[i]);
    if (threaded) {
        seen.returned = measure();
        lio_loop_destroy(loop);
    }
    seen.ok = true;
    return seen;
}

static void releases_open_connections(bool run_threaded) {
    threaded = run_threaded;
    held start = measure();
    round_seen first = run_round();
    TEST_REQUIRE(first.ok);
    held before = measure();
    round_seen second = run_round();
    TEST_REQUIRE(second.ok);
    held after = measure();

    say_held("  before the first round", start);
    say_held("  before the second", before);
    say_held("  after it", after);
    if (threaded) {
        say_held("  in it, before lio_loop_run_threaded", second.serving);
        say_held("  once it returned", second.returned);
    }
    say_number("  the clients served, of ", CLIENTS);
    say_number(": ", first.served);
    say_number(" and ", second.served);
    say_number("; of them closed by the loop's end: ", first.closed);
    say_number(" and ", second.closed);
    lc_print_newline(TEST_FD);

    TEST_ASSERT_EQ(first.served, CLIENTS);
    TEST_ASSERT_EQ(second.served, CLIENTS);
    TEST_ASSERT_EQ(first.closed, first.served);    /* each socket was closed */
    TEST_ASSERT_EQ(second.closed, second.served);
    TEST_ASSERT(start.fds >= 0 && start.vm_kb >= 0);
    TEST_ASSERT_EQ(after.fds, start.fds);
    TEST_ASSERT_EQ(after.fds, before.fds);
    TEST_ASSERT_EQ(after.vm_kb, before.vm_kb);     /* each stack was unmapped */
    if (threaded) {
        TEST_ASSERT_EQ(second.run_error, 0);
        TEST_ASSERT_EQ(second.run_value, (int64_t)WORKERS);
        TEST_ASSERT_EQ(second.returned.fds, second.serving.fds);
        TEST_ASSERT_EQ(second.returned.vm_kb, second.serving.vm_kb);
    }
}

static void test_threaded_run_releases_open_connections(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    releases_open_connections(true);
}

static void test_destroy_releases_open_connections(void) {
    if (!have_io_uring) TEST_SKIP(NO_IO_URING);
    releases_open_connections(false);
}

/* ===== The same, in lio_run's API (A.6) ===== */

#define READ_BOUND_MS 10000   /* a reader's second read, which the end of its run cuts */

static bool have_lio_run;

typedef struct {
    int32_t   fds[CLIENTS];   /* the server's end of each connection the run serves */
    int32_t   count;
    lc_result result;
    lc_thread thread;
} task_run;

static task_run task_runs[WORKERS];
static _Atomic(int32_t) tasks_reading;     /* readers in their second read */
static _Atomic(int32_t) tasks_cancelled;   /* readers it ended with LC_ERR_CANCELED */
static _Atomic(int32_t) tasks_end;         /* the test says: end the runs */

static lc_result read_handle(lio_handle h, void *buffer, uint32_t len, lio_deadline by) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buffer, .len = len,
                       .asked = len, .on_handle = true, .handle = h };
    return lio_task_wait_op(&op, by);
}

static void serves_one(void *arg) {
    lio_handle_result h = lio_adopt((int32_t)(intptr_t)arg);
    if (h.error != 0) return;
    char buf[64];
    lc_result r = read_handle(h.value, buf, sizeof buf, lio_after_ms(REPLY_WAIT_MS));
    if (r.error == 0 && r.value == 4) {
        atomic_fetch_add(&tasks_reading, 1);
        r = read_handle(h.value, buf, sizeof buf, lio_after_ms(READ_BOUND_MS));
        if (r.error == LC_ERR_CANCELED && r.value == 0) atomic_fetch_add(&tasks_cancelled, 1);
    }
    (void)lio_close(h.value);
}

static void ends_on_the_word(void *arg) {
    (void)arg;
    for (int32_t ms = 0; ms < READ_BOUND_MS && !atomic_load(&tasks_end); ms++)
        if (lc_is_err(lio_sleep_until(lio_after_ms(1)))) return;
    lio_run_end_now();
}

static void serves_its_connections(void *arg) {
    task_run *tr = arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < tr->count; i++)
        if (lc_is_err(lio_spawn(&scope, serves_one, (void *)(intptr_t)tr->fds[i]))) lc_kernel_close_file(tr->fds[i]);
    (void)lio_spawn(&scope, ends_on_the_word, NULL);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static int32_t runs_tasks(void *arg) {
    task_run *tr = arg;
    tr->result = lio_run(NULL, serves_its_connections, tr);
    return 0;
}

static void ends_at_once(void *arg) {
    (void)arg;
}

/* Waits up to REPLY_WAIT_MS for *count to reach `want` */
static bool count_reaches(_Atomic(int32_t) *count, int32_t want) {
    for (int32_t ms = 0; ms < REPLY_WAIT_MS; ms++) {
        if (atomic_load(count) >= want) return true;
        lc_time_sleep_milliseconds(1);
    }
    return false;
}

/* One round: CLIENTS connections, accepted by the test and served by the
 * tasks of `runs` runs, each on a thread of its own, ended with every
 * reader waiting. .served is how many readers waited in their second read
 * as the runs were ended, .run_value the sum of the tasks given up */
static round_seen task_round(int32_t runs, int32_t *cancelled) {
    round_seen seen = { false, 0, 0, { -1, -1 }, { -1, -1 }, -1, -1 };
    lc_socket_address any = lc_socket_address_create(127, 0, 0, 1, 0);
    lc_result listener = lc_socket_listen_on(&any, CLIENTS);
    if (lc_is_err(listener)) return seen;
    lc_socket_address bound;
    uint32_t length = sizeof bound;
    if (lc_kernel_getsockname((int32_t)listener.value, &bound, &length) != 0) return seen;
    uint16_t port = lc_network_to_host_16(bound.port);
    seen.serving = measure();
    int32_t clients[CLIENTS];
    for (int32_t r = 0; r < runs; r++) task_runs[r].count = 0;
    for (int32_t i = 0; i < CLIENTS; i++) {
        lc_result c = lc_socket_connect_to(127, 0, 0, 1, port);
        clients[i] = lc_is_ok(c) ? (int32_t)c.value : -1;
        lc_result a = lc_socket_accept_flags((int32_t)listener.value, NULL, NULL, 0);
        if (lc_is_err(a)) return seen;
        task_run *tr = &task_runs[i % runs];
        tr->fds[tr->count++] = (int32_t)a.value;
    }
    lc_socket_close((int32_t)listener.value);
    atomic_store(&tasks_reading, 0);
    atomic_store(&tasks_cancelled, 0);
    atomic_store(&tasks_end, 0);
    for (int32_t r = 0; r < runs; r++) {
        task_runs[r].result = lc_err(-1);
        if (lc_is_err(lc_thread_create(&task_runs[r].thread, runs_tasks, &task_runs[r]))) return seen;
    }
    for (int32_t i = 0; i < CLIENTS; i++)
        if (clients[i] >= 0) (void)lc_socket_send(clients[i], "ping", 4);
    (void)count_reaches(&tasks_reading, CLIENTS);
    seen.served = atomic_load(&tasks_reading);
    atomic_store(&tasks_end, 1);
    seen.run_error = 0;
    seen.run_value = 0;
    for (int32_t r = 0; r < runs; r++) {
        lc_thread_join(&task_runs[r].thread);
        if (seen.run_error == 0) seen.run_error = task_runs[r].result.error;
        seen.run_value += task_runs[r].result.value;
    }
    seen.closed = closed_clients(clients);
    for (int32_t i = 0; i < CLIENTS; i++)
        if (clients[i] >= 0) lc_socket_close(clients[i]);
    seen.returned = settled();
    *cancelled = atomic_load(&tasks_cancelled);
    seen.ok = true;
    return seen;
}

static void tasks_release_open_connections(int32_t runs) {
    int32_t cancelled[2] = { -1, -1 };
    held start = settled();
    round_seen first = task_round(runs, &cancelled[0]);
    TEST_REQUIRE(first.ok);
    held before = settled();
    round_seen second = task_round(runs, &cancelled[1]);
    TEST_REQUIRE(second.ok);
    held after = settled();

    say_held("  before the first round", start);
    say_held("  before the second", before);
    say_held("  after it", after);
    say_held("  in it, the connections accepted", second.serving);
    say_held("  once the runs returned", second.returned);
    say_number("  the readers waiting as their run ended, of ", CLIENTS);
    say_number(": ", first.served);
    say_number(" and ", second.served);
    say_number("; ended by the cancel: ", cancelled[0]);
    say_number(" and ", cancelled[1]);
    say_number("; their clients closed: ", first.closed);
    say_number(" and ", second.closed);
    lc_print_newline(TEST_FD);

    TEST_ASSERT_EQ(first.served, CLIENTS);
    TEST_ASSERT_EQ(second.served, CLIENTS);
    TEST_ASSERT_EQ(cancelled[0], CLIENTS);       /* each resumed, its read cut */
    TEST_ASSERT_EQ(cancelled[1], CLIENTS);
    TEST_ASSERT_EQ(first.closed, CLIENTS);       /* each handle closed */
    TEST_ASSERT_EQ(second.closed, CLIENTS);
    TEST_ASSERT_EQ(first.run_error, 0);
    TEST_ASSERT_EQ(second.run_error, 0);
    TEST_ASSERT_EQ(first.run_value, 0);          /* no task given up */
    TEST_ASSERT_EQ(second.run_value, 0);
    TEST_ASSERT(start.fds >= 0 && start.vm_kb >= 0);
    TEST_ASSERT_EQ(after.fds, start.fds);
    TEST_ASSERT_EQ(after.fds, before.fds);
    TEST_ASSERT_EQ(after.vm_kb, before.vm_kb);   /* each stack, each run's ring and tables, unmapped */
}

static void test_runs_on_threads_release_open_connections(void) {
    if (!have_lio_run) TEST_SKIP(NO_IO_URING);
    tasks_release_open_connections(WORKERS);
}

static void test_a_run_releases_open_connections(void) {
    if (!have_lio_run) TEST_SKIP(NO_IO_URING);
    tasks_release_open_connections(1);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    lc_result_ptr ring = lc_async_ring_create(4);
    have_io_uring = lc_ptr_is_ok(ring);
    if (have_io_uring) lc_async_ring_destroy(ring.value);
    have_lio_run = have_io_uring && lc_is_ok(lio_run(NULL, ends_at_once, NULL));   /* A.6 */

    TEST_RUN(test_threaded_run_releases_open_connections);
    TEST_RUN(test_destroy_releases_open_connections);
    TEST_RUN(test_runs_on_threads_release_open_connections);   /* A.6 */
    TEST_RUN(test_a_run_releases_open_connections);            /* A.6 */
    return test_main();
}
