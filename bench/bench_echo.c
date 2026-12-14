/*
 * bench_echo — lightio's baseline: an echo server on lightio and the
 * client that loads it, in one program. The server's loop runs on a
 * thread pinned to a CPU of its own, and the client on CLIENTS threads,
 * each pinned to a CPU of its own, so that the server, not the client, is
 * what runs out of CPU first. They are the same on every run: CPU 1 for
 * the server and CPUs 2 and 3 for the client (SERVER_CPU and the CLIENTS
 * from CLIENT_CPU_FIRST), or, where the program may not run on all of
 * those, the first CPUs it may run on. With one client CPU, both CPUs ran
 * out at once, a third of each in softirq, and the numbers measured the
 * client as much as the server.
 *
 * It measures, in turn, each with a loop of its own, made for it and
 * destroyed after it:
 *
 *   echo, at 1, 64 and 1,000 connections
 *       Each connection has one round trip in flight at a time: it sends a
 *       message of MESSAGE bytes, waits for the whole echo, checks it, and
 *       sends the next. Round trips per second, over every connection,
 *       and the latency of a round trip, from just before the submission
 *       of its send to just after the reaping of the last byte of its
 *       echo: the median and the 99th percentile.
 *   connect, echo, close
 *       One connection at a time: connect, send a message, read its echo
 *       and close. Connections per second, and the latency of each, from
 *       before its connect to after its close.
 *
 * Each runs WARM_MS untimed, then is timed over MEASURE_MS: what completes
 * within that time is counted, and kept, up to MAX_SAMPLES latencies. It
 * prints one line, which also says how busy each CPU was while timed, by
 * /proc/stat, so softirq time and other programs' time on it included: the
 * server's CPU near 100%, and the client's below it, say that the server
 * is the bottleneck, as the numbers mean it to be.
 *
 * The client is written on lightc's ring, lc_async, as lightio accepts
 * connections but makes none, and its loop's ring is its own. Each client
 * thread's ring keeps a send and a receive in flight for each of its
 * connections, so that 1,000 connections need neither a thread each nor a
 * poll of every socket for each round trip, and the thread reads the clock
 * once in each pass that completes a round trip, not once for each. The
 * connections are made one at a time, each with a round trip of blocking
 * calls, so that the listener's backlog, of 128, never overflows.
 *
 * The server is the handler of lightio's README, with a buffer of 4 KiB:
 * it reads, and writes back what it read, until its client closes. Its
 * loop keeps the idle limit it starts with, the default. lio_tcp_serve
 * listens on every IPv4 interface, so for as long as a measurement runs
 * the server takes connections from any host that can reach one, on a
 * port the kernel picks; the client connects over the loopback.
 *
 * 1,000 connections take 2,000 fds and a few: the soft limit of
 * RLIMIT_NOFILE is raised to what a measurement needs, up to the hard
 * limit. A measurement the hard limit leaves no room for fails, and says
 * so.
 *
 * Every wait is bounded: a watchdog thread ends the program, saying what
 * it was measuring, when nothing has completed for STALL_MS.
 *
 * The server's thread is named "lio-server", each client thread
 * "bench-client", and the main thread, which times each measurement, is
 * named after it as its timed part begins, "win echo 64", and as it ends,
 * "end echo 64", so that a tool that counts the system calls of each
 * thread, as a tracer does, can take the server's over the timed part
 * alone, and leave the client's threads untraced. Such a count comes from
 * a run of its own, as a tracer slows what it watches.
 *
 * Usage: bench_echo [1] [64] [1000] [connect]
 *   The measurements named, in that order, or each of them.
 */

#include <lightio/lightio.h>
#include <lightc/async.h>
#include <lightc/format.h>
#include <lightc/heap.h>
#include <lightc/lifecycle.h>
#include <lightc/print.h>
#include <lightc/socket.h>
#include <lightc/sort.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#ifndef LIO_BENCH_MODE
#define LIO_BENCH_MODE "a mode configure did not name"
#endif

#define MESSAGE           64          /* bytes of each message */
#define MAX_CONNECTIONS   1000
#define WARM_MS           200
#define MEASURE_MS        2000
#define MAX_SAMPLES       (1u << 21)  /* latencies a measurement keeps, over every client thread */
#define STALL_MS          10000
#define CLIENTS           2           /* client threads */
#define SERVER_CPU        1
#define CLIENT_CPU_FIRST  2           /* the client threads' CPUs: 2 and 3 */
#define RING_ENTRIES      1024        /* a send and a receive for each of a thread's connections */
#define REAP              256         /* completions a wait of the client takes */
#define FDS_SPARE         64          /* beyond the sockets of the connections */
#define RLIMIT_NOFILE_RES 7           /* asm-generic/resource.h, as on both arches */
#define TCP_NODELAY_OPT   1           /* TCP_NODELAY, at level LC_IPPROTO_TCP */
#define MAX_CPU           64          /* CPUs whose /proc/stat times are read */
#define MS                1000000LL   /* ns */

_Static_assert(RING_ENTRIES >= 2 * (MAX_CONNECTIONS + CLIENTS - 1) / CLIENTS,
               "a client thread's ring takes a send and a receive for each of its connections");

/* ===== Saying what happened ===== */

static void say(int32_t fd, const char *text) {
    lc_print_string(fd, text, lc_string_length(text));
}

/* What the watchdog, and a failure, name */
static _Atomic(const char *) measuring = "setting up";

/* End the program, saying what failed: `what`, in the measurement under
 * way, with the errno `error`, or none for 0. From any thread. */
[[noreturn]] static void fail(const char *what, int32_t error) {
    say(STDERR, "bench_echo: ");
    say(STDERR, atomic_load(&measuring));
    say(STDERR, ": ");
    say(STDERR, what);
    if (error != 0) {
        say(STDERR, ": ");
        say(STDERR, lc_error_name(error));
    }
    say(STDERR, "\n");
    lc_exit(1);
}

/* ===== CPUs, fds, clocks and names ===== */

/* The CPUs the server's thread and each client thread are pinned to: -1
 * for none, where the program may run on one CPU only. */
static int32_t server_cpu = -1;
static int32_t client_cpus[CLIENTS] = { -1, -1 };

/* SERVER_CPU and the CLIENTS from CLIENT_CPU_FIRST where the program may
 * run on each, or else its first CPUs: the server's, then the clients',
 * which share the last when there are too few. */
static void choose_cpus(void) {
    uint64_t mask[128];   /* 8,192 CPUs, as <lightc/syscall.h> advises */
    lc_bytes_fill(mask, 0, sizeof mask);
    lc_sysret got = lc_kernel_sched_getaffinity(0, sizeof mask, mask);
    if (got <= 0) return;
    int32_t cpus = (int32_t)got * 8 < MAX_CPU ? (int32_t)got * 8 : MAX_CPU;
    bool preferred = SERVER_CPU < cpus && (mask[0] >> SERVER_CPU & 1);
    for (int32_t k = 0; k < CLIENTS; k++)
        preferred = preferred && CLIENT_CPU_FIRST + k < cpus && (mask[0] >> (CLIENT_CPU_FIRST + k) & 1);
    if (preferred) {
        server_cpu = SERVER_CPU;
        for (int32_t k = 0; k < CLIENTS; k++) client_cpus[k] = CLIENT_CPU_FIRST + k;
        return;
    }
    int32_t found[1 + CLIENTS], n = 0;
    for (int32_t cpu = 0; cpu < cpus && n < 1 + CLIENTS; cpu++)
        if (mask[0] >> cpu & 1) found[n++] = cpu;
    if (n < 2) return;
    server_cpu = found[0];
    for (int32_t k = 0; k < CLIENTS; k++) client_cpus[k] = found[1 + k < n ? 1 + k : n - 1];
}

/* Pin the calling thread to `cpu`, or leave it where it may run, for -1. */
static void pin(int32_t cpu) {
    if (cpu < 0) return;
    uint64_t mask[128];
    lc_bytes_fill(mask, 0, sizeof mask);
    mask[cpu / 64] = 1ULL << cpu % 64;
    lc_sysret pinned = lc_kernel_sched_setaffinity(0, sizeof mask, mask);
    if (pinned != 0) fail("a thread cannot be pinned to its CPU", (int32_t)-pinned);
}

/* Raise the soft limit of RLIMIT_NOFILE to `fds`, up to the hard limit, or
 * fail, saying what the hard limit is. */
static void room_for(uint64_t fds) {
    uint64_t limit[2];   /* struct rlimit: the soft limit, then the hard */
    lc_sysret got = lc_syscall4(SYS_prlimit64, 0, RLIMIT_NOFILE_RES, 0, (int64_t)limit);
    if (got != 0) fail("RLIMIT_NOFILE cannot be read", (int32_t)-got);
    if (limit[0] >= fds) return;
    if (limit[1] < fds) {
        say(STDERR, "bench_echo: RLIMIT_NOFILE's hard limit, ");
        lc_print_unsigned(STDERR, limit[1]);
        say(STDERR, ", is below the ");
        lc_print_unsigned(STDERR, fds);
        say(STDERR, " fds the measurement needs\n");
        fail("no room for the fds", 0);
    }
    limit[0] = fds;
    lc_sysret set = lc_syscall4(SYS_prlimit64, 0, RLIMIT_NOFILE_RES, (int64_t)limit, 0);
    if (set != 0) fail("RLIMIT_NOFILE cannot be raised", (int32_t)-set);
}

/* The monotonic clock, in ns */
static int64_t now_ns(void) {
    lc_timespec ts;
    lc_sysret got = lc_kernel_get_clock(LC_CLOCK_MONOTONIC, &ts);
    if (got != 0) fail("the monotonic clock cannot be read", (int32_t)-got);
    return ts.seconds * 1000000000 + ts.nanoseconds;
}

/* Sleep until `at` on the monotonic clock */
static void sleep_until(int64_t at) {
    lc_timespec ts = { at / 1000000000, at % 1000000000 };
    for (;;) {
        lc_sysret slept = lc_kernel_clock_sleep(LC_CLOCK_MONOTONIC, LC_TIMER_ABSTIME, &ts, NULL);
        if (slept == 0) return;
        if (slept != -LC_ERR_INTR) fail("clock_nanosleep", (int32_t)-slept);
    }
}

/* Name the calling thread, for a tracer or ps: 15 bytes at most. */
static void name_thread(const char *name) {
    (void)lc_kernel_prctl(PR_SET_NAME, (uint64_t)(uintptr_t)name, 0, 0, 0);
}

/* What /proc/stat says of a CPU: its time busy, and in all, in its ticks */
typedef struct {
    uint64_t busy, total;
} cpu_time;

/* Each CPU's times below MAX_CPU, from /proc/stat's lines "cpuN user nice
 * system idle iowait irq softirq steal ...": busy is all but idle and
 * iowait. A CPU without a line keeps zeros. */
static void cpu_times(cpu_time times[MAX_CPU]) {
    static char text[16384];   /* the cpu lines come first */
    lc_bytes_fill(times, 0, MAX_CPU * sizeof times[0]);
    lc_sysret fd = lc_kernel_open_file("/proc/stat", O_RDONLY | O_CLOEXEC, 0);
    if (fd < 0) fail("open /proc/stat", (int32_t)-fd);
    lc_sysret got = lc_kernel_read_all((int32_t)fd, text, sizeof text - 1);
    lc_kernel_close_file((int32_t)fd);
    if (got < 0) fail("read /proc/stat", (int32_t)-got);
    text[got] = '\0';
    for (const char *p = text; *p != '\0';) {
        if (p[0] == 'c' && p[1] == 'p' && p[2] == 'u' && p[3] >= '0' && p[3] <= '9') {
            p += 3;
            uint64_t cpu = 0, field[8] = { 0 };
            while (*p >= '0' && *p <= '9') cpu = cpu * 10 + (uint64_t)(*p++ - '0');
            for (int32_t k = 0; k < 8; k++) {
                while (*p == ' ') p++;
                while (*p >= '0' && *p <= '9') field[k] = field[k] * 10 + (uint64_t)(*p++ - '0');
            }
            if (cpu < MAX_CPU) {
                uint64_t idle = field[3] + field[4];
                uint64_t all = 0;
                for (int32_t k = 0; k < 8; k++) all += field[k];
                times[cpu] = (cpu_time){ all - idle, all };
            }
        }
        while (*p != '\0' && *p != '\n') p++;
        if (*p == '\n') p++;
    }
}

/* ===== The watchdog ===== */

/* Round trips and connections each client thread completed, which the
 * watchdog watches, each in a cache line of its own */
typedef struct {
    alignas(64) _Atomic(uint64_t) count;
} progress_line;
static progress_line progress[CLIENTS + 1];   /* the last is the main thread's */

static void moved(int32_t who, uint64_t count) {
    atomic_fetch_add_explicit(&progress[who].count, count, memory_order_relaxed);
}

/* Ends the program when no thread has moved for STALL_MS. */
static int32_t watchdog(void *arg) {
    (void)arg;
    uint64_t last = 0;
    int64_t still_ms = 0;
    for (;;) {
        lc_time_sleep_milliseconds(500);
        uint64_t now = 0;
        for (int32_t k = 0; k <= CLIENTS; k++) now += atomic_load_explicit(&progress[k].count, memory_order_relaxed);
        still_ms = now == last ? still_ms + 500 : 0;
        last = now;
        if (still_ms >= STALL_MS) fail("nothing completed for 10 s", 0);
    }
    return 0;
}

/* ===== The server ===== */

/* The handler of lightio's README, which echoes until its client closes */
static void echo(lio_stream *stream) {
    char buf[4096];
    for (;;) {
        int32_t n = lio_read(stream, buf, sizeof buf);
        if (n <= 0) return;
        if (lio_write(stream, buf, (uint32_t)n) != n) return;
    }
}

typedef struct {
    lio_loop        *loop;
    lc_thread        thread;
    uint16_t         port;
    _Atomic(bool)    ready;
} server;

static int32_t serve(void *arg) {
    server *s = arg;
    pin(server_cpu);
    name_thread("lio-server");
    atomic_store(&s->ready, true);
    lio_loop_run(s->loop);
    return 0;
}

/* A loop with the echo handler, listening on a port the kernel picks, and
 * run on a thread of its own, pinned to server_cpu. */
static void server_start(server *s) {
    lc_result_ptr made = lio_loop_create_ex();
    if (lc_ptr_is_err(made)) fail("lio_loop_create_ex", made.error);
    s->loop = made.value;

    /* The listener's fd is the lowest free one, as lio_tcp_serve opens it
     * first: its address gives the port the kernel picked. */
    lc_sysret next = lc_kernel_open_file("/dev/null", O_RDONLY, 0);
    if (next < 0) fail("open /dev/null", (int32_t)-next);
    lc_kernel_close_file((int32_t)next);
    lc_result served = lio_tcp_serve(s->loop, 0, echo);
    if (lc_is_err(served)) fail("lio_tcp_serve", served.error);
    lc_socket_address bound;
    uint32_t bound_length = sizeof bound;
    lc_sysret named = lc_kernel_getsockname((int32_t)next, &bound, &bound_length);
    if (named != 0) fail("getsockname of the listener", (int32_t)-named);
    s->port = lc_network_to_host_16(bound.port);

    atomic_store(&s->ready, false);
    lc_result started = lc_thread_create(&s->thread, serve, s);
    if (lc_is_err(started)) fail("lc_thread_create", started.error);
    for (int32_t ms = 0; !atomic_load(&s->ready); ms++) {
        if (ms >= STALL_MS) fail("the server's thread did not start", 0);
        lc_time_sleep_milliseconds(1);
    }
}

static void server_stop(server *s) {
    lio_loop_stop(s->loop);
    lc_thread_join(&s->thread);
    int32_t error = lio_loop_error(s->loop);
    if (error != 0) fail("the server's loop", error);
    lio_loop_destroy(s->loop);
}

/* ===== The client ===== */

static uint8_t message[MESSAGE];

/* The latencies kept, in ns: each client thread's in a share of its own */
static uint32_t *samples;

typedef struct {
    int32_t fd;
    int32_t got;       /* bytes of the echo received */
    int64_t sent_at;   /* when the round trip's send was submitted */
    uint8_t echo[MESSAGE];
} connection;

static connection connections[MAX_CONNECTIONS];

/* A client thread: its connections, the timed part, and what it timed */
typedef struct {
    int32_t   index;      /* of its CPU, and its progress */
    uint32_t  first;      /* its connections: first, and how many */
    uint32_t  count;
    int64_t   t0, t1;     /* what completes in (t0, t1] is timed */
    uint32_t *kept;       /* its share of the samples, of `room` */
    uint32_t  room;
    uint32_t  timed;      /* round trips or connections timed */
    uint32_t  held;       /* latencies kept, of them */
    lc_thread thread;
} client;

/* Count a round trip or connection that completed at `now`, after
 * `latency`, when it falls in the timed part. */
static void timed(client *c, int64_t now, int64_t latency) {
    if (now <= c->t0 || now > c->t1) return;
    c->timed++;
    if (c->held < c->room) c->kept[c->held++] = latency > (int64_t)UINT32_MAX ? UINT32_MAX : (uint32_t)latency;
}

static int32_t connect_to(uint16_t port) {
    lc_result made = lc_socket_connect_to(127, 0, 0, 1, port);
    if (lc_is_err(made)) fail("connect", made.error);
    return (int32_t)made.value;
}

/* One round trip on fd, of blocking calls, and a check of the echo */
static void round_trip(int32_t fd) {
    lc_result sent = lc_socket_send(fd, message, MESSAGE);
    if (lc_is_err(sent)) fail("send", sent.error);
    if (sent.value != MESSAGE) fail("a short send", 0);
    uint8_t echoed[MESSAGE];
    for (int64_t got = 0; got < MESSAGE;) {
        lc_result r = lc_socket_receive(fd, echoed + got, (size_t)(MESSAGE - got));
        if (lc_is_err(r)) fail("receive", r.error);
        if (r.value == 0) fail("the server closed the connection", 0);
        got += r.value;
    }
    if (lc_bytes_compare(echoed, message, MESSAGE) != 0) fail("an echo is not its message", 0);
}

/* A tag: the connection's index, and whether it is its receive's */
#define TAG_RECEIVE 1u

static void stage(lc_async_ring *ring, bool receive, uint32_t i) {
    connection *c = &connections[i];
    for (int32_t attempt = 0;; attempt++) {
        lc_result r = receive ? lc_async_submit_receive(ring, c->fd, c->echo + c->got,
                                                        (uint32_t)(MESSAGE - c->got), 0,
                                                        (uint64_t)i << 1 | TAG_RECEIVE)
                              : lc_async_submit_send(ring, c->fd, message, MESSAGE, 0, (uint64_t)i << 1);
        if (lc_is_ok(r)) return;
        if (attempt > 0) fail("the client's ring is full", r.error);
        lc_result flushed = lc_async_flush_ex(ring);
        if (flushed.error != 0) fail("the client's ring", flushed.error);
    }
}

/* A client thread of echo: a round trip in flight on each of its
 * connections, until the timed part has ended. Each pass reaps what
 * completed, reads the clock once if a round trip completed, and sends
 * each such connection's next message, unless the timed part has ended,
 * when the connection stops; the thread returns once each has. */
static int32_t echo_client(void *arg) {
    client *c = arg;
    pin(client_cpus[c->index]);
    name_thread("bench-client");
    lc_result_ptr made = lc_async_ring_create(RING_ENTRIES);
    if (lc_ptr_is_err(made)) fail("lc_async_ring_create", made.error);
    lc_async_ring *ring = made.value;

    int64_t now = now_ns();
    for (uint32_t i = c->first; i < c->first + c->count; i++) {
        connections[i].got = 0;
        connections[i].sent_at = now;
        stage(ring, false, i);
        stage(ring, true, i);
    }
    uint32_t in_flight = c->count;
    while (in_flight > 0) {
        lc_async_result results[REAP];
        lc_result waited = lc_async_wait_ex(ring, results, REAP);
        if (waited.error != 0) fail("the client's ring", waited.error);
        now = 0;
        uint32_t done = 0;
        for (uint32_t k = 0; k < (uint32_t)waited.value; k++) {
            uint32_t i = (uint32_t)(results[k].tag >> 1);
            int32_t got = results[k].result;
            connection *conn = &connections[i];
            if ((results[k].tag & TAG_RECEIVE) == 0) {
                if (got < 0) fail("a send of the client", -got);
                if (got != MESSAGE) fail("a short send of the client", 0);
                continue;
            }
            if (got < 0) fail("a receive of the client", -got);
            if (got == 0) fail("the server closed a connection", 0);
            conn->got += got;
            if (conn->got < MESSAGE) {
                stage(ring, true, i);
                continue;
            }
            if (lc_bytes_compare(conn->echo, message, MESSAGE) != 0) fail("an echo is not its message", 0);
            if (now == 0) now = now_ns();
            timed(c, now, now - conn->sent_at);
            done++;
            conn->got = 0;
            if (now > c->t1) {
                in_flight--;
                continue;
            }
            conn->sent_at = now;
            stage(ring, false, i);
            stage(ring, true, i);
        }
        if (done > 0) moved(c->index, done);
    }
    lc_async_ring_destroy(ring);
    return 0;
}

/* The client of connect, echo, close: one connection at a time, until the
 * timed part has ended. */
static uint16_t connect_port;

static int32_t connect_client(void *arg) {
    client *c = arg;
    pin(client_cpus[c->index]);
    name_thread("bench-client");
    int64_t now = now_ns();
    while (now <= c->t1) {
        int64_t began = now;
        int32_t fd = connect_to(connect_port);
        round_trip(fd);
        lc_socket_close(fd);
        now = now_ns();
        timed(c, now, now - began);
        moved(c->index, 1);
    }
    return 0;
}

/* ===== A measurement ===== */

typedef struct {
    const char *label;     /* as printed */
    const char *unit;      /* what the rate counts, a second */
    const char *begin;     /* the main thread's names over the timed part, for a tracer */
    const char *end;
    uint32_t    connections;   /* for echo, or 0 for connect, echo, close */
} measurement;

typedef struct {
    uint64_t timed;              /* round trips or connections timed */
    uint32_t held;               /* latencies kept, at the front of samples */
    int64_t  elapsed;            /* the timed part, in ns */
    cpu_time cpus[MAX_CPU];      /* each CPU's times over it */
} result;

/* Run measurement m: a server of its own, its connections, made and
 * checked one at a time, and its client threads, which the main thread
 * times. */
static void measure(const measurement *m, result *r) {
    atomic_store(&measuring, m->label);
    room_for(2 * (uint64_t)m->connections + FDS_SPARE);
    server s;
    server_start(&s);

    for (uint32_t i = 0; i < m->connections; i++) {
        int32_t fd = connect_to(s.port);
        int32_t one = 1;
        lc_result set = lc_socket_set_option(fd, LC_IPPROTO_TCP, TCP_NODELAY_OPT, &one, sizeof one);
        if (lc_is_err(set)) fail("setsockopt TCP_NODELAY", set.error);
        round_trip(fd);
        connections[i] = (connection){ .fd = fd };
        moved(CLIENTS, 1);
    }
    connect_port = s.port;

    /* The connections split between the client threads, the first taking
     * the odd one; connect, echo, close takes one thread. */
    int32_t threads = m->connections == 0 ? 1 : m->connections < CLIENTS ? (int32_t)m->connections : CLIENTS;
    int64_t t0 = now_ns() + WARM_MS * MS, t1 = t0 + MEASURE_MS * MS;
    client clients[CLIENTS];
    uint32_t first = 0;
    for (int32_t k = 0; k < threads; k++) {
        uint32_t count = m->connections / (uint32_t)threads + (k < (int32_t)(m->connections % (uint32_t)threads));
        clients[k] = (client){ .index = k, .first = first, .count = count, .t0 = t0, .t1 = t1,
                               .kept = samples + (size_t)k * (MAX_SAMPLES / CLIENTS),
                               .room = MAX_SAMPLES / CLIENTS };
        first += count;
        lc_result started = lc_thread_create(&clients[k].thread, m->connections == 0 ? connect_client : echo_client,
                                             &clients[k]);
        if (lc_is_err(started)) fail("lc_thread_create", started.error);
    }

    cpu_time before[MAX_CPU], after[MAX_CPU];
    sleep_until(t0);
    name_thread(m->begin);
    cpu_times(before);
    sleep_until(t1);
    cpu_times(after);
    name_thread(m->end);
    for (int32_t k = 0; k < threads; k++) lc_thread_join(&clients[k].thread);

    for (uint32_t i = 0; i < m->connections; i++) lc_socket_close(connections[i].fd);
    server_stop(&s);

    /* Each thread's latencies, one after another */
    r->timed = 0;
    r->held = 0;
    for (int32_t k = 0; k < threads; k++) {
        r->timed += clients[k].timed;
        lc_bytes_move(samples + r->held, clients[k].kept, (size_t)clients[k].held * sizeof samples[0]);
        r->held += clients[k].held;
    }
    r->elapsed = t1 - t0;
    for (int32_t cpu = 0; cpu < MAX_CPU; cpu++)
        r->cpus[cpu] = (cpu_time){ after[cpu].busy - before[cpu].busy, after[cpu].total - before[cpu].total };
}

/* ===== Its line ===== */

static int32_t by_value(const void *a, const void *b, void *context) {
    (void)context;
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return x < y ? -1 : x > y;
}

/* The q-th percentile of the `count` latencies kept, sorted, by nearest
 * rank */
static uint32_t percentile(uint32_t count, uint32_t q) {
    uint64_t rank = ((uint64_t)count * q + 99) / 100;
    return count == 0 ? 0 : samples[rank > 0 ? rank - 1 : 0];
}

/* ns as µs, to a tenth */
static void add_us(lc_format *f, uint32_t ns) {
    uint64_t tenths = ((uint64_t)ns + 50) / 100;
    lc_format_add_unsigned_padded(f, tenths / 10, 6, ' ');
    lc_format_add_char(f, '.');
    lc_format_add_unsigned(f, tenths % 10);
    lc_format_add_text(f, " us");
}

/* How busy `cpu` was, as a share of its time, or "-" when not pinned */
static void add_busy(lc_format *f, const result *r, int32_t cpu) {
    if (cpu < 0 || cpu >= MAX_CPU || r->cpus[cpu].total == 0) {
        lc_format_add_char(f, '-');
        return;
    }
    const cpu_time *t = &r->cpus[cpu];
    lc_format_add_unsigned(f, (t->busy * 100 + t->total / 2) / t->total);
    lc_format_add_char(f, '%');
}

static void report(const measurement *m, result *r) {
    lc_sort(samples, r->held, sizeof samples[0], by_value, NULL);
    uint64_t rate = r->timed * 1000000000ULL / (uint64_t)r->elapsed;
    char line[256];
    lc_format f = lc_format_start(line, sizeof line);
    lc_format_add_text(&f, "  ");
    lc_format_add_string_left(&f, m->label, lc_string_length(m->label), 24, ' ');
    lc_format_add_unsigned_padded(&f, rate, 8, ' ');
    lc_format_add_char(&f, ' ');
    lc_format_add_string_left(&f, m->unit, lc_string_length(m->unit), 14, ' ');
    lc_format_add_text(&f, "  p50");
    add_us(&f, percentile(r->held, 50));
    lc_format_add_text(&f, "  p99");
    add_us(&f, percentile(r->held, 99));
    lc_format_add_text(&f, "  busy: server ");
    add_busy(&f, r, server_cpu);
    lc_format_add_text(&f, ", client");
    for (int32_t k = 0; k < CLIENTS; k++) {
        if (k > 0 && client_cpus[k] == client_cpus[k - 1]) continue;
        lc_format_add_char(&f, ' ');
        add_busy(&f, r, client_cpus[k]);
    }
    lc_format_add_text(&f, "  ");
    lc_format_add_unsigned(&f, r->timed);
    lc_format_add_text(&f, " timed\n");
    lc_format_finish(&f);
    lc_print_string(STDOUT, line, lc_format_length(&f));
}

/* ===== main ===== */

static const measurement measurements[] = {
    { "echo, 1 connection",     "round trips/s", "win echo 1",    "end echo 1",    1 },
    { "echo, 64 connections",   "round trips/s", "win echo 64",   "end echo 64",   64 },
    { "echo, 1000 connections", "round trips/s", "win echo 1000", "end echo 1000", 1000 },
    { "connect, echo, close",   "connections/s", "win connect",   "end connect",   0 },
};
static const char *const names[] = { "1", "64", "1000", "connect" };
#define MEASUREMENTS (sizeof measurements / sizeof measurements[0])

static bool same(const char *a, const char *b) {
    return lc_string_equal(a, lc_string_length(a), b, lc_string_length(b));
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    bool chosen[MEASUREMENTS] = { false };
    for (int i = 1; i < argc; i++) {
        size_t k = 0;
        while (k < MEASUREMENTS && !same(argv[i], names[k])) k++;
        if (k == MEASUREMENTS) {
            say(STDERR, "usage: bench_echo [1] [64] [1000] [connect]\n");
            return 2;
        }
        chosen[k] = true;
    }

    for (uint32_t i = 0; i < MESSAGE; i++) message[i] = (uint8_t)('a' + i % 26);
    lc_result_ptr room = lc_heap_allocate((size_t)MAX_SAMPLES * sizeof samples[0]);
    if (lc_ptr_is_err(room)) fail("lc_heap_allocate", room.error);
    samples = room.value;
    lc_bytes_fill(samples, 0, (size_t)MAX_SAMPLES * sizeof samples[0]);   /* no page faults while timed */

    choose_cpus();
    lc_thread guard;
    lc_result guarded = lc_thread_create(&guard, watchdog, NULL);
    if (lc_is_err(guarded)) fail("lc_thread_create", guarded.error);

    char head[256];
    lc_format f = lc_format_start(head, sizeof head);
    lc_format_add_text(&f, "\nlightio echo, " LIO_BENCH_MODE ": ");
    if (server_cpu >= 0) {
        lc_format_add_text(&f, "server on CPU ");
        lc_format_add_signed(&f, server_cpu);
        lc_format_add_text(&f, ", client on CPU");
        for (int32_t k = 0; k < CLIENTS; k++) {
            if (k > 0 && client_cpus[k] == client_cpus[k - 1]) continue;
            lc_format_add_text(&f, k > 0 ? " and " : " ");
            lc_format_add_signed(&f, client_cpus[k]);
        }
    } else {
        lc_format_add_text(&f, "server and client on one CPU");
    }
    lc_format_add_text(&f, "; messages of ");
    lc_format_add_unsigned(&f, MESSAGE);
    lc_format_add_text(&f, " bytes; each timed over ");
    lc_format_add_unsigned(&f, MEASURE_MS);
    lc_format_add_text(&f, " ms, after ");
    lc_format_add_unsigned(&f, WARM_MS);
    lc_format_add_text(&f, " ms untimed\n");
    lc_format_finish(&f);
    lc_print_string(STDOUT, head, lc_format_length(&f));

    static result r;   /* 1 KiB of CPU times: not on the stack */
    for (size_t k = 0; k < MEASUREMENTS; k++) {
        if (argc > 1 && !chosen[k]) continue;
        measure(&measurements[k], &r);
        report(&measurements[k], &r);
    }

    /* The watchdog sleeps until the process ends, with main. */
    return 0;
}
