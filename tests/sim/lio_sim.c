/*
 * lio_sim.c — the real loop on the simulated kernel (tests/sim/sim.h),
 * with peers the seed makes, and a model of what each call may give.
 *
 *   lio_sim --seed N [--trace FILE]   run seed N here, its trace to FILE
 *   lio_sim --seeds A-B               run each seed from A to B, each in a
 *                                     child, and list those that fail
 *   lio_sim --twice N                 run seed N twice here: the two
 *                                     traces must hash the same
 *   lio_sim --tasks ...               any of the three, with lio_run's
 *                                     tasks in place of the 0.1.x loop
 *
 * A seed makes a run: the simulated kernel's choices (how much work an
 * enter runs, which register calls an enabled ring takes, how often a
 * completion fails, waits or comes in pieces, whether the ring outlives
 * its close as when a child of fork holds it), and the peers: a few that
 * send bytes in chunks at random times and then half-close, reset or go
 * silent, with an idle limit or none; or, as the deferred-work and late
 * cancel defects needed, 65 to 200 that send a byte each around their
 * deadline while one more handler, the blocker, keeps the loop's thread
 * busy past the deadlines, so that more completions wait than a pass
 * reaps. Each handler echoes what it reads, sometimes sleeping first,
 * sometimes closing early. The loop runs one to three times, each run
 * ended by a stop, scheduled in the middle of the traffic or made when
 * nothing more can come, and is then destroyed, with requests in flight
 * or not; some runs have every enter fail from the last stop on, so the
 * end must give up on what is in flight.
 *
 * The model. Each call's result is checked against what the peers and the
 * kernel did, as the simulated kernel reports it:
 *   - a read gives the peer's next bytes, and no more than it asked for;
 *     the end of the stream only once the peer half-closed; -ETIMEDOUT
 *     only under an idle limit, no sooner than the limit after the call,
 *     and only if none of the peer's bytes had come by its deadline (the
 *     loop acts on a deadline once it is sure that what came before it is
 *     in); another error only as the kernel gave it, or as the peer's
 *     reset makes it; never -ECANCELED, as a run's end parks a read;
 *   - a write's count is what the peer got; an error is the kernel's, the
 *     reset's, or the idle limit's after the limit;
 *   - a sleep never ends early;
 *   - in the end each peer got the bytes it sent, in order, as far as the
 *     loop says it sent them; the loop's run fails only as the kernel
 *     made it fail; and the kernel's own checks (sim.h) hold.
 * A break is a violation: the run goes on, and the program exits 3. A
 * panic of the loop, or an ASan or UBSan report, ends it at once.
 *
 * With --tasks (A.7), a seed makes a run of lio_run instead: peers whose
 * sockets the program holds already, each read by a task with a deadline
 * of the seed's on each read, or none, many racing their bytes against
 * it; tasks that sleep until deadlines of the seed's; and the first task's
 * close of their scope, with a deadline or none, which cancels what is
 * left. The model:
 *   - a read gives the peer's next bytes, no more than it asked for, or
 *     the end of the stream once the peer half-closed; LC_ERR_TIMEDOUT only
 *     with a deadline, never before it, with nothing moved, and only if
 *     none of the peer's bytes had come by it (a completion that races its
 *     deadline gives one result: the kernel's, when it completed); then
 *     the bytes stay for the next read; LC_ERR_CANCELED only once the
 *     close's deadline has passed;
 *   - a sleep ends at or after its deadline, and the sleeps that waited
 *     end in the order of their deadlines (design.md, 5.2), or with
 *     LC_ERR_CANCELED once the close's deadline has passed;
 *   - every peer gets nothing back, and the run's own checks hold.
 *
 * A.8 gives each seed's run of the 0.1.x loop (without --tasks) a second
 * part, lio_run's handles, on a simulation of its own: "A.8: handles, on
 * lio_run" below says what it does.
 *
 * A.6 gives each --tasks seed's run a second part, cancellation, the grace
 * and the end of a run, on a simulation of its own: "A.6: cancellation,
 * the grace, and the end of a run" below says what it does.
 *
 * A.9 gives it a third, stopping, a run with a stopper stopped at a
 * moment of the seed's, on a simulation of its own: "A.9: stopping" below
 * says what it does. The earlier parts are as they were, so that their
 * seeds find what they found.
 */

#define _GNU_SOURCE
/* The C library's headers first, then lightc's, which define some of the
 * same names, as P_ALL and EFD_CLOEXEC, as macros: the hosted lane takes
 * lightc's headers with -isystem here, so that their redefinitions of the
 * C library's macros, to the same values, say nothing. */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "sim.h"
#include "../../src/task.h"
#include <lightio/lightio.h>

#define NS_PER_MS 1000000LL
#define MAX_PEERS 256
#define BUF       512

typedef struct {
    int32_t  conn;
    uint32_t read_sizes[4];
    uint32_t sleep_permille;
    int64_t  sleep_ms_max;
    uint32_t close_after;      /* rounds, or 0 */
    bool     blocker;
    int64_t  busy_ns;
    uint32_t sent;             /* bytes the peer sends, all told */

    bool     started, returned;
    uint32_t read;             /* bytes its handler has read */
    uint32_t written;          /* bytes its handler says it wrote */
    uint32_t rounds;
} peer;

static struct {
    uint64_t  seed;
    lio_loop *loop;
    peer      peers[MAX_PEERS];
    int32_t   count;
    int64_t   idle_ns;         /* the loop's idle limit, or -1 */
    uint32_t  runs;
    int32_t   expect_error;    /* the loop's error the kernel made, or 0 */
    bool      fail_enters;     /* every enter fails from the last stop on */
    uint32_t  stops;
    bool      running;
} D;

/* ===== The model ===== */

static uint8_t pattern(int32_t conn, uint32_t offset) {
    uint64_t x = (uint64_t)conn * 0x9E3779B97F4A7C15ULL + offset + 1;
    x ^= x >> 31;
    x *= 0xBF58476D1CE4E5B9ULL;
    x ^= x >> 29;
    return (uint8_t)x;
}

/* A read's result, at t0 + ... */
static bool check_read(peer *p, int32_t got, const uint8_t *buf, uint32_t asked, int64_t t0) {
    int32_t conn = p->conn;
    int64_t now = sim_now();
    if (got > 0) {
        if ((uint32_t)got > asked) {
            sim_violation("invariant 8.1: peer %d's read of %u gives %d", conn, asked, got);
            return false;
        }
        for (int32_t i = 0; i < got; i++) {
            if (buf[i] != pattern(conn, p->read + (uint32_t)i)) {
                sim_violation("peer %d's read gives byte %u of its stream as 0x%02x, where the peer sent 0x%02x",
                              conn, p->read + (uint32_t)i, buf[i], pattern(conn, p->read + (uint32_t)i));
                return false;
            }
        }
        p->read += (uint32_t)got;
        return true;
    }
    if (got == 0) {
        if (!sim_conn_shut(conn))
            sim_violation("peer %d's read gives the end of its stream, which the peer never sent", conn);
        return false;
    }
    if (sim_take_fault(conn, got)) return false;
    if (got == -LC_ERR_TIMEDOUT) {
        if (D.idle_ns < 0) {
            sim_violation("peer %d's read times out, with no idle limit", conn);
        } else if (now - t0 < D.idle_ns) {
            sim_violation("invariant 5.2: peer %d's read is cut %lld ns after it began, before its idle limit of "
                          "%lld", conn, (long long)(now - t0), (long long)D.idle_ns);
        } else {
            int64_t came = sim_conn_unread_since(conn);
            if (came <= t0 + D.idle_ns)
                sim_violation("peer %d's read is cut by the idle limit, though the peer's bytes came %lld ns "
                              "after it began, before its deadline at %lld (LIO-deferred-work)",
                              conn, (long long)(came - t0), (long long)D.idle_ns);
        }
        return false;
    }
    if ((got == -LC_ERR_CONNRESET) && sim_conn_reset(conn)) return false;
    sim_violation("peer %d's read gives %d, which neither the peer nor the kernel made", conn, got);
    return false;
}

static void check_write(peer *p, int32_t wrote, uint32_t length, int64_t t0) {
    int32_t conn = p->conn;
    if (wrote > 0) {
        if ((uint32_t)wrote > length) sim_violation("peer %d's write of %u says %d", conn, length, wrote);
        p->written += (uint32_t)wrote;
        return;
    }
    if (wrote == 0) {
        sim_violation("peer %d's write of %u gives 0", conn, length);
        return;
    }
    if (sim_take_fault(conn, wrote)) return;
    if ((wrote == -LC_ERR_CONNRESET || wrote == -LC_ERR_PIPE) && sim_conn_reset(conn)) return;
    if (wrote == -LC_ERR_TIMEDOUT && D.idle_ns >= 0) {
        if (sim_now() - t0 < D.idle_ns)
            sim_violation("invariant 5.2: peer %d's write is cut %lld ns after it began, before its idle limit",
                          conn, (long long)(sim_now() - t0));
        return;
    }
    sim_violation("peer %d's write gives %d, which neither the peer nor the kernel made", conn, wrote);
}

static void handler(lio_stream *stream) {
    int32_t conn = sim_conn_of_fd(lio_stream_fd(stream));
    if (conn < 0 || conn >= D.count) {
        sim_violation("a handler's stream is no peer's socket");
        return;
    }
    peer *p = &D.peers[conn];
    if (p->started) sim_violation("a second handler for peer %d", conn);
    p->started = true;
    sim_trace("handler %d starts", conn);
    uint8_t buf[BUF];
    for (;;) {
        uint32_t asked = p->read_sizes[p->rounds % 4];
        int64_t t0 = sim_now();
        int32_t got = lio_read(stream, buf, asked);
        sim_trace("handler %d read %u: %d", conn, asked, got);
        if (!check_read(p, got, buf, asked, t0)) break;
        if (p->blocker && p->rounds == 0) sim_busy(p->busy_ns);
        if (p->sleep_permille && sim_below(1000) < p->sleep_permille) {
            int64_t ms = (int64_t)sim_below((uint64_t)p->sleep_ms_max + 1);
            int64_t t1 = sim_now();
            int32_t slept = lio_sleep(stream, ms);
            sim_trace("handler %d sleep %lld: %d", conn, (long long)ms, slept);
            if (slept != 0) sim_violation("peer %d's sleep of %lld ms gives %d", conn, (long long)ms, slept);
            else if (sim_now() - t1 < ms * NS_PER_MS)
                sim_violation("invariant 5.2: peer %d's sleep of %lld ms ends after %lld ns", conn, (long long)ms,
                              (long long)(sim_now() - t1));
        }
        int64_t t2 = sim_now();
        int32_t wrote = lio_write(stream, buf, (uint32_t)got);
        sim_trace("handler %d write %d: %d", conn, got, wrote);
        check_write(p, wrote, (uint32_t)got, t2);
        if (wrote != got) break;
        p->rounds++;
        if (p->close_after && p->rounds >= p->close_after) {
            lio_stream_close(stream);
            break;
        }
    }
    p->returned = true;
    sim_trace("handler %d returns", conn);
}

/* ===== Stops ===== */

static void stop_now(void *arg) {
    (void)arg;
    D.stops++;
    sim_trace("stop %u", D.stops);
    if (D.fail_enters && D.stops == D.runs) {
        /* From the last stop on, every enter fails, as the ring's fd went
         * bad: the run's end and the teardown cannot cancel or reap */
        sim_script((sim_fault){ .opcode = SIM_ENTER, .nth = (uint32_t)sim_counts_of().enters + 1,
                                .error = -LC_ERR_PERM, .from_then_on = true });
        D.expect_error = LC_ERR_PERM;
    }
    lio_loop_stop(D.loop);
}

static bool stuck(void *arg) {
    (void)arg;
    if (!D.running) return false;
    sim_trace("nothing more can come: stop");
    stop_now(NULL);
    return true;
}

/* ===== A seed's run ===== */

static int64_t ms(int64_t n) {
    return n * NS_PER_MS;
}

static void make_peers(void) {
    int64_t t = sim_now();
    bool many = sim_below(4) == 0;
    if (many) {
        D.idle_ns = ms(50 + (int64_t)sim_below(251));
        D.count = 66 + (int32_t)sim_below(135);
    } else {
        uint64_t limit = sim_below(10);
        D.idle_ns = limit < 3 ? -1 : ms(20 + (int64_t)sim_below(limit < 7 ? 300 : 2000));
        D.count = 1 + (int32_t)sim_below(12);
    }
    for (int32_t i = 0; i < D.count; i++) {
        peer *p = &D.peers[i];
        memset(p, 0, sizeof *p);
        int64_t at = t + (int64_t)sim_below(many ? (uint64_t)ms(5) : (uint64_t)ms(300));
        p->conn = sim_peer_connect(at);
        for (int r = 0; r < 4; r++) p->read_sizes[r] = 1 + (uint32_t)sim_below(sim_below(2) ? 16 : BUF);
        if (!many && sim_below(3) == 0) {
            p->sleep_permille = 200 + (uint32_t)sim_below(600);
            p->sleep_ms_max = 1 + (int64_t)sim_below(80);
        }
        if (sim_below(8) == 0) p->close_after = 1 + (uint32_t)sim_below(4);

        uint32_t chunks;
        int64_t spread;
        if (many && i == 0) {
            /* The blocker: its byte comes first, and its handler keeps the
             * loop's thread busy past every reader's deadline */
            p->blocker = true;
            p->busy_ns = D.idle_ns * 3 / 2 + (int64_t)sim_below((uint64_t)D.idle_ns * 2);
            chunks = 1;
            spread = 0;
        } else if (many) {
            chunks = 1 + (uint32_t)sim_below(2);
            spread = D.idle_ns * 2;
        } else {
            chunks = (uint32_t)sim_below(9);
            spread = ms(50 + (int64_t)sim_below(1500));
        }
        uint8_t bytes[BUF];
        for (uint32_t c = 0; c < chunks; c++) {
            uint32_t length = many ? 1 : 1 + (uint32_t)sim_below(sim_below(2) ? 32 : 400);
            for (uint32_t b = 0; b < length; b++) bytes[b] = pattern(p->conn, p->sent + b);
            at += 1 + (int64_t)sim_below((uint64_t)spread / (chunks ? chunks : 1) + 1);
            sim_peer_send(p->conn, at, bytes, length);
            p->sent += length;
        }
        if (D.idle_ns > 0 && sim_below(5) == 0) sim_peer_race(p->conn, D.idle_ns);
        uint64_t end = sim_below(10);
        if (end < 6) sim_peer_shutdown(p->conn, at + (int64_t)sim_below((uint64_t)ms(100)));
        else if (end < 7) sim_peer_reset(p->conn, t + (int64_t)sim_below((uint64_t)(at - t + ms(100))));
    }
}

static int run_seed(uint64_t seed, int32_t trace_fd) {
    memset(&D, 0, sizeof D);
    D.seed = seed;
    sim_config config = { .seed = seed, .trace_fd = trace_fd };
    sim_start(&config);
    /* The kernel's choices, from the seed's first numbers */
    uint64_t pick = sim_below(10);
    config.work = pick < 4 ? SIM_WORK_ALL : pick < 8 ? SIM_WORK_SOME : SIM_WORK_ONE;
    pick = sim_below(20);
    config.registers = pick < 10 ? SIM_REGISTER_7_0 : pick < 19 ? SIM_REGISTER_6_12 : SIM_REGISTER_NONE;
    config.fault_permille = sim_below(2) ? 0 : 1 + (uint32_t)sim_below(40);
    config.defer_permille = (uint32_t)sim_below(500);
    config.short_permille = (uint32_t)sim_below(500);
    static const int64_t jitters[] = { 0, 1000, 50000 };
    config.clock_jitter_ns = jitters[sim_below(3)];
    config.ring_outlives_close = sim_below(2);
    sim_start(&config);
    (void)sim_rand();

    make_peers();
    D.runs = 1 + (uint32_t)sim_below(3);
    bool cut_short = sim_below(3) == 0;   /* the last run stops in the middle too */
    D.fail_enters = config.ring_outlives_close && sim_below(4) == 0;
    int64_t window = ms(D.idle_ns > 0 ? D.idle_ns / NS_PER_MS * 3 : 1000);
    for (uint32_t r = 0; r + 1 < D.runs + (cut_short ? 1 : 0); r++)
        sim_at(sim_now() + (int64_t)sim_below((uint64_t)window) + 1, stop_now, NULL);
    sim_on_stuck(stuck, NULL);
    sim_trace("peers %d idle %lld runs %u cut %d fail-enters %d", D.count, (long long)D.idle_ns, D.runs,
              cut_short, D.fail_enters);

    lc_result_ptr made = lio_loop_create_on(sim_kernel());
    if (lc_ptr_is_err(made)) {
        sim_violation("lio_loop_create_on fails: %d", made.error);
        return 3;
    }
    D.loop = made.value;
    if (D.idle_ns > 0 && lc_is_err(lio_loop_set_idle_limit(D.loop, D.idle_ns / NS_PER_MS)))
        sim_violation("the idle limit is refused");
    if (D.idle_ns < 0 && lc_is_err(lio_loop_set_idle_limit(D.loop, LIO_NO_IDLE_LIMIT)))
        sim_violation("no idle limit is refused");
    if (lc_is_err(lio_tcp_serve(D.loop, 0, handler))) {
        fprintf(stderr, "lio_sim: lio_tcp_serve fails: no listener on port 0\n");
        return 2;
    }
    if (config.registers == SIM_REGISTER_NONE) D.expect_error = LC_ERR_OPNOTSUPP;

    for (uint32_t r = 0; r < D.runs; r++) {
        D.running = true;
        sim_trace("run %u", r);
        lio_loop_run(D.loop);
        D.running = false;
        int32_t error = lio_loop_error(D.loop);
        sim_trace("run %u returns %d", r, error);
        if (error != 0 && error != D.expect_error)
            sim_violation("run %u fails with %d, which the kernel did not make", r, error);
        if (error != 0) break;
    }
    lio_loop_counts counts = lio_loop_counts_of(D.loop);
    lio_loop_destroy(D.loop);
    sim_finish();

    for (int32_t i = 0; i < D.count; i++) {
        peer *p = &D.peers[i];
        uint8_t got[8192];
        uint32_t have = sim_peer_received(p->conn, got, sizeof got);
        if (have < p->written || have > p->read)
            sim_violation("peer %d got %u bytes, where its handler read %u and says it wrote %u", i, have, p->read,
                          p->written);
        uint32_t check = have < sizeof got ? have : (uint32_t)sizeof got;
        for (uint32_t b = 0; b < check; b++) {
            if (got[b] != pattern(p->conn, b)) {
                sim_violation("peer %d got byte %u as 0x%02x, not its own 0x%02x back", i, b, got[b],
                              pattern(p->conn, b));
                break;
            }
        }
    }
    sim_counts kernel = sim_counts_of();
    sim_trace("end passes %llu enters %llu most %llu", (unsigned long long)counts.passes,
              (unsigned long long)counts.enters, (unsigned long long)counts.most_enters_in_a_pass);
    printf("seed %llu: %s, %d peers, %u runs, passes %llu, enters %llu, completions %llu, cancels %llu, "
           "trace %016llx\n",
           (unsigned long long)seed, sim_violations() ? "VIOLATED" : "ok", D.count, D.runs,
           (unsigned long long)counts.passes, (unsigned long long)kernel.enters,
           (unsigned long long)kernel.completed, (unsigned long long)kernel.cancels,
           (unsigned long long)sim_trace_hash());
    fflush(stdout);
    return sim_violations() ? 3 : 0;
}

/* ===== Tasks (A.7): lio_run on the simulated kernel ===== */

#define TASK_PEERS    24
#define TASK_SLEEPERS 40
#define TASK_ROUNDS   64

typedef struct {
    int32_t  conn, fd;
    uint32_t sizes[4];
    int64_t  limit_ns;          /* a read's deadline, after its start; -1 for none */
    uint32_t sent, read, rounds;
    bool     ended;
} task_peer;

static struct {
    task_peer peers[TASK_PEERS];
    int32_t   count;
    int32_t   sleepers;
    int64_t   sleep_ns_max;
    int64_t   close_by;         /* the close's deadline, INT64_MAX for none */
    int64_t   last_woke;        /* the deadline of the last sleep that waited and ended */
    uint64_t  sleeps, timeouts, cancels;
} T;

static bool close_passed(void) {
    return T.close_by != INT64_MAX && sim_now() >= T.close_by;
}

/* A task's read's result: whether the task reads on */
static bool check_task_read(task_peer *p, lc_result r, const uint8_t *buf, uint32_t asked, lio_deadline by) {
    int32_t conn = p->conn;
    if (r.error == 0 && r.value > 0) {
        if ((uint64_t)r.value > asked) {
            sim_violation("invariant 8.1: task %d's read of %u gives %lld", conn, asked, (long long)r.value);
            return false;
        }
        for (int64_t i = 0; i < r.value; i++) {
            if (buf[i] != pattern(conn, p->read + (uint32_t)i)) {
                sim_violation("task %d's read gives byte %u of its stream as 0x%02x, where the peer sent 0x%02x",
                              conn, p->read + (uint32_t)i, buf[i], pattern(conn, p->read + (uint32_t)i));
                return false;
            }
        }
        p->read += (uint32_t)r.value;
        return true;
    }
    if (r.error == 0) {
        if (r.value != 0 || !sim_conn_shut(conn))
            sim_violation("task %d's read gives %lld, the end of its stream, which the peer never sent", conn,
                          (long long)r.value);
        return false;
    }
    if (r.value != 0) sim_violation("task %d's read fails with %d, and says it moved %lld", conn, r.error,
                                    (long long)r.value);
    if (r.error == LC_ERR_TIMEDOUT) {
        T.timeouts++;
        if (by.ns == INT64_MAX) {
            sim_violation("task %d's read times out, with no deadline", conn);
        } else if (sim_now() < by.ns) {
            sim_violation("invariant 5.2: task %d's read is cut %lld ns before its deadline", conn,
                          (long long)(by.ns - sim_now()));
        } else {
            int64_t came = sim_conn_unread_since(conn);
            if (came <= by.ns)
                sim_violation("task %d's read is cut by its deadline, though the peer's bytes came %lld ns before "
                              "it (LIO-deferred-work)", conn, (long long)(by.ns - came));
        }
        return p->rounds < TASK_ROUNDS;
    }
    if (r.error == LC_ERR_CANCELED) {
        T.cancels++;
        if (!close_passed()) sim_violation("task %d's read is cancelled before the close's deadline", conn);
        return false;
    }
    if (r.error == LC_ERR_CONNRESET && sim_conn_reset(conn)) return false;
    if (sim_take_fault(conn, -r.error)) return false;
    sim_violation("task %d's read fails with %d, which neither the peer nor the kernel made", conn, r.error);
    return false;
}

static void task_reader(void *arg) {
    task_peer *p = &T.peers[(intptr_t)arg];
    uint8_t buf[BUF];
    for (;;) {
        uint32_t asked = p->sizes[p->rounds++ % 4];
        lio_deadline by = p->limit_ns < 0 ? LIO_NO_DEADLINE : (lio_deadline){ lio_now().ns + p->limit_ns };
        lio_task_op op = { .opcode = LIO_IORING_OP_READ, .fd = p->fd, .addr = (uint64_t)(uintptr_t)buf,
                           .len = asked, .op_flags = 0, .asked = asked };
        lc_result r = lio_task_wait_op(&op, by);
        sim_trace("task %d read %u: %d %lld", p->conn, asked, r.error, (long long)r.value);
        if (!check_task_read(p, r, buf, asked, by)) break;
    }
    p->ended = true;
}

static void task_sleeper(void *arg) {
    intptr_t id = (intptr_t)arg;
    uint32_t rounds = 1 + (uint32_t)sim_below(4);
    for (uint32_t i = 0; i < rounds; i++) {
        int64_t by = lio_now().ns + (int64_t)sim_below((uint64_t)T.sleep_ns_max + 1) - 1000;
        uint64_t before = lio_run_counts_now().sleeps;
        lc_result r = lio_sleep_until((lio_deadline){ by });
        bool waited = lio_run_counts_now().sleeps != before;
        sim_trace("sleeper %d until %lld: %d", (int)id, (long long)(by - sim_now()), r.error);
        if (r.error == LC_ERR_CANCELED) {
            T.cancels++;
            if (!close_passed()) sim_violation("sleeper %d is cancelled before the close's deadline", (int)id);
            return;
        }
        if (r.error != 0 || r.value != 0)
            sim_violation("sleeper %d's sleep gives %d, %lld", (int)id, r.error, (long long)r.value);
        if (sim_now() < by)
            sim_violation("invariant 5.2: sleeper %d's sleep ends %lld ns before its deadline", (int)id,
                          (long long)(by - sim_now()));
        if (waited) {
            T.sleeps++;
            if (by < T.last_woke)
                sim_violation("invariant 5.2: a sleep until %lld ends after one until %lld", (long long)by,
                              (long long)T.last_woke);
            T.last_woke = by;
        }
    }
}

static void task_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (intptr_t i = 0; i < T.count; i++)
        if (lc_is_err(lio_spawn_sized(&scope, task_reader, (void *)i, LIO_STACK_16K)))
            sim_violation("a reader's spawn fails");
    for (intptr_t i = 0; i < T.sleepers; i++)
        if (lc_is_err(lio_spawn_sized(&scope, task_sleeper, (void *)i, LIO_STACK_16K)))
            sim_violation("a sleeper's spawn fails");
    lc_result closed = lio_scope_close(&scope, (lio_deadline){ T.close_by });
    sim_trace("close: %d %lld", closed.error, (long long)closed.value);
    if (closed.error == LC_ERR_CANCELED && !close_passed())
        sim_violation("the close cancels its tasks before its deadline");
    if (closed.error != 0 && closed.error != LC_ERR_CANCELED) sim_violation("the close gives %d", closed.error);
    if (closed.error == 0 && closed.value != 0) sim_violation("the close says %lld were cancelled", (long long)closed.value);
}

static int run_tasks_seed(uint64_t seed, int32_t trace_fd) {
    memset(&T, 0, sizeof T);
    sim_config config = { .seed = seed, .trace_fd = trace_fd };
    sim_start(&config);
    uint64_t pick = sim_below(10);
    config.work = pick < 4 ? SIM_WORK_ALL : pick < 8 ? SIM_WORK_SOME : SIM_WORK_ONE;
    pick = sim_below(20);
    config.registers = pick < 10 ? SIM_REGISTER_7_0 : pick < 19 ? SIM_REGISTER_6_12 : SIM_REGISTER_NONE;
    config.fault_permille = sim_below(2) ? 0 : 1 + (uint32_t)sim_below(40);
    config.defer_permille = (uint32_t)sim_below(500);
    config.short_permille = (uint32_t)sim_below(500);
    static const int64_t jitters[] = { 0, 1000, 50000 };
    config.clock_jitter_ns = jitters[sim_below(3)];
    sim_start(&config);
    (void)sim_rand();

    /* The peers, each read by a task, and each ending in a half-close or
     * a reset, so that a read that its cancel cannot cut, as one the
     * kernel's worker runs, ends too */
    int64_t t = sim_now();
    T.count = (int32_t)sim_below(TASK_PEERS + 1);
    for (int32_t i = 0; i < T.count; i++) {
        task_peer *p = &T.peers[i];
        p->conn = sim_peer_open();
        p->fd = sim_conn_fd(p->conn);
        for (int r = 0; r < 4; r++) p->sizes[r] = 1 + (uint32_t)sim_below(sim_below(2) ? 16 : BUF);
        uint64_t limit = sim_below(10);
        p->limit_ns = limit < 2 ? -1 : ms(1 + (int64_t)sim_below(limit < 6 ? 30 : 300));
        uint32_t chunks = (uint32_t)sim_below(9);
        int64_t at = t, spread = ms(1 + (int64_t)sim_below(600));
        uint8_t bytes[BUF];
        for (uint32_t c = 0; c < chunks; c++) {
            uint32_t length = 1 + (uint32_t)sim_below(sim_below(2) ? 32 : 400);
            for (uint32_t b = 0; b < length; b++) bytes[b] = pattern(p->conn, p->sent + b);
            at += 1 + (int64_t)sim_below((uint64_t)spread / (chunks ? chunks : 1) + 1);
            sim_peer_send(p->conn, at, bytes, length);
            p->sent += length;
        }
        if (p->limit_ns > 0 && sim_below(2) == 0) sim_peer_race(p->conn, p->limit_ns);
        if (sim_below(5) == 0) sim_peer_reset(p->conn, t + (int64_t)sim_below((uint64_t)(at - t + ms(100))));
        else sim_peer_shutdown(p->conn, at + (int64_t)sim_below((uint64_t)ms(100)));
    }
    T.sleepers = (int32_t)sim_below(TASK_SLEEPERS + 1);
    T.sleep_ns_max = ms(1 + (int64_t)sim_below(sim_below(2) ? 5 : 500));
    T.close_by = sim_below(3) == 0 ? t + ms(1 + (int64_t)sim_below(700)) : INT64_MAX;
    T.last_woke = INT64_MIN;
    sim_trace("tasks: peers %d sleepers %d close %lld", T.count, T.sleepers,
              (long long)(T.close_by == INT64_MAX ? -1 : T.close_by - t));

    lio_options options = lio_options_default();
    options.max_tasks = TASK_PEERS + TASK_SLEEPERS + 1;
    lc_result r = lio_run_on(sim_kernel(), &options, task_main, NULL);
    sim_trace("run: %d", r.error);
    int32_t expect = config.registers == SIM_REGISTER_NONE ? LC_ERR_OPNOTSUPP : 0;
    if (r.error != expect) sim_violation("lio_run gives %d, where %d was expected", r.error, expect);
    for (int32_t i = 0; i < T.count; i++) {
        task_peer *p = &T.peers[i];
        if (r.error == 0 && !p->ended) sim_violation("task %d never ended", p->conn);
        if (sim_peer_received(p->conn, NULL, 0) != 0) sim_violation("peer %d got bytes from a reader", p->conn);
        (void)sim_kernel()->close_file(p->fd);
    }
    sim_finish();
    sim_counts kernel = sim_counts_of();
    printf("tasks seed %llu: %s, %d peers, %d sleepers, sleeps %llu, timeouts %llu, cancels %llu, enters %llu, "
           "completions %llu, trace %016llx\n",
           (unsigned long long)seed, sim_violations() ? "VIOLATED" : "ok", T.count, T.sleepers,
           (unsigned long long)T.sleeps, (unsigned long long)T.timeouts, (unsigned long long)T.cancels,
           (unsigned long long)kernel.enters, (unsigned long long)kernel.completed,
           (unsigned long long)sim_trace_hash());
    fflush(stdout);
    return sim_violations() ? 3 : 0;
}

/* ===== A.6: cancellation, the grace, and the end of a run =====
 *
 * The second part of each --tasks seed's run: lio_run on the simulated
 * kernel, in a simulation of its own from the same seed, whose trace
 * begins with the first part's hash. Workers each take a lock (a count of
 * the model's), a block of memory and a handle, their peer's socket, then
 * wait, each as its kind says: a reader reads its peer's stream, into its
 * block or into a buffer on its stack, and once the stream ends sleeps; a
 * sleeper sleeps, with LIO_NO_DEADLINE or a deadline far off; a yielder
 * yields, computing a little between; a closer closes a scope of its own,
 * whose one task sleeps; a gracer reads as a reader does, and once
 * cancelled asks for its grace (lio_grace) and makes one last wait, a read
 * or a sleep, with a deadline of the seed's; a stubborn one ignores its
 * cancel and computes on for ever. Once its wait gives LC_ERR_CANCELED, a
 * worker tries a sleep, a read and a yield, then gives back what it holds:
 * its handle (lio_close), its block, its lock. What cancels them, as the
 * seed says: the first task's cancel of their scope; its close of the
 * scope at a deadline; a task that ends the run (src/task.h's
 * lio_run_end_now, A.9's stop to come); or io_uring_enter, failing with
 * EBADF from one enter of the seed's on, that task ending the run later
 * if it has not failed by then. Stubborn workers come only where the
 * run's end does. The kernel interrupts a request its worker runs as a
 * cancel finds it, or not, so that a read whose peer is silent may never
 * end; the ring outlives its close, as when a child of fork holds it, or
 * not; and each close of an fd by the loop is checked against 2.5.
 *
 * The model:
 *   - no wait gives LC_ERR_CANCELED, with nothing moved, before a cancel
 *     came, and a worker's read gives its peer's next bytes, the end of
 *     the stream, or its reset, as the read raced its cancel; never
 *     LC_ERR_INTR, by the EINTR rule (src/task.h), where it holds;
 *   - each wait of a cancelled task fails at once with LC_ERR_CANCELED,
 *     but within its grace; lio_grace gives 0 the first time, but on a
 *     ring that failed, and LC_ERR_CANCELED after; a wait in the grace
 *     ends by its own deadline only when that comes before the grace's
 *     end, and else with LC_ERR_CANCELED, not before the grace's end, nor
 *     long after it, but for a read that the kernel would not cancel,
 *     which ends as the kernel ends it;
 *   - each worker that ended gave back its lock, its memory and its
 *     handle, whose socket the loop closed;
 *   - lio_run gives EBADF only where the enters failed, and as .value the
 *     count of the tasks that never ended; none is given up before the
 *     bound, 1 s after the run's end began, but where the ring failed, and
 *     there only those with a read in the kernel, which no completion can
 *     end any more, or that ignore their cancel; a
 *     task that ignores its cancel is given up within a few ms of the
 *     bound; and the loop leaves open the socket of a task given up only
 *     with a read on it the loop could not see end (2.4);
 *   - the kernel's own checks hold, as a stack unmapped while a request
 *     names it (2.3); and a ring that outlives its close completes what it
 *     holds, at sim_finish, into the given-up tasks' memory, which must
 *     still be theirs. */

#define C_MAX      10
#define C_STOP_NS  (1000 * NS_PER_MS)   /* src/task.c's bound: design.md's default */
#define C_GRACE_NS (250 * NS_PER_MS)    /* and its grace */
#define C_SLACK_NS (20 * NS_PER_MS)     /* past a bound, for the passes to act on it */

enum { C_READER, C_SLEEPER, C_YIELDER, C_CLOSER, C_GRACER, C_STUBBORN, C_KINDS };
enum { C_BY_CANCEL, C_BY_CLOSE, C_BY_END, C_BY_FAILURE, C_SOURCES };

typedef struct {
    int32_t    kind, conn;
    lio_handle handle;
    uint8_t   *block;
    uint32_t   sent, read, rounds;
    uint32_t   read_sizes[4];
    int64_t    last_ns;        /* a gracer's last wait's deadline, after its start */
    bool       on_stack;       /* a reader reads into its stack, else into its block */
    bool       far;            /* a sleeper's deadline is far off, else LIO_NO_DEADLINE */
    bool       in_read;        /* in a read's wait */
    bool       ended, child_ended;
} cworker;

static struct {
    cworker  w[C_MAX];
    int32_t  count;
    int32_t  source;
    int64_t  at;               /* the cancel's time, the close's deadline, or the run's end's */
    int64_t  cancel_from;      /* when the first cancel was made, as its maker saw it */
    int64_t  end_from;         /* when the run's end began, as far as the tasks saw */
    bool     ender, ender_ended, main_ended;
    int32_t  locks;
    uint64_t cancels, graces, last_waits;
} C;

static int32_t c_index(const cworker *w) {
    return (int32_t)(w - C.w);
}

/* Whether io_uring_enter has failed: the only faults of this part */
static bool c_failed(void) {
    return sim_counts_of().faults > 0;
}

/* Whether a cancel has come by now */
static bool c_cancel_came(void) {
    return sim_now() >= C.cancel_from || (C.source == C_BY_CLOSE && sim_now() >= C.at) || c_failed();
}

static void c_cancelled(int32_t i, const char *what, lc_result r) {
    C.cancels++;
    if (r.value != 0) sim_violation("worker %d's %s gives LC_ERR_CANCELED, and says it moved %lld", i, what,
                                    (long long)r.value);
    if (!c_cancel_came()) sim_violation("worker %d's %s gives LC_ERR_CANCELED before any cancel", i, what);
}

static lc_result c_read(cworker *w, uint8_t *buf, uint32_t asked, lio_deadline by) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = asked,
                       .asked = asked, .on_handle = true, .handle = w->handle };
    w->in_read = true;
    lc_result r = lio_task_wait_op(&op, by);
    w->in_read = false;
    return r;
}

/* A worker's read's result: 1 to read on, 0 once its stream has ended, -1
 * once it is cancelled */
static int c_check_read(cworker *w, lc_result r, const uint8_t *buf, uint32_t asked) {
    int32_t i = c_index(w);
    if (r.error == 0 && r.value > 0) {
        if ((uint64_t)r.value > asked) {
            sim_violation("invariant 8.1: worker %d's read of %u gives %lld", i, asked, (long long)r.value);
            return 0;
        }
        for (int64_t b = 0; b < r.value; b++)
            if (buf[b] != pattern(w->conn, w->read + (uint32_t)b)) {
                sim_violation("worker %d's read gives byte %u of its stream as 0x%02x, where the peer sent 0x%02x",
                              i, w->read + (uint32_t)b, buf[b], pattern(w->conn, w->read + (uint32_t)b));
                return 0;
            }
        w->read += (uint32_t)r.value;
        return 1;
    }
    if (r.error == 0) {
        if (!sim_conn_shut(w->conn)) sim_violation("worker %d's read gives the end of a stream not ended", i);
        return 0;
    }
    if (r.error == LC_ERR_CANCELED) {
        c_cancelled(i, "read", r);
        return -1;
    }
    if (r.error == LC_ERR_CONNRESET && sim_conn_reset(w->conn)) return 0;
#if LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT
    if (r.error == LC_ERR_INTR) {
        sim_violation("worker %d's read gives LC_ERR_INTR: its cancel's cut, which the EINTR rule makes "
                      "LC_ERR_CANCELED", i);
        return -1;
    }
#else
    if (r.error == LC_ERR_INTR && c_cancel_came() && sim_take_fault(w->conn, -LC_ERR_INTR)) return -1;
#endif
    sim_violation("worker %d's read gives %d, %lld, which neither the peer nor the kernel made", i, r.error,
                  (long long)r.value);
    return 0;
}

/* A wait that only a cancel ends */
static void c_wait_for_the_cancel(cworker *w, const char *what, lc_result r) {
    if (r.error == LC_ERR_CANCELED) c_cancelled(c_index(w), what, r);
    else sim_violation("worker %d's %s gives %d, %lld, not LC_ERR_CANCELED", c_index(w), what, r.error,
                       (long long)r.value);
}

/* Each wait of a cancelled task, outside its grace: LC_ERR_CANCELED at once,
 * with nothing submitted */
static void c_later_waits(cworker *w, uint8_t *buf) {
    int32_t i = c_index(w);
    lio_run_counts before = lio_run_counts_now();
    lc_result r[3];
    r[0] = lio_sleep_until(lio_after_ms(1));
    r[1] = c_read(w, buf, 1, LIO_NO_DEADLINE);
    /* neither waited, nor staged anything */
    lio_run_counts after = lio_run_counts_now();
    if (after.waits != before.waits || after.sleeps != before.sleeps || after.passes != before.passes)
        sim_violation("worker %d is cancelled, and its sleep or its read waits", i);
    r[2] = lio_yield();
    static const char *const names[3] = { "a sleep", "a read", "a yield" };
    for (int32_t k = 0; k < 3; k++)
        if (r[k].error != LC_ERR_CANCELED)
            sim_violation("worker %d is cancelled, and %s gives %d, not LC_ERR_CANCELED at once", i, names[k],
                          r[k].error);
}

/* A gracer's grace: lio_grace, then a last wait, with a deadline of the
 * seed's, which the grace's end bounds */
static void c_grace(cworker *w, uint8_t *buf, bool reads) {
    int32_t i = c_index(w);
    int64_t t0 = sim_now();
    lc_result g = lio_grace();
    int64_t t1 = sim_now();
    sim_trace("worker %d grace: %d", i, g.error);
    if (g.error == LC_ERR_CANCELED) {
        if (!c_failed()) sim_violation("worker %d's first lio_grace gives LC_ERR_CANCELED, its ring sound", i);
        return;
    }
    if (g.error != 0) sim_violation("worker %d's lio_grace gives %d", i, g.error);
    C.graces++;
    if (lio_grace().error != LC_ERR_CANCELED) sim_violation("worker %d's second lio_grace is not LC_ERR_CANCELED", i);
    int64_t g_min = t0 + C_GRACE_NS, g_max = t1 + C_GRACE_NS;
    lio_deadline by = { lio_now().ns + w->last_ns };
    lc_result r = reads ? c_read(w, buf, w->read_sizes[0], by) : lio_sleep_until(by);
    int64_t now = sim_now();
    C.last_waits++;
    sim_trace("worker %d last %s: %d %lld", i, reads ? "read" : "sleep", r.error, (long long)r.value);
    if (c_failed()) return;   /* no wait runs on a ring that failed */
    /* A read the kernel would not cancel, its worker running it, ends
     * when the kernel ends it, as a wait returns only once its last
     * completion is reaped (2.1): only then may it outlive the bound */
    int64_t bound = by.ns < g_max ? by.ns : g_max;
    bool kernels = reads && r.error != LC_ERR_CANCELED && r.error != LC_ERR_TIMEDOUT;
    if (now > bound + C_SLACK_NS && !kernels)
        sim_violation("a wait in worker %d's grace outlives the grace: it ends %lld ns after the earlier of its "
                      "deadline and the grace's end", i, (long long)(now - bound));
    if (r.error == LC_ERR_CANCELED) {
        if (now < g_min) sim_violation("worker %d's wait in its grace is cancelled %lld ns before the grace's end", i,
                                       (long long)(g_min - now));
        if (r.value != 0) sim_violation("worker %d's wait in its grace is cut, and says it moved %lld", i,
                                        (long long)r.value);
    } else if (r.error == LC_ERR_TIMEDOUT || (!reads && r.error == 0)) {
        if (now < by.ns) sim_violation("invariant 5.2: worker %d's last wait ends before its deadline", i);
        if (by.ns > g_max) sim_violation("a wait in worker %d's grace outlives the grace: its deadline, %lld ns "
                                         "after the grace's end, ended it", i, (long long)(by.ns - g_max));
    } else if (reads) {
        (void)c_check_read(w, r, buf, w->read_sizes[0]);
    } else {
        sim_violation("worker %d's sleep in its grace gives %d", i, r.error);
    }
    /* The grace may run still: a sleep for ever ends at its end, or at
     * once, should the ring fail, as no deadline can be waited for then */
    if (sim_now() < g_min) {
        lc_result last = lio_sleep_until(LIO_NO_DEADLINE);
        if (last.error != LC_ERR_CANCELED ||
            (!c_failed() && (sim_now() < g_min || sim_now() > g_max + C_SLACK_NS)))
            sim_violation("worker %d's sleep for ever in its grace gives %d, %lld ns from the grace's end", i,
                          last.error, (long long)(sim_now() - g_min));
    }
}

/* A task that ignores its cancel: it computes on, and the run's end must
 * give it up at its bound */
[[noreturn]] static void c_stubborn(cworker *w) {
    for (;;) {
        sim_busy(NS_PER_MS);
        (void)lio_yield();
        if (c_failed() && C.end_from == INT64_MAX) C.end_from = sim_now();
        if (C.end_from != INT64_MAX && sim_now() > C.end_from + C_STOP_NS + C_SLACK_NS) {
            sim_violation("worker %d ignores its cancel, and runs %lld ns past the end's bound", c_index(w),
                          (long long)(sim_now() - C.end_from - C_STOP_NS));
            fflush(stdout);
            exit(3);
        }
    }
}

static void c_child(void *arg) {
    cworker *w = arg;
    c_wait_for_the_cancel(w, "closer's task's sleep", lio_sleep_until(LIO_NO_DEADLINE));
    w->child_ended = true;
}

static void c_worker(void *arg) {
    cworker *w = arg;
    int32_t i = c_index(w);
    C.locks++;
    w->block = malloc(BUF);
    lio_handle_result h = lio_adopt(sim_conn_fd(w->conn));
    if (w->block == NULL || h.error != 0) {
        sim_violation("worker %d cannot take what it holds: %d", i, h.error);
        return;
    }
    w->handle = h.value;
    uint8_t on_stack[BUF];
    uint8_t *buf = w->on_stack ? on_stack : w->block;
    bool reads = w->kind == C_READER || w->kind == C_GRACER;
    bool cancelled = false;
    switch (w->kind) {
    case C_READER:
    case C_GRACER: {
        int state = 1;
        while (state > 0) {
            uint32_t asked = w->read_sizes[w->rounds++ % 4];
            lc_result r = c_read(w, buf, asked, LIO_NO_DEADLINE);
            sim_trace("worker %d read %u: %d %lld", i, asked, r.error, (long long)r.value);
            state = c_check_read(w, r, buf, asked);
        }
        cancelled = state < 0;
        if (!cancelled) reads = false;   /* its stream ended: a gracer's last wait is a sleep */
        break;
    }
    case C_SLEEPER:
        c_wait_for_the_cancel(w, "sleep", lio_sleep_until(w->far ? lio_after_ms(100000) : LIO_NO_DEADLINE));
        cancelled = true;
        break;
    case C_YIELDER: {
        lc_result r;
        do {
            sim_busy(1 + (int64_t)sim_below(200000));
            r = lio_yield();
        } while (r.error == 0);
        c_wait_for_the_cancel(w, "yield", r);
        cancelled = true;
        break;
    }
    case C_CLOSER: {
        lio_scope inner;
        lio_scope_open(&inner);
        if (lc_is_err(lio_spawn(&inner, c_child, w))) sim_violation("worker %d's task is not spawned", i);
        lc_result r = lio_scope_close(&inner, LIO_NO_DEADLINE);
        if (r.value != 1) sim_violation("worker %d's close says %lld of its 1 task were cancelled", i,
                                        (long long)r.value);
        r.value = 0;
        c_wait_for_the_cancel(w, "close", r);
        cancelled = true;
        break;
    }
    case C_STUBBORN:
        c_wait_for_the_cancel(w, "sleep", lio_sleep_until(LIO_NO_DEADLINE));
        c_stubborn(w);
    }
    /* A stream that ended: the worker waits for its cancel */
    if (!cancelled) c_wait_for_the_cancel(w, "sleep after its stream", lio_sleep_until(LIO_NO_DEADLINE));
    if (w->kind == C_GRACER) c_grace(w, buf, reads);
    c_later_waits(w, buf);
    /* What it holds, given back */
    if (lio_close(w->handle).error != 0) sim_violation("worker %d's close of its handle fails", i);
    free(w->block);
    w->block = NULL;
    C.locks--;
    w->ended = true;
    sim_trace("worker %d ends", i);
}

static void c_ender(void *arg) {
    (void)arg;
    lc_result s = lio_sleep_until((lio_deadline){ C.at });
    if (s.error == LC_ERR_CANCELED && !c_failed()) sim_violation("the ender's sleep is cancelled, its ring sound");
    if (s.error != 0 && s.error != LC_ERR_CANCELED) sim_violation("the ender's sleep gives %d", s.error);
    if (C.end_from == INT64_MAX) C.end_from = sim_now();
    if (C.cancel_from == INT64_MAX) C.cancel_from = sim_now();
    sim_trace("the run's end");
    lio_run_end_now();
    if (lio_yield().error != LC_ERR_CANCELED) sim_violation("the ender's yield after the end is not LC_ERR_CANCELED");
    C.ender_ended = true;
}

static void c_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < C.count; i++)
        if (lc_is_err(lio_spawn(&scope, c_worker, &C.w[i]))) sim_violation("worker %d is not spawned", i);
    if (C.ender && lc_is_err(lio_spawn(&scope, c_ender, NULL))) sim_violation("the ender is not spawned");
    lc_result closed;
    if (C.source == C_BY_CANCEL) {
        lc_result s = lio_sleep_until((lio_deadline){ C.at });
        if (s.error != 0) sim_violation("the first task's sleep gives %d", s.error);
        C.cancel_from = sim_now();
        sim_trace("the scope's cancel");
        lio_scope_cancel(&scope);
        closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    } else {
        closed = lio_scope_close(&scope, C.source == C_BY_CLOSE ? (lio_deadline){ C.at } : LIO_NO_DEADLINE);
    }
    sim_trace("cleanup close: %d %lld", closed.error, (long long)closed.value);
    int64_t tasks = C.count + (C.ender ? 1 : 0);
    if (tasks > 0 && (closed.error != LC_ERR_CANCELED || closed.value != tasks))
        sim_violation("the scope's close gives %d, %lld, where its %lld tasks were all cancelled", closed.error,
                      (long long)closed.value, (long long)tasks);
    if (tasks == 0 && (closed.error != 0 || closed.value != 0))
        sim_violation("the close of an empty scope gives %d, %lld", closed.error, (long long)closed.value);
    C.main_ended = true;
}

static int run_cleanup(uint64_t seed, int32_t trace_fd, uint64_t first_hash) {
    memset(&C, 0, sizeof C);
    sim_config config = { .seed = seed, .trace_fd = trace_fd, .closes_checked = true };
    sim_start(&config);
    uint64_t pick = sim_below(10);
    config.work = pick < 4 ? SIM_WORK_ALL : pick < 8 ? SIM_WORK_SOME : SIM_WORK_ONE;
    config.registers = sim_below(2) ? SIM_REGISTER_7_0 : SIM_REGISTER_6_12;
    config.defer_permille = (uint32_t)sim_below(500);
    config.short_permille = (uint32_t)sim_below(500);
    static const int64_t jitters[] = { 0, 1000, 50000 };
    config.clock_jitter_ns = jitters[sim_below(3)];
    config.cancel_interrupts = sim_below(2);
    config.ring_outlives_close = sim_below(4) == 0;
    sim_start(&config);
    sim_trace("cleanup: the first part's trace %016llx", (unsigned long long)first_hash);
    (void)sim_rand();

    int64_t t = sim_now();
    C.source = (int32_t)sim_below(C_SOURCES);
    C.at = t + ms(1 + (int64_t)sim_below(300));
    C.cancel_from = C.end_from = INT64_MAX;
    C.ender = C.source >= C_BY_END;
    if (C.source == C_BY_FAILURE)
        sim_script((sim_fault){ .opcode = SIM_ENTER, .conn = -1, .nth = 1 + (uint32_t)sim_below(40),
                                .error = -LC_ERR_BADF, .from_then_on = true });
    C.count = (int32_t)sim_below(C_MAX + 1);
    for (int32_t i = 0; i < C.count; i++) {
        cworker *w = &C.w[i];
        w->kind = (int32_t)sim_below(C_KINDS);
        if (w->kind == C_STUBBORN && !C.ender) w->kind = C_READER;
        w->conn = sim_peer_open();
        for (int r = 0; r < 4; r++) w->read_sizes[r] = 1 + (uint32_t)sim_below(sim_below(2) ? 16 : BUF);
        w->on_stack = sim_below(2);
        w->far = sim_below(2);
        w->last_ns = ms(1 + (int64_t)sim_below(400));
        uint32_t chunks = (uint32_t)sim_below(6);
        int64_t at = t, spread = ms(1 + (int64_t)sim_below(400));
        uint8_t bytes[BUF];
        for (uint32_t c = 0; c < chunks; c++) {
            uint32_t length = 1 + (uint32_t)sim_below(sim_below(2) ? 32 : 400);
            for (uint32_t b = 0; b < length; b++) bytes[b] = pattern(w->conn, w->sent + b);
            at += 1 + (int64_t)sim_below((uint64_t)spread / (chunks ? chunks : 1) + 1);
            sim_peer_send(w->conn, at, bytes, length);
            w->sent += length;
        }
        /* A silent peer's read may never end once its cancel finds it in
         * the kernel's worker: only where the interrupt or the run's end
         * ends it */
        uint64_t end = sim_below(6);
        bool silent_ok = config.cancel_interrupts || C.ender;
        if (end == 0) sim_peer_reset(w->conn, at + (int64_t)sim_below((uint64_t)ms(100)));
        else if (end < 3 || !silent_ok) sim_peer_shutdown(w->conn, at + (int64_t)sim_below((uint64_t)ms(400)));
    }
    sim_trace("cleanup: workers %d source %d at %lld", C.count, C.source, (long long)(C.at - t));

    lc_result r = lio_run_on(sim_kernel(), NULL, c_main, NULL);
    bool failed = c_failed();
    sim_trace("cleanup: lio_run returns %d %lld", r.error, (long long)r.value);
    if (r.error != (failed ? LC_ERR_BADF : 0))
        sim_violation("lio_run gives %d, where %d was expected", r.error, failed ? LC_ERR_BADF : 0);
    int64_t alive = !C.main_ended + (C.ender && !C.ender_ended);
    for (int32_t i = 0; i < C.count; i++) {
        const cworker *w = &C.w[i];
        alive += !w->ended + (w->kind == C_CLOSER && !w->child_ended);
    }
    if (r.value != alive)
        sim_violation("lio_run says it gave up %lld tasks, where %lld never ended", (long long)r.value,
                      (long long)alive);
    if (r.value > 0 && !failed) {
        if (C.end_from == INT64_MAX)
            sim_violation("lio_run gave up %lld tasks, and the run never ended (LIO-no-cleanup)", (long long)r.value);
        else if (sim_now() < C.end_from + C_STOP_NS)
            sim_violation("lio_run gave up %lld tasks %lld ns after its end began, before the bound: a task that "
                          "waits as its run ends must be resumed (LIO-no-cleanup)",
                          (long long)r.value, (long long)(sim_now() - C.end_from));
    }
    int32_t holding = 0;
    for (int32_t i = 0; i < C.count; i++) {
        cworker *w = &C.w[i];
        if (w->ended) {
            if (!sim_conn_closed_by_loop(w->conn)) sim_violation("worker %d ended, and its socket is open", i);
        } else {
            holding++;
            if (!sim_conn_closed_by_loop(w->conn)) sim_conn_given_up(w->conn);
            /* On a ring that failed, only a task whose read is in the
             * kernel, or one that ignores its cancel, cannot end */
            if (failed && !w->in_read && w->kind != C_STUBBORN)
                sim_violation("worker %d is given up on a ring that failed, with nothing of its in the kernel", i);
        }
    }
    if (C.locks != holding) sim_violation("%d locks are held, by %d workers given up", C.locks, holding);
    sim_finish();
    /* The memory of the workers given up, which the kernel may have
     * written until now */
    for (int32_t i = 0; i < C.count; i++) free(C.w[i].block);
    printf("tasks seed %llu cleanup: %s, %d workers, source %d, error %d, given up %lld, cancels %llu, graces %llu, "
           "trace %016llx\n",
           (unsigned long long)seed, sim_violations() ? "VIOLATED" : "ok", C.count, C.source, r.error,
           (long long)r.value, (unsigned long long)C.cancels, (unsigned long long)C.graces,
           (unsigned long long)sim_trace_hash());
    fflush(stdout);
    return sim_violations() ? 3 : 0;
}

/* ===== A.9: stopping =====
 *
 * The third part of each --tasks seed's run: lio_run with a stopper in its
 * options, on the simulated kernel, in a simulation of its own from the
 * same seed, whose trace begins with the earlier parts' hash. Workers
 * wait for the stop: sleepers, with a deadline far off (so that the run's
 * wait in the kernel has a timeout) or none; readers, on peers that stay
 * silent, through handles. The stop comes, as the seed says:
 *   S_BEFORE    before the run, once or more, as a SIGTERM handler during a
 *               program's start: the run is to begin its end before main
 *               waits, main's first wait, a sleep of 100 s, giving
 *               LC_ERR_CANCELED at once; then a second run with the same
 *               stopper must not be stopped: the stop is used once;
 *   S_WAIT      at a time of the seed's, inside the run's wait in the
 *               kernel, as from another thread or a signal handler: the
 *               run must wake for it (lio-1's shape), its first sleeper
 *               cancelled within S_WAKE_NS of the stop;
 *   S_STUCK     as the run's wait would last for ever, every worker
 *               waiting with no deadline: the run must wake for it;
 *   S_GRACE     while a worker is in its grace, after the first task's
 *               cancel of their scope: the grace runs on, bounded as ever;
 *   S_END       during the end that a task began (lio_run_end_now): it
 *               changes nothing;
 *   S_TASK      from a task of the run, on the run's own stopper;
 *   S_CLOSE     as the run, ended on its own, closes its eventfd: the stop
 *               must find it out of the stopper already, and write
 *               nothing; and the next run is not stopped;
 *   S_WRITING   from "another thread" that marks the stop, then is held in
 *               the middle of its write, which it makes later: at a time
 *               of the seed's, at a nap of the run's end as it waits for
 *               it, or never; a ticker task makes the run look at the mark
 *               every ms. The run must close its eventfd only after that
 *               write, or, for a write that never comes, leave it open;
 *   S_WAKE_FAILS the read of the eventfd fails, EBADF: the run ends, every
 *               worker cancelled, and lio_run gives EBADF.
 * Where the run's end comes, a worker may ignore its cancel (stubborn),
 * computing on, and a reader's read may be one the kernel's worker runs
 * and the cancel cannot cut, as the seed says: the run gives them up at
 * its bound, with its eventfd's read cancelled and reaped, and its eventfd
 * closed, all the same.
 * The model:
 *   - no worker's wait gives LC_ERR_CANCELED before the stop (or the
 *     cancel, or the end, or the failed read), and each gives it after;
 *   - lio_run gives 0 (EBADF for S_WAKE_FAILS), and as .value the tasks
 *     that never ended: only stubborn ones, readers whose read the cancel
 *     could not cut, and the tasks that wait for them, and none before the
 *     end's bound;
 *   - the kernel's checks: no stop writes into an eventfd that is not
 *     open (a closed one, whose number may be another file's), the
 *     eventfd is closed only with no read in flight on it (2.5), and is
 *     closed at the end, but where the run is to leave it open. */

#define S_MAX      6
#define S_WAKE_NS  (2 * NS_PER_MS)      /* from a stop to the first sleeper's cancel */
#define S_FAR_NS   (100000 * NS_PER_MS) /* a deadline the run must not wait for */

enum { S_BEFORE, S_WAIT, S_STUCK, S_GRACE, S_END, S_TASK, S_CLOSE, S_WRITING, S_WAKE_FAILS, S_KINDS };
enum { S_SLEEPER, S_FOREVER, S_READER, S_WORKER_KINDS, S_STUBBORN = S_WORKER_KINDS };
enum { S_WRITE_AT, S_WRITE_AT_NAP, S_WRITE_NEVER };

typedef struct {
    int32_t    kind, conn;
    lio_handle handle;
    bool       gracer;          /* S_GRACE: asks for its grace once cancelled */
    bool       ended;
    int64_t    cancelled_at;
} sworker;

static lio_stopper s_stopper = LIO_STOPPER_INIT;

static struct {
    int32_t  scenario;
    sworker  w[S_MAX];
    int32_t  count;
    int64_t  t0;
    int64_t  at;                /* the stop's time, or the scope cancel's, or the end's */
    int64_t  stop_at;           /* when the stop was made, INT64_MAX before */
    int64_t  cancel_from;       /* when the first reason to cancel came, INT64_MAX before */
    int64_t  end_from;          /* when the run's end began, by a stop, an end or a failed read */
    int64_t  first_cancel;      /* when a sleeper first saw LC_ERR_CANCELED */
    int32_t  write_mode;
    int64_t  write_at;
    uint32_t write_nap;
    bool     entered, written;
    lio_stop_window window;
    bool     main_ended, ticker_ended, ender_ended, second;
    int32_t  main_first;        /* S_BEFORE: main's first wait's error */
} SS;

static void s_cancel_came(void) {
    if (SS.cancel_from == INT64_MAX) SS.cancel_from = sim_now();
}

static void s_stop(void *arg) {
    (void)arg;
    sim_trace("stop");
    if (SS.stop_at == INT64_MAX) SS.stop_at = sim_now();
    if (SS.end_from == INT64_MAX) SS.end_from = sim_now();
    s_cancel_came();
    lio_stop(&s_stopper);
}

static bool s_stuck(void *arg) {
    if (SS.scenario != S_STUCK || SS.stop_at != INT64_MAX) return false;
    s_stop(arg);
    return true;
}

/* S_WRITING: the stop's mark, then its write later */
static void s_enter(void *arg) {
    (void)arg;
    sim_trace("stop marked");
    SS.stop_at = sim_now();
    if (SS.end_from == INT64_MAX) SS.end_from = sim_now();
    s_cancel_came();
    SS.entered = lio_stop_enter(&s_stopper, &SS.window);
    if (!SS.entered) sim_violation("the first stop of a run with its eventfd published counts no write");
}

static void s_finish(void *arg) {
    (void)arg;
    if (!SS.entered || SS.written) return;
    SS.written = true;
    sim_trace("stop writes");
    lio_stop_write(&SS.window);
    lio_stop_leave(&s_stopper);
}

static void s_nap(void *arg) {
    if (SS.write_mode == S_WRITE_AT_NAP && SS.write_nap > 0 && --SS.write_nap == 0) s_finish(arg);
}

static void s_closed(void *arg) {
    if (SS.scenario != S_CLOSE || SS.second) return;
    uint64_t writes = sim_stop_writes();
    s_stop(arg);
    if (sim_stop_writes() != writes) sim_violation("a stop made as the run closes its eventfd writes it");
}

static void s_cancelled(sworker *w, const char *what, lc_result r) {
    int32_t i = (int32_t)(w - SS.w);
    if (r.error != LC_ERR_CANCELED) {
        sim_violation("worker %d's %s gives %d, %lld, where only a cancel could end it", i, what, r.error,
                      (long long)r.value);
        return;
    }
    w->cancelled_at = sim_now();
    if (sim_now() < SS.cancel_from) sim_violation("worker %d's %s is cancelled before any stop or cancel", i, what);
    if (w->kind != S_READER && sim_now() < SS.first_cancel) SS.first_cancel = sim_now();
}

/* A worker that ignores its cancel: the run's end gives it up at its bound */
[[noreturn]] static void s_stubborn(sworker *w) {
    for (;;) {
        sim_busy(NS_PER_MS);
        (void)lio_yield();
        if (SS.end_from != INT64_MAX && sim_now() > SS.end_from + C_STOP_NS + C_SLACK_NS) {
            sim_violation("worker %d ignores its cancel, and runs %lld ns past the end's bound", (int)(w - SS.w),
                          (long long)(sim_now() - SS.end_from - C_STOP_NS));
            fflush(stdout);
            exit(3);
        }
    }
}

static void s_worker(void *arg) {
    sworker *w = arg;
    int32_t i = (int32_t)(w - SS.w);
    lc_result r;
    if (w->kind == S_STUBBORN) s_stubborn(w);
    if (w->kind == S_READER) {
        uint8_t buf[64];
        lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = sizeof buf,
                           .asked = sizeof buf, .on_handle = true, .handle = w->handle };
        r = lio_task_wait_op(&op, LIO_NO_DEADLINE);
        s_cancelled(w, "read", r);
    } else {
        r = lio_sleep_until(w->kind == S_SLEEPER ? lio_after_ns(S_FAR_NS) : LIO_NO_DEADLINE);
        s_cancelled(w, "sleep", r);
    }
    sim_trace("worker %d: %d", i, r.error);
    if (w->gracer && lio_grace().error == 0) {
        int64_t t = sim_now();
        lc_result g = lio_sleep_until(LIO_NO_DEADLINE);
        if (g.error != LC_ERR_CANCELED || sim_now() < t + C_GRACE_NS || sim_now() > t + C_GRACE_NS + C_SLACK_NS)
            sim_violation("worker %d's sleep in its grace gives %d, %lld ns after it began, a stop or not", i,
                          g.error, (long long)(sim_now() - t));
    }
    if (w->kind == S_READER && lio_close(w->handle).error != 0) sim_violation("worker %d's close fails", i);
    w->ended = true;
}

static void s_ticker(void *arg) {
    (void)arg;
    lc_result r;
    while ((r = lio_sleep_until(lio_after_ms(1))).error == 0) {
    }
    if (r.error != LC_ERR_CANCELED || sim_now() < SS.cancel_from)
        sim_violation("the ticker's sleep gives %d, before or without a stop", r.error);
    SS.ticker_ended = true;
}

static void s_ender(void *arg) {
    (void)arg;
    if (lio_sleep_until((lio_deadline){ SS.at }).error != 0) sim_violation("the ender's sleep is cut");
    s_cancel_came();
    if (SS.end_from == INT64_MAX) SS.end_from = sim_now();
    sim_trace("the run's end");
    lio_run_end_now();
    SS.ender_ended = true;
}

static void s_task_stops(void *arg) {
    if (lio_sleep_until((lio_deadline){ SS.at }).error != 0) sim_violation("the stopping task's sleep is cut");
    s_stop(arg);
    SS.ender_ended = true;
}

static void s_main(void *arg) {
    (void)arg;
    if (SS.scenario == S_BEFORE) {
        int64_t t = sim_now();
        SS.main_first = lio_sleep_until(lio_after_ns(S_FAR_NS)).error;
        if (SS.main_first != LC_ERR_CANCELED || sim_now() > t + S_WAKE_NS)
            sim_violation("a stop made before the run is not kept: main's first sleep gives %d, %lld ns later",
                          SS.main_first, (long long)(sim_now() - t));
        SS.main_ended = true;
        return;
    }
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < SS.count; i++) {
        sworker *w = &SS.w[i];
        if (w->kind == S_READER) {
            lio_handle_result h = lio_adopt(sim_conn_fd(w->conn));
            if (h.error != 0) sim_violation("worker %d's adopt gives %d", i, h.error);
            w->handle = h.value;
        }
        if (lc_is_err(lio_spawn(&scope, s_worker, w))) sim_violation("worker %d is not spawned", i);
    }
    if (SS.scenario == S_WRITING && lc_is_err(lio_spawn(&scope, s_ticker, NULL)))
        sim_violation("the ticker is not spawned");
    if (SS.scenario == S_END && lc_is_err(lio_spawn(&scope, s_ender, NULL))) sim_violation("the ender is not spawned");
    if (SS.scenario == S_TASK && lc_is_err(lio_spawn(&scope, s_task_stops, NULL)))
        sim_violation("the stopping task is not spawned");
    if (SS.scenario == S_GRACE) {
        if (lio_sleep_until((lio_deadline){ SS.at }).error != 0) sim_violation("main's sleep is cut");
        s_cancel_came();
        sim_trace("the scope's cancel");
        lio_scope_cancel(&scope);
    }
    lio_deadline by = LIO_NO_DEADLINE;
    if (SS.scenario == S_CLOSE) {
        /* the run ends on its own: the close cancels its tasks at its
         * deadline, and the stop comes only as the eventfd closes */
        by = lio_after_ms(1);
        SS.cancel_from = by.ns;
    }
    lc_result closed = lio_scope_close(&scope, by);
    sim_trace("stopping close: %d %lld", closed.error, (long long)closed.value);
    SS.main_ended = true;
}

/* S_BEFORE's and S_CLOSE's second run, on the same stopper, with no stop
 * of its own: it must not be stopped */
static void s_second_main(void *arg) {
    (void)arg;
    lc_result r = lio_sleep_until(lio_after_ms(5));
    if (r.error != 0) sim_violation("a run after a stopped one is stopped too: its sleep gives %d", r.error);
    SS.main_ended = true;
}

static int run_stopping(uint64_t seed, int32_t trace_fd, uint64_t earlier_hash) {
    memset(&SS, 0, sizeof SS);
    s_stopper = (lio_stopper)LIO_STOPPER_INIT;
    sim_config config = { .seed = seed, .trace_fd = trace_fd, .closes_checked = true, .cancel_interrupts = true };
    sim_start(&config);
    for (int i = 0; i < 3; i++) (void)sim_rand();
    uint64_t pick = sim_below(10);
    config.work = pick < 4 ? SIM_WORK_ALL : pick < 8 ? SIM_WORK_SOME : SIM_WORK_ONE;
    config.registers = sim_below(2) ? SIM_REGISTER_7_0 : SIM_REGISTER_6_12;
    static const int64_t jitters[] = { 0, 1000, 50000 };
    config.clock_jitter_ns = jitters[sim_below(3)];
    config.ring_outlives_close = sim_below(4) == 0;
    config.cancel_interrupts = sim_below(4) != 0;
    sim_start(&config);
    for (int i = 0; i < 4; i++) (void)sim_rand();
    sim_trace("stopping: the earlier parts' trace %016llx", (unsigned long long)earlier_hash);

    SS.t0 = sim_now();
    SS.scenario = (int32_t)sim_below(S_KINDS);
    SS.at = SS.t0 + ms(1 + (int64_t)sim_below(300));
    SS.stop_at = SS.cancel_from = SS.end_from = SS.first_cancel = INT64_MAX;
    SS.count = 1 + (int32_t)sim_below(S_MAX);
    /* a stubborn worker, where the run's end comes from something else
     * than the close of main's scope; and readers the cancel may not cut,
     * where a stubborn one may be */
    bool stubborn_ok = SS.scenario == S_WAIT || SS.scenario == S_GRACE || SS.scenario == S_END ||
                       SS.scenario == S_TASK;
    bool stubborn = stubborn_ok && SS.count > 1 && sim_below(4) == 0;
    for (int32_t i = 0; i < SS.count; i++) {
        sworker *w = &SS.w[i];
        w->kind = (int32_t)sim_below(S_WORKER_KINDS);
        if (stubborn && i == SS.count - 1) w->kind = S_STUBBORN;
        if (w->kind == S_READER && !config.cancel_interrupts && !stubborn_ok) w->kind = S_FOREVER;
        if (SS.scenario == S_STUCK && w->kind == S_SLEEPER) w->kind = S_FOREVER;
        if (SS.scenario == S_WAKE_FAILS && w->kind == S_READER) w->kind = S_FOREVER;
        if (i == 0 && SS.scenario == S_WAIT) w->kind = S_SLEEPER;   /* the one whose wake is timed */
        w->gracer = SS.scenario == S_GRACE && sim_below(2);
        w->cancelled_at = INT64_MAX;
        if (w->kind == S_READER) w->conn = sim_peer_open();   /* silent: it never sends */
    }
    switch (SS.scenario) {
    case S_BEFORE: {
        uint32_t stops = 1 + (uint32_t)sim_below(3);
        for (uint32_t k = 0; k < stops; k++) s_stop(NULL);
        break;
    }
    case S_WAIT:
    case S_GRACE:
        sim_at(SS.scenario == S_WAIT ? SS.at : SS.at + ms(1 + (int64_t)sim_below(200)), s_stop, NULL);
        break;
    case S_END:
        sim_at(SS.at + ms(1 + (int64_t)sim_below(50)), s_stop, NULL);
        break;
    case S_STUCK:
        sim_on_stuck(s_stuck, NULL);
        break;
    case S_WRITING:
        SS.write_mode = (int32_t)sim_below(3);
        SS.write_at = SS.at + (int64_t)sim_below((uint64_t)ms(50));
        SS.write_nap = 1 + (uint32_t)sim_below(4);
        sim_at(SS.at, s_enter, NULL);
        if (SS.write_mode == S_WRITE_AT) sim_at(SS.write_at, s_finish, NULL);
        if (SS.write_mode == S_WRITE_NEVER) sim_event_fd_kept();
        sim_on_nap(s_nap, NULL);
        break;
    case S_WAKE_FAILS:
        /* the run's first read is its eventfd's */
        sim_script((sim_fault){ .opcode = LIO_IORING_OP_READ, .conn = -1, .nth = 1, .error = -LC_ERR_BADF });
        SS.cancel_from = SS.end_from = SS.t0;
        break;
    default:
        break;
    }
    sim_on_event_close(s_closed, NULL);
    sim_trace("stopping: scenario %d workers %d at %lld write %d", SS.scenario, SS.count,
              (long long)(SS.at - SS.t0), SS.write_mode);

    lio_options options = lio_options_default();
    options.max_tasks = S_MAX + 2;
    options.stopper = &s_stopper;
    lc_result r = lio_run_on(sim_kernel(), &options, s_main, NULL);
    sim_trace("stopping: lio_run returns %d %lld", r.error, (long long)r.value);
    int32_t expect = SS.scenario == S_WAKE_FAILS ? LC_ERR_BADF : 0;
    int64_t alive = !SS.main_ended;
    if (SS.scenario != S_BEFORE)
        for (int32_t i = 0; i < SS.count; i++) {
            const sworker *w = &SS.w[i];
            if (w->ended) continue;
            alive++;
            if (w->kind != S_STUBBORN && (w->kind != S_READER || config.cancel_interrupts))
                sim_violation("worker %d never ended, though nothing kept it from its cancel", i);
        }
    if (r.error != expect || r.value != alive)
        sim_violation("lio_run gives %d, %lld, where %d, %lld was expected", r.error, (long long)r.value, expect,
                      (long long)alive);
    if (r.value > 0 && (SS.end_from == INT64_MAX || sim_now() < SS.end_from + C_STOP_NS))
        sim_violation("lio_run gave up %lld tasks before the end's bound", (long long)r.value);
    if (!SS.main_ended && alive == 1) sim_violation("main never ended, and no task kept it");
    if (SS.scenario == S_WAIT && SS.first_cancel > SS.stop_at + S_WAKE_NS)
        sim_violation("a stop did not wake the run: its first sleeper was cancelled %lld ns after it (a lost wake)",
                      (long long)(SS.first_cancel - SS.stop_at));
    if (SS.scenario == S_STUCK && SS.stop_at == INT64_MAX) sim_violation("the run never waited for its stop");
    if (SS.scenario == S_WRITING) {
        bool open = sim_event_fd_open();
        if (SS.write_mode == S_WRITE_NEVER && !open)
            sim_violation("the run closed its eventfd with a stop in the middle of its write");
        if (SS.write_mode != S_WRITE_NEVER && open) sim_violation("the run left its eventfd open");
        /* the stop's write, if it has not come yet, comes now, late: into
         * the eventfd the run left open, never into one it closed */
        s_finish(NULL);
    }
    /* The stop is used once: a second run, with no stop of its own */
    if (SS.scenario == S_BEFORE || SS.scenario == S_CLOSE) {
        SS.second = true;
        SS.main_ended = false;
        lc_result again = lio_run_on(sim_kernel(), &options, s_second_main, NULL);
        if (again.error != 0 || again.value != 0 || !SS.main_ended)
            sim_violation("the second run gives %d, %lld", again.error, (long long)again.value);
    }
    for (int32_t i = 0; i < SS.count; i++)
        if (SS.w[i].kind == S_READER && !SS.w[i].ended) sim_conn_given_up(SS.w[i].conn);
    sim_finish();
    printf("tasks seed %llu stopping: %s, scenario %d, %d workers, error %d, given up %lld, trace %016llx\n",
           (unsigned long long)seed, sim_violations() ? "VIOLATED" : "ok", SS.scenario, SS.count, r.error,
           (long long)r.value, (unsigned long long)sim_trace_hash());
    fflush(stdout);
    return sim_violations() ? 3 : 0;
}

/* The parts of a --tasks seed's run: A.7's tasks, A.6's cleanup, then
 * A.9's stopping */
static int run_tasks_all(uint64_t seed, int32_t trace_fd) {
    int first = run_tasks_seed(seed, trace_fd);
    int second = run_cleanup(seed, trace_fd, sim_trace_hash());
    int third = run_stopping(seed, trace_fd, sim_trace_hash());
    return first ? first : second ? second : third;
}

/* ===== A.8: handles, on lio_run =====
 *
 * The second part of each seed's run of the 0.1.x loop: lio_run on the
 * simulated kernel, in a simulation of its own from the same seed, whose
 * trace begins with the first part's hash. Peers whose sockets the program
 * has (sim_peer_open) are adopted as handles. A reader task each reads its
 * peer's stream through its handle, with lio_task_wait_op on the handle
 * (src/task.h: no public call waits on a handle in this release), until
 * the stream ends: some with a deadline of the seed's on each read, some
 * yielding before some reads, so that passes with a task ready and reads in
 * flight come up; for some, a closer task waits for the byte of a peer of
 * its own, its timer, and then closes the reader's handle, or first tries
 * to release it and, given the fd back, adopts it again; a peer whose
 * stream never ends has a closer always. The kernel interrupts a request
 * its worker runs when a cancel finds it (cancel_interrupts), and checks
 * invariant 2.5 at each close of an fd by the loop (closes_checked).
 *
 * The model:
 *   - a read gives the peer's next bytes, in order, no more than asked;
 *     0 only once the peer half-closed; LC_ERR_BADF, with nothing moved,
 *     only once its handle was closed or released, and from every call
 *     after that; LC_ERR_TIMEDOUT only with a deadline, never before it,
 *     with nothing moved, and only if none of the peer's bytes had come by
 *     it; another error only as the kernel or the peer's reset made it;
 *     never LC_ERR_CANCELED: one result each (5.3), a read its close could
 *     not cut giving what the kernel gave, and a read whose deadline fired
 *     before the close its LC_ERR_TIMEDOUT;
 *   - lio_release gives LC_ERR_BUSY only while the reader is in a read,
 *     and else the fd; lio_close gives 0 once, and LC_ERR_BADF after it;
 *   - random 64-bit values, as forged handles, give LC_ERR_BADF from each
 *     call, and adopting a socket held already LC_ERR_EXIST;
 *   - each socket is closed by the loop, only once nothing of the
 *     kernel's names it (sim.c's check of invariant 2.5), by a close or by
 *     the end of the run, and sim_finish finds every one closed.
 * On a kernel that holds the ring to none of its register calls, lio_run
 * fails with LC_ERR_OPNOTSUPP, and nothing else happens. */

#define H_MAX    8
#define H_ROUNDS 64

typedef struct {
    int32_t    conn;            /* its peer */
    int32_t    timer;           /* its closer's timer peer, or -1: no closer */
    lio_handle handle;          /* the reader's */
    lio_handle timer_handle;
    lio_handle again;           /* the fd adopted again, after a release */
    uint32_t   read_sizes[4];
    uint32_t   sent, read, rounds;
    int64_t    limit_ns;        /* a read's deadline, after its start; -1 for none */
    bool       yields;          /* the reader yields before some reads */
    bool       in_read;         /* the reader is in a read */
    bool       gone;            /* its handle was closed or released */
    bool       closer_releases; /* its closer tries a release first */
    bool       reader_closes;   /* the reader closes its handle as its stream ends */
} hpeer;

static struct {
    hpeer   peers[H_MAX];
    int32_t count;
    bool    adopted;
} H;

static int32_t h_index(const hpeer *p) {
    return (int32_t)(p - H.peers);
}

/* A read through the handle, as a module's call on a handle will make it */
static lc_result h_read(lio_handle h, void *buf, uint32_t asked, lio_deadline by) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = asked,
                       .asked = asked, .on_handle = true, .handle = h };
    return lio_task_wait_op(&op, by);
}

/* Whether h is one the run gave and still holds open, as far as the model
 * knows: a forged value that is one is not used */
static bool h_known(lio_handle h) {
    for (int32_t i = 0; i < H.count; i++) {
        const hpeer *p = &H.peers[i];
        if (h.bits == p->handle.bits || h.bits == p->again.bits || (p->timer >= 0 && h.bits == p->timer_handle.bits))
            return true;
    }
    return false;
}

/* Every call that takes a handle gives LC_ERR_BADF for h */
static void h_expect_badf(lio_handle h, const char *what, int32_t i) {
    uint8_t byte;
    lc_result r[3] = {
        lio_close(h),
        lio_release(h),
        h_read(h, &byte, 1, LIO_NO_DEADLINE),
    };
    static const char *const names[3] = { "lio_close", "lio_release", "a read" };
    for (int32_t c = 0; c < 3; c++)
        if (r[c].error != LC_ERR_BADF)
            sim_violation("%s of %s of peer %d gives %d, %lld, not LC_ERR_BADF", names[c], what, i, r[c].error,
                          (long long)r[c].value);
}

static void h_forged(int32_t i) {
    for (int32_t k = 0; k < 4; k++) {
        lio_handle f = { sim_rand() };
        if (k == 0) f.bits = 0;
        if (!h_known(f)) h_expect_badf(f, "a forged handle", i);
    }
}

/* A read's result: whether the reader reads on */
static bool h_check_read(hpeer *p, lc_result r, const uint8_t *buf, uint32_t asked, lio_deadline by) {
    int32_t i = h_index(p);
    int32_t got = r.error != 0 ? -r.error : (int32_t)r.value;
    if (r.error != 0 && r.value != 0)
        sim_violation("reader %d's read fails with %d, and says it moved %lld", i, r.error, (long long)r.value);
    if (got > 0) {
        if ((uint32_t)got > asked) {
            sim_violation("invariant 8.1: reader %d's read of %u gives %d", i, asked, got);
            return false;
        }
        for (int32_t b = 0; b < got; b++) {
            if (buf[b] != pattern(p->conn, p->read + (uint32_t)b)) {
                sim_violation("reader %d's read gives byte %u of its stream as 0x%02x, where the peer sent 0x%02x",
                              i, p->read + (uint32_t)b, buf[b], pattern(p->conn, p->read + (uint32_t)b));
                return false;
            }
        }
        p->read += (uint32_t)got;
        return true;
    }
    if (got == 0) {
        if (!sim_conn_shut(p->conn))
            sim_violation("reader %d's read gives the end of its stream, which the peer never sent", i);
        return false;
    }
    if (got == -LC_ERR_BADF) {
        if (!p->gone) sim_violation("reader %d's read gives LC_ERR_BADF, and its handle is open", i);
        return false;
    }
    if (got == -LC_ERR_TIMEDOUT) {
        if (by.ns == INT64_MAX) {
            sim_violation("reader %d's read times out, with no deadline", i);
        } else if (sim_now() < by.ns) {
            sim_violation("invariant 5.2: reader %d's read is cut %lld ns before its deadline", i,
                          (long long)(by.ns - sim_now()));
        } else {
            int64_t came = sim_conn_unread_since(p->conn);
            if (came <= by.ns)
                sim_violation("reader %d's read is cut by its deadline, though the peer's bytes came %lld ns before "
                              "it (LIO-deferred-work)", i, (long long)(by.ns - came));
        }
        return !p->gone && p->rounds < H_ROUNDS;
    }
    if (got == -LC_ERR_CANCELED) {
        sim_violation("reader %d's read gives LC_ERR_CANCELED, and nothing cancels its scope", i);
        return false;
    }
    if (sim_take_fault(p->conn, got)) return false;
    if (got == -LC_ERR_CONNRESET && sim_conn_reset(p->conn)) return false;
    sim_violation("reader %d's read gives %d, which neither the peer nor the kernel made", i, got);
    return false;
}

static void h_reader(void *arg) {
    hpeer *p = arg;
    int32_t i = h_index(p);
    uint8_t buf[BUF];
    for (;;) {
        uint32_t asked = p->read_sizes[p->rounds++ % 4];
        if (p->yields && sim_below(4) == 0 && lc_is_err(lio_yield()))
            sim_violation("reader %d's yield fails, and nothing cancels its scope", i);
        bool gone = p->gone;
        lio_deadline by = p->limit_ns < 0 ? LIO_NO_DEADLINE : (lio_deadline){ lio_now().ns + p->limit_ns };
        p->in_read = true;
        lc_result r = h_read(p->handle, buf, asked, by);
        p->in_read = false;
        sim_trace("reader %d read %u: %d %lld", i, asked, r.error, (long long)r.value);
        if (gone && r.error != LC_ERR_BADF)
            sim_violation("reader %d's read on a handle closed already gives %d, not LC_ERR_BADF", i, r.error);
        if (!h_check_read(p, r, buf, asked, by)) break;
    }
    if (!p->gone && p->reader_closes) {
        lc_result c = lio_close(p->handle);
        sim_trace("reader %d closes: %d", i, c.error);
        if (c.error != 0) sim_violation("reader %d's close of its open handle gives %d", i, c.error);
        p->gone = true;
    }
    if (p->gone) h_expect_badf(p->handle, "a closed handle", i);
    h_forged(i);
}

static void h_closer(void *arg) {
    hpeer *p = arg;
    int32_t i = h_index(p);
    uint8_t byte;
    lc_result woke = h_read(p->timer_handle, &byte, 1, LIO_NO_DEADLINE);
    sim_trace("closer %d wakes: %d", i, woke.error);
    if (!p->gone && p->closer_releases) {
        bool reading = p->in_read;
        lc_result r = lio_release(p->handle);
        sim_trace("closer %d releases: %d", i, r.error);
        if (r.error == LC_ERR_BUSY) {
            if (!reading) sim_violation("closer %d's release gives LC_ERR_BUSY, with no read in flight", i);
        } else if (r.error == 0) {
            p->gone = true;
            if (r.value != sim_conn_fd(p->conn))
                sim_violation("closer %d's release gives fd %lld, not its peer's", i, (long long)r.value);
            h_expect_badf(p->handle, "a released handle", i);
            lio_handle_result again = lio_adopt((int32_t)r.value);
            if (again.error != 0) {
                sim_violation("closer %d cannot adopt again the fd it was given back: %d", i, again.error);
            } else {
                p->again = again.value;
                if (again.value.bits == p->handle.bits) sim_violation("closer %d's adopt gives the released handle", i);
                if (sim_below(2) && lio_close(again.value).error != 0)
                    sim_violation("closer %d's close of the handle adopted again fails", i);
            }
        } else {
            sim_violation("closer %d's release gives %d", i, r.error);
        }
    }
    if (!p->gone) {
        bool reading = p->in_read;
        lc_result c = lio_close(p->handle);
        sim_trace("closer %d closes, %s: %d", i, reading ? "a read in flight" : "no read", c.error);
        if (c.error != 0) sim_violation("closer %d's close of an open handle gives %d", i, c.error);
        p->gone = true;
        if (lio_close(p->handle).error != LC_ERR_BADF) sim_violation("closer %d's second close is not LC_ERR_BADF", i);
    }
    h_expect_badf(p->handle, "a closed handle", i);
    if (lio_close(p->timer_handle).error != 0) sim_violation("closer %d's close of its timer fails", i);
}

static void h_main(void *arg) {
    (void)arg;
    H.adopted = true;
    for (int32_t i = 0; i < H.count; i++) {
        hpeer *p = &H.peers[i];
        lio_handle_result h = lio_adopt(sim_conn_fd(p->conn));
        if (h.error != 0 || h.value.bits == 0) {
            sim_violation("peer %d's socket is not adopted: %d", i, h.error);
            return;
        }
        p->handle = h.value;
        if (lio_adopt(sim_conn_fd(p->conn)).error != LC_ERR_EXIST)
            sim_violation("peer %d's socket is adopted twice", i);
        if (p->timer >= 0) {
            h = lio_adopt(sim_conn_fd(p->timer));
            if (h.error != 0) {
                sim_violation("timer %d's socket is not adopted: %d", i, h.error);
                return;
            }
            p->timer_handle = h.value;
        }
    }
    h_forged(-1);
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < H.count; i++) {
        hpeer *p = &H.peers[i];
        if (lc_is_err(lio_spawn(&scope, h_reader, p))) sim_violation("reader %d is not spawned", i);
        if (p->timer >= 0 && lc_is_err(lio_spawn(&scope, h_closer, p))) sim_violation("closer %d is not spawned", i);
    }
    lc_result closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    if (lc_is_err(closed)) sim_violation("the scope closes with %d", closed.error);
    /* What is open still: closed here, or left for the run's end */
    for (int32_t i = 0; i < H.count; i++) {
        hpeer *p = &H.peers[i];
        if (!p->gone && sim_below(2)) {
            if (lio_close(p->handle).error != 0) sim_violation("main's close of peer %d's handle fails", i);
            p->gone = true;
        }
    }
}

static int run_handles(uint64_t seed, int32_t trace_fd, uint64_t first_hash) {
    memset(&H, 0, sizeof H);
    sim_config config = { .seed = seed, .trace_fd = trace_fd, .cancel_interrupts = true, .closes_checked = true };
    sim_start(&config);
    uint64_t pick = sim_below(10);
    config.work = pick < 4 ? SIM_WORK_ALL : pick < 8 ? SIM_WORK_SOME : SIM_WORK_ONE;
    pick = sim_below(20);
    config.registers = pick < 10 ? SIM_REGISTER_7_0 : pick < 19 ? SIM_REGISTER_6_12 : SIM_REGISTER_NONE;
    config.fault_permille = sim_below(2) ? 0 : 1 + (uint32_t)sim_below(40);
    config.defer_permille = (uint32_t)sim_below(500);
    config.short_permille = (uint32_t)sim_below(500);
    static const int64_t jitters[] = { 0, 1000, 50000 };
    config.clock_jitter_ns = jitters[sim_below(3)];
    sim_start(&config);
    sim_trace("handles: the first part's trace %016llx", (unsigned long long)first_hash);
    (void)sim_rand();

    int32_t expect = config.registers == SIM_REGISTER_NONE ? LC_ERR_OPNOTSUPP : 0;
    int64_t t = sim_now();
    if (expect == 0) {
        H.count = 1 + (int32_t)sim_below(H_MAX);
        for (int32_t i = 0; i < H.count; i++) {
            hpeer *p = &H.peers[i];
            p->conn = sim_peer_open();
            p->timer = -1;
            for (int r = 0; r < 4; r++) p->read_sizes[r] = 1 + (uint32_t)sim_below(sim_below(2) ? 16 : BUF);
            bool closer = sim_below(3) != 0;
            uint32_t chunks = (uint32_t)sim_below(8);
            int64_t at = t, spread = ms(5 + (int64_t)sim_below(500));
            uint8_t bytes[BUF];
            for (uint32_t c = 0; c < chunks; c++) {
                uint32_t length = 1 + (uint32_t)sim_below(sim_below(2) ? 32 : 400);
                for (uint32_t b = 0; b < length; b++) bytes[b] = pattern(p->conn, p->sent + b);
                at += 1 + (int64_t)sim_below((uint64_t)spread / (chunks ? chunks : 1) + 1);
                sim_peer_send(p->conn, at, bytes, length);
                p->sent += length;
            }
            uint64_t end = sim_below(10);
            if (end < 6 || (!closer && end >= 8)) sim_peer_shutdown(p->conn, at + (int64_t)sim_below((uint64_t)ms(50)));
            else if (end < 8) sim_peer_reset(p->conn, at + (int64_t)sim_below((uint64_t)ms(50)));
            /* else silent: only its closer ends its read */
            if (closer) {
                p->timer = sim_peer_open();
                int64_t when = t + (int64_t)sim_below((uint64_t)(at - t + ms(60)));
                uint8_t tick = 1;
                sim_peer_send(p->timer, when, &tick, 1);
                sim_peer_shutdown(p->timer, when + 1);
                p->closer_releases = sim_below(3) == 0;
            }
            p->reader_closes = sim_below(2);
            /* A.7's deadlines: none, a short one, or a longer one */
            uint64_t limit = sim_below(10);
            p->limit_ns = limit < 5 ? -1 : ms(1 + (int64_t)sim_below(limit < 8 ? 20 : 200));
            if (p->limit_ns > 0 && sim_below(2) == 0) sim_peer_race(p->conn, p->limit_ns);
            p->yields = sim_below(2) == 0;
        }
    }
    sim_trace("handles: peers %d", H.count);

    lc_result r = lio_run_on(sim_kernel(), NULL, h_main, NULL);
    sim_trace("handles: lio_run returns %d", r.error);
    if (r.error != expect) sim_violation("lio_run fails with %d, where %d was expected", r.error, expect);
    if (expect == 0 && !H.adopted) sim_violation("lio_run's first task never ran");
    for (int32_t i = 0; i < H.count; i++) {
        hpeer *p = &H.peers[i];
        if (p->read > p->sent) sim_violation("reader %d read %u bytes of %u sent", i, p->read, p->sent);
        if (!sim_conn_closed_by_loop(p->conn)) sim_violation("peer %d's socket is not closed by the loop", i);
        if (p->timer >= 0 && !sim_conn_closed_by_loop(p->timer))
            sim_violation("timer %d's socket is not closed by the loop", i);
    }
    sim_finish();
    printf("seed %llu handles: %s, %d peers, error %d, trace %016llx\n", (unsigned long long)seed,
           sim_violations() ? "VIOLATED" : "ok", H.count, r.error, (unsigned long long)sim_trace_hash());
    fflush(stdout);
    return sim_violations() ? 3 : 0;
}

/* Both parts of a seed's run: the 0.1.x loop's, then lio_run's handles
 * (A.8) */
static int run_seed_all(uint64_t seed, int32_t trace_fd) {
    int first = run_seed(seed, trace_fd);
    int second = run_handles(seed, trace_fd, sim_trace_hash());
    return first ? first : second;
}

/* ===== main ===== */

static int usage(void) {
    fprintf(stderr, "usage: lio_sim [--tasks] --seed N [--trace FILE] | --seeds A-B | --twice N\n");
    return 2;
}

static int (*run_one)(uint64_t seed, int32_t trace_fd) = run_seed_all;

int main(int argc, char **argv) {
    if (argc >= 2 && strcmp(argv[1], "--tasks") == 0) {
        run_one = run_tasks_all;   /* A.6: and its second part */
        argc--;
        argv++;
    }
    if (argc < 3) return usage();
    if (strcmp(argv[1], "--seed") == 0) {
        int32_t trace_fd = -1;
        if (argc == 5 && strcmp(argv[3], "--trace") == 0) {
            trace_fd = open(argv[4], O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
            if (trace_fd < 0) {
                perror(argv[4]);
                return 2;
            }
        } else if (argc != 3) {
            return usage();
        }
        int status = run_one(strtoull(argv[2], NULL, 10), trace_fd);
        if (trace_fd >= 0) close(trace_fd);
        return status;
    }
    if (strcmp(argv[1], "--twice") == 0 && argc == 3) {
        uint64_t seed = strtoull(argv[2], NULL, 10);
        int first = run_one(seed, -1);
        uint64_t hash = sim_trace_hash();
        int second = run_one(seed, -1);
        if (sim_trace_hash() != hash) {
            fprintf(stderr, "lio_sim: seed %llu's two runs differ: trace %016llx, then %016llx\n",
                    (unsigned long long)seed, (unsigned long long)hash, (unsigned long long)sim_trace_hash());
            return 1;
        }
        return first ? first : second;
    }
    if (strcmp(argv[1], "--seeds") == 0 && argc == 3) {
        char *dash = strchr(argv[2], '-');
        if (!dash) return usage();
        uint64_t from = strtoull(argv[2], NULL, 10), to = strtoull(dash + 1, NULL, 10);
        uint32_t failed = 0;
        for (uint64_t seed = from; seed <= to; seed++) {
            fflush(stdout);
            pid_t child = fork();
            if (child < 0) {
                perror("fork");
                return 2;
            }
            if (child == 0) {
                int devnull = open("/dev/null", O_WRONLY);
                if (devnull >= 0) dup2(devnull, 1);
                _exit(run_one(seed, -1));
            }
            int status = 0;
            if (waitpid(child, &status, 0) < 0) {
                perror("waitpid");
                return 2;
            }
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                failed++;
                if (WIFSIGNALED(status)) printf("FAIL seed %llu: signal %d\n", (unsigned long long)seed,
                                                WTERMSIG(status));
                else printf("FAIL seed %llu: exit %d\n", (unsigned long long)seed, WEXITSTATUS(status));
                fflush(stdout);
            }
        }
        printf("seeds %llu-%llu: %u failed\n", (unsigned long long)from, (unsigned long long)to, failed);
        return failed ? 1 : 0;
    }
    return usage();
}
