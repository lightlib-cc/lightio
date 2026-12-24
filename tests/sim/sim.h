/*
 * sim.h — a simulated kernel under the ring's seam (V.1).
 *
 * The ring calls the kernel through a lio_ring_kernel (src/ring.h). This
 * is one more such table, sim_kernel(), which stands where Linux stands:
 * it maps memory of its own for the queues and the SQEs, reads the SQEs on
 * each enter, and completes them as a seed says: in any order, late, in
 * pieces, with any error the opcode can give, racing each cancel with its
 * target's completion, and writing into a buffer, or reading out of it, at
 * the last moment it may, which is as it posts the completion. It holds
 * the kernel's work for a request (IORING_SETUP_DEFER_TASKRUN) until an
 * enter runs it, all of it as Linux 6.1 to 6.12 do, or a part an enter as
 * later kernels may; it takes register calls as Linux 6.12 does, or as
 * 7.0 was seen to; it waits with a timeout (IORING_ENTER_EXT_ARG), as
 * lio_run's passes do; and it gives the clock, whose time moves only as it
 * says, and random bytes from its seed. Nothing of it reads the real
 * clock, so that a run repeats exactly from its seed: its trace, every
 * event the kernel saw or made, is the same, byte for byte.
 *
 * The program that runs on it is the real loop, every line of it above
 * the ring, with peers the simulated kernel stands in for too: each
 * connects, sends its bytes, half-closes or resets at a time of the
 * driver's choosing, and keeps what the loop sends it. tests/sim/lio_sim.c
 * is that driver.
 *
 * The kernel checks, as it runs, what the loop must hold to of it, and
 * records each break as a violation (sim_violation): the completion queue
 * never overflows (invariant 6.4 of the design); no two requests in flight
 * share a user_data, but cancels, whose user_data names their target; a
 * request's memory is the loop's to lend until its last completion: a
 * stack released, or a buffer freed, while the kernel may still write into
 * it is reported as it happens (2.1, 2.3), and under ASan the write itself
 * is then a report too; an enabled ring takes no register call (7.2); an
 * enter that only submits, with room left in the submission queue, is one
 * enter too many (A.2); and at the end, every connection's socket was
 * closed. Its one instance is global, as the seam's calls take no context
 * of their own: one simulation runs at a time, on the loop's thread.
 */

#ifndef LIGHTIO_TESTS_SIM_SIM_H
#define LIGHTIO_TESTS_SIM_SIM_H

#include "../../src/ring.h"

/* How much of the work it holds an enter runs */
typedef enum {
    SIM_WORK_ALL,    /* all of it, as Linux 6.1 to 6.12 do */
    SIM_WORK_SOME,   /* a part, of 1 to 20 items, as later kernels may */
    SIM_WORK_ONE,    /* one item, the least a kernel that runs any runs */
} sim_work_policy;

/* Which register calls an enabled, restricted ring takes */
typedef enum {
    SIM_REGISTER_6_12,   /* none but those its restrictions allow */
    SIM_REGISTER_7_0,    /* so only when they allow at least one; else all */
    SIM_REGISTER_NONE,   /* all of them: a kernel that holds no ring to them */
} sim_register_rule;

typedef struct {
    uint64_t          seed;
    sim_work_policy   work;
    sim_register_rule registers;
    /* Per thousand: how often a completion that could fail fails with an
     * error its opcode can give, an enter is refused with EAGAIN or EBUSY,
     * or ends its wait for a signal */
    uint32_t          fault_permille;
    /* Per thousand: how often a send finds the peer's window shut, and
     * completes later, as work held, and how often a send or a receive
     * takes only a part of what it could. (A receive or an accept that can
     * complete as it is submitted does, as Linux's do; one that completes
     * later always does so as work held.) */
    uint32_t          defer_permille;
    uint32_t          short_permille;
    /* The most a read of the clock moves it, in ns */
    int64_t           clock_jitter_ns;
    /* Whether the ring outlives its close, as when a child of fork holds
     * its fd: what is in flight then stays in flight, and sim_finish
     * completes it, into the memory its SQEs named */
    bool              ring_outlives_close;
    /* Where the trace goes, a line an event, or -1 for nowhere: its hash
     * is kept either way */
    int32_t           trace_fd;
    /* A.8: whether a cancel that finds its target running (-EALREADY)
     * interrupts it, as Linux's io-wq does its worker, with a signal: the
     * target then completes with -EINTR within 1 ms, unless it completes
     * first. Off, a running request completes only as it would have. */
    bool              cancel_interrupts;
    /* A.8: whether each close of an fd by the loop is checked against
     * invariant 2.5 of the design: that no request in flight, no SQE
     * published and not yet taken, and no completion posted and not yet
     * reaped names it. lio_sim checks lio_run's handles: the 0.1.x loop's
     * teardown closes a socket whose request it gave up on, where design.md's
     * 2.4 leaks it instead (A.6). */
    bool              closes_checked;
} sim_config;

/* Begin a simulation, forgetting the last: the clock starts at a time the
 * seed gives, and every choice comes from the seed. */
void sim_start(const sim_config *config);

/* The kernel's table, for lio_loop_create_on */
const lio_ring_kernel *sim_kernel(void);

/* The seed's numbers, for the driver's choices too: the next 64 bits, and
 * one below n (n > 0) */
uint64_t sim_rand(void);
uint64_t sim_below(uint64_t n);

/* The clock's time, without moving it; and a handler that computes for ns
 * while the loop's thread is busy: the clock moves on, and what comes
 * meanwhile, a peer's bytes or a timeout's expiry, is work the kernel
 * holds for the next enter */
int64_t sim_now(void);
void sim_busy(int64_t ns);

/* ===== Peers ===== */

/* A peer that connects at `at`, into the listener's backlog: its index */
int32_t sim_peer_connect(int64_t at);
/* A peer connected already, whose socket the program holds, as one it
 * accepted before (lio_run's tasks, whose ring takes no accept): its
 * index, and the socket's fd */
int32_t sim_peer_open(void);
int32_t sim_conn_fd(int32_t conn);
/* Its bytes, which come at `at` */
void sim_peer_send(int32_t conn, int64_t at, const uint8_t *bytes, uint32_t length);
/* It half-closes at `at`: the loop reads 0 once it has read the rest */
void sim_peer_shutdown(int32_t conn, int64_t at);
/* It resets at `at`: a receive gives -ECONNRESET, a send -ECONNRESET or
 * -EPIPE, and the bytes not yet read are lost */
void sim_peer_reset(int32_t conn, int64_t at);
/* Each receive submitted on its socket while bytes of its are still to
 * come has the next of them come within 2 us of the receive's submission
 * plus ns, before or after, so that the bytes race the loop's idle limit
 * of ns */
void sim_peer_race(int32_t conn, int64_t ns);

/* What the loop sent it, in order: the count, and up to max bytes of it */
uint32_t sim_peer_received(int32_t conn, uint8_t *out, uint32_t max);
/* The peer whose socket the loop holds at fd, or -1 */
int32_t sim_conn_of_fd(int32_t fd);
/* When the first byte of the peer's still in the socket, not yet read by
 * the loop, came; INT64_MAX when none is */
int64_t sim_conn_unread_since(int32_t conn);
/* Whether its half-close, or its reset, has come by now */
bool sim_conn_shut(int32_t conn);
bool sim_conn_reset(int32_t conn);
/* Whether the kernel gave a request on its socket `error` (a negative
 * errno) of its own choosing, as a fault: each such error is taken once */
bool sim_take_fault(int32_t conn, int32_t error);
/* Whether the loop shut its socket down, or closed it */
bool sim_conn_shut_by_loop(int32_t conn);
bool sim_conn_closed_by_loop(int32_t conn);
/* A.6: the loop gave up the task that held its socket, and with it a
 * request on the socket that it could not see end, and so left the socket
 * open, as design.md's 2.4 says it must: sim_finish then counts it as no
 * leak. The driver says so only of a socket the loop did not close. */
void sim_conn_given_up(int32_t conn);

/* ===== Faults the driver scripts =====
 *
 * The nth (from 1) request of `opcode` on peer `conn` (-1: any) completes
 * with `error` instead of what it would. opcode SIM_ENTER is the nth
 * enter, which then fails with `error` before it submits anything, and,
 * with `from_then_on`, so does every enter after it. */
#define SIM_ENTER 0xFF
typedef struct {
    uint8_t  opcode;
    int32_t  conn;
    uint32_t nth;
    int32_t  error;
    bool     from_then_on;
} sim_fault;
void sim_script(sim_fault fault);

/* ===== The driver's hooks ===== */

/* Call fn(arg) as the clock passes `at` */
void sim_at(int64_t at, void (*fn)(void *arg), void *arg);
/* Call fn(arg) when an enter would wait for ever, nothing being due: it
 * gives whether it did something that may end the wait, as a stop of the
 * loop. When it did not, or the wait goes on, the run is stuck: a
 * violation, and the program ends. */
void sim_on_stuck(bool (*fn)(void *arg), void *arg);

/* ===== A.9: the runs' eventfds =====
 *
 * fn(arg) is called right after the kernel closes a run's eventfd, as
 * another thread could act then; and after each nap of the run's, as it
 * waits for a stop in the middle of its write. sim_event_fd_kept says the
 * run is to leave its eventfd open (a stop that never ends its write), so
 * that sim_finish finds no leak in it. sim_stop_writes counts the stops'
 * writes, and sim_event_fd_open says whether an eventfd of a run's is
 * open. */
void sim_on_event_close(void (*fn)(void *arg), void *arg);
void sim_on_nap(void (*fn)(void *arg), void *arg);
void sim_event_fd_kept(void);
uint64_t sim_stop_writes(void);
bool sim_event_fd_open(void);

/* ===== What it found ===== */

/* Record a break of what the loop must hold to, and say so on stderr */
void sim_violation(const char *format, ...) __attribute__((format(printf, 1, 2)));
uint32_t sim_violations(void);

/* Add a line to the trace, as the driver's events are part of the run */
void sim_trace(const char *format, ...) __attribute__((format(printf, 1, 2)));
/* The hash of the trace so far, FNV-1a of its bytes */
uint64_t sim_trace_hash(void);

/* The counts of the run */
typedef struct {
    uint64_t enters, submitted, completed, cancels, faults, work_run, clock_reads, stacks_released;
} sim_counts;
sim_counts sim_counts_of(void);

/* Once the loop is destroyed: complete what a ring that outlived its close
 * still holds, into the memory its SQEs named, as the kernel would once
 * a peer's bytes came; then check that each connection's socket was
 * closed, and nothing of the kernel's is left. */
void sim_finish(void);

/* The hosted shim's call (tests/sim/shim.c): a stack of the loop's, from
 * base for length bytes, is being unmapped */
void sim_memory_released(const void *base, size_t length);

#endif /* LIGHTIO_TESTS_SIM_SIM_H */
