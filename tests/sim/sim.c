/*
 * sim.c — the simulated kernel of sim.h: what it models, and how.
 *
 * Time. The clock is a count of ns that moves only when the kernel says:
 * by a jitter of the seed's at each read of the clock, as the loop's code
 * takes time between reads; by sim_busy, as a handler computes; and in an
 * enter that waits, to the next thing due. Each time it moves, what has
 * come by then is taken, in the order it is due: a peer's connection,
 * bytes, half-close or reset, a send's completion that waited for the
 * peer's window, a timeout's expiry, a fault due, the driver's calls.
 *
 * Work held. What makes a request complete once it is in flight (its
 * peer's bytes, a connection in the backlog, its timeout's expiry, a fault)
 * does not post its completion: it is work the kernel holds, as Linux
 * holds a ring's task work under IORING_SETUP_DEFER_TASKRUN, and says so
 * with IORING_SQ_TASKRUN in the submission queue's flags. Only an enter
 * with IORING_ENTER_GETEVENTS runs it, after it has submitted what it was
 * offered, and the policy says how much of it one run takes. A request
 * that can complete as it is submitted, a receive whose bytes are there
 * or an accept whose connection is, completes then, as Linux tries each
 * request at once, without blocking, as it issues it: a seed that held
 * those as work let the loop's idle limit cut a receive whose bytes had
 * come before it was submitted, which Linux never does. A send the peer
 * has room for completes then, or waits as work, as the seed says; a
 * cancel completes then.
 *
 * The last moment. A receive's bytes are copied into its buffer, and a
 * send's out of its buffer, only as its completion is posted, the last
 * moment the kernel may touch them, and each is checked, under ASan, to be
 * memory the loop may still lend, before it is touched: a stack unmapped
 * or a block freed is a report, not luck.
 *
 * Cancels. IORING_OP_ASYNC_CANCEL finds the request whose user_data its
 * addr names, among those in flight, whose completion is not posted: one
 * whose completion is work held is still found, as Linux finds a request
 * whose task work is queued, and is cut, its bytes left in the socket for
 * the next receive; or, as the seed says, its work is taken as already
 * running, and the cancel gives -EALREADY and the request completes as it
 * would have. A request the seed has in a kernel worker gives -EALREADY
 * too. The cut request's -ECANCELED is posted before the cancel's own
 * completion, after it, or as work held, as the seed says.
 *
 * A.9: the eventfd of a run's stopper. The seam's event_fd makes a real
 * eventfd, which the kernel knows as the run's: a read of it on the ring
 * completes once it is readable, as any real fd's does here, and a stop's
 * write, through the seam's event_write, is checked to name an eventfd of
 * a run's that is open: a write into one closed, whose number may be
 * another file's by then, is a violation, the one A.9's protocol rules
 * out. Its close, through close_file, is checked as a socket's is
 * (invariant 2.5: no read in flight names it), and then calls the
 * driver's hook (sim_on_event_close), as another thread might act right
 * after the close(2) returns. The run's naps, as it waits for a stop in
 * the middle of its write, move the clock, and call the driver's hook
 * (sim_on_nap). At the end, every eventfd must be closed, but one the
 * driver said the run would leave open (sim_event_fd_kept).
 *
 * A wait with a timeout (IORING_ENTER_EXT_ARG, lio_run's, A.7): it ends at
 * the first of a completion and its timeout, which may be late by the
 * seed's clock jitter at most, never early; at one instant, the
 * completion first or the timeout first, as the seed says, and the work
 * held as the timeout ends it is run then, or left for the next enter.
 */

#define _GNU_SOURCE
/* The C library's headers first, then lightc's, which define some of the
 * same names, as P_ALL and EFD_CLOEXEC, as macros: the hosted lane takes
 * lightc's headers with -isystem here, so that their redefinitions of the
 * C library's macros, to the same values, say nothing. */
#include <errno.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include "sim.h"
#include <lightc/socket.h>

#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#define SIM_ASAN 1
#endif
#endif
#if defined(__SANITIZE_ADDRESS__)
#define SIM_ASAN 1
#endif
#ifdef SIM_ASAN
#include <sanitizer/asan_interface.h>
#endif

#define MAX_OPS     8192
#define MAX_WORK    16384
#define MAX_EVENTS  65536
#define MAX_CONNS   1024
#define MAX_SCRIPTS 64
#define MAX_FAULTS  16
#define MAX_ENTERS  4000000ULL   /* a run past these spins: a violation */

#define CQ_OVERFLOW (1U << 1)    /* IORING_SQ_CQ_OVERFLOW */

/* ===== The seed's numbers: xoshiro256**, seeded by splitmix64 ===== */

static uint64_t splitmix(uint64_t *x) {
    uint64_t z = (*x += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static uint64_t rotl(uint64_t x, int k) {
    return (x << k) | (x >> (64 - k));
}

/* ===== State ===== */

typedef enum { OP_FREE, OP_ACCEPT, OP_RECV, OP_SEND, OP_READ_FD, OP_TIMEOUT } op_kind;

typedef struct {
    op_kind  kind;
    uint64_t seq;            /* its submission's number: work held names it by this too */
    uint64_t user_data;
    uint8_t  opcode;
    int32_t  fd;
    uint64_t addr;
    uint32_t len;
    int32_t  conn;           /* the peer, or -1 */
    int64_t  submitted;
    int64_t  expires;        /* OP_TIMEOUT */
    int32_t  fault;          /* an error it completes with, or 0 */
    bool     queued;         /* its completion is work held */
    bool     cancelled;      /* cut by a cancel: it completes with -ECANCELED */
    bool     worker;         /* a cancel finds it running: -EALREADY */
    bool     orphan;         /* its ring was closed while it was in flight */
} sim_op;

typedef enum { EV_CONNECT, EV_DATA, EV_SHUT, EV_RESET, EV_CALL, EV_WAKE_OP } ev_kind;

typedef struct {
    int64_t  at;
    uint64_t seq;
    ev_kind  kind;
    int32_t  conn;
    uint8_t *bytes;
    uint32_t length;
    bool     raced;
    void   (*fn)(void *arg);
    void    *arg;
    uint32_t op;             /* EV_WAKE_OP: the op, and its seq */
    uint64_t op_seq;
} sim_event;

typedef struct {
    int64_t  at;
    uint32_t end;            /* the offset in the peer's stream after the chunk */
} sim_chunk;

typedef struct {
    bool      connected, accepted, peer_shut, peer_reset, shut_by_loop, closed_by_loop;
    int32_t   fd;            /* the loop's socket, a placeholder fd of the sim's, or -1 */
    int32_t   placeholder;   /* the fd the sim holds open for it until the loop closes it */
    uint8_t  *in;            /* bytes the peer sent that have come */
    uint32_t  in_length, in_capacity, in_read;
    sim_chunk *chunks;
    uint32_t  chunk_count, chunk_capacity;
    uint8_t  *out;           /* bytes the loop sent the peer */
    uint32_t  out_length, out_capacity;
    int64_t   race_ns;
    int32_t   faults[MAX_FAULTS];
    uint32_t  fault_count;
    uint32_t  op_counts[64];
    bool      given_up;      /* A.6: left open, as its task was given up (sim_conn_given_up) */
} sim_conn;

static struct {
    sim_config config;
    uint64_t   rng[4];
    int64_t    now, start;

    /* The ring */
    int32_t          ring_fd;
    bool             ring_open, enabled, restricted, register_listed, told_registers;
    lio_uring_params report;
    uint8_t         *queues;
    size_t           queues_size;
    lio_uring_sqe   *sqes;
    uint32_t         sq_entries, cq_entries;
    uint64_t         allowed_ops;
    uint8_t          allowed_flags;

    sim_op    ops[MAX_OPS];
    uint32_t  ops_used;
    uint64_t  op_seq;
    struct { uint32_t op; uint64_t seq; } work[MAX_WORK];
    uint32_t  work_head, work_tail;

    sim_event *events;       /* a heap by (at, seq) */
    uint32_t   event_count;
    uint64_t   event_seq;

    sim_conn  conns[MAX_CONNS];
    uint32_t  conn_count;
    uint32_t  backlog[MAX_CONNS];
    uint32_t  backlog_head, backlog_tail;

    sim_fault scripts[MAX_SCRIPTS];
    uint32_t  script_count;
    uint32_t  op_counts[64];          /* of each opcode, on any peer */
    bool      enters_fail;
    int32_t   enters_error;

    bool (*stuck)(void *arg);
    void  *stuck_arg;

    /* A.9: the runs' eventfds, and the driver's hooks */
    struct { int32_t fd; bool open; } efds[16];
    uint32_t efd_count;
    bool     efd_kept;
    void   (*on_efd_close)(void *arg);
    void    *on_efd_close_arg;
    void   (*on_nap)(void *arg);
    void    *on_nap_arg;
    uint64_t naps, stop_writes;

    int32_t    accepted;     /* the peer an accept being posted takes, or -1 */

    uint64_t   hash;
    uint32_t   violations;
    sim_counts counts;
} S;

/* A.8: what invariant 2.5's check needs (check_close): the fd each
 * completion posted names, by its place in the completion queue; the fd
 * of the request whose completion is being posted, or -1; and the fd each
 * request submitted named, by its user_data, for a cancel that finds its
 * target gone (a direct-mapped table: a collision forgets, and the check
 * is then the weaker for that completion, never wrong) */
#define A8_CQ_MAX   65536
#define A8_NAMED    16384
static int32_t a8_cq_fd[A8_CQ_MAX];
static int32_t a8_posting_fd = -1;
static struct { uint64_t user_data; int32_t fd; } a8_named[A8_NAMED];

/* ===== The trace ===== */

static void trace_bytes(const char *text, size_t length) {
    for (size_t i = 0; i < length; i++) {
        S.hash ^= (uint8_t)text[i];
        S.hash *= 0x100000001B3ULL;
    }
    if (S.config.trace_fd >= 0) {
        size_t done = 0;
        while (done < length) {
            ssize_t wrote = write(S.config.trace_fd, text + done, length - done);
            if (wrote <= 0) break;
            done += (size_t)wrote;
        }
    }
}

/* The format is sim_trace's, which its callers' formats are checked
 * against (sim.h) */
__attribute__((format(printf, 1, 0)))
static void vtrace(const char *format, va_list args) {
    char line[512];
    int head = snprintf(line, sizeof line, "%lld ", (long long)(S.now - S.start));
    int body = vsnprintf(line + head, sizeof line - (size_t)head - 1, format, args);
    size_t length = (size_t)head + (body < 0 ? 0 : (size_t)body);
    if (length > sizeof line - 2) length = sizeof line - 2;
    line[length++] = '\n';
    trace_bytes(line, length);
}

void sim_trace(const char *format, ...) {
    va_list args;
    va_start(args, format);
    vtrace(format, args);
    va_end(args);
}

uint64_t sim_trace_hash(void) {
    return S.hash;
}

void sim_violation(const char *format, ...) {
    char line[512];
    va_list args;
    va_start(args, format);
    vsnprintf(line, sizeof line, format, args);
    va_end(args);
    S.violations++;
    fprintf(stderr, "sim: seed %llu, at %lld ns: VIOLATION: %s\n", (unsigned long long)S.config.seed,
            (long long)(S.now - S.start), line);
    sim_trace("violation %s", line);
}

uint32_t sim_violations(void) {
    return S.violations;
}

sim_counts sim_counts_of(void) {
    return S.counts;
}

/* ===== Numbers ===== */

uint64_t sim_rand(void) {
    uint64_t *s = S.rng;
    uint64_t result = rotl(s[1] * 5, 7) * 9;
    uint64_t t = s[1] << 17;
    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl(s[3], 45);
    return result;
}

uint64_t sim_below(uint64_t n) {
    return n == 0 ? 0 : sim_rand() % n;
}

static bool chance(uint32_t permille) {
    return sim_below(1000) < permille;
}

/* ===== Memory the loop lends ===== */

/* Whether [addr, addr + length) is memory the loop may lend the kernel
 * now: under ASan, no byte of it poisoned, as a freed block's, or a stack
 * the shim has taken back, are. A break is a violation, which says what
 * the kernel was about to do; the access that follows is then ASan's
 * report. */
static void check_lent(const sim_op *op, uint64_t addr, uint32_t length, const char *doing) {
    if (length == 0) return;
#ifdef SIM_ASAN
    void *bad = __asan_region_is_poisoned((void *)(uintptr_t)addr, length);
    if (bad != NULL)
        sim_violation("invariant 2.1/2.3: the kernel %s %u bytes of a request (user_data 0x%llx, opcode %u%s) "
                      "into memory the loop no longer lends it, %lld bytes in",
                      doing, length, (unsigned long long)op->user_data, op->opcode,
                      op->orphan ? ", of a ring closed while it was in flight" : "",
                      (long long)((uintptr_t)bad - (uintptr_t)addr));
#else
    (void)op;
    (void)addr;
    (void)doing;
#endif
}

void sim_memory_released(const void *base, size_t length) {
    uintptr_t from = (uintptr_t)base, to = from + length;
    S.counts.stacks_released++;
    sim_trace("stack released, %zu bytes", length);
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        const sim_op *op = &S.ops[i];
        if (op->kind == OP_FREE || op->kind == OP_TIMEOUT || op->kind == OP_ACCEPT) continue;
        uintptr_t a = (uintptr_t)op->addr, b = a + op->len;
        if (a < to && from < b)
            sim_violation("invariant 2.3: a stack is unmapped while a request (user_data 0x%llx, opcode %u%s) "
                          "names %u bytes in it, which the kernel may still write or read",
                          (unsigned long long)op->user_data, op->opcode,
                          op->orphan ? ", of a ring closed while it was in flight" : "", op->len);
    }
}

/* ===== Peers ===== */

static sim_conn *conn_at(int32_t conn) {
    if (conn < 0 || (uint32_t)conn >= S.conn_count) {
        fprintf(stderr, "sim: no peer %d\n", conn);
        abort();
    }
    return &S.conns[conn];
}

int32_t sim_conn_of_fd(int32_t fd) {
    if (fd < 0) return -1;
    for (uint32_t i = 0; i < S.conn_count; i++)
        if (S.conns[i].accepted && !S.conns[i].closed_by_loop && S.conns[i].fd == fd) return (int32_t)i;
    return -1;
}

static void grow(void **buffer, uint32_t *capacity, uint32_t need, size_t unit) {
    if (need <= *capacity) return;
    uint32_t next = *capacity ? *capacity : 64;
    while (next < need) next *= 2;
    void *grown = realloc(*buffer, (size_t)next * unit);
    if (!grown) abort();
    *buffer = grown;
    *capacity = next;
}

uint32_t sim_peer_received(int32_t conn, uint8_t *out, uint32_t max) {
    sim_conn *c = conn_at(conn);
    uint32_t length = c->out_length < max ? c->out_length : max;
    if (out && length) memcpy(out, c->out, length);   /* c->out is NULL until the peer is sent something */
    return c->out_length;
}

int64_t sim_conn_unread_since(int32_t conn) {
    sim_conn *c = conn_at(conn);
    if (c->peer_reset) return INT64_MAX;
    for (uint32_t i = 0; i < c->chunk_count; i++)
        if (c->chunks[i].end > c->in_read) return c->chunks[i].at;
    return INT64_MAX;
}

bool sim_conn_shut(int32_t conn) {
    return conn_at(conn)->peer_shut;
}

bool sim_conn_reset(int32_t conn) {
    return conn_at(conn)->peer_reset;
}

bool sim_conn_shut_by_loop(int32_t conn) {
    return conn_at(conn)->shut_by_loop;
}

bool sim_conn_closed_by_loop(int32_t conn) {
    return conn_at(conn)->closed_by_loop;
}

/* A.6 */
void sim_conn_given_up(int32_t conn) {
    sim_conn *c = conn_at(conn);
    if (c->closed_by_loop) sim_violation("peer %d's socket is said to be given up, and the loop closed it", conn);
    c->given_up = true;
    sim_trace("peer %d given up", conn);
}

bool sim_take_fault(int32_t conn, int32_t error) {
    sim_conn *c = conn_at(conn);
    for (uint32_t i = 0; i < c->fault_count; i++) {
        if (c->faults[i] == error) {
            c->faults[i] = c->faults[--c->fault_count];
            return true;
        }
    }
    return false;
}

/* ===== Events, a heap by time, then by the order they were made ===== */

static bool event_before(const sim_event *a, const sim_event *b) {
    return a->at < b->at || (a->at == b->at && a->seq < b->seq);
}

static void event_swap(uint32_t i, uint32_t j) {
    sim_event t = S.events[i];
    S.events[i] = S.events[j];
    S.events[j] = t;
}

static void event_up(uint32_t i) {
    while (i > 0) {
        uint32_t parent = (i - 1) / 2;
        if (!event_before(&S.events[i], &S.events[parent])) break;
        event_swap(i, parent);
        i = parent;
    }
}

static void event_down(uint32_t i) {
    for (;;) {
        uint32_t least = i, l = 2 * i + 1, r = l + 1;
        if (l < S.event_count && event_before(&S.events[l], &S.events[least])) least = l;
        if (r < S.event_count && event_before(&S.events[r], &S.events[least])) least = r;
        if (least == i) break;
        event_swap(i, least);
        i = least;
    }
}

static void event_add(sim_event e) {
    if (S.event_count >= MAX_EVENTS) {
        fprintf(stderr, "sim: too many events\n");
        abort();
    }
    e.seq = S.event_seq++;
    S.events[S.event_count] = e;
    event_up(S.event_count++);
}

static sim_event event_pop(void) {
    sim_event e = S.events[0];
    S.events[0] = S.events[--S.event_count];
    if (S.event_count) event_down(0);
    return e;
}

int32_t sim_peer_open(void) {
    if (S.conn_count >= MAX_CONNS) abort();
    int32_t conn = (int32_t)S.conn_count++;
    sim_conn *c = &S.conns[conn];
    memset(c, 0, sizeof *c);
    int fd = eventfd(0, EFD_CLOEXEC);
    if (fd < 0) {
        perror("sim: eventfd");
        abort();
    }
    c->connected = c->accepted = true;
    c->placeholder = c->fd = fd;
    sim_trace("peer %d opened", conn);
    return conn;
}

int32_t sim_conn_fd(int32_t conn) {
    return conn_at(conn)->fd;
}

int32_t sim_peer_connect(int64_t at) {
    if (S.conn_count >= MAX_CONNS) abort();
    int32_t conn = (int32_t)S.conn_count++;
    sim_conn *c = &S.conns[conn];
    memset(c, 0, sizeof *c);
    c->fd = -1;
    c->placeholder = -1;
    event_add((sim_event){ .at = at, .kind = EV_CONNECT, .conn = conn });
    return conn;
}

void sim_peer_send(int32_t conn, int64_t at, const uint8_t *bytes, uint32_t length) {
    (void)conn_at(conn);
    uint8_t *copy = malloc(length ? length : 1);
    if (!copy) abort();
    memcpy(copy, bytes, length);
    event_add((sim_event){ .at = at, .kind = EV_DATA, .conn = conn, .bytes = copy, .length = length });
}

void sim_peer_shutdown(int32_t conn, int64_t at) {
    (void)conn_at(conn);
    event_add((sim_event){ .at = at, .kind = EV_SHUT, .conn = conn });
}

void sim_peer_reset(int32_t conn, int64_t at) {
    (void)conn_at(conn);
    event_add((sim_event){ .at = at, .kind = EV_RESET, .conn = conn });
}

void sim_peer_race(int32_t conn, int64_t ns) {
    conn_at(conn)->race_ns = ns;
}

void sim_at(int64_t at, void (*fn)(void *arg), void *arg) {
    event_add((sim_event){ .at = at, .kind = EV_CALL, .fn = fn, .arg = arg });
}

void sim_on_stuck(bool (*fn)(void *arg), void *arg) {
    S.stuck = fn;
    S.stuck_arg = arg;
}

void sim_script(sim_fault fault) {
    if (S.script_count >= MAX_SCRIPTS) abort();
    S.scripts[S.script_count++] = fault;
}

/* ===== The completion queue ===== */

static uint32_t *field(uint32_t offset) {
    return (uint32_t *)(S.queues + offset);
}

static uint32_t cq_ready(void) {
    if (!S.queues) return 0;
    return __atomic_load_n(field(S.report.cq_off.tail), __ATOMIC_ACQUIRE) -
           __atomic_load_n(field(S.report.cq_off.head), __ATOMIC_ACQUIRE);
}

static void post(uint64_t user_data, int32_t res) {
    S.counts.completed++;
    /* An accept's fd is the placeholder's number, which depends on what
     * else the process holds open: the trace names its peer instead */
    if (S.accepted >= 0) sim_trace("cqe 0x%llx peer %d", (unsigned long long)user_data, S.accepted);
    else sim_trace("cqe 0x%llx %d", (unsigned long long)user_data, res);
    if (!S.queues) return;
    uint32_t tail = *field(S.report.cq_off.tail);
    uint32_t head = __atomic_load_n(field(S.report.cq_off.head), __ATOMIC_ACQUIRE);
    if (tail - head >= S.cq_entries) {
        __atomic_fetch_or(field(S.report.sq_off.flags), CQ_OVERFLOW, __ATOMIC_SEQ_CST);
        sim_violation("invariant 6.4: the completion queue overflows: %u completions wait in %u entries",
                      tail - head, S.cq_entries);
        return;
    }
    lio_uring_cqe *cqes = (lio_uring_cqe *)(S.queues + S.report.cq_off.cqes);
    cqes[tail & (S.cq_entries - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    a8_cq_fd[tail & (S.cq_entries - 1) & (A8_CQ_MAX - 1)] = a8_posting_fd;   /* A.8 */
    __atomic_store_n(field(S.report.cq_off.tail), tail + 1, __ATOMIC_RELEASE);
}

static void set_taskrun(void) {
    if (!S.queues) return;
    uint32_t *flags = field(S.report.sq_off.flags);
    if (S.work_head != S.work_tail) __atomic_fetch_or(flags, LIO_IORING_SQ_TASKRUN, __ATOMIC_SEQ_CST);
    else __atomic_fetch_and(flags, ~LIO_IORING_SQ_TASKRUN, __ATOMIC_SEQ_CST);
}

/* ===== Requests ===== */

static uint32_t op_index(const sim_op *op) {
    return (uint32_t)(op - S.ops);
}

static sim_op *op_new(void) {
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        if (S.ops[i].kind == OP_FREE) {
            memset(&S.ops[i], 0, sizeof S.ops[i]);
            S.ops[i].seq = ++S.op_seq;
            S.ops_used++;
            return &S.ops[i];
        }
    }
    fprintf(stderr, "sim: too many requests in flight\n");
    abort();
}

static void op_free(sim_op *op) {
    op->kind = OP_FREE;
    S.ops_used--;
}

/* The request in flight on the ring whose user_data is `user_data`: the
 * oldest, as Linux's cancel finds the first */
static sim_op *op_find(uint64_t user_data) {
    sim_op *found = NULL;
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        sim_op *op = &S.ops[i];
        if (op->kind == OP_FREE || op->orphan || op->user_data != user_data) continue;
        if (!found || op->seq < found->seq) found = op;
    }
    return found;
}

/* Its completion is now work the kernel holds */
static void queue_work(sim_op *op) {
    if (op->queued) return;
    if (S.work_tail - S.work_head >= MAX_WORK) {
        fprintf(stderr, "sim: too much work held\n");
        abort();
    }
    op->queued = true;
    S.work[S.work_tail % MAX_WORK].op = op_index(op);
    S.work[S.work_tail % MAX_WORK].seq = op->seq;
    S.work_tail++;
    set_taskrun();
}

/* Wake each request of the peer's that waits on its socket */
static void wake_conn(int32_t conn) {
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        sim_op *op = &S.ops[i];
        if ((op->kind == OP_RECV || op->kind == OP_SEND) && op->conn == conn && !op->orphan) queue_work(op);
    }
}

static void wake_kind(op_kind kind) {
    for (uint32_t i = 0; i < MAX_OPS; i++)
        if (S.ops[i].kind == kind && !S.ops[i].orphan) queue_work(&S.ops[i]);
}

/* The error a request of opcode could complete with, as a fault, or 0 */
static int32_t fault_for(uint8_t opcode, int32_t conn) {
    uint32_t nth_any = ++S.op_counts[opcode & 63];
    uint32_t nth_conn = conn >= 0 ? ++conn_at(conn)->op_counts[opcode & 63] : 0;
    for (uint32_t i = 0; i < S.script_count; i++) {
        const sim_fault *f = &S.scripts[i];
        if (f->opcode != opcode) continue;
        uint32_t nth = f->conn < 0 ? nth_any : (f->conn == conn ? nth_conn : 0);
        if (nth == f->nth || (f->from_then_on && nth > f->nth && f->nth > 0)) return f->error;
    }
    if (!chance(S.config.fault_permille)) return 0;
    switch (opcode) {
    case LIO_IORING_OP_RECV: {
        static const int32_t errors[] = { -LC_ERR_CONNRESET, -LC_ERR_NOMEM, -LC_ERR_TIMEDOUT };
        return errors[sim_below(3)];
    }
    case LIO_IORING_OP_SEND: {
        static const int32_t errors[] = { -LC_ERR_PIPE, -LC_ERR_CONNRESET, -LC_ERR_NOBUFS };
        return errors[sim_below(3)];
    }
    case LIO_IORING_OP_ACCEPT: {
        static const int32_t errors[] = { -LC_ERR_MFILE, -LC_ERR_NFILE, -LC_ERR_NOBUFS,
                                          -LC_ERR_NOMEM, -LC_ERR_CONNABORTED, -LC_ERR_INTR };
        return errors[sim_below(6)];
    }
    default:
        return 0;
    }
}

/* Complete op with res, and let it go */
static void complete(sim_op *op, int32_t res) {
    if (op->fault != 0 && op->conn >= 0 && res == op->fault) {
        sim_conn *c = conn_at(op->conn);
        if (c->fault_count < MAX_FAULTS) c->faults[c->fault_count++] = res;
    }
    int32_t posting = a8_posting_fd;   /* A.8: the fd its completion names */
    a8_posting_fd = op->fd;
    if (op->orphan) sim_trace("orphan 0x%llx %d", (unsigned long long)op->user_data, res);
    else post(op->user_data, res);
    a8_posting_fd = posting;
    op_free(op);
}

/* What a receive gives now, or whether it must wait: its bytes, at most
 * len, all that are there or, as the seed says, a part, copied into its
 * buffer as it completes; 0 once the peer half-closed, or the loop shut
 * the socket down, with nothing left to read; -ECONNRESET once the peer
 * reset. */
static bool try_recv(sim_op *op) {
    sim_conn *c = conn_at(op->conn);
    if (op->fault) {
        complete(op, op->fault);
        return true;
    }
    if (c->peer_reset) {
        complete(op, -LC_ERR_CONNRESET);
        return true;
    }
    uint32_t have = c->in_length - c->in_read;
    if (have > 0 && op->len > 0 && !c->shut_by_loop) {
        uint32_t n = have < op->len ? have : op->len;
        if (n > 1 && chance(S.config.short_permille)) n = 1 + (uint32_t)sim_below(n);
        check_lent(op, op->addr, n, "writes");
        memcpy((void *)(uintptr_t)op->addr, c->in + c->in_read, n);
        c->in_read += n;
        complete(op, (int32_t)n);
        return true;
    }
    if (c->peer_shut || c->shut_by_loop || op->len == 0) {
        complete(op, 0);
        return true;
    }
    return false;
}

/* What a send gives now: the bytes the peer has room for, read out of its
 * buffer as it completes; -EPIPE once the loop shut the socket down, and
 * -ECONNRESET or -EPIPE once the peer reset. */
static void do_send(sim_op *op) {
    sim_conn *c = conn_at(op->conn);
    if (op->fault) {
        complete(op, op->fault);
        return;
    }
    if (c->peer_reset) {
        complete(op, chance(500) ? -LC_ERR_CONNRESET : -LC_ERR_PIPE);
        return;
    }
    if (c->shut_by_loop) {
        complete(op, -LC_ERR_PIPE);
        return;
    }
    uint32_t n = op->len;
    if (n > 1 && chance(S.config.short_permille)) n = 1 + (uint32_t)sim_below(n);
    check_lent(op, op->addr, n, "reads");
    grow((void **)&c->out, &c->out_capacity, c->out_length + n, 1);
    memcpy(c->out + c->out_length, (const void *)(uintptr_t)op->addr, n);
    c->out_length += n;
    complete(op, (int32_t)n);
}

/* The connection an accept takes: a placeholder fd of the sim's own, an
 * eventfd, stands for its socket, so that its number is one no other file
 * of the process has, as the kernel's would be */
static bool try_accept(sim_op *op) {
    if (op->fault) {
        complete(op, op->fault);
        return true;
    }
    if (S.backlog_head == S.backlog_tail) return false;
    int32_t conn = (int32_t)S.backlog[S.backlog_head++ % MAX_CONNS];
    sim_conn *c = conn_at(conn);
    int fd = eventfd(0, EFD_CLOEXEC);
    if (fd < 0) {
        perror("sim: eventfd");
        abort();
    }
    c->placeholder = fd;
    c->fd = fd;
    c->accepted = true;
    S.accepted = conn;
    complete(op, fd);
    S.accepted = -1;
    return true;
}

/* A read of a real fd, the loop's eventfd: whether it can be read now */
static bool fd_readable(int32_t fd) {
    struct pollfd p = { .fd = fd, .events = POLLIN };
    return poll(&p, 1, 0) == 1 && (p.revents & (POLLIN | POLLERR | POLLHUP | POLLNVAL));
}

static bool try_read_fd(sim_op *op) {
    if (op->fault) {
        complete(op, op->fault);
        return true;
    }
    if (!fd_readable(op->fd)) return false;
    uint8_t got[64];
    uint32_t want = op->len < sizeof got ? op->len : (uint32_t)sizeof got;
    ssize_t n = read(op->fd, got, want);
    if (n < 0) {
        complete(op, -errno);
        return true;
    }
    check_lent(op, op->addr, (uint32_t)n, "writes");
    memcpy((void *)(uintptr_t)op->addr, got, (size_t)n);
    complete(op, (int32_t)n);
    return true;
}

/* Run the work held for op: complete it, if it can now */
static void run_op(sim_op *op) {
    op->queued = false;
    S.counts.work_run++;
    if (op->cancelled) {
        complete(op, -LC_ERR_CANCELED);
        return;
    }
    switch (op->kind) {
    case OP_RECV:
        (void)try_recv(op);
        break;
    case OP_SEND:
        do_send(op);
        break;
    case OP_ACCEPT:
        (void)try_accept(op);
        break;
    case OP_READ_FD:
        (void)try_read_fd(op);
        break;
    case OP_TIMEOUT:
        complete(op, op->fault ? op->fault : -LC_ERR_TIME);
        break;
    case OP_FREE:
        break;
    }
}

/* An enter's run of the work held: as the policy says, of what is held as
 * it begins */
static uint32_t run_work(void) {
    uint32_t held = S.work_tail - S.work_head, most = held;
    if (S.config.work == SIM_WORK_SOME) most = 1 + (uint32_t)sim_below(20);
    else if (S.config.work == SIM_WORK_ONE) most = 1;
    uint32_t ran = 0;
    while (ran < most && S.work_head != S.work_tail) {
        uint32_t at = S.work_head++ % MAX_WORK;
        sim_op *op = &S.ops[S.work[at].op];
        if (op->kind == OP_FREE || op->seq != S.work[at].seq || !op->queued) continue;
        ran++;
        run_op(op);
    }
    set_taskrun();
    return ran;
}

/* ===== Time ===== */

/* Take what is due by now, in its order */
static void take_due(void) {
    while (S.event_count > 0 && S.events[0].at <= S.now) {
        sim_event e = event_pop();
        switch (e.kind) {
        case EV_CONNECT: {
            sim_conn *c = conn_at(e.conn);
            c->connected = true;
            S.backlog[S.backlog_tail++ % MAX_CONNS] = (uint32_t)e.conn;
            sim_trace("peer %d connects", e.conn);
            wake_kind(OP_ACCEPT);
            break;
        }
        case EV_DATA: {
            sim_conn *c = conn_at(e.conn);
            if (!c->peer_reset && !c->peer_shut) {
                grow((void **)&c->in, &c->in_capacity, c->in_length + e.length, 1);
                memcpy(c->in + c->in_length, e.bytes, e.length);
                c->in_length += e.length;
                grow((void **)&c->chunks, &c->chunk_capacity, c->chunk_count + 1, sizeof(sim_chunk));
                c->chunks[c->chunk_count++] = (sim_chunk){ .at = e.at, .end = c->in_length };
                sim_trace("peer %d sends %u", e.conn, e.length);
                wake_conn(e.conn);
            }
            free(e.bytes);
            break;
        }
        case EV_SHUT:
            conn_at(e.conn)->peer_shut = true;
            sim_trace("peer %d half-closes", e.conn);
            wake_conn(e.conn);
            break;
        case EV_RESET: {
            sim_conn *c = conn_at(e.conn);
            c->peer_reset = true;
            c->in_read = c->in_length;
            sim_trace("peer %d resets", e.conn);
            wake_conn(e.conn);
            break;
        }
        case EV_CALL:
            sim_trace("call");
            e.fn(e.arg);
            break;
        case EV_WAKE_OP: {
            sim_op *op = &S.ops[e.op];
            if (op->kind != OP_FREE && op->seq == e.op_seq && !op->orphan) queue_work(op);
            break;
        }
        }
    }
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        sim_op *op = &S.ops[i];
        if (op->orphan || op->queued) continue;
        if (op->kind == OP_TIMEOUT && op->expires <= S.now) queue_work(op);
        else if (op->kind == OP_READ_FD && fd_readable(op->fd)) queue_work(op);
    }
    set_taskrun();
}

/* When the next thing is due, or INT64_MAX */
static int64_t next_due(void) {
    int64_t next = S.event_count > 0 ? S.events[0].at : INT64_MAX;
    for (uint32_t i = 0; i < MAX_OPS; i++)
        if (S.ops[i].kind == OP_TIMEOUT && !S.ops[i].orphan && !S.ops[i].queued && S.ops[i].expires < next)
            next = S.ops[i].expires;
    return next;
}

static void advance(int64_t to) {
    if (to > S.now) S.now = to;
    take_due();
}

int64_t sim_now(void) {
    return S.now;
}

void sim_busy(int64_t ns) {
    sim_trace("busy %lld", (long long)ns);
    advance(S.now + ns);
}

/* The peer's next bytes come about ns from now, 2 us before or after, but
 * never before now nor after the bytes that follow them: a stream keeps
 * its order */
static void race(int32_t conn, int64_t ns) {
    int64_t first = -1, second = -1;
    for (uint32_t i = 0; i < S.event_count; i++) {
        const sim_event *e = &S.events[i];
        if (e->kind != EV_DATA || e->conn != conn) continue;
        if (first < 0 || event_before(e, &S.events[first])) {
            second = first;
            first = i;
        } else if (second < 0 || event_before(e, &S.events[second])) {
            second = i;
        }
    }
    if (first < 0 || S.events[first].raced) return;
    sim_event *e = &S.events[first];
    int64_t at = S.now + ns + (int64_t)sim_below(4001) - 2000;
    if (at < S.now) at = S.now;
    if (second >= 0 && at > S.events[second].at) at = S.events[second].at;
    e->at = at;
    e->raced = true;
    event_up((uint32_t)first);
    for (uint32_t i = 0; i < S.event_count; i++) event_down(S.event_count - 1 - i);
}

/* ===== Submission ===== */

/* Whether this kernel, by its rule, keeps the enabled ring from register
 * calls its restrictions do not allow */
static bool registers_held(void) {
    if (!S.restricted) return false;
    switch (S.config.registers) {
    case SIM_REGISTER_6_12: return true;
    case SIM_REGISTER_7_0:  return S.register_listed;
    default:                return false;
    }
}

static void submit(const lio_uring_sqe *sqe) {
    S.counts.submitted++;
    sim_trace("sqe op %u fd-peer %d len %u flags %u ud 0x%llx", sqe->opcode,
              sqe->opcode == LIO_IORING_OP_ASYNC_CANCEL || sqe->opcode == LIO_IORING_OP_TIMEOUT
                  ? -1 : sim_conn_of_fd(sqe->fd),
              sqe->opcode == LIO_IORING_OP_ASYNC_CANCEL || sqe->opcode == LIO_IORING_OP_TIMEOUT ? 0 : sqe->len,
              sqe->rw_flags, (unsigned long long)sqe->user_data);

    if (!S.told_registers && !registers_held()) {
        S.told_registers = true;
        sim_violation("invariant 7.2: the loop submits to a ring that, enabled, takes io_uring_register calls "
                      "its restrictions do not allow, on this kernel's rule (%s)",
                      S.config.registers == SIM_REGISTER_7_0 ? "Linux 7.0's" : "none");
    }
    /* A.8: the fd it names, for a cancel of it that finds it gone */
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL && sqe->opcode != LIO_IORING_OP_TIMEOUT) {
        uint32_t at = (uint32_t)((sqe->user_data * 0x9E3779B97F4A7C15ULL) >> 50) & (A8_NAMED - 1);
        a8_named[at].user_data = sqe->user_data;
        a8_named[at].fd = sqe->fd;
    }
    if (S.restricted && (sqe->opcode >= 64 || !(S.allowed_ops & (1ULL << sqe->opcode)))) {
        post(sqe->user_data, -LC_ERR_ACCES);
        return;
    }
    if (S.restricted && (sqe->flags & ~S.allowed_flags)) {
        post(sqe->user_data, -LC_ERR_ACCES);
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL && op_find(sqe->user_data) != NULL)
        sim_violation("invariant 3.2: a request is submitted with the user_data 0x%llx of one still in flight",
                      (unsigned long long)sqe->user_data);

    switch (sqe->opcode) {
    case LIO_IORING_OP_ACCEPT: {
        if (sim_conn_of_fd(sqe->fd) >= 0) {
            post(sqe->user_data, -LC_ERR_INVAL);
            return;
        }
        if (!(sqe->rw_flags & LIO_SOCK_CLOEXEC))
            sim_violation("an accept takes its connection without SOCK_CLOEXEC (NET-no-cloexec)");
        sim_op *op = op_new();
        *op = (sim_op){ .kind = OP_ACCEPT, .seq = op->seq, .user_data = sqe->user_data, .opcode = sqe->opcode,
                        .fd = sqe->fd, .conn = -1, .submitted = S.now };
        op->fault = fault_for(sqe->opcode, -1);
        if (op->fault && chance(500)) event_add((sim_event){ .at = S.now + (int64_t)sim_below(5000000),
                                                             .kind = EV_WAKE_OP, .op = op_index(op), .op_seq = op->seq });
        else if (op->fault || S.backlog_head != S.backlog_tail) {
            /* As the kernel issues an SQE, it tries the request at once,
             * not blocking: one that can complete then does, in the enter
             * that submits it. Only what comes later is deferred work. */
            (void)try_accept(op);
        }
        return;
    }
    case LIO_IORING_OP_RECV:
    case LIO_IORING_OP_SEND:
    case LIO_IORING_OP_READ: {
        int32_t conn = sim_conn_of_fd(sqe->fd);
        if (conn < 0 && sqe->opcode != LIO_IORING_OP_READ) {
            post(sqe->user_data, -LC_ERR_BADF);
            return;
        }
        if (sqe->opcode == LIO_IORING_OP_SEND && !(sqe->rw_flags & LIO_MSG_NOSIGNAL))
            sim_violation("a send without MSG_NOSIGNAL, which a reset peer makes SIGPIPE (NET-uring-sigpipe)");
        sim_op *op = op_new();
        op_kind kind = sqe->opcode == LIO_IORING_OP_SEND ? OP_SEND : conn < 0 ? OP_READ_FD : OP_RECV;
        *op = (sim_op){ .kind = kind, .seq = op->seq, .user_data = sqe->user_data, .opcode = sqe->opcode,
                        .fd = sqe->fd, .addr = sqe->addr, .len = sqe->len, .conn = conn, .submitted = S.now };
        op->fault = fault_for(sqe->opcode, conn);
        if (kind == OP_READ_FD) {
            /* A.9: a fault of the script's fails it at once */
            if (op->fault || fd_readable(op->fd)) queue_work(op);
            return;
        }
        sim_conn *c = conn_at(conn);
        if (op->fault) {
            /* It fails as it would complete, or within 5 ms if nothing
             * would complete it sooner */
            sim_trace("fault %d for 0x%llx", op->fault, (unsigned long long)op->user_data);
            event_add((sim_event){ .at = S.now + (int64_t)sim_below(5000000), .kind = EV_WAKE_OP,
                                   .op = op_index(op), .op_seq = op->seq });
        }
        if (kind == OP_SEND) {
            /* The peer's window: room now, or after a while */
            if (op->fault) return;
            if (chance(S.config.defer_permille))
                event_add((sim_event){ .at = S.now + (int64_t)sim_below(chance(100) ? 400000000 : 2000000),
                                       .kind = EV_WAKE_OP, .op = op_index(op), .op_seq = op->seq });
            else do_send(op);
            return;
        }
        op->worker = chance(20);
        /* The peer that races the idle limit: its next bytes come about
         * race_ns after this receive */
        if (c->race_ns > 0) race(conn, c->race_ns);
        bool ready = c->in_length > c->in_read || c->peer_shut || c->peer_reset || c->shut_by_loop;
        if (ready) (void)try_recv(op);
        return;
    }
    case LIO_IORING_OP_TIMEOUT: {
        /* The kernel copies the timespec as it takes the SQE: it is read
         * here, and not later */
        lio_timespec ts;
        memcpy(&ts, (const void *)(uintptr_t)sqe->addr, sizeof ts);
        if (sqe->len != 1 || ts.tv_sec < 0 || ts.tv_nsec < 0 || ts.tv_nsec >= 1000000000) {
            post(sqe->user_data, -LC_ERR_INVAL);
            return;
        }
        sim_op *op = op_new();
        *op = (sim_op){ .kind = OP_TIMEOUT, .seq = op->seq, .user_data = sqe->user_data, .opcode = sqe->opcode,
                        .fd = -1, .conn = -1, .submitted = S.now };
        op->expires = ts.tv_sec > (INT64_MAX - S.now) / 1000000000 - 1 ? INT64_MAX
                                                                        : S.now + ts.tv_sec * 1000000000 + ts.tv_nsec;
        op->fault = fault_for(sqe->opcode, -1);
        if (op->fault) op->expires = S.now;
        return;
    }
    case LIO_IORING_OP_ASYNC_CANCEL: {
        S.counts.cancels++;
        sim_op *target = op_find(sqe->addr);
        /* A.8: the cancel's completion names its target's fd */
        if (target != NULL) {
            a8_posting_fd = target->fd;
        } else {
            uint32_t at = (uint32_t)((sqe->addr * 0x9E3779B97F4A7C15ULL) >> 50) & (A8_NAMED - 1);
            a8_posting_fd = a8_named[at].user_data == sqe->addr ? a8_named[at].fd : -1;
        }
        if (!target) {
            post(sqe->user_data, -LC_ERR_NOENT);
            return;
        }
        if (target->worker || (target->queued && chance(300))) {
            post(sqe->user_data, -LC_ERR_ALREADY);
            /* A.8: Linux's io-wq signals the worker, whose request ends */
            if (S.config.cancel_interrupts && target->worker && !target->fault) {
                target->fault = -LC_ERR_INTR;
                target->worker = false;
                event_add((sim_event){ .at = S.now + (int64_t)sim_below(1000000), .kind = EV_WAKE_OP,
                                       .op = op_index(target), .op_seq = target->seq });
            }
            return;
        }
        target->cancelled = true;
        switch (sim_below(3)) {
        case 0:
            run_op(target);
            post(sqe->user_data, 0);
            break;
        case 1:
            post(sqe->user_data, 0);
            run_op(target);
            break;
        default:
            post(sqe->user_data, 0);
            target->queued = false;
            queue_work(target);
            break;
        }
        return;
    }
    default:
        post(sqe->user_data, -LC_ERR_INVAL);
        return;
    }
}

/* ===== The seam ===== */

static lc_sysret sim_setup(uint32_t entries, lio_uring_params *params) {
    uint32_t flags = params->flags;
    uint32_t cq = flags & LIO_IORING_SETUP_CQSIZE ? params->cq_entries : 2 * entries;
    /* Linux's sizes (io_uring_setup(2)): an SQ of 1 to IORING_MAX_ENTRIES,
     * 32,768, a CQ of no more than IORING_MAX_CQ_ENTRIES, 65,536, and no
     * fewer than the SQ's (A.10: the run sizes them from max_tasks) */
    if (entries == 0 || entries > 32768 || cq == 0 || cq > 65536 || cq < entries) {
        sim_trace("setup %u %u: EINVAL", entries, cq);
        return -LC_ERR_INVAL;
    }
    int fd = eventfd(0, EFD_CLOEXEC);
    if (fd < 0) return -errno;
    S.ring_fd = fd;
    S.ring_open = true;
    S.enabled = !(flags & LIO_IORING_SETUP_R_DISABLED);
    S.restricted = S.register_listed = S.told_registers = false;
    S.allowed_ops = 0;
    S.allowed_flags = 0;
    S.sq_entries = entries;
    S.cq_entries = cq;
    lio_uring_params *p = &S.report;
    memset(p, 0, sizeof *p);
    p->sq_entries = entries;
    p->cq_entries = cq;
    p->flags = flags;
    p->features = LIO_IORING_FEAT_SINGLE_MMAP | LIO_IORING_FEAT_NODROP | LIO_IORING_FEAT_EXT_ARG;
    p->sq_off.head = 0;
    p->sq_off.tail = 4;
    p->cq_off.head = 8;
    p->cq_off.tail = 12;
    p->sq_off.ring_mask = 16;
    p->cq_off.ring_mask = 20;
    p->sq_off.ring_entries = 24;
    p->cq_off.ring_entries = 28;
    p->sq_off.dropped = 32;
    p->sq_off.flags = 36;
    p->cq_off.flags = 40;
    p->cq_off.overflow = 44;
    p->cq_off.cqes = 64;
    p->sq_off.array = 64 + cq * (uint32_t)sizeof(lio_uring_cqe);
    *params = *p;
    sim_trace("setup %u %u", entries, cq);
    return fd;
}

static lc_sysret sim_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    sim_trace("register %u %u", opcode, nr_args);
    if (!S.ring_open || fd != S.ring_fd) return -LC_ERR_BADF;
    if (S.enabled) {
        if (registers_held()) {
            bool listed = opcode == LIO_IORING_REGISTER_ENABLE_RINGS && S.register_listed;
            if (!listed) return -LC_ERR_ACCES;
        }
        if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) return -LC_ERR_BADFD;
        if (opcode == LIO_IORING_REGISTER_RESTRICTIONS) return -LC_ERR_BADFD;
        return arg == NULL ? -LC_ERR_INVAL : 0;
    }
    switch (opcode) {
    case LIO_IORING_REGISTER_RESTRICTIONS: {
        if (S.restricted) return -LC_ERR_BUSY;
        const lio_uring_restriction *r = arg;
        for (uint32_t i = 0; i < nr_args; i++) {
            switch (r[i].opcode) {
            case LIO_IORING_RESTRICTION_SQE_OP:
                if (r[i].value >= 64) return -LC_ERR_INVAL;
                S.allowed_ops |= 1ULL << r[i].value;
                break;
            case LIO_IORING_RESTRICTION_SQE_FLAGS_ALLOWED:
                S.allowed_flags = r[i].value;
                break;
            case LIO_IORING_RESTRICTION_REGISTER_OP:
                S.register_listed = true;
                break;
            default:
                return -LC_ERR_INVAL;
            }
        }
        S.restricted = true;
        return 0;
    }
    case LIO_IORING_REGISTER_ENABLE_RINGS:
        S.enabled = true;
        return 0;
    default:
        return arg == NULL ? -LC_ERR_INVAL : 0;
    }
}

static lc_result_ptr sim_map(int32_t fd, size_t length, uint64_t offset) {
    if (!S.ring_open || fd != S.ring_fd) return lc_err_ptr(LC_ERR_BADF);
    if (offset == LIO_IORING_OFF_SQES) {
        if (length != (size_t)S.sq_entries * sizeof(lio_uring_sqe)) return lc_err_ptr(LC_ERR_INVAL);
        S.sqes = calloc(S.sq_entries, sizeof(lio_uring_sqe));
        if (!S.sqes) return lc_err_ptr(LC_ERR_NOMEM);
        return lc_ok_ptr(S.sqes);
    }
    if (offset != LIO_IORING_OFF_SQ_RING) return lc_err_ptr(LC_ERR_INVAL);
    size_t need = S.report.sq_off.array + (size_t)S.sq_entries * sizeof(uint32_t);
    if (length < need) return lc_err_ptr(LC_ERR_INVAL);
    S.queues = aligned_alloc(4096, (length + 4095) & ~(size_t)4095);
    if (!S.queues) return lc_err_ptr(LC_ERR_NOMEM);
    memset(S.queues, 0, length);
    S.queues_size = length;
    *field(S.report.sq_off.ring_mask) = S.sq_entries - 1;
    *field(S.report.sq_off.ring_entries) = S.sq_entries;
    *field(S.report.cq_off.ring_mask) = S.cq_entries - 1;
    *field(S.report.cq_off.ring_entries) = S.cq_entries;
    return lc_ok_ptr(S.queues);
}

static void sim_unmap(void *address, size_t length) {
    (void)length;
    sim_trace("unmap");
    if (address == S.queues) {
        free(S.queues);
        S.queues = NULL;
    } else if (address == (void *)S.sqes) {
        free(S.sqes);
        S.sqes = NULL;
    }
}

/* The ring's close: what is in flight ends with it, but where the ring
 * outlives it, as a child of fork holds its fd, when it stays, orphaned,
 * for sim_finish */
static void sim_close(int32_t fd) {
    if (!S.ring_open || fd != S.ring_fd) {
        (void)close(fd);
        return;
    }
    uint32_t left = 0;
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        sim_op *op = &S.ops[i];
        if (op->kind == OP_FREE || op->orphan) continue;
        left++;
        if (S.config.ring_outlives_close) op->orphan = true;
        else op_free(op);
    }
    sim_trace("close ring, %u in flight%s", left, left && S.config.ring_outlives_close ? ", kept" : "");
    S.work_head = S.work_tail;
    (void)close(S.ring_fd);
    S.ring_open = false;
    S.ring_fd = -1;
}

/* An enter; with `timeout`, its wait ends once that is over too */
static lc_sysret sim_enter_with(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                const lio_timespec *timeout) {
    S.counts.enters++;
    if (timeout == NULL)
        sim_trace("enter %u %u %u", to_submit, min_complete, flags);
    else
        sim_trace("enter %u %u %u timeout %lld", to_submit, min_complete, flags,
                  (long long)(timeout->tv_sec * 1000000000LL + timeout->tv_nsec));
    if (S.counts.enters > MAX_ENTERS) {
        sim_violation("the loop spins: %llu enters", (unsigned long long)S.counts.enters);
        exit(3);
    }
    if (!S.ring_open || fd != S.ring_fd || !S.queues) return -LC_ERR_BADF;
    if (!S.enabled) return -LC_ERR_BADFD;
    if (flags & ~LIO_IORING_ENTER_GETEVENTS) return -LC_ERR_INVAL;
    take_due();

    /* A scripted failure of this enter, or every enter from one on */
    uint32_t nth = ++S.op_counts[SIM_ENTER & 63];
    for (uint32_t i = 0; i < S.script_count; i++) {
        const sim_fault *f = &S.scripts[i];
        if (f->opcode == SIM_ENTER && (nth == f->nth || (f->from_then_on && nth > f->nth))) {
            S.counts.faults++;
            sim_trace("enter fails %d", f->error);
            return f->error;
        }
    }
    if (to_submit > 0 && chance(S.config.fault_permille / 4)) {
        int32_t error = chance(500) ? -LC_ERR_AGAIN : -LC_ERR_BUSY;
        S.counts.faults++;
        sim_trace("enter refuses to submit %d", error);
        return error;
    }

    uint32_t head = *field(S.report.sq_off.head);
    uint32_t tail = __atomic_load_n(field(S.report.sq_off.tail), __ATOMIC_ACQUIRE);
    uint32_t offered = tail - head;
    if (offered > S.sq_entries) {
        sim_violation("the submission queue's tail is %u past its head, beyond its %u entries", offered,
                      S.sq_entries);
        offered = 0;
    }
    uint32_t n = to_submit < offered ? to_submit : offered;
    /* A.2: an enter that submits and waits for nothing, while the queue has
     * room, is one enter more than a pass needs */
    if (n > 0 && min_complete == 0 && offered < S.sq_entries)
        sim_violation("an enter only to submit %u of %u entries, with room left: a pass submits and waits "
                      "in one enter (LIO-two-enters)", n, S.sq_entries);
    const uint32_t *array = (const uint32_t *)(S.queues + S.report.sq_off.array);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t index = array[(head + i) & (S.sq_entries - 1)];
        if (index >= S.sq_entries) {
            sim_violation("the submission queue names SQE %u of %u", index, S.sq_entries);
            continue;
        }
        lio_uring_sqe sqe = S.sqes[index];
        submit(&sqe);
        a8_posting_fd = -1;   /* A.8 */
    }
    __atomic_store_n(field(S.report.sq_off.head), head + n, __ATOMIC_RELEASE);

    if (flags & LIO_IORING_ENTER_GETEVENTS) {
        (void)run_work();
        bool asked = false;
        int64_t end = INT64_MAX;
        if (timeout != NULL) {
            int64_t ns = timeout->tv_sec * 1000000000LL + timeout->tv_nsec;
            if (timeout->tv_sec < 0 || timeout->tv_nsec < 0 || timeout->tv_nsec >= 1000000000LL)
                sim_violation("a wait's timeout is out of its range: %lld s %lld ns", (long long)timeout->tv_sec,
                              (long long)timeout->tv_nsec);
            /* A timer is late by the seed's jitter at most, never early */
            int64_t late = ns > 0 && S.config.clock_jitter_ns > 0
                               ? (int64_t)sim_below((uint64_t)S.config.clock_jitter_ns + 1) : 0;
            end = ns > INT64_MAX - S.now - late ? INT64_MAX : S.now + ns + late;
        }
        while (cq_ready() < min_complete) {
            if (n == 0 && chance(S.config.fault_permille / 4)) {
                S.counts.faults++;
                sim_trace("enter interrupted");
                return -LC_ERR_INTR;
            }
            if (S.work_head != S.work_tail) {
                (void)run_work();
                continue;
            }
            int64_t next = next_due();
            if (timeout != NULL && (next > end || (next == end && chance(500)))) {
                /* The timeout first: what comes due at its instant is work
                 * held, which this wait runs or leaves, as the seed says */
                advance(end);
                if (chance(500)) (void)run_work();
                sim_trace("enter times out");
                return n > 0 ? (lc_sysret)n : -LC_ERR_TIME;
            }
            if (next == INT64_MAX) {
                if (asked || !S.stuck || !S.stuck(S.stuck_arg)) {
                    sim_violation("the loop waits for ever: nothing it has in flight can complete");
                    exit(3);
                }
                asked = true;
                take_due();
                continue;
            }
            advance(next);
        }
    }
    return n;
}

static lc_sysret sim_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    return sim_enter_with(fd, to_submit, min_complete, flags, NULL);
}

static lc_sysret sim_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                 const lio_timespec *timeout) {
    if (timeout == NULL) {
        sim_violation("a wait with a timeout, and no timeout");
        return -LC_ERR_FAULT;
    }
    return sim_enter_with(fd, to_submit, min_complete, flags, timeout);
}

static lc_sysret sim_clock(lc_timespec *now) {
    S.counts.clock_reads++;
    if (S.config.clock_jitter_ns > 0) S.now += (int64_t)sim_below((uint64_t)S.config.clock_jitter_ns + 1);
    take_due();
    now->seconds = S.now / 1000000000;
    now->nanoseconds = S.now % 1000000000;
    return 0;
}

static lc_sysret sim_random(void *buffer, size_t length) {
    uint8_t *out = buffer;
    for (size_t i = 0; i < length; i++) out[i] = (uint8_t)sim_rand();
    return (lc_sysret)length;
}

static lc_sysret sim_shutdown(int32_t fd, int32_t how) {
    int32_t conn = sim_conn_of_fd(fd);
    sim_trace("shutdown peer %d how %d", conn, how);
    if (conn < 0) return -LC_ERR_NOTSOCK;
    S.conns[conn].shut_by_loop = true;
    wake_conn(conn);
    return 0;
}

/* A.8: invariant 2.5, as the loop closes fd, peer conn's socket or not:
 * nothing of the kernel's names it any more */
static void check_close(int32_t fd, int32_t conn) {
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        const sim_op *op = &S.ops[i];
        if (op->kind == OP_FREE || op->kind == OP_TIMEOUT || op->orphan || op->fd != fd) continue;
        sim_violation("invariant 2.5: the loop closes peer %d's socket while a request (user_data 0x%llx, "
                      "opcode %u) in flight names it", conn, (unsigned long long)op->user_data, op->opcode);
    }
    if (S.queues == NULL || S.sqes == NULL) return;
    const uint32_t *array = (const uint32_t *)(S.queues + S.report.sq_off.array);
    uint32_t head = *field(S.report.sq_off.head);
    uint32_t tail = __atomic_load_n(field(S.report.sq_off.tail), __ATOMIC_ACQUIRE);
    for (uint32_t at = head; at != tail && tail - head <= S.sq_entries; at++) {
        uint32_t index = array[at & (S.sq_entries - 1)];
        if (index >= S.sq_entries) continue;
        const lio_uring_sqe *sqe = &S.sqes[index];
        if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL && sqe->opcode != LIO_IORING_OP_TIMEOUT && sqe->fd == fd)
            sim_violation("invariant 2.5: the loop closes peer %d's socket while an SQE it has published, and "
                          "the kernel not yet taken, names it (user_data 0x%llx)", conn,
                          (unsigned long long)sqe->user_data);
    }
    uint32_t cq_head = __atomic_load_n(field(S.report.cq_off.head), __ATOMIC_ACQUIRE);
    uint32_t cq_tail = *field(S.report.cq_off.tail);
    const lio_uring_cqe *cqes = (const lio_uring_cqe *)(S.queues + S.report.cq_off.cqes);
    for (uint32_t at = cq_head; at != cq_tail && cq_tail - cq_head <= S.cq_entries; at++)
        if (a8_cq_fd[at & (S.cq_entries - 1) & (A8_CQ_MAX - 1)] == fd)
            sim_violation("invariant 2.5: the loop closes peer %d's socket before a completion that names it "
                          "(user_data 0x%llx) was reaped", conn,
                          (unsigned long long)cqes[at & (S.cq_entries - 1)].user_data);
}

static int32_t efd_open_at(int32_t fd);

static lc_sysret sim_close_file(int32_t fd) {
    /* A.9: the run's eventfd */
    int32_t efd = efd_open_at(fd);
    if (efd >= 0) {
        if (S.config.closes_checked) check_close(fd, -1);
        sim_trace("close eventfd %d", efd);
        S.efds[efd].open = false;
        int got = close(fd);
        if (S.on_efd_close) S.on_efd_close(S.on_efd_close_arg);
        return got < 0 ? -errno : 0;
    }
    int32_t conn = sim_conn_of_fd(fd);
    if (S.config.closes_checked) check_close(fd, conn);   /* A.8 */
    sim_trace("close peer %d", conn);
    if (conn < 0) return close(fd) < 0 ? -errno : 0;
    sim_conn *c = &S.conns[conn];
    c->closed_by_loop = true;
    c->fd = -1;
    (void)close(c->placeholder);
    c->placeholder = -1;
    return 0;
}

/* A.9: the run's eventfd, a real one, known as the run's */
static lc_sysret sim_event_fd(void) {
    if (S.efd_count == sizeof S.efds / sizeof S.efds[0]) return -LC_ERR_MFILE;
    int fd = eventfd(0, EFD_CLOEXEC);
    if (fd < 0) return -errno;
    S.efds[S.efd_count].fd = fd;
    S.efds[S.efd_count].open = true;
    sim_trace("eventfd %u", S.efd_count);
    S.efd_count++;
    return fd;
}

static int32_t efd_open_at(int32_t fd) {
    for (uint32_t i = 0; i < S.efd_count; i++)
        if (S.efds[i].open && S.efds[i].fd == fd) return (int32_t)i;
    return -1;
}

/* A stop's write: into an open eventfd of a run's, or a violation. It
 * may be called as from a signal handler, inside another of the kernel's
 * calls, as the driver's hooks run: it keeps errno */
static lc_sysret sim_event_write(int32_t fd) {
    int saved = errno;
    S.stop_writes++;
    int32_t at = efd_open_at(fd);
    if (at < 0) {
        sim_violation("a stop writes into fd %d, which is no open eventfd of a run's: a closed eventfd, whose "
                      "number may be another file's (A.9)", fd);
        errno = saved;
        return -LC_ERR_BADF;
    }
    sim_trace("stop writes eventfd %d", at);
    uint64_t one = 1;
    lc_sysret got = write(fd, &one, sizeof one) == (ssize_t)sizeof one ? 0 : -errno;
    errno = saved;
    return got;
}

static void sim_nap(int64_t ns) {
    S.naps++;
    sim_trace("nap %lld", (long long)ns);
    advance(S.now + ns);
    if (S.on_nap) S.on_nap(S.on_nap_arg);
}

void sim_on_event_close(void (*fn)(void *arg), void *arg) {
    S.on_efd_close = fn;
    S.on_efd_close_arg = arg;
}

void sim_on_nap(void (*fn)(void *arg), void *arg) {
    S.on_nap = fn;
    S.on_nap_arg = arg;
}

void sim_event_fd_kept(void) {
    S.efd_kept = true;
}

uint64_t sim_stop_writes(void) {
    return S.stop_writes;
}

bool sim_event_fd_open(void) {
    for (uint32_t i = 0; i < S.efd_count; i++)
        if (S.efds[i].open) return true;
    return false;
}

static const lio_ring_kernel sim_table = {
    .setup         = sim_setup,
    .enter         = sim_enter,
    .register_ring = sim_register,
    .map           = sim_map,
    .unmap         = sim_unmap,
    .close         = sim_close,
    .clock         = sim_clock,
    .random        = sim_random,
    .shutdown      = sim_shutdown,
    .close_file    = sim_close_file,
    .enter_timed   = sim_enter_timed,
    .event_fd      = sim_event_fd,
    .event_write   = sim_event_write,
    .nap           = sim_nap,
};

const lio_ring_kernel *sim_kernel(void) {
    return &sim_table;
}

/* ===== Start and finish ===== */

static void forget_all(void) {
    for (uint32_t i = 0; i < S.event_count; i++) free(S.events[i].bytes);
    free(S.events);
    for (uint32_t i = 0; i < S.conn_count; i++) {
        sim_conn *c = &S.conns[i];
        if (c->placeholder >= 0) (void)close(c->placeholder);
        free(c->in);
        free(c->out);
        free(c->chunks);
    }
    free(S.queues);
    free(S.sqes);
    if (S.ring_open) (void)close(S.ring_fd);
    for (uint32_t i = 0; i < S.efd_count; i++)
        if (S.efds[i].open) (void)close(S.efds[i].fd);
}

void sim_start(const sim_config *config) {
    static bool started;
    if (started) forget_all();
    started = true;
    memset(&S, 0, sizeof S);
    memset(a8_named, 0, sizeof a8_named);   /* A.8: nothing of the last simulation's */
    a8_posting_fd = -1;
    S.config = *config;
    S.events = calloc(MAX_EVENTS, sizeof(sim_event));
    if (!S.events) abort();
    uint64_t x = config->seed;
    for (int i = 0; i < 4; i++) S.rng[i] = splitmix(&x);
    S.hash = 0xCBF29CE484222325ULL;
    S.ring_fd = -1;
    S.accepted = -1;
    /* The clock starts somewhere in its first days, as the seed says */
    S.start = S.now = 1000000000LL + (int64_t)sim_below(1000000000000000LL);
    sim_trace("start seed %llu work %d registers %d faults %u defer %u short %u jitter %lld outlives %d",
              (unsigned long long)config->seed, config->work, config->registers, config->fault_permille,
              config->defer_permille, config->short_permille, (long long)config->clock_jitter_ns,
              config->ring_outlives_close);
}

void sim_finish(void) {
    uint32_t orphans = 0;
    for (uint32_t i = 0; i < MAX_OPS; i++) {
        sim_op *op = &S.ops[i];
        if (op->kind == OP_FREE) continue;
        if (!op->orphan) {
            sim_violation("a request (user_data 0x%llx, opcode %u) is in flight on a ring the loop never closed",
                          (unsigned long long)op->user_data, op->opcode);
            op_free(op);
            continue;
        }
        /* The bytes a peer sends later, the count an eventfd's write
         * makes: the kernel writes them where the request said, as it
         * completes it, long after the loop is gone */
        orphans++;
        static const uint8_t late[] = "INFLIGHT-DATA-INFLIGHT-DATA-INFLIGHT-DATA";
        uint32_t n = op->len < sizeof late - 1 ? op->len : (uint32_t)(sizeof late - 1);
        switch (op->kind) {
        case OP_RECV:
        case OP_READ_FD:
            check_lent(op, op->addr, n, "writes");
            memcpy((void *)(uintptr_t)op->addr, late, n);
            complete(op, (int32_t)n);
            break;
        case OP_SEND: {
            uint8_t sink[64];
            check_lent(op, op->addr, n, "reads");
            memcpy(sink, (const void *)(uintptr_t)op->addr, n);
            complete(op, (int32_t)n);
            break;
        }
        default:
            complete(op, -LC_ERR_CANCELED);
            break;
        }
    }
    if (orphans) sim_trace("finish: %u requests of a closed ring completed", orphans);
    for (uint32_t i = 0; i < S.conn_count; i++) {
        sim_conn *c = &S.conns[i];
        if (c->accepted && !c->closed_by_loop && !c->given_up)
            sim_violation("the loop is gone, and peer %u's socket was never closed (LIO-shutdown-leak)", i);
    }
    if (S.ring_open) sim_violation("the loop is gone, and its ring was never closed");
    /* A.9 */
    for (uint32_t i = 0; i < S.efd_count; i++)
        if (S.efds[i].open && !S.efd_kept) sim_violation("the run is gone, and its eventfd %u was never closed", i);
    sim_trace("finish enters %llu submitted %llu completed %llu", (unsigned long long)S.counts.enters,
              (unsigned long long)S.counts.submitted, (unsigned long long)S.counts.completed);
}
