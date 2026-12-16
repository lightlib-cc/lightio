#include <lightio/lightio.h>
#include <lightc/assert.h>
#include <lightc/coroutine.h>
#include <lightc/event.h>
#include <lightc/socket.h>
#include <lightc/syscall.h>
#include <lightc/string.h>
#include <lightc/heap.h>
#include <lightc/print.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>
#include "lightio_kernel.h"  /* LIO_IORING_OP_*, LIO_SOCK_CLOEXEC, LIO_MSG_NOSIGNAL, lio_timespec */
#include "ring.h"            /* the loop's ring */

/* ========================================================================
 * The ABI tag
 * ======================================================================== */

/* lio_abi_MAJOR_MINOR, which each object compiled with lightio's headers
 * refers to: see <lightio/version.h>. It is an absolute symbol, with no
 * storage, defined once, here.
 *
 * It is in this object, which holds every lio_ function, and not in one of
 * its own, as lightc's tag is in its version.o: a program that refers to
 * it links this object. One that took lightc 0.2.x's own copy of the lio_
 * functions from liblightc.a, as when liblightc.a comes first in its link,
 * then links both copies, and fails on the functions they both define,
 * instead of running lightc's copy under lightio's headers. */
__asm__(".globl " LIO_ABI_STRING(LIO_ABI_TAG) "\n\t"
        ".set " LIO_ABI_STRING(LIO_ABI_TAG) ", 0");

/* ========================================================================
 * Constants
 * ======================================================================== */

/* The limits <lightio/lightio.h> states: the connections a loop serves at
 * once, and each handler's stack, above a guard page. */
#define LIO_MAX_SLOTS     1024
#define LIO_STACK_SIZE    (64 * 1024)   /* 64 KiB per coroutine */

/* The sizes of the loop's ring, from what the loop can have in flight.
 *
 * Completions: at most a request of each of the LIO_MAX_SLOTS slots, and
 * a cancel of each, the idle limit's or a drain's; and the loop's own: the
 * accept or the backoff's timeout, the eventfd's read, the tick and the
 * drain's bound, and a cancel of each. That is 2 * 1,024 + 8, and the
 * completion queue has the power of two above it, so that every
 * completion has room in it. The ring stages nothing past it either.
 *
 * Submissions: an SQE waits in the submission queue only from its stage
 * to the pass's enter. A pass stages a request for each handler it runs,
 * and the loop's own; 512 are half the slots, so a pass in which more than
 * 512 handlers make a request makes room with an enter more each 512
 * (lio_stage), and no larger queue is mapped for passes that seldom
 * come. */
#define LIO_CQ_ENTRIES    4096
#define LIO_SQ_ENTRIES    512
_Static_assert(LIO_CQ_ENTRIES >= 2 * LIO_MAX_SLOTS + 8, "a completion for everything the loop can have in flight");

/* Every operation the loop submits carries a tag, which the kernel gives
 * back with its completion, as its user_data. Bits 62 and 63 say what the
 * operation is: */
#define LIO_KIND_SHIFT    62
#define LIO_KIND_OWN      0ULL   /* one of the loop's own, LIO_TAG_* below */
#define LIO_KIND_REQUEST  1ULL   /* a connection's request: lio_read's, a send of lio_write's, lio_sleep's */
#define LIO_KIND_CANCEL   2ULL   /* a cancel of a connection's request */

/* A connection's request, and a cancel of one, name the request by its
 * slot's index, in bits 0 to 15, and by its generation, in bits 16 to 61:
 * the number of requests the slot has made, one more with each, across
 * every connection the slot serves. A completion is taken as a request's
 * only when its slot waits for the request of that generation, and a
 * cancel finds the one request it was made for, by its whole tag: a
 * cancel, or the completion of one, that comes after its request has
 * completed cannot touch the slot's next request, nor the next
 * connection's. A completion that names no slot, or a request its slot
 * does not wait for, means the loop's state is broken, and the program
 * stops with lc_panic. The generation wraps after 2^46 requests of one
 * slot, and is only compared for equality. */
#define LIO_SLOT_BITS        16
#define LIO_SLOT_MASK        ((1ULL << LIO_SLOT_BITS) - 1)
#define LIO_GENERATION_MASK  ((1ULL << (LIO_KIND_SHIFT - LIO_SLOT_BITS)) - 1)
_Static_assert(LIO_MAX_SLOTS <= (1 << LIO_SLOT_BITS), "a slot's index must fit its bits of a tag");

/* The tags of the loop's own operations, of kind LIO_KIND_OWN */
#define LIO_TAG_ACCEPT    0xFFFFFFFFULL   /* the accept on the listener */
#define LIO_TAG_WAKE      0xFFFFFFFEULL   /* the read of the loop's eventfd */
#define LIO_TAG_BACKOFF   0xFFFFFFFDULL   /* the timeout before the accept's next try */
#define LIO_TAG_CANCEL    0xFFFFFFFCULL   /* a cancel of one of the loop's own operations */
#define LIO_TAG_DRAIN     0xFFFFFFFBULL   /* the timeout that bounds a drain's wait */
#define LIO_TAG_TICK      0xFFFFFFFAULL   /* the timeout that ends the wait at the nearest idle deadline */

/* The idle limit of <lightio/lightio.h>. A cancel of a request past its
 * limit completes at once; the request then completes too, with
 * -ECANCELED, unless it completed first, or the kernel is running it. So
 * once the cancel has completed, the request has LIO_IDLE_GRACE_MS more to
 * complete, after which its socket gets shutdown(2), which ends a receive
 * or a send there. A pass cancels at most LIO_IDLE_SWEEP requests, and the
 * next pass goes on: each cancel and its request give two completions, and
 * a pass reaps 64, so that a loop whose every connection is past its limit
 * at once does not overrun its completion queue. */
#define LIO_IDLE_GRACE_MS 100
#define LIO_IDLE_SWEEP    32

/* The most enters a pass makes, beyond its own, to run the kernel's work
 * for the ring's requests that an enter left, before it acts on a deadline
 * (lio_settle). Each runs some of it, and a pass that finds work still left
 * after them acts on no deadline: the next pass runs more. */
#define LIO_SETTLE_ENTERS 16

/* The longest a drain, a run's end's or the teardown's, waits for what it
 * cancelled to complete. A cancel completes at once, and so does what it
 * cancels, unless the kernel is in the middle of running it; this bounds a
 * request that ignores its cancel, and for the teardown a shutdown(2) of
 * its socket too. */
#define LIO_DRAIN_MS      1000

/* The backoff of an accept that failed for want of an fd or of memory:
 * 10 ms after the first such failure, twice as long after each next one,
 * up to 100 ms, and back to 10 ms once an accept succeeds. */
#define LIO_BACKOFF_FIRST_MS  10
#define LIO_BACKOFF_LAST_MS   100

/* Where the loop's accepting stands. The accept and the backoff's timeout
 * are never in flight together: the timeout is armed once the accept has
 * failed, and the accept again once the timeout has completed. */
typedef enum {
    LIO_ACCEPT_IDLE,         /* neither is in flight: the next pass arms the accept */
    LIO_ACCEPT_ARMED,        /* the accept is in flight */
    LIO_ACCEPT_BACKOFF_DUE,  /* it failed, with an error to wait out: the next pass arms the timeout */
    LIO_ACCEPT_BACKING_OFF,  /* the timeout is in flight */
    LIO_ACCEPT_STOPPED,      /* it failed with an error of the listener's: none is armed again */
} lio_accept_state;

/* Slot states */
#define SLOT_FREE     0
#define SLOT_READY    1
#define SLOT_RUNNING  2
#define SLOT_WAITING  3
#define SLOT_FINISHED 4
#define SLOT_CANCELLING 5   /* WAITING, with a drain's cancel of its request staged */
#define SLOT_PARKED   6     /* its request, cancelled by a run's end before it did anything, is made again at
                             * the next run */

/* Where a WAITING slot's request stands with the idle limit */
#define LIO_IDLE_NONE       0   /* not past it, or not bound by it */
#define LIO_IDLE_CANCELLING 1   /* past it: a cancel of the request is in flight */
#define LIO_IDLE_GRACE      2   /* the cancel completed: the request has LIO_IDLE_GRACE_MS to complete */
#define LIO_IDLE_SHUT_DOWN  3   /* it did not: its socket got shutdown(2) */

/* The list of the loop's a WAITING slot is on, by the idle limit */
#define LIO_LIST_NONE   0
#define LIO_LIST_FRESH  1   /* its wait began in this pass, and has no deadline yet */
#define LIO_LIST_TIMED  2   /* its wait has a deadline */

/* ========================================================================
 * Structures
 * ======================================================================== */

/* Exposed to user code */
struct lio_stream {
    lio_loop *loop;
    int32_t   slot;
    int32_t   fd;
};

/* Internal: one slot per connection */
typedef struct {
    int32_t              state;
    int32_t              fd;
    void                *stack_base;
    size_t               stack_size;     /* of the mapping, guard included */
    int32_t              pending_result;
    lc_coroutine_context context;
    lio_handler          handler;
    lio_stream           stream;

    /* The generation of the slot's request in flight, or of its last: see
     * LIO_SLOT_BITS. Never reset, so a new connection's first request is
     * not its slot's last one's. */
    uint64_t             generation;
    /* That request, as its handler made it: its opcode, a receive, a send
     * or a timeout, its buffer or timespec and its length, so that a run's
     * end that cancels it before it did anything can make it again at the
     * next run; and for a timeout, when it ends on the monotonic clock, in
     * ns, or 0 when the clock could not be read. */
    uint8_t              op;
    uint64_t             op_addr;
    uint32_t             op_len;
    int64_t              op_until;
    /* By the idle limit: its request's deadline on the monotonic clock,
     * in ns, while on LIO_LIST_TIMED; the list it is on, LIO_LIST_*, and
     * its neighbours there, slot indices or -1; and LIO_IDLE_*. */
    int64_t              deadline;
    int32_t              prev, next;
    uint8_t              list;
    uint8_t              idle;
} lio_slot;

/* A list of slots, linked through their prev and next: the first and the
 * last, or -1 when it is empty. */
typedef struct {
    int32_t head, tail;
} lio_slot_list;

/* The event loop */
struct lio_loop {
    /* The ring, src/ring.c's: set up as the loop is made, disabled, and
     * enabled by the thread of its first run, which is then its issuer,
     * the only thread whose enters it takes. A later run on another thread
     * sets up a ring of its own, which it can as every run returns with
     * nothing in flight (lio_drain). */
    lio_ring             ring;
    lc_coroutine_context main_context;   /* event loop's saved context */

    lio_slot             slots[LIO_MAX_SLOTS];
    /* The slot whose coroutine runs, from the switch into it to the switch
     * back, or -1 while the loop's own code runs: the check of every call
     * a handler makes with its stream rests on it (lio_handler_slot). */
    int32_t              current_slot;
    uint32_t             active_count;   /* number of active coroutines */
    uint32_t             parked;         /* slots SLOT_PARKED */

    /* Whether a run of the loop is going, of lio_loop_run or
     * lio_loop_run_threaded: set as it starts and cleared as it returns, so
     * that a second run of the loop, or a destroy, while it goes is refused
     * with lc_panic. Atomic, so that two threads that start a run of the
     * loop at once cannot both take it. */
    _Atomic(bool)        running;

    /* Stopping. lio_loop_stop sets stop_requested and writes wake_fd, an
     * eventfd, and touches nothing else of the loop: it may run on any
     * thread, or in a signal handler. A run returns at the first check that
     * sees the flag, and clears it as it returns, so a stop made before the
     * run is kept for it. While lio_loop_run waits, it keeps a read of the
     * eventfd in flight on the ring, tagged LIO_TAG_WAKE, so the write ends
     * the wait; wake_armed is true from its submit to its completion, and
     * the kernel writes the count it reads into wake_count. Only the thread
     * that runs the loop reads or writes those two. */
    _Atomic(bool)        stop_requested;
    int32_t              wake_fd;
    bool                 wake_armed;
    uint64_t             wake_count;

    /* TCP server */
    int32_t              server_fd;
    uint16_t             server_port;
    lio_handler          accept_handler;

    /* Accepting, which lio_accept_arm and lio_take_completions move on.
     * accept_state says what is in flight; accept_error is the errno that
     * stopped accepting, or 0; backoff_ms is the length of the next
     * backoff, and backoff_spec the time its timeout reads, as the kernel
     * takes the timeout. cancels counts the loop's cancels in flight. Only
     * the thread that runs the loop reads or writes these. */
    lio_accept_state     accept_state;
    int32_t              accept_error;
    int32_t              backoff_ms;
    lio_timespec         backoff_spec;
    uint32_t             cancels;

    /* Timeout support — one timespec per slot (for lio_sleep) */
    lio_timespec         timeout_specs[LIO_MAX_SLOTS];

    /* The idle limit, in ms, or LIO_NO_IDLE_LIMIT: atomic, as
     * lio_loop_set_idle_limit may set it from any thread. The slots whose
     * read or send waits for the peer, by it: fresh, those whose wait began
     * in this pass, to which the pass gives a deadline as it ends, by the
     * clock it reads then; timed, those with a deadline, the nearest first,
     * which each pass cancels once past it (lio_idle_pass). The tick is a
     * timeout, tagged LIO_TAG_TICK, that ends the loop's wait at the first
     * deadline, tick_at: tick_armed is true from its submit to its
     * completion, and tick_cancelling while a cancel of it is in flight, as
     * when a nearer deadline came. tick_spec is its time, as the kernel
     * takes it. seen is the clock's time as the last pass that read it
     * did, and seen_enters the ring's count of enters then; settled is a
     * time that a pass read before an enter of the ring's, the latest the
     * loop knows of, before which the kernel has completed what the peers
     * sent: no deadline after it is acted on (lio_idle_pass). Only the
     * thread that runs the loop reads or writes these but idle_ms. */
    _Atomic(int64_t)     idle_ms;
    lio_slot_list        fresh;
    lio_slot_list        timed;
    bool                 tick_armed;
    bool                 tick_cancelling;
    int64_t              tick_at;
    lio_timespec         tick_spec;
    int64_t              seen;
    uint64_t             seen_enters;
    int64_t              settled;

    /* The errno of the io_uring failure that stopped the loop, or 0 */
    int32_t              error;

    /* For the tests, through src/ring.h: the passes of the loop's runs,
     * the most io_uring_enter calls one of them made, and the opcodes the
     * loop has staged, a bit each, as LIO_RING_OP sets it */
    uint64_t             passes;
    uint64_t             most_enters_in_a_pass;
    uint64_t             ops_staged;

    /* The teardown, lio_loop_teardown. pid is the process that made the
     * loop, as getpid gives it: only there are the ring's requests the
     * loop's to cancel, as a child of fork shares the ring with its
     * parent. torn_down says that the teardown has run, and keep_memory
     * that it left the eventfd's read in flight, which the kernel may yet
     * complete into wake_count, so that the loop's memory must not be
     * freed. drain_spec is the time of the timeout that bounds a drain's
     * wait, as the kernel takes it. */
    int32_t              pid;
    bool                 torn_down;
    bool                 keep_memory;
    lio_timespec         drain_spec;
};

/* ========================================================================
 * Per-thread: the trampoline needs to know which loop is current.
 *
 * lightio keeps each thread's current loop under a TLS key of its own, read
 * with lc_tls_get and set with lc_tls_set, as it builds on lightc's public
 * headers alone: the field of lightc's per-thread control block that held
 * the loop through 0.2.1 is lightc's own, out of reach of a library built
 * on it. The key is made once, by the first lio_loop_create or
 * lio_loop_create_ex of the process, in whatever thread, with lc_call_once.
 * A failed creation is not tried again: no key is ever freed, so once every
 * key is taken no creation can succeed. Every create then fails, with
 * LC_ERR_AGAIN, before it allocates or opens anything, rather than run a
 * loop with a key that is not its own: the one it failed to get would be
 * 0, the program's first, as it was for the scheduler and lightio before
 * regress/THR-tls-key-fail. A loop exists only once the key does, so each
 * thread that runs one has it.
 *
 * Only the trampoline reads the key, once for each connection, as its
 * coroutine starts. lio_loop_run sets it as the run begins and gives it
 * back the value it had as the run returns, as lc_scheduler_run does its
 * scheduler, so that a handler that runs a loop of its own finds its
 * thread's current loop as it left it. Nothing reads or writes the key as
 * the loop resumes a coroutine.
 * ======================================================================== */

static lc_once    lio_key_once = LC_ONCE_INIT;
static lc_tls_key lio_key;
static bool       lio_key_made;   /* written once, under lio_key_once */

static void lio_key_create(void) {
    lio_key_made = lc_tls_key_create(&lio_key);
}

/* Whether the key is made: by this call, the first time. */
static bool lio_key_ready(void) {
    lc_call_once(&lio_key_once, lio_key_create);
    return lio_key_made;
}

static lio_loop *get_current_loop(void) {
    return (lio_loop *)lc_tls_get(lio_key);
}

static void set_current_loop(lio_loop *loop) {
    lc_tls_set(lio_key, loop);
}

/* ========================================================================
 * Internal helpers
 * ======================================================================== */

/* The opcodes the loop submits, and the calls that submit each: its ring
 * allows these, and no other, nor any SQE flag, which the loop sets none
 * of, nor, once enabled, any io_uring_register call but the enable, which
 * the kernel then refuses (lio_ring_setup, lio_ring_enable). Each request
 * goes through lio_stage, which stops the program at any other opcode, a
 * defect of the loop's.
 *
 *   IORING_OP_ACCEPT        the accept of each connection on the listener
 *                           of lio_tcp_serve (submit_accept)
 *   IORING_OP_RECV          lio_read
 *   IORING_OP_SEND          lio_write, with MSG_NOSIGNAL
 *   IORING_OP_TIMEOUT       lio_sleep; and the loop's own: the backoff of
 *                           a failed accept (lio_accept_arm), the tick of
 *                           the idle limit (lio_tick_arm) and the bound of
 *                           a drain (lio_drain)
 *   IORING_OP_READ          the read of the loop's eventfd, which
 *                           lio_loop_stop writes (lio_wake_arm)
 *   IORING_OP_ASYNC_CANCEL  the idle limit's cancel of a wait past its
 *                           limit, and of the tick (lio_idle_pass,
 *                           lio_tick_arm); and a drain's of all in flight,
 *                           as a run returns and in lio_loop_destroy
 *                           (lio_drain) */
const uint64_t lio_loop_ops = LIO_RING_OP(LIO_IORING_OP_ACCEPT) | LIO_RING_OP(LIO_IORING_OP_RECV) |
                              LIO_RING_OP(LIO_IORING_OP_SEND) | LIO_RING_OP(LIO_IORING_OP_TIMEOUT) |
                              LIO_RING_OP(LIO_IORING_OP_READ) | LIO_RING_OP(LIO_IORING_OP_ASYNC_CANCEL);

#define LIO_NOT_ALLOWED "lightio: the loop staged an opcode its ring does not allow"

/* Stage an SQE on the loop's ring, at offset 0, for the pass's enter.
 * With the submission queue full, an enter submits what is staged, to make
 * room, and the stage is tried again: the one case in which a pass enters
 * the kernel more than once. False when the second try fails too, as when
 * the kernel refuses what is queued: then nothing was staged. An opcode
 * that is not one of lio_loop_ops stops the program. */
static bool lio_stage(lio_loop *loop, uint8_t opcode, int32_t fd, uint64_t addr,
                      uint32_t len, uint32_t op_flags, uint64_t tag) {
    if (opcode >= 64 || !(lio_loop_ops & LIO_RING_OP(opcode))) lc_panic(LIO_NOT_ALLOWED);
    loop->ops_staged |= LIO_RING_OP(opcode);
    if (lio_ring_stage(&loop->ring, opcode, fd, addr, len, op_flags, tag)) return true;
    (void)lio_ring_submit(&loop->ring);
    return lio_ring_stage(&loop->ring, opcode, fd, addr, len, op_flags, tag);
}

/* Queue an accept on the loop's server socket. Its op flags are accept4's:
 * the accepted socket is close-on-exec, as every socket lightc makes. */
static bool submit_accept(lio_loop *loop) {
    return lio_stage(loop, LIO_IORING_OP_ACCEPT, loop->server_fd, 0, 0, LIO_SOCK_CLOEXEC, LIO_TAG_ACCEPT);
}

/* Cancel the loop's operation of `tag`, with IORING_OP_ASYNC_CANCEL, which
 * finds it by its tag. That operation then completes with -ECANCELED,
 * unless it has completed already, and the cancel completes too, tagged
 * LIO_TAG_CANCEL: with 0 when it found the operation, -ENOENT when the
 * operation had completed and -EALREADY when it was completing. cancels
 * counts the cancels in flight. False when it could not be staged. */
static bool lio_cancel(lio_loop *loop, uint64_t tag) {
    if (!lio_stage(loop, LIO_IORING_OP_ASYNC_CANCEL, -1, tag, 0, 0, LIO_TAG_CANCEL)) return false;
    loop->cancels++;
    return true;
}

/* ===== Tags of connections' requests, as LIO_SLOT_BITS says ===== */

static uint64_t lio_tag(uint64_t kind, int32_t slot, uint64_t generation) {
    return kind << LIO_KIND_SHIFT | (generation & LIO_GENERATION_MASK) << LIO_SLOT_BITS | (uint64_t)slot;
}

static uint64_t lio_tag_kind(uint64_t tag) {
    return tag >> LIO_KIND_SHIFT;
}

static uint64_t lio_tag_generation(uint64_t tag) {
    return tag >> LIO_SLOT_BITS & LIO_GENERATION_MASK;
}

/* The index of the slot a request's or a cancel's tag names, or a panic
 * with `no_slot`, as one beyond the loop's slots names none. */
static int32_t lio_tag_slot(uint64_t tag, const char *no_slot) {
    uint64_t index = tag & LIO_SLOT_MASK;
    if (index >= LIO_MAX_SLOTS) lc_panic(no_slot);
    return (int32_t)index;
}

/* The next request of `slot`, whose handler, or a run that makes a parked
 * request again, is about to make one: of the slot's next generation, with
 * no idle cancel of it yet. */
static void lio_next_request(lio_loop *loop, int32_t slot) {
    lio_slot *s = &loop->slots[slot];
    s->generation = (s->generation + 1) & LIO_GENERATION_MASK;
    s->idle = LIO_IDLE_NONE;
}

/* Stage the request `slot` waits for, as the slot says its handler made
 * it, with the tag of its generation: a receive, a send, with
 * MSG_NOSIGNAL, or a timeout, of len 1, off 0 and no flags, a relative one
 * that no count of completions ends, which completes with -ETIME. 0, or
 * LC_ERR_AGAIN when it could not be staged, even after a submit: then
 * nothing was staged, and no completion will come for it. */
static int32_t lio_stage_request(lio_loop *loop, int32_t slot) {
    lio_slot *s = &loop->slots[slot];
    uint64_t tag = lio_tag(LIO_KIND_REQUEST, slot, s->generation);
    bool timeout = s->op == LIO_IORING_OP_TIMEOUT;
    uint32_t op_flags = s->op == LIO_IORING_OP_SEND ? LIO_MSG_NOSIGNAL : 0;
    return lio_stage(loop, s->op, timeout ? -1 : s->fd, s->op_addr, s->op_len, op_flags, tag) ? 0 : LC_ERR_AGAIN;
}

/* Cancel the request `slot` waits for, by its tag, with a cancel whose own
 * tag names the same request, so that the cancel's completion says which
 * request it was for. cancels counts it. False when it could not be
 * staged. */
static bool lio_cancel_request(lio_loop *loop, int32_t slot) {
    uint64_t generation = loop->slots[slot].generation;
    if (!lio_stage(loop, LIO_IORING_OP_ASYNC_CANCEL, -1, lio_tag(LIO_KIND_REQUEST, slot, generation),
                   0, 0, lio_tag(LIO_KIND_CANCEL, slot, generation)))
        return false;
    loop->cancels++;
    return true;
}

/* ===== The lists of the idle limit: fresh and timed ===== */

static lio_slot_list *lio_list(lio_loop *loop, uint8_t which) {
    return which == LIO_LIST_FRESH ? &loop->fresh : &loop->timed;
}

/* Put `slot`, on no list, on list `which`, after the slot `after`, or
 * first for -1. */
static void lio_list_insert(lio_loop *loop, uint8_t which, int32_t after, int32_t slot) {
    lio_slot_list *list = lio_list(loop, which);
    lio_slot *s = &loop->slots[slot];
    int32_t next = after >= 0 ? loop->slots[after].next : list->head;
    s->prev = after;
    s->next = next;
    s->list = which;
    if (after >= 0) loop->slots[after].next = slot;
    else list->head = slot;
    if (next >= 0) loop->slots[next].prev = slot;
    else list->tail = slot;
}

/* Take `slot` off the list it is on, if any. */
static void lio_list_remove(lio_loop *loop, int32_t slot) {
    lio_slot *s = &loop->slots[slot];
    if (s->list == LIO_LIST_NONE) return;
    lio_slot_list *list = lio_list(loop, s->list);
    if (s->prev >= 0) loop->slots[s->prev].next = s->next;
    else list->head = s->next;
    if (s->next >= 0) loop->slots[s->next].prev = s->prev;
    else list->tail = s->prev;
    s->prev = -1;
    s->next = -1;
    s->list = LIO_LIST_NONE;
}

/* Put `slot` on the timed list with `deadline`, after every slot whose
 * deadline is no later: last, unless the limit was made shorter while
 * requests were waiting, so this looks at one slot as a rule. */
static void lio_timed_insert(lio_loop *loop, int32_t slot, int64_t deadline) {
    int32_t after = loop->timed.tail;
    while (after >= 0 && loop->slots[after].deadline > deadline) after = loop->slots[after].prev;
    loop->slots[slot].deadline = deadline;
    lio_list_insert(loop, LIO_LIST_TIMED, after, slot);
}

/* Whether the loop accepts connections: it has a listener, and no error of
 * the listener's has stopped its accepting. */
static bool lio_accepting(const lio_loop *loop) {
    return loop->server_fd >= 0 && loop->accept_state != LIO_ACCEPT_STOPPED;
}

/* What an accept that failed with `error` leaves the loop to do:
 *   - ECONNABORTED and EINTR end that one try, as the connection it was
 *     taking went away or a signal came: the accept is armed again at once.
 *     So does ECANCELED, of the loop's own cancel as its run ended: the
 *     next run arms it again.
 *   - EINVAL, EBADF and ENOTSOCK are the listener's own: it no longer
 *     listens, as after shutdown(2), or its fd is closed, or is no socket,
 *     as after a dup2 of another file onto it. Each would come back at once
 *     on every try, so the loop stops accepting.
 *   - EMFILE, ENFILE, ENOBUFS and ENOMEM last until something frees an fd
 *     or memory, which the loop cannot see: it waits a backoff out before
 *     the next try. So does any other errno, which may last too: a backoff
 *     keeps a connection waiting 100 ms at most, where an error that lasts,
 *     tried again at once, spins the loop at full CPU. At the fd limit, an
 *     accept fails so at once, as the kernel takes the fd before it looks
 *     for a connection, which waits in the listener's backlog meanwhile. */
static lio_accept_state lio_accept_failed(int32_t error) {
    switch (error) {
    case LC_ERR_CONNABORTED:
    case LC_ERR_INTR:
    case LC_ERR_CANCELED:
        return LIO_ACCEPT_IDLE;
    case LC_ERR_INVAL:
    case LC_ERR_BADF:
    case LC_ERR_NOTSOCK:
        return LIO_ACCEPT_STOPPED;
    default:
        return LIO_ACCEPT_BACKOFF_DUE;
    }
}

/* Whether an accept's `error` says that the listener's fd number is no
 * longer the listener's: EBADF, as the program closed it, or ENOTSOCK, as
 * it is another file now. The loop then drops the number, so that neither
 * lio_loop_destroy nor a new lio_tcp_serve closes it, nor a worker accepts
 * on it, when it may by then be a file of the program's. EINVAL leaves the
 * listener the loop's, shut down, so the loop keeps it, to close. */
static bool lio_listener_lost(int32_t error) {
    return error == LC_ERR_BADF || error == LC_ERR_NOTSOCK;
}

/* Arm what accepting needs next, before the loop waits: the accept, or the
 * backoff's timeout, as accept_state says. Each is staged here and goes to
 * the kernel with the pass's enter; one that cannot be staged leaves the
 * state as it was, and the next pass tries again, as lio_wake_arm does.
 * The loop arms them only in a pass that saw no stop, as it did the
 * accept's re-arm before. A stop that comes during the pass ends the wait
 * after it: the run's end then takes both back, and the next run's first
 * pass arms the accept again, at once. A connection that comes between
 * the runs waits in the listener's backlog.
 *
 * The accept is armed only while a slot is free. With every slot taken,
 * the loop has no accept in flight, so a connection that comes waits in
 * the listener's backlog, rather than be accepted and closed unserved; the
 * pass after a slot frees arms the accept again. As only an accept takes a
 * slot, and one at most is in flight, its connection always finds one. */
static void lio_accept_arm(lio_loop *loop) {
    if (loop->server_fd < 0) return;
    if (loop->accept_state == LIO_ACCEPT_IDLE) {
        if (loop->active_count >= LIO_MAX_SLOTS) return;
        if (submit_accept(loop)) loop->accept_state = LIO_ACCEPT_ARMED;
    } else if (loop->accept_state == LIO_ACCEPT_BACKOFF_DUE) {
        /* A relative timeout that no count of completions ends: len 1, off
         * 0 and no flags, as lio_sleep's. It completes with -ETIME. */
        int32_t ms = loop->backoff_ms;
        loop->backoff_spec.tv_sec  = ms / 1000;
        loop->backoff_spec.tv_nsec = (int64_t)(ms % 1000) * 1000000;
        if (lio_stage(loop, LIO_IORING_OP_TIMEOUT, -1, (uint64_t)(uintptr_t)&loop->backoff_spec,
                      1, 0, LIO_TAG_BACKOFF)) {
            loop->accept_state = LIO_ACCEPT_BACKING_OFF;
            loop->backoff_ms = ms >= LIO_BACKOFF_LAST_MS / 2 ? LIO_BACKOFF_LAST_MS : ms * 2;
        }
    }
}

static int32_t alloc_slot(lio_loop *loop, int32_t fd) {
    for (int32_t i = 0; i < LIO_MAX_SLOTS; i++) {
        if (loop->slots[i].state == SLOT_FREE) {
            loop->slots[i].state          = SLOT_READY;
            loop->slots[i].fd             = fd;
            loop->slots[i].pending_result = 0;
            loop->slots[i].idle           = LIO_IDLE_NONE;
            loop->slots[i].stream.loop    = loop;
            loop->slots[i].stream.slot    = i;
            loop->slots[i].stream.fd      = fd;
            loop->slots[i].handler        = loop->accept_handler;
            loop->active_count++;
            return i;
        }
    }
    return -1;
}

/*
 * Coroutine entry point. When lc_coroutine_switch "returns" into a freshly
 * initialized context, execution begins here. We call the user handler,
 * mark the slot finished, and switch back to the event loop.
 */
static void connection_trampoline(void) {
    lio_loop *loop = get_current_loop();
    int32_t slot   = loop->current_slot;
    lio_slot *s    = &loop->slots[slot];

    /* Run the user's handler */
    s->handler(&s->stream);

    /* Mark finished and return to event loop */
    s->state = SLOT_FINISHED;
    lc_coroutine_switch(&s->context, &loop->main_context);
    __builtin_unreachable();
}

static void init_coroutine_for_slot(lio_loop *loop, int32_t slot) {
    lio_slot *s = &loop->slots[slot];

    /* A stack with a guard page below it, as lc_coroutine_create's: an
     * overflow faults instead of running into the mapping below. */
    lc_result_ptr stack = lc_coroutine_stack_map(LIO_STACK_SIZE, &s->stack_size);
    s->stack_base = stack.value;
    if (lc_ptr_is_err(stack)) {
        /* Roll the slot fully back to FREE. Marking it SLOT_FINISHED would
         * strand it: the event loop only cleans up FINISHED slots on the path
         * out of a RUNNING coroutine, which this slot never entered — so the
         * client fd, the slot, and its active_count would all leak, and the
         * phantom count would keep the loop from ever going idle. */
        if (s->fd >= 0) {
            lc_kernel_close_file(s->fd);
            s->fd = -1;
        }
        s->state = SLOT_FREE;
        loop->active_count--;
        return;
    }

    /* Enter connection_trampoline on it, aligned as after a call. */
    lc_coroutine_context_init(&s->context, s->stack_base, s->stack_size, connection_trampoline);
}

/* ========================================================================
 * Public API: Event Loop
 * ======================================================================== */

lc_result_ptr lio_loop_create_on(const lio_ring_kernel *kernel) {
    /* The key of each thread's current loop first: with every key taken,
     * no loop is made, and nothing is allocated or opened. */
    if (!lio_key_ready()) return lc_err_ptr(LC_ERR_AGAIN);

    lc_result_ptr loop_alloc = lc_heap_allocate(sizeof(lio_loop));
    if (lc_ptr_is_err(loop_alloc)) return lc_err_ptr(loop_alloc.error);
    lio_loop *loop = loop_alloc.value;

    lc_bytes_fill(loop, 0, sizeof(*loop));

    /* The ring, disabled and restricted to the loop's opcodes: the thread
     * that runs the loop enables it */
    int32_t ring_error = lio_ring_setup(&loop->ring, kernel, LIO_SQ_ENTRIES, LIO_CQ_ENTRIES, lio_loop_ops);
    if (ring_error != 0) {
        lc_heap_free(loop);
        return lc_err_ptr(ring_error);
    }

    /* The eventfd lio_loop_stop wakes the loop with. It blocks: io_uring
     * completes a read of a non-blocking fd at once with -EAGAIN when there
     * is nothing to read, where it waits for a blocking fd to be readable.
     * After the ring, so the ring's fd is the lowest free one, as before. */
    lc_result wake = lc_event_fd_create(0, 0);
    if (lc_is_err(wake)) {
        lio_ring_close(&loop->ring);
        lc_heap_free(loop);
        return lc_err_ptr(wake.error);
    }
    loop->wake_fd = (int32_t)wake.value;
    loop->wake_armed = false;
    atomic_init(&loop->stop_requested, false);

    /* Initialize all slots as free, on no list */
    for (int32_t i = 0; i < LIO_MAX_SLOTS; i++) {
        loop->slots[i].state      = SLOT_FREE;
        loop->slots[i].fd         = -1;
        loop->slots[i].stack_base = NULL;
        loop->slots[i].prev       = -1;
        loop->slots[i].next       = -1;
        loop->slots[i].list       = LIO_LIST_NONE;
    }

    /* The idle limit's default, and nothing waits by it yet */
    atomic_init(&loop->idle_ms, LIO_IDLE_LIMIT_DEFAULT_MS);
    loop->fresh = (lio_slot_list){ -1, -1 };
    loop->timed = (lio_slot_list){ -1, -1 };
    loop->tick_armed = false;
    loop->tick_cancelling = false;

    loop->current_slot  = -1;
    loop->active_count  = 0;
    atomic_init(&loop->running, false);
    loop->server_fd     = -1;
    loop->accept_handler = NULL;

    /* Nothing in flight: a run's first pass arms the accept */
    loop->accept_state = LIO_ACCEPT_IDLE;
    loop->accept_error = 0;
    loop->backoff_ms   = LIO_BACKOFF_FIRST_MS;
    loop->cancels      = 0;

    /* The teardown has not run; its ring's requests are this process's */
    loop->pid         = lc_kernel_get_process_id();
    loop->torn_down   = false;
    loop->keep_memory = false;

    return lc_ok_ptr(loop);
}

lc_result_ptr lio_loop_create_ex(void) {
    return lio_loop_create_on(&lio_ring_linux);
}

lio_loop *lio_loop_create(void) {
    lc_result_ptr created = lio_loop_create_ex();
    return lc_ptr_is_ok(created) ? created.value : NULL;
}

lio_loop_counts lio_loop_counts_of(const lio_loop *loop) {
    return (lio_loop_counts){ .passes = loop->passes, .enters = loop->ring.enters,
                              .most_enters_in_a_pass = loop->most_enters_in_a_pass,
                              .ops_staged = loop->ops_staged };
}

const lio_ring *lio_loop_ring(const lio_loop *loop) {
    return &loop->ring;
}

static bool lio_loop_teardown(lio_loop *loop);

/* Whether a destroy of `loop` here is made from inside its run, or while
 * it goes: then the destroy would unmap the stack of the handler that
 * calls it, or free the loop under the run, and it is refused. In the
 * process that made the loop, that is whenever a run is going. In a child
 * of fork, whose copy of the loop says that a run was going in the parent
 * as the child was forked, it is when the child was forked from inside
 * that run, as from a handler: its thread's current loop is then the
 * loop, and the child runs on the copy of a stack the teardown unmaps. A
 * child forked by another thread has no run of the loop, and may destroy
 * its copy, as the header says. */
static bool lio_destroy_from_inside(lio_loop *loop) {
    if (!atomic_load(&loop->running)) return false;
    return lc_kernel_get_process_id() == loop->pid || get_current_loop() == loop;
}

/* The teardown first, which leaves nothing in flight on the ring, then the
 * listener, which no accept holds any more, so that its port is free once
 * this returns, then the eventfd. The loop's memory stays when the
 * teardown left a read of the eventfd in flight, which can complete into
 * it. */
void lio_loop_destroy(lio_loop *loop) {
    if (!loop) return;
    if (lio_destroy_from_inside(loop))
        lc_panic("lio_loop_destroy: the loop's run is going: a loop is destroyed once its run "
                 "has returned, not from a handler or another thread while it runs");
    bool may_free = lio_loop_teardown(loop);
    if (loop->server_fd >= 0) lc_kernel_close_file(loop->server_fd);
    lc_kernel_close_file(loop->wake_fd);
    if (may_free) lc_heap_free(loop);
}

/* lio_loop_stop runs in signal handlers, which may interrupt anything, so
 * the flag it sets must not be one that a lock stands in for. */
_Static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "lio_loop_stop's flag must be lock-free");

/* Async-signal-safe, so a handler may call it whatever the thread it
 * interrupts was doing, even running this loop:
 *   - the store is to a lock-free atomic, one instruction or an LL/SC loop,
 *     which takes no lock and cannot be torn by the handler;
 *   - lc_event_fd_write makes one write(2) of the eventfd and touches no
 *     state of lightc's: no lock, no allocation, no errno;
 *   - the write cannot block: an eventfd's write waits only when it would
 *     take the counter past UINT64_MAX - 1, and each stop adds 1 to a
 *     counter the loop's read empties.
 * The flag comes first, so a run that is woken by the write sees it. When
 * the write fails, as when the program closed the fd, the flag still holds,
 * and the loop sees it at its next completion or signal. */
void lio_loop_stop(lio_loop *loop) {
    atomic_store(&loop->stop_requested, true);
    (void)lc_event_fd_write(loop->wake_fd, 1);
}

static bool lio_stop_requested(lio_loop *loop) {
    return atomic_load(&loop->stop_requested);
}

int32_t lio_loop_error(const lio_loop *loop) {
    return loop->error;
}

/* Relaxed: the limit orders nothing else, and the loop's thread reads it
 * once a pass, and as each read or send begins. */
lc_result lio_loop_set_idle_limit(lio_loop *loop, int64_t milliseconds) {
    if (milliseconds != LIO_NO_IDLE_LIMIT && (milliseconds < 1 || milliseconds > LIO_IDLE_LIMIT_MAX_MS))
        return lc_err(LC_ERR_INVAL);
    atomic_store_explicit(&loop->idle_ms, milliseconds, memory_order_relaxed);
    return lc_ok(0);
}

int64_t lio_loop_idle_limit(const lio_loop *loop) {
    return atomic_load_explicit(&loop->idle_ms, memory_order_relaxed);
}

/* An io_uring error the loop waits out: EINTR, and EAGAIN and EBUSY, which
 * clear as completions are reaped. Any other, such as EBADF, recurs on every
 * enter, so the loop stops instead of spinning. */
static bool lio_can_retry(int32_t error) {
    return error == 0 || error == LC_ERR_INTR || error == LC_ERR_AGAIN || error == LC_ERR_BUSY;
}

/* Keep a read of the loop's eventfd in flight, so that the write of
 * lio_loop_stop ends the loop's wait. It is staged here and goes to the
 * kernel with the pass's enter. With the queue full, an enter makes room,
 * as for a connection's read. Should the second try fail too, the kernel
 * is refusing what is queued, and then the pass's enter returns that error
 * at once instead of sleeping, and the next pass arms it. */
static void lio_wake_arm(lio_loop *loop) {
    if (loop->wake_armed) return;
    loop->wake_armed = lio_stage(loop, LIO_IORING_OP_READ, loop->wake_fd, (uint64_t)(uintptr_t)&loop->wake_count,
                                 sizeof loop->wake_count, 0, LIO_TAG_WAKE);
}

/* ===== The idle limit, each pass ===== */

/* Arm the tick for the nearest deadline, the timed list's first, `now`
 * being the monotonic clock's time in ns: a relative timeout of what is
 * left, which so ends no sooner than the deadline. One is in flight at a
 * time. A tick in flight for a later deadline than the first, as when the
 * limit was made shorter, is cancelled, and the pass after its completion
 * arms one for the first. A tick that cannot be staged is tried again by
 * the next pass. With no deadline, none is armed; one in flight then ends
 * a wait for nothing, once. */
static void lio_tick_arm(lio_loop *loop, int64_t now) {
    if (loop->timed.head < 0) return;
    int64_t at = loop->slots[loop->timed.head].deadline;
    if (loop->tick_armed) {
        if (at < loop->tick_at && !loop->tick_cancelling)
            loop->tick_cancelling = lio_cancel(loop, LIO_TAG_TICK);
        return;
    }
    int64_t left = at > now ? at - now : 0;
    loop->tick_spec.tv_sec  = left / 1000000000;
    loop->tick_spec.tv_nsec = left % 1000000000;
    /* As lio_sleep's: len 1, off 0 and no flags; it completes with -ETIME */
    if (lio_stage(loop, LIO_IORING_OP_TIMEOUT, -1, (uint64_t)(uintptr_t)&loop->tick_spec, 1, 0,
                  LIO_TAG_TICK)) {
        loop->tick_armed = true;
        loop->tick_at = at;
    }
}

/* Whether loop->seen, a time read before the enters made since, is
 * settled: whether the kernel holds none of its work for the ring's
 * requests that those enters left. When it holds some, and a deadline is
 * at or before seen, which this pass would act on once seen is settled,
 * the pass runs that work, with enters that submit nothing and wait for
 * nothing, until none is left, LIO_SETTLE_ENTERS at most. Without such a
 * deadline it makes none, and the next pass's enter runs more of it: so a
 * pass enters once, unless a deadline is due. */
static bool lio_settle(lio_loop *loop) {
    if (!lio_ring_deferred(&loop->ring)) return true;
    if (loop->timed.head < 0 || loop->slots[loop->timed.head].deadline > loop->seen) return false;
    return lio_ring_run_deferred(&loop->ring, LIO_SETTLE_ENTERS);
}

/* The idle limit's part of a pass, after its handlers have run and before
 * it waits. With a read or send waiting under a limit, it reads the
 * monotonic clock, once: each wait that began in this pass gets its
 * deadline, that time and the limit the loop has now, so that none is cut
 * before the limit has passed since it began; one past its cancel's grace
 * gets the grace's; with no limit, one gets none. Then it takes the waits
 * past their deadline from the front of the timed list, which is in the
 * order of the deadlines, and so looks at those and one more, not at every
 * slot: each is cancelled, by its request's tag, or, past its grace, gets
 * shutdown(2) on its socket. Last it arms the tick, so that the wait ends
 * at the next deadline. Returns the errno of a clock that cannot be read,
 * as under a seccomp filter that refuses clock_gettime, on which the run
 * stops, as no limit could be kept, or 0.
 *
 * A deadline is acted on once it is before loop->settled, a time a pass
 * read before an enter of the ring's, and not as soon as it has passed.
 * The ring runs the kernel's work for its requests, as the reads of the
 * bytes a peer sent, only in an enter of its own (IORING_SETUP_DEFER_TASKRUN),
 * and an enter submits before it runs that work: a cancel staged as soon
 * as the deadline passed would go to the kernel ahead of the work for the
 * bytes that came while the loop's thread was busy in a handler, and cut a
 * wait that the peer had ended. So a time is settled only once an enter
 * has been made after it and the kernel holds none of that work any more,
 * as it says (lio_settle): an enter of Linux 6.1 to 6.12 runs all the work
 * that was there as it began, but a later kernel's may run a part, and
 * leave the rest for the next enter. Past settled, the work for what came
 * before it has run, so a wait that the peer ended by then has its
 * completion, and the cancel finds it done. The cost is a pass: the one
 * that sees the deadline pass, whose wait the tick, armed for a deadline
 * already past, ends at once, and the next, which acts. */
static int32_t lio_idle_pass(lio_loop *loop) {
    if (loop->fresh.head < 0 && loop->timed.head < 0) return 0;
    int64_t limit_ms = atomic_load_explicit(&loop->idle_ms, memory_order_relaxed);
    bool timing = loop->timed.head >= 0 || limit_ms != LIO_NO_IDLE_LIMIT;
    for (int32_t slot = loop->fresh.head; !timing && slot >= 0; slot = loop->slots[slot].next)
        timing = loop->slots[slot].idle == LIO_IDLE_GRACE;
    int64_t now = 0;
    if (timing) {
        lc_timespec clock;
        lc_sysret read = lc_kernel_get_clock(LC_CLOCK_MONOTONIC, &clock);
        if (read < 0) return (int32_t)-read;
        now = clock.seconds * 1000000000 + clock.nanoseconds;
        if (loop->ring.enters != loop->seen_enters && lio_settle(loop)) loop->settled = loop->seen;
        loop->seen = now;
        loop->seen_enters = loop->ring.enters;
    }

    while (loop->fresh.head >= 0) {
        int32_t slot = loop->fresh.head;
        lio_list_remove(loop, slot);
        if (loop->slots[slot].idle == LIO_IDLE_GRACE)
            lio_timed_insert(loop, slot, now + (int64_t)LIO_IDLE_GRACE_MS * 1000000);
        else if (limit_ms != LIO_NO_IDLE_LIMIT)
            lio_timed_insert(loop, slot, now + limit_ms * 1000000);
    }
    if (!timing) return 0;

    int32_t cancelled = 0;
    while (loop->timed.head >= 0 && cancelled < LIO_IDLE_SWEEP) {
        int32_t slot = loop->timed.head;
        lio_slot *s = &loop->slots[slot];
        if (s->deadline > loop->settled) break;
        if (s->idle == LIO_IDLE_GRACE) {
            if (s->fd >= 0) (void)lc_socket_shutdown(s->fd, LC_SHUT_BOTH);
            s->idle = LIO_IDLE_SHUT_DOWN;
        } else {
            if (!lio_cancel_request(loop, slot)) break;   /* the queue is full: the next pass */
            s->idle = LIO_IDLE_CANCELLING;
            cancelled++;
        }
        lio_list_remove(loop, slot);
    }

    lio_tick_arm(loop, now);
    return 0;
}

/* What lc_panic says of a completion that matches nothing of the loop's */
#define LIO_NO_OPERATION "lightio: a completion's tag names no operation of the loop's"
#define LIO_NO_SLOT      "lightio: a completion's tag names a slot beyond the loop's"
#define LIO_NOT_WAITED   "lightio: a request's completion is not for the request its slot waits for, by its " \
                         "generation: it is an earlier request's, or the slot waits for none"
#define LIO_NOT_CANCELLED "lightio: a cancel's completion is for the request its slot waits for, which the " \
                          "loop has not cancelled"
#define LIO_NO_FREE_SLOT "lightio: an accept completed with no slot free, though the loop arms one only " \
                         "while a slot is free"

/* Whether a slot's request is in flight */
static bool lio_slot_in_flight(const lio_slot *s) {
    return s->state == SLOT_WAITING || s->state == SLOT_CANCELLING;
}

/* A connection's request has completed with `got`: its slot, which must
 * wait for the request of that generation, is READY to resume with `got`,
 * and leaves the idle lists. A request that the idle limit cancelled
 * gives -ETIMEDOUT for -ECANCELED, and one whose socket it shut down for
 * what that gave, 0 or an error: data it got, or bytes it sent, are
 * given as they are. A request that a run's end cancelled before it did
 * anything, with -ECANCELED, is parked instead: the next run makes it
 * again, and the slot keeps its place on the idle lists, and its deadline
 * there. */
static void lio_request_done(lio_loop *loop, uint64_t tag, int32_t got) {
    int32_t slot = lio_tag_slot(tag, LIO_NO_SLOT);
    lio_slot *s = &loop->slots[slot];
    if (!lio_slot_in_flight(s) || s->generation != lio_tag_generation(tag)) lc_panic(LIO_NOT_WAITED);
    if (s->state == SLOT_CANCELLING && got == -LC_ERR_CANCELED && s->idle == LIO_IDLE_NONE) {
        s->state = SLOT_PARKED;
        loop->parked++;
        return;
    }
    lio_list_remove(loop, slot);
    if (got == -LC_ERR_CANCELED && s->idle != LIO_IDLE_NONE) got = -LC_ERR_TIMEDOUT;
    else if (got <= 0 && s->idle == LIO_IDLE_SHUT_DOWN) got = -LC_ERR_TIMEDOUT;
    s->pending_result = got;
    s->state = SLOT_READY;
}

/* A cancel of the idle limit's has completed, with `got`. One that comes
 * after its request has completed, as the slot then waits for a later
 * request or for none, touches nothing but the count, and so does a
 * drain's, whose slot is CANCELLING. One for the request
 * the slot waits for found it and cancelled it (0), so that its completion
 * follows; or found it completed (-ENOENT), with its completion not yet
 * taken; or found the kernel running it (-EALREADY). Either way the
 * request now has LIO_IDLE_GRACE_MS to complete, from the end of this pass:
 * the slot goes on the fresh list, for its grace's deadline. */
static void lio_cancel_done(lio_loop *loop, uint64_t tag, int32_t got) {
    (void)got;
    int32_t slot = lio_tag_slot(tag, LIO_NO_SLOT);
    lio_slot *s = &loop->slots[slot];
    if (loop->cancels > 0) loop->cancels--;
    if (s->state != SLOT_WAITING || s->generation != lio_tag_generation(tag)) return;
    if (s->idle != LIO_IDLE_CANCELLING) lc_panic(LIO_NOT_CANCELLED);
    s->idle = LIO_IDLE_GRACE;
    lio_list_insert(loop, LIO_LIST_FRESH, loop->fresh.tail, slot);
}

/* Take the completions a wait returned. An accept's starts a coroutine for
 * the connection, or, when it failed, moves accepting on as
 * lio_accept_failed says; the backoff timeout's ends the backoff; a
 * cancel's is counted; a connection's request's makes its coroutine READY
 * to resume, or parks it, and a cancel of one moves its idle state on; the
 * eventfd read's says it is no longer in flight, as the tick's does. A
 * completion that matches nothing of the loop's stops the program, with
 * lc_panic. It submits nothing: the loop arms the next accept, timeout or
 * read in the pass before its next wait, so a run's end's drain, which
 * takes completions too, arms none. Returns the errno a read of the
 * eventfd failed with, as when the program closed the fd, or the tick's
 * timeout, or 0: the loop stops on one, as nothing could wake it any more,
 * or end a wait at a deadline. EINTR is not one, nor ECANCELED, of the
 * drain's cancel. */
static int32_t lio_take_completions(lio_loop *loop, const lio_uring_cqe *results, uint32_t n) {
    int32_t wake_error = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint64_t tag = results[i].user_data;
        uint64_t kind = lio_tag_kind(tag);
        if (kind == LIO_KIND_REQUEST) {
            lio_request_done(loop, tag, results[i].res);
        } else if (kind == LIO_KIND_CANCEL) {
            lio_cancel_done(loop, tag, results[i].res);
        } else if (kind != LIO_KIND_OWN) {
            lc_panic(LIO_NO_OPERATION);
        } else if (tag == LIO_TAG_WAKE) {
            loop->wake_armed = false;
            int32_t got = results[i].res;
            if (got < 0 && got != -LC_ERR_INTR && got != -LC_ERR_CANCELED && wake_error == 0) wake_error = -got;
        } else if (tag == LIO_TAG_TICK) {
            /* -ETIME when it ran out, -ECANCELED when it was taken back.
             * Any other errno means the timeout could not run, and the
             * next would fail as it did, at once. */
            loop->tick_armed = false;
            loop->tick_cancelling = false;
            int32_t got = results[i].res;
            if (got < 0 && got != -LC_ERR_TIME && got != -LC_ERR_CANCELED && wake_error == 0)
                wake_error = -got;
        } else if (tag == LIO_TAG_ACCEPT) {
            int32_t got = results[i].res;
            if (got >= 0) {
                /* A connection: the next accept is armed at once, if a
                 * slot is still free */
                loop->accept_state = LIO_ACCEPT_IDLE;
                loop->backoff_ms = LIO_BACKOFF_FIRST_MS;
                int32_t slot = alloc_slot(loop, got);
                if (slot < 0) lc_panic(LIO_NO_FREE_SLOT);
                init_coroutine_for_slot(loop, slot);
            } else {
                loop->accept_state = lio_accept_failed(-got);
                if (loop->accept_state == LIO_ACCEPT_STOPPED) {
                    loop->accept_error = -got;
                    if (lio_listener_lost(-got)) loop->server_fd = -1;
                }
            }
        } else if (tag == LIO_TAG_BACKOFF) {
            /* -ETIME when the backoff ran out, -ECANCELED when a run's
             * end took it back: either way the next pass, of this run or
             * the next, arms the accept. Any other errno means the timeout
             * could not run, and the next would fail as it did, at once:
             * then the loop stops accepting, with that errno, rather than
             * try again and again at full CPU. */
            int32_t got = results[i].res;
            if (got >= 0 || got == -LC_ERR_TIME || got == -LC_ERR_CANCELED) {
                loop->accept_state = LIO_ACCEPT_IDLE;
            } else {
                loop->accept_state = LIO_ACCEPT_STOPPED;
                loop->accept_error = -got;
            }
        } else if (tag == LIO_TAG_CANCEL) {
            if (loop->cancels > 0) loop->cancels--;
        } else {
            lc_panic(LIO_NO_OPERATION);
        }
    }
    return wake_error;
}

/* ========================================================================
 * Draining the ring
 *
 * Nothing of a loop's outlives its run in the kernel. What a loop can have
 * in flight on its ring as a run ends: the accept, or the backoff's
 * timeout; the eventfd's read; the tick; the idle limit's cancels; and
 * each WAITING slot's request, a receive, a send or lio_sleep's timeout,
 * into or out of a buffer that is often on the slot's coroutine stack.
 * Unmapped with such a request in flight, the stack's pages could be
 * mapped again, by anything, and the kernel would then write what the
 * socket receives into that memory: a child of fork that holds the ring's
 * fd keeps the ring and its requests alive past the ring's close, and
 * closing a socket does not end a request on it, which holds the socket.
 *
 * And the ring takes the enters of one thread only, its issuer, the
 * thread that enabled it: a destroy from another thread, as when the
 * loop's thread has returned from its run, or a later run on another
 * thread, could neither cancel nor reap what was left in flight on it.
 *
 * So each run, as it returns, drains the ring, on its own thread: it
 * cancels every operation in flight, by its tag, with
 * IORING_OP_ASYNC_CANCEL, and reaps until each has completed, taking each
 * completion as the loop does. A cancelled request completes with
 * -ECANCELED, having done nothing: its slot is parked, and the next run
 * makes the request again, so that its handler, suspended in lio_read,
 * lio_write or lio_sleep, never sees the stop. A request that completed
 * first keeps what it did, and its handler resumes with it at the next
 * run, as does one that an accept took meanwhile. A cancel names a
 * connection's request by its tag, slot and generation, as the idle
 * limit's do; a slot whose idle cancel is in flight gets no second one.
 *
 * lio_loop_destroy and each worker of lio_loop_run_threaded, as its run
 * returns, end a loop with lio_loop_teardown, whose drain finds nothing in
 * flight after a run that drained, and makes no enter. After one that
 * could not, as io_uring failed, it drains as the run's end does, but
 * takes the completions as the end of the loop: a connection that an
 * accept took is closed, unserved; no coroutine is resumed, so a handler
 * suspended in lio_read, lio_write or lio_sleep never returns from it; and
 * a cancel that finds the request it was made for running in the kernel
 * (-EALREADY), as an io_uring worker thread runs one that blocks, gets
 * shutdown(2) on the slot's socket, which ends a receive or a send there.
 * Then each slot that is not FREE has its socket closed and its stack
 * unmapped, and the ring is closed.
 *
 * Each drain's wait is bounded: a timeout of LIO_DRAIN_MS, tagged
 * LIO_TAG_DRAIN and itself cancelled and reaped once nothing else is in
 * flight, ends a wait that nothing else would, and the monotonic clock
 * bounds a run of waits that io_uring answers at once with EAGAIN or
 * EBUSY. At the bound, or when io_uring fails with an error it cannot wait
 * out, as on a thread that is not the ring's issuer, which it refuses with
 * EEXIST, the drain gives up on what is still in flight. The teardown's
 * then gets shutdown(2) on each such slot's socket, which is not waited
 * for, and the slot's stack stays mapped, as does the loop's memory while
 * the eventfd's read is among them, so that a late completion writes into
 * memory that nothing else uses; its sockets are still closed and the ring
 * closed. A cancel that cannot be staged, the queue being full, is staged
 * again after the next wait has made room.
 * ======================================================================== */

/* Whether an operation of the loop's own or a slot's request is in
 * flight. Cancels, and a drain's bound, are counted apart. */
static bool lio_pending(const lio_loop *loop) {
    if (loop->wake_armed || loop->tick_armed) return true;
    if (loop->accept_state == LIO_ACCEPT_ARMED || loop->accept_state == LIO_ACCEPT_BACKING_OFF)
        return true;
    for (int32_t i = 0; i < LIO_MAX_SLOTS; i++)
        if (lio_slot_in_flight(&loop->slots[i])) return true;
    return false;
}

/* Whether anything of the loop's is in flight on its ring */
static bool lio_busy(const lio_loop *loop) {
    return loop->cancels > 0 || lio_pending(loop);
}

/* shutdown(2) on the socket of each slot whose request is still in
 * flight: the teardown's last resort, which ends a receive or send the
 * kernel is in, without waiting for it. */
static void lio_shut_down_in_flight(lio_loop *loop) {
    for (int32_t i = 0; i < LIO_MAX_SLOTS; i++) {
        lio_slot *s = &loop->slots[i];
        if (lio_slot_in_flight(s) && s->fd >= 0) (void)lc_socket_shutdown(s->fd, LC_SHUT_BOTH);
    }
}

/* A drain's own state: whether the timeout that bounds its wait is in
 * flight, and whether it ran out. */
typedef struct {
    bool deadline;
    bool ran_out;
} lio_drain_state;

/* Take a completion the teardown reaps. Each says only that its operation
 * is no longer in flight: nothing is served, resumed or armed again. A
 * connection an accept took is closed. A slot's cancel that found the
 * request it was made for running (-EALREADY) shuts its socket down, to
 * end it. A request's completion must be for the request its slot waits
 * for, and one that matches nothing of the loop's stops the program, with
 * lc_panic, as in the run. */
static void lio_teardown_take(lio_loop *loop, uint64_t tag, int32_t got) {
    uint64_t kind = lio_tag_kind(tag);
    if (kind == LIO_KIND_REQUEST) {
        int32_t slot = lio_tag_slot(tag, LIO_NO_SLOT);
        lio_slot *s = &loop->slots[slot];
        if (!lio_slot_in_flight(s) || s->generation != lio_tag_generation(tag)) lc_panic(LIO_NOT_WAITED);
        lio_list_remove(loop, slot);
        s->pending_result = got;
        s->state = SLOT_READY;
    } else if (kind == LIO_KIND_CANCEL) {
        lio_slot *s = &loop->slots[lio_tag_slot(tag, LIO_NO_SLOT)];
        if (loop->cancels > 0) loop->cancels--;
        if (got == -LC_ERR_ALREADY && lio_slot_in_flight(s) && s->generation == lio_tag_generation(tag) &&
            s->fd >= 0)
            (void)lc_socket_shutdown(s->fd, LC_SHUT_BOTH);
    } else if (kind != LIO_KIND_OWN) {
        lc_panic(LIO_NO_OPERATION);
    } else if (tag == LIO_TAG_WAKE) {
        loop->wake_armed = false;
    } else if (tag == LIO_TAG_ACCEPT) {
        if (got >= 0) lc_kernel_close_file(got);
        loop->accept_state = LIO_ACCEPT_IDLE;
    } else if (tag == LIO_TAG_BACKOFF) {
        loop->accept_state = LIO_ACCEPT_IDLE;
    } else if (tag == LIO_TAG_TICK) {
        loop->tick_armed = false;
        loop->tick_cancelling = false;
    } else if (tag == LIO_TAG_CANCEL) {
        if (loop->cancels > 0) loop->cancels--;
    } else {
        lc_panic(LIO_NO_OPERATION);
    }
}

/* Take the completions a drain reaps: the bound's own, and each other as
 * the run takes it, or, for the teardown, as lio_teardown_take does. */
static void lio_drain_take(lio_loop *loop, lio_drain_state *t, bool teardown,
                           const lio_uring_cqe *results, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) {
        if (results[i].user_data == LIO_TAG_DRAIN) {
            t->deadline = false;
            if (results[i].res == -LC_ERR_TIME) t->ran_out = true;
        } else if (teardown) {
            lio_teardown_take(loop, results[i].user_data, results[i].res);
        } else {
            (void)lio_take_completions(loop, &results[i], 1);
        }
    }
}

/* Cancel what is in flight and reap until nothing is, within the bound,
 * as the comment above says: a run's end's drain, or the teardown's. */
static void lio_drain(lio_loop *loop, bool teardown) {
    if (!lio_busy(loop)) return;
    const int64_t bound_ns = (int64_t)LIO_DRAIN_MS * 1000000;
    int64_t start = lc_time_now_monotonic();
    lio_drain_state t = { false, false };
    bool accept_cancelled = false, backoff_cancelled = false, wake_cancelled = false;
    bool tick_cancelled = loop->tick_cancelling, deadline_cancelled = false, gave_up = false;

    for (;;) {
        int64_t elapsed = lc_time_now_monotonic() - start;
        bool waiting = !gave_up && lio_pending(loop);
        if (waiting && (t.ran_out || elapsed >= bound_ns)) {
            if (teardown) lio_shut_down_in_flight(loop);
            gave_up = true;
            waiting = false;
        }
        if (!waiting && loop->cancels == 0) {
            /* Nothing of the loop's is left: the bound's timeout goes too */
            if (!t.deadline) break;
            if (!deadline_cancelled) deadline_cancelled = lio_cancel(loop, LIO_TAG_DRAIN);
        }
        if (elapsed >= 2 * bound_ns) break;   /* cancels never take this: a stop for a spin */

        /* The bound, before every wait for something else */
        if (!t.deadline && !deadline_cancelled) {
            loop->drain_spec.tv_sec  = LIO_DRAIN_MS / 1000;
            loop->drain_spec.tv_nsec = (int64_t)(LIO_DRAIN_MS % 1000) * 1000000;
            t.deadline = lio_stage(loop, LIO_IORING_OP_TIMEOUT, -1, (uint64_t)(uintptr_t)&loop->drain_spec,
                                   1, 0, LIO_TAG_DRAIN);
        }
        /* A cancel of each operation in flight that has none yet */
        if (waiting) {
            if (loop->accept_state == LIO_ACCEPT_ARMED && !accept_cancelled)
                accept_cancelled = lio_cancel(loop, LIO_TAG_ACCEPT);
            if (loop->accept_state == LIO_ACCEPT_BACKING_OFF && !backoff_cancelled)
                backoff_cancelled = lio_cancel(loop, LIO_TAG_BACKOFF);
            if (loop->wake_armed && !wake_cancelled)
                wake_cancelled = lio_cancel(loop, LIO_TAG_WAKE);
            if (loop->tick_armed && !tick_cancelled)
                tick_cancelled = lio_cancel(loop, LIO_TAG_TICK);
            for (int32_t i = 0; i < LIO_MAX_SLOTS; i++) {
                lio_slot *s = &loop->slots[i];
                if (s->state != SLOT_WAITING || s->idle == LIO_IDLE_CANCELLING) continue;
                if (!lio_cancel_request(loop, i)) break;   /* the queue is full: after the wait */
                s->state = SLOT_CANCELLING;
            }
        }
        lio_uring_cqe results[64];
        lc_sysret entered = lio_ring_submit_and_wait(&loop->ring);
        lio_drain_take(loop, &t, teardown, results, lio_ring_reap(&loop->ring, results, 64));
        if (entered < 0 && !lio_can_retry((int32_t)-entered)) {
            if (teardown && !gave_up) lio_shut_down_in_flight(loop);
            break;
        }
    }
}

/* Make again each request that a run's end parked, as its handler made it,
 * with a generation of its own: its slot waits for it again, on the idle
 * list it was on, with the deadline it had there. A timeout waits out what
 * was left of its time, by the monotonic clock, or all of it again when
 * the clock could not be read. A request that cannot be staged gives its
 * handler -EAGAIN, as the call that made it gives for one it cannot queue.
 * At the start of a pass, before the handlers that are READY run, so that
 * no slot is READY as the pass waits. */
static void lio_unpark(lio_loop *loop) {
    int64_t now = 0;
    bool clock_read = false;
    for (int32_t i = 0; i < LIO_MAX_SLOTS && loop->parked > 0; i++) {
        lio_slot *s = &loop->slots[i];
        if (s->state != SLOT_PARKED) continue;
        loop->parked--;
        if (s->op == LIO_IORING_OP_TIMEOUT && s->op_until != 0) {
            if (!clock_read) {
                now = lc_time_now_monotonic();
                clock_read = true;
            }
            if (now != 0) {
                int64_t left = s->op_until > now ? s->op_until - now : 0;
                loop->timeout_specs[i].tv_sec  = left / 1000000000;
                loop->timeout_specs[i].tv_nsec = left % 1000000000;
            }
        }
        lio_next_request(loop, i);
        if (lio_stage_request(loop, i) == 0) {
            s->state = SLOT_WAITING;
        } else {
            lio_list_remove(loop, i);
            s->pending_result = -LC_ERR_AGAIN;
            s->state = SLOT_READY;
        }
    }
}

/* Make the loop's ring this thread's for the run. A ring set up disabled
 * has for its issuer the thread that enables it, and takes no other
 * thread's enters, so the first run enables the ring the loop was made
 * with, and a later run on the same thread finds it its own. A later run
 * on another thread, of another id or one the ring refuses with EEXIST,
 * sets up a ring of its own, restricted as the first was, and enables it,
 * as the run before drained the last one; so does a run in a child of
 * fork, whose copy of the ring is its parent's. 0, or the errno that ends
 * the run before its first pass: the set-up's or the enable's, the latter
 * LC_ERR_OPNOTSUPP, with the ring closed, where the kernel does not refuse
 * a register call the restrictions do not allow once the ring is enabled;
 * or EEXIST when the last run could not drain its ring, which is then not
 * given up. */
static int32_t lio_ring_take(lio_loop *loop) {
    lio_ring *ring = &loop->ring;
    if (ring->fd >= 0 && ring->pid == lc_kernel_get_process_id()) {
        if (!ring->enabled) return lio_ring_enable(ring);
        /* A thread of the issuer's id: ours, unless it took the id of an
         * issuer that has exited, which the probe's EEXIST says, or the
         * ring failing as the first pass will find, as with EBADF. The
         * probe is made of that thread only, as a kernel may take an
         * enter that waits for nothing from another thread while no
         * completion of the ring's is due. */
        if (ring->issuer == lc_kernel_get_thread_id() && lio_ring_probe(ring) != -LC_ERR_EXIST) return 0;
    }
    if (ring->fd >= 0) {
        if (lio_busy(loop)) return LC_ERR_EXIST;
        lio_ring_close(ring);
    }
    int32_t error = lio_ring_setup(ring, ring->kernel, LIO_SQ_ENTRIES, LIO_CQ_ENTRIES, lio_loop_ops);
    if (error != 0) return error;
    return lio_ring_enable(ring);
}

/* Take the loop for a run, of lio_loop_run or lio_loop_run_threaded, or
 * panic with `misuse`, which names the call: a second run of a loop whose
 * run is going, from one of its handlers or from another thread, would
 * save its context over the first's, and that one would go on in a dead
 * frame. */
static void lio_run_begin(lio_loop *loop, const char *misuse) {
    if (atomic_exchange(&loop->running, true)) lc_panic(misuse);
}

void lio_loop_run(lio_loop *loop) {
    lio_run_begin(loop, "lio_loop_run: the loop's run is going already: a loop runs once at a "
                        "time, not again from one of its handlers or from another thread");
    loop->error = 0;
    /* The thread's current loop, for the trampoline of each connection the
     * run starts, and the one it had, given back as the run returns. */
    lio_loop *outer = get_current_loop();
    set_current_loop(loop);
    bool stopped = false;

    /* The ring, this thread's for the run: one that cannot be made so ends
     * the run, with its errno, before the first pass. No deadline is acted
     * on before the run's ring has been entered once (lio_idle_pass). */
    loop->error = lio_ring_take(loop);
    loop->seen_enters = loop->ring.enters;
    loop->settled = INT64_MIN;

    while (loop->error == 0) {
        uint64_t enters_before = loop->ring.enters;

        /* A stop: one made before the run, on entry, and then after each
         * wait, which a stop's write to the eventfd ends, as does the
         * signal whose handler stopped the loop on this thread. */
        if (lio_stop_requested(loop)) {
            stopped = true;
            break;
        }

        /* 1. Make again what the last run's end parked, then run all READY
         * coroutines */
        if (loop->parked > 0) lio_unpark(loop);
        for (int32_t i = 0; i < LIO_MAX_SLOTS; i++) {
            if (loop->slots[i].state == SLOT_READY) {
                loop->current_slot = i;
                loop->slots[i].state = SLOT_RUNNING;
                lc_coroutine_switch(&loop->main_context, &loop->slots[i].context);
                loop->current_slot = -1;   /* no handler runs until the next switch */

                /* Back from coroutine — it either yielded (WAITING) or finished */
                if (loop->slots[i].state == SLOT_FINISHED) {
                    /* Only a waiting slot is on an idle list */
                    if (loop->slots[i].list != LIO_LIST_NONE)
                        lc_panic("lightio: a slot whose handler returned is on a list of waits");
                    if (loop->slots[i].fd >= 0) {
                        lc_kernel_close_file(loop->slots[i].fd);
                        loop->slots[i].fd = -1;
                    }
                    if (loop->slots[i].stack_base) {
                        lc_coroutine_stack_unmap(loop->slots[i].stack_base, loop->slots[i].stack_size);
                        loop->slots[i].stack_base = NULL;
                    }
                    loop->slots[i].state = SLOT_FREE;
                    loop->active_count--;
                }
            }
        }

        /* A connection's handler, or a signal's, may have stopped the loop */
        if (lio_stop_requested(loop)) {
            stopped = true;
            break;
        }

        /* Nothing left to do: no connection, and no listener, or one whose
         * error stopped accepting */
        if (loop->active_count == 0 && !lio_accepting(loop)) break;

        /* 2. The idle limit: deadlines for the waits begun in this pass,
         * cancels of those past theirs, and the tick for the next */
        int32_t clock_error = lio_idle_pass(loop);
        if (clock_error != 0) {
            loop->error = clock_error;
            break;
        }

        /* 3. Keep the eventfd's read in flight, and arm the accept or its
         * backoff */
        lio_wake_arm(loop);
        lio_accept_arm(loop);

        /* 4. The pass's one entry into the kernel: submit what the pass
         * staged and wait for a completion, together, or not at all when
         * completions are waiting already. A signal ends the wait too. */
        lc_sysret entered = lio_ring_submit_and_wait(&loop->ring);
        uint64_t made = loop->ring.enters - enters_before;
        if (made > loop->most_enters_in_a_pass) loop->most_enters_in_a_pass = made;
        loop->passes++;

        /* 5. Process completions */
        lio_uring_cqe results[64];
        uint32_t n = lio_ring_reap(&loop->ring, results, 64);
        int32_t wake_error = lio_take_completions(loop, results, n);

        /* After the completions the enter gave, so none is lost */
        if (entered < 0 && !lio_can_retry((int32_t)-entered)) {
            loop->error = (int32_t)-entered;
            break;
        }
        if (wake_error != 0) {
            loop->error = wake_error;
            break;
        }
    }

    /* Nothing of the run's is left in flight, but what an io_uring failure
     * keeps there: the next run, on any thread, and the teardown, find the
     * ring drained. */
    lio_drain(loop, false);

    /* The errno that stopped accepting, unless io_uring's made the run
     * return: kept across runs, so a run of a loop whose listener failed
     * returns it too. */
    if (loop->error == 0) loop->error = loop->accept_error;

    /* Cleared as the run returns: a stop made until now is the one it
     * returns for, and one made after is kept for the next run. */
    if (stopped) atomic_store(&loop->stop_requested, false);

    set_current_loop(outer);
    atomic_store(&loop->running, false);
}

/* ========================================================================
 * Teardown
 * ======================================================================== */

/* Close slot's socket and free its stack. A request still in flight, as
 * after a teardown that gave up, keeps the stack mapped: the kernel may yet
 * write into it what the socket receives, or send from it. */
static void lio_slot_release(lio_loop *loop, lio_slot *s) {
    if (s->fd >= 0) lc_kernel_close_file(s->fd);
    if (s->stack_base && !lio_slot_in_flight(s))
        lc_coroutine_stack_unmap(s->stack_base, s->stack_size);
    s->fd = -1;
    s->stack_base = NULL;
    s->state = SLOT_FREE;
    loop->active_count--;
}

/* End the loop's ring and connections, as the comment on draining says,
 * once: a second call does nothing. In a child of fork, whose copy of the
 * loop shares its ring with the parent, the requests in flight are the
 * parent's, into the parent's memory: the child cancels and reaps none of
 * them, and only closes its copies of the sockets, unmaps its copies of
 * the stacks and closes its copy of the ring. A child that ran the loop
 * has a ring of its own, made by its run, and drains it as the parent
 * does its. The listener and the eventfd are the caller's to close.
 * Returns whether the loop's memory may be freed: false when the
 * eventfd's read may still complete into it. */
static bool lio_loop_teardown(lio_loop *loop) {
    if (loop->torn_down) return !loop->keep_memory;
    loop->torn_down = true;
    bool own = loop->ring.fd >= 0 && loop->ring.pid == lc_kernel_get_process_id();
    if (own) lio_drain(loop, true);
    for (int32_t i = 0; i < LIO_MAX_SLOTS; i++) {
        lio_slot *s = &loop->slots[i];
        if (s->state == SLOT_FREE) continue;
        if (!own) s->state = SLOT_READY;   /* nothing of the child's is in flight */
        lio_slot_release(loop, s);
    }
    loop->parked = 0;
    loop->fresh = (lio_slot_list){ -1, -1 };
    loop->timed = (lio_slot_list){ -1, -1 };
    loop->keep_memory = own && loop->wake_armed;
    lio_ring_close(&loop->ring);
    return !loop->keep_memory;
}

/* ========================================================================
 * Public API: TCP Server
 * ======================================================================== */

lc_result lio_tcp_serve(lio_loop *loop, uint16_t port, lio_handler handler) {
    /* One listener a loop. While it has one that accepts, its accept may be
     * in flight, as a run leaves it for the next, so a second is refused
     * rather than swapped in under it. One whose error stopped the
     * accepting has nothing in flight, and is replaced below. */
    if (loop->server_fd >= 0 && loop->accept_state != LIO_ACCEPT_STOPPED)
        return lc_err(LC_ERR_BUSY);

    /* Create server socket */
    lc_result r = lc_socket_open(LC_AF_INET, LC_SOCK_STREAM, 0);
    if (lc_is_err(r)) return r;
    int32_t fd = (int32_t)r.value;

    /* SO_REUSEADDR, so that the port binds again at once after the loop:
     * its own connections, closed first by it, wait in TIME_WAIT for a
     * minute, which blocks a bind to the port without it. */
    lc_result reuse = lc_socket_set_reuse_address(fd);
    if (lc_is_err(reuse)) {
        lc_socket_close(fd);
        return reuse;
    }

    /* Bind to port */
    lc_socket_address addr = lc_socket_address_any(port);
    lc_result bind_r = lc_socket_bind(fd, &addr);
    if (lc_is_err(bind_r)) {
        lc_socket_close(fd);
        return bind_r;
    }

    /* Listen */
    lc_result listen_r = lc_socket_listen(fd, 128);
    if (lc_is_err(listen_r)) {
        lc_socket_close(fd);
        return listen_r;
    }

    /* The last listener, whose error stopped the accepting, if the loop
     * still holds it: shut down, as EINVAL says (EBADF and ENOTSOCK made
     * the loop drop it), or failed by its backoff's timeout. */
    if (loop->server_fd >= 0) lc_kernel_close_file(loop->server_fd);

    loop->server_fd      = fd;
    loop->server_port    = port;
    loop->accept_handler = handler;

    /* The run's first pass arms the accept. A new listener is tried even
     * if an error of the last one stopped accepting. */
    if (loop->accept_state == LIO_ACCEPT_STOPPED) loop->accept_state = LIO_ACCEPT_IDLE;
    loop->accept_error = 0;

    return lc_ok(0);
}

/* ========================================================================
 * Public API: Async I/O (called from within a handler coroutine)
 * ======================================================================== */

/* Make the request of the handler of `slot`, as the slot now describes
 * it, and stage it. With the submission queue full, an enter makes room
 * and the stage is tried again; if it still fails the handler must NOT
 * suspend: no SQE was queued, so no completion would ever come, and the
 * coroutine would wait for ever, holding its slot, stack and fd. The call
 * gives the error instead: -EAGAIN. */
static int32_t lio_request(lio_loop *loop, int32_t slot, uint8_t op, uint64_t addr, uint32_t len) {
    lio_slot *s = &loop->slots[slot];
    lio_next_request(loop, slot);
    s->op = op;
    s->op_addr = addr;
    s->op_len = len;
    return lio_stage_request(loop, slot);
}

/* The slot of the handler that makes a call with stream, which must be the
 * stream the loop gave that handler, while it runs: the running slot's.
 * Anything else is the program's misuse, stopped with lc_panic and
 * `misuse`, which names the call, as
 * going on would corrupt memory: a call with another handler's stream
 * would save the caller's context over that handler's, and both would be
 * lost; one outside every handler, as from another thread or a signal
 * handler, would switch into the loop's saved context from a frame that is
 * not a coroutine's; and a stream kept after its handler has returned is
 * its slot's, which a later connection takes. So the thread's current loop
 * must be the stream's, which it is only on the thread that runs that
 * loop, and the slot whose coroutine runs, current_slot, must be the
 * stream's: -1 while the loop's own code runs, as a signal handler on its
 * thread would find it. The loop is read only once it is known to be this
 * thread's current one, so a stale stream from another loop reads nothing
 * of it. A stream kept after its handler returned and used by the handler
 * of its slot's next connection is that handler's own stream, and goes
 * unseen. */
static lio_slot *lio_handler_slot(const lio_stream *stream, const char *misuse) {
    lio_loop *loop = stream != NULL ? stream->loop : NULL;
    if (loop == NULL || loop != get_current_loop()) lc_panic(misuse);
    int32_t running = loop->current_slot;
    if (running < 0 || stream != &loop->slots[running].stream) lc_panic(misuse);
    return &loop->slots[running];
}

/* The message of lio_handler_slot's panic, for the call `name` */
#define LIO_NOT_ITS_STREAM(name)                                                    \
    name ": not the stream of the handler that runs: a stream is used by its own " \
         "handler, while it runs, and not after it has returned"

/* Suspend the handler of `slot` until the request it submitted completes,
 * and return what the request gave. A wait for the peer, a read's or a
 * send's, goes on the fresh list, and the pass gives it the deadline of the
 * loop's idle limit as it ends, or none; lio_sleep's has its own bound. */
static int32_t lio_wait(lio_loop *loop, int32_t slot, bool for_the_peer) {
    lio_slot *s = &loop->slots[slot];
    if (for_the_peer) lio_list_insert(loop, LIO_LIST_FRESH, loop->fresh.tail, slot);
    s->state = SLOT_WAITING;
    lc_coroutine_switch(&s->context, &loop->main_context);
    return s->pending_result;
}

int32_t lio_read(lio_stream *stream, void *buf, uint32_t count) {
    (void)lio_handler_slot(stream, LIO_NOT_ITS_STREAM("lio_read"));
    lio_loop *loop = stream->loop;

    /* A receive on the socket */
    int32_t error = lio_request(loop, stream->slot, LIO_IORING_OP_RECV, (uint64_t)(uintptr_t)buf, count);
    if (error != 0) return -error;   /* fail fast rather than suspend forever */

    /* Suspend this coroutine until it completes, or the idle limit passes */
    return lio_wait(loop, stream->slot, true);
}

/* Send until every byte has gone, or a send fails. Its return is an
 * int32_t, so a count above INT32_MAX is refused before anything is sent:
 * a write of all of it would return a negative number. A send that fails
 * after some bytes went, or that cannot be queued then, ends the write
 * with their count, as the header says: the count is what the API can
 * report, and the error comes back to the next write, if it lasts. */
int32_t lio_write(lio_stream *stream, const void *buf, uint32_t count) {
    (void)lio_handler_slot(stream, LIO_NOT_ITS_STREAM("lio_write"));
    lio_loop *loop = stream->loop;
    if (count > INT32_MAX) return -LC_ERR_INVAL;
    uint32_t written = 0;

    while (written < count) {
        /* A send, not a write: a write to a socket whose peer has reset
         * the connection raises SIGPIPE, which ends the process, as one
         * client could make it. The send has MSG_NOSIGNAL, and completes
         * with -EPIPE instead. */
        int32_t error = lio_request(loop, stream->slot, LIO_IORING_OP_SEND,
                                    (uint64_t)(uintptr_t)((const uint8_t *)buf + written), count - written);
        if (error != 0) {
            /* Nothing was queued; report the error rather than hang. If some
             * bytes were already written, return that partial count instead. */
            return written > 0 ? (int32_t)written : -error;
        }

        /* Each send waits for the peer, within the idle limit of its own */
        int32_t result = lio_wait(loop, stream->slot, true);

        /* An error, a timeout among them, or a send that took nothing, ends
         * the write: with the count already sent, when there is one, else
         * with what it gave */
        if (result <= 0) return written > 0 ? (int32_t)written : result;
        written += (uint32_t)result;
    }
    return (int32_t)written;
}

void lio_close(lio_stream *stream) {
    lio_slot *s = lio_handler_slot(stream, LIO_NOT_ITS_STREAM("lio_close"));
    if (stream->fd >= 0) {
        lc_kernel_close_file(stream->fd);
        stream->fd = -1;
        /* Also update the slot's fd so the event loop doesn't double-close */
        s->fd = -1;
    }
}

int32_t lio_stream_fd(const lio_stream *stream) {
    (void)lio_handler_slot(stream, LIO_NOT_ITS_STREAM("lio_stream_fd"));
    return stream->fd;
}

/* ========================================================================
 * Public API: Timer
 * ======================================================================== */

/* A negative time is refused before anything is queued: the kernel would
 * refuse its timespec, and the sleep would return at once. A timeout that
 * cannot be queued, the submission queue being full after an enter, gives
 * that error instead of a sleep of no time, which a caller's loop around
 * the sleep would make a spin. */
int32_t lio_sleep(lio_stream *stream, int64_t milliseconds) {
    (void)lio_handler_slot(stream, LIO_NOT_ITS_STREAM("lio_sleep"));
    lio_loop *loop = stream->loop;
    int32_t slot   = stream->slot;
    if (milliseconds < 0) return -LC_ERR_INVAL;

    /* Its time, relative, as the kernel takes it, and when it ends on the
     * monotonic clock, so that a run's end that parks it leaves it what is
     * left of it at the next run: 0 when the clock cannot be read, and the
     * farthest time for a sleep that ends past it. */
    loop->timeout_specs[slot].tv_sec  = milliseconds / 1000;
    loop->timeout_specs[slot].tv_nsec = (milliseconds % 1000) * 1000000;
    int64_t now = lc_time_now_monotonic();
    int64_t until = 0;
    if (now > 0) until = milliseconds <= (INT64_MAX - now) / 1000000 ? now + milliseconds * 1000000 : INT64_MAX;
    loop->slots[slot].op_until = until;

    /* A timeout of len 1, off 0 and no flags, which completes with -ETIME
     * once its time has passed. If it can't be queued, no completion will
     * wake the handler: say so, rather than block for ever or return as if
     * it had slept. */
    int32_t error = lio_request(loop, slot, LIO_IORING_OP_TIMEOUT, (uint64_t)(uintptr_t)&loop->timeout_specs[slot], 1);
    if (error != 0) return -error;

    /* Its own time bounds it: the idle limit does not cut it */
    int32_t got = lio_wait(loop, slot, false);

    /* Resumed after timeout: -ETIME is the time run out, and any other
     * error the kernel's refusal of the timeout */
    return got < 0 && got != -LC_ERR_TIME ? got : 0;
}

/* ========================================================================
 * Public API: Multi-threaded event loop
 *
 * Each worker thread runs a lio_loop of its own, with its own io_uring ring.
 * lio_loop_run_threaded creates those loops in the calling thread, before it
 * starts the workers, so a worker that cannot get one is known before any
 * thread runs, and the caller holds every worker's loop from before its
 * start to after its join. All workers share the same server fd and call
 * IORING_OP_ACCEPT on it. The kernel distributes incoming connections
 * across workers.
 *
 * A worker runs its loop with lio_loop_run, and stops as any loop does:
 * the caller waits for its own loop's stop in read(2) of that loop's
 * eventfd, then calls lio_loop_stop on each worker's loop, whose write to
 * that loop's eventfd ends the worker's wait.
 * ======================================================================== */

#define LIO_MAX_WORKERS 16

/* Free a worker's loop once its thread has been joined, or did not start.
 * The worker's thread tore the loop down as its run returned; this tears
 * down one whose thread did not start, with nothing in flight. The
 * eventfd is closed only now, after the join, as the caller's
 * lio_loop_stop may write it until then. The server fd is the caller's,
 * which stays open. */
static void lio_worker_loop_free(lio_loop *loop) {
    loop->server_fd = -1;
    bool may_free = lio_loop_teardown(loop);
    lc_kernel_close_file(loop->wake_fd);
    if (may_free) lc_heap_free(loop);
}

/* A worker: its loop, which the caller made, accepts on the shared server
 * fd until the caller stops it, or until its ring fails, or until an error
 * of the listener's has stopped its accepting and its connections have
 * finished, with the errno kept in the loop. Its run arms the accept, and
 * backs it off, as any run does. Then it tears its loop down, on this
 * thread, which submitted what is in flight: the kernel completes a
 * cancelled request of a thread that has exited in a worker of its own,
 * later. The loop is the caller's, which frees it after the join. */
static int32_t lio_worker_thread(void *arg) {
    lio_loop *loop = (lio_loop *)arg;
    lio_loop_run(loop);
    (void)lio_loop_teardown(loop);
    return 0;
}

static lc_result lio_run_threaded(lio_loop *loop, uint32_t thread_count);

/* The run of the caller's loop, which it waits in, is taken as
 * lio_loop_run takes it, so that neither runs the loop while the other
 * does, and a destroy is refused meanwhile. */
lc_result lio_loop_run_threaded(lio_loop *loop, uint32_t thread_count) {
    lio_run_begin(loop, "lio_loop_run_threaded: the loop's run is going already: a loop runs "
                        "once at a time, not again from one of its handlers or from another "
                        "thread");
    lc_result result = lio_run_threaded(loop, thread_count);
    atomic_store(&loop->running, false);
    return result;
}

static lc_result lio_run_threaded(lio_loop *loop, uint32_t thread_count) {
    /* Without a listener a worker would accept on fd -1 and re-arm the
     * failed accept for ever, at full CPU; lio_loop_run returns at once.
     * A loop that dropped its listener's number gives the errno that made
     * it, as lio_loop_run does. */
    if (loop->server_fd < 0) {
        int32_t error = loop->accept_error != 0 ? loop->accept_error : LC_ERR_BADF;
        loop->error = error;
        return lc_err(error);
    }

    if (thread_count == 0) thread_count = 4;  /* default */
    if (thread_count > LIO_MAX_WORKERS) thread_count = LIO_MAX_WORKERS;

    /* Each worker's loop, and its thread */
    lio_loop *workers[LIO_MAX_WORKERS];
    lc_thread threads[LIO_MAX_WORKERS];

    /* Create each worker's loop here, then start its thread (all share the
     * same server fd). A worker whose loop or thread cannot be made is left
     * out, and the first errno kept. The workers that start are packed at
     * the front: each goes into the next unused handle, so workers and
     * threads[0 .. created_count) are exactly the live ones, the ones joined
     * below. A create that fails reuses its handle for the next try. */
    uint32_t created_count = 0;
    int32_t first_error = 0;
    for (uint32_t i = 0; i < thread_count; i++) {
        lc_result_ptr created = lio_loop_create_on(loop->ring.kernel);
        if (lc_ptr_is_err(created)) {
            if (first_error == 0) first_error = created.error;
            continue;
        }
        lio_loop *worker = created.value;
        /* Share the server fd — don't create a new socket */
        worker->server_fd      = loop->server_fd;
        worker->server_port    = loop->server_port;
        worker->accept_handler = loop->accept_handler;
        /* And the idle limit, as the loop has it now */
        atomic_store_explicit(&worker->idle_ms, lio_loop_idle_limit(loop), memory_order_relaxed);

        workers[created_count] = worker;
        lc_result started = lc_thread_create(&threads[created_count], lio_worker_thread, worker);
        if (lc_is_err(started)) {
            if (first_error == 0) first_error = started.error;
            lio_worker_loop_free(worker);
            continue;
        }
        created_count++;
    }

    /* No worker started: say why at once, instead of waiting for a stop
     * with nothing serving. */
    if (created_count == 0) {
        loop->error = first_error;
        return lc_err(first_error);
    }

    /* Wait for the stop, kept if it came before the call: lio_loop_stop
     * sets the flag, then writes the eventfd, which ends the read. So does
     * a signal, after which the flag is looked at again. No io_uring read
     * of the eventfd takes the write instead: lio_loop_run leaves none in
     * flight, but after an io_uring failure, and the drain here ends one
     * that a run on this thread left. One left on the ring of a run on
     * another thread is done only in an enter of that thread's, as the
     * ring is set up, and so takes no write. A read that fails otherwise,
     * as when the program closed the fd, ends the wait, with its errno for
     * lio_loop_error. */
    lio_drain(loop, false);
    int32_t wait_error = 0;
    while (!lio_stop_requested(loop)) {
        lc_result woken = lc_event_fd_read(loop->wake_fd, NULL);
        if (lc_is_err(woken) && woken.error != LC_ERR_INTR) {
            wait_error = woken.error;
            break;
        }
    }

    /* Stop every worker first, so that they wind down together: each write
     * ends that worker's wait, and a worker that has not yet begun its run
     * returns on entry. */
    for (uint32_t i = 0; i < created_count; i++) {
        lio_loop_stop(workers[i]);
    }

    /* Join only the threads that were actually created. The join orders each
     * worker's write of its error before the read here. Each worker has
     * torn its loop down by then, its connections closed and nothing in
     * flight on its ring, so no accept holds the listener any more. A
     * worker that found the listener's number closed or another file's
     * dropped it, and so does the loop. */
    int32_t error = wait_error;
    for (uint32_t i = 0; i < created_count; i++) {
        lc_thread_join(&threads[i]);
        if (error == 0) error = workers[i]->error;
        if (workers[i]->server_fd < 0 && lio_listener_lost(workers[i]->accept_error)) {
            loop->server_fd    = -1;
            loop->accept_state = LIO_ACCEPT_STOPPED;
            loop->accept_error = workers[i]->accept_error;
        }
        lio_worker_loop_free(workers[i]);
    }
    loop->error = error;

    /* Cleared as the call returns, as lio_loop_run clears it. */
    if (wait_error == 0) atomic_store(&loop->stop_requested, false);
    return lc_ok(created_count);
}
