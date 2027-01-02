/*
 * task.c — lio_run, its tasks and their scopes, and their waits and
 * deadlines (design.md, sections 3 and 6; src/task.h says how the run
 * keeps them).
 *
 * The life of a task (design.md, section 3):
 *
 *   FREE --spawn--> READY --a pass switches in--> RUNNING
 *   RUNNING --lio_yield--> READY, on the ready list for the next pass
 *   RUNNING --a wait--> WAITING: lio_scope_close with tasks left, until
 *       its scope's last task ends; lio_sleep_until, until its deadline or
 *       a cancel; an operation (lio_task_wait_op), until the operation's
 *       last completion, its cancel's included, has been reaped
 *   WAITING --what it waits for--> READY
 *   RUNNING --its function returns--> ENDED --stack unmapped--> FREE
 *
 * A pass (design.md, section 3):
 *   1. it takes the ready list as it begins, and switches into each of
 *      those tasks once, in the order they became ready;
 *   2. with a deadline in the heap, it reads the clock, once, and fires
 *      the deadlines that have passed, nearest first: a sleep's makes its
 *      task ready, a scope close's cancels the scope, and an operation's
 *      marks the operation to be cancelled;
 *   3. it stages the cancels marked, IORING_OP_ASYNC_CANCEL, each through
 *      the table of operations;
 *   4. it enters the kernel once, through lio_ring_wait, which submits
 *      what the tasks staged and waits: for a completion, or until the
 *      nearest deadline, as the timeout of the wait itself
 *      (IORING_ENTER_EXT_ARG), so that a deadline costs no operation of its
 *      own; for nothing when a task is ready; and not at all when a task is
 *      ready and nothing is in flight or staged;
 *   5. it takes the completions, the completion queue's entries at most,
 *      each through the table of operations, which stops the program at
 *      one that matches nothing, and makes ready each task whose
 *      operation's last completion it was.
 * A pass costs the tasks it runs, the deadlines it fires and the
 * completions it takes, and not the tasks that wait: nothing here looks
 * at a task it does not run, end, spawn, wake, fire or cancel.
 *
 * The deadlines. Every wait of a task has one, absolute, on the monotonic
 * clock; LIO_NO_DEADLINE puts none in the heap. A task waits on one thing
 * at a time, so the heap holds a task at most once, and its capacity is
 * the run's max_tasks: one heap for every kind of wait, the nearest first,
 * equal deadlines in the order they came. A deadline never fires before
 * its time: each fires only once the clock, as the pass read it, is at or
 * past it, and an operation's only once it is at or before `settled`, a
 * time read before an enter after which the kernel held none of its work
 * for the ring's requests (DEFER_TASKRUN, as 0.1.1's idle limit learned it:
 * src/lightio.c, lio_idle_pass): so a completion that came before the
 * deadline is in, and the cancel finds it done. They fire in their order,
 * and a pass that finds one fired before one nearer stops the program
 * (design.md, invariant 5.2): the heap gives the nearest first, and stops
 * at an operation's deadline that is not settled yet, so that no later
 * deadline passes it.
 *
 * One result. A deadline, or a cancel of the task's scope, cancels the
 * operation the task waits on, through the table: the cancel's completion
 * is one more due on the operation's record (design.md, section 2), so the
 * task resumes once both have come, and gets one result (invariant 5.3):
 * the kernel's, a count or its own error, when the operation completed on
 * its own; LC_ERR_TIMEDOUT or LC_ERR_CANCELED, with nothing moved, when the
 * cancel cut it (-ECANCELED).
 *
 * The clock. lio_run reads it before it makes anything but its ring, and
 * fails with the errno of a clock that cannot be read, as under a seccomp
 * filter that refuses clock_gettime: no deadline could be kept. A read
 * that fails later stops the program, for the same reason.
 *
 * Why the loop never waits for nothing: at the end of a pass with no task
 * ready, each task waits in lio_scope_close for a task that waits in turn,
 * or in a sleep or an operation; the chain of scopes ends at a task that
 * sleeps or waits on an operation, as each task is in one scope, opened by
 * one task. With no deadline in the heap and nothing in flight, nothing
 * could ever make a task ready: the program is stopped, as its state could
 * be trusted no more (a sleep with LIO_NO_DEADLINE that nothing cancels).
 *
 * A.6: cancellation, the grace, and the end of a run (design.md, sections
 * 3 and 6, invariants 2.4 and 5.4).
 *
 * A cancel of a task, by its scope's cancel, the scope's close at its
 * deadline, or the end of the run, ends the wait it is in: a sleep at
 * once; an operation's once the cancel the pass stages and the operation
 * have completed, both reaped (2.1), giving LC_ERR_CANCELED, or what the
 * kernel gave when the operation completed on its own first, its count
 * when it moved bytes (5.3); a scope close not at all, as it waits for
 * its tasks, which the cancel reached too. The task resumes, releases
 * what it holds and ends. Each later wait of the task fails at once with
 * LC_ERR_CANCELED, with nothing staged, but within its grace: lio_grace,
 * asked once, lets its waits run again for grace_ns, each until the
 * earlier of its own deadline and the grace's end, which ends it with
 * LC_ERR_CANCELED, as a deadline's firing does, to send a last message.
 *
 * The EINTR rule (task.h, LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT). A cancel
 * that finds its operation running in a kernel worker (-EALREADY) gets the
 * worker interrupted, and the operation ends with -EINTR: an -EINTR on an
 * operation whose cancel the loop staged counts as the cancel's cut, so
 * the wait gives its reason, LC_ERR_CANCELED, LC_ERR_TIMEDOUT or
 * LC_ERR_BADF; one without a cancel of the loop's stays LC_ERR_INTR.
 *
 * The end of a run is that cancel, of every task: lio_run_end cancels the
 * root scope, which reaches every task alive, as each is in a scope that a
 * task alive opened. The passes go on, each wait in the kernel bounded by
 * stop_ns after the end began too, and the tasks clean up and end. A task
 * still alive at that bound is given up: never resumed again, its stack
 * left mapped, its record ABANDONED and the fd of a handle with an
 * operation in flight left open, as the kernel may still write into the
 * memory or use the fd (2.4), but shut down, if a socket, as the 0.1.x
 * loop's teardown does, so that the kernel's receive there ends; lio_run
 * says how many tasks it gave up in .value.
 * The run starts its end from lio_run_end_now (task.h), from a stop of
 * its stopper (A.9, below), and as its ring fails.
 *
 * A ring that fails. An io_uring_enter that fails with an error no wait
 * can pass, as EBADF, would fail again at every enter: the run takes the
 * completions that enter left, keeps the errno, and begins its end. It
 * makes no enter after it, so no cancel reaches the kernel and no
 * completion comes: a task whose operation is in flight can never be
 * resumed. The others, sleepers woken by their cancel or, in a grace, at
 * once, closers whose tasks end, run on, without a grace (each wait fails
 * at once), and once no task
 * is ready, which nothing could change any more, or at the bound, those
 * left are given up at once. lio_run returns the errno, and how many.
 *
 * A.9: stopping (design.md, section 6, lio_stop; the stopper's protocol is
 * at "A.9: stopping", below). A run with a stopper makes an eventfd, puts
 * its number in the stopper, and keeps a read of it in flight on its ring,
 * a record of the loop's own (LIO_OP_LOOP, the one record of the table
 * beside the tasks'), armed again in each pass after it completes. A
 * stop marks the stopper and, the first of the run's, writes the
 * eventfd, which completes the read: so a pass that waits in the kernel
 * wakes, from a stop on any thread or in any signal handler. Each pass
 * looks at the mark as it begins, and the first that finds it begins the
 * run's end (lio_run_end), as lio_run_end_now does; a mark made before the
 * run took the stopper is found as the run puts its eventfd in it, and
 * ends the run before main has run. As the run returns, the read, if in
 * flight, is cancelled and reaped, within stop_ns (or left ABANDONED, the
 * run's memory and the eventfd kept for ever, rule 2, where it cannot be;
 * an enter that fails for good under that cancel gives lio_run its errno);
 * then the eventfd is taken out of the stopper, the run waits for a stop in
 * the middle of its write, and only then closes the eventfd, and lets the
 * stopper go, its mark cleared.
 */

#include <lightio/lightio.h>
#include <lightc/assert.h>
#include <lightc/coroutine.h>
#include <lightc/heap.h>
#include <lightc/memory.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/time.h>
#include <stdatomic.h>
#include "lightio_kernel.h"
#include "ring.h"
#include "ops.h"
#include "task.h"
#include "handle.h"

/* ========================================================================
 * Constants
 * ======================================================================== */

/* The first word of a run's loop, which tells it from a 0.1.x lio_loop
 * under the thread's key: "lio-run!", which is no user address. */
#define LIO_RUN_KIND 0x6c696f2d72756e21ULL

/* A.10: a run's table of operations and its ring, sized from its
 * max_tasks (design.md, section 1 and invariant 6.4; lio_run_sizes):
 *   - the records: one for each task, as a task waits on one operation at
 *     a time, and LIO_RUN_OWN for the loop's own, the wake's read (A.9):
 *     so a task's operation always finds a record free;
 *   - the completion queue: the power of two at or above twice the
 *     records, room for a completion of each record's operation and one of
 *     its cancel's, as a record has one cancel in flight at most, so that
 *     it cannot overflow, nor the ring, which stages nothing past its
 *     entries, refuse an SQE for want of room in it;
 *   - the submission queue: the power of two at or above the records, and
 *     LIO_RUN_SQ_MAX at most, as the 0.1.x loop's: an SQE waits there only
 *     from its stage to the pass's enter, and a pass that stages more
 *     makes room with an enter (lio_run_stage).
 * Linux makes a completion queue of LIO_RUN_CQ_MAX entries at most
 * (IORING_MAX_CQ_ENTRIES), and refuses a larger one: that is what bounds
 * max_tasks, LIO_MAX_TASKS_LIMIT. Every size here is then far from
 * wrapping its 32 bits. */
#define LIO_RUN_OWN         1u
#define LIO_RUN_WAKE        0u   /* A.9: the owner of the loop's own record, the read of its eventfd */
#define LIO_RUN_SQ_MAX      512u
#define LIO_RUN_CQ_MAX      65536u
#define LIO_RUN_RECORDS_MAX (LIO_MAX_TASKS_LIMIT + LIO_RUN_OWN)
_Static_assert(2ull * LIO_RUN_RECORDS_MAX <= LIO_RUN_CQ_MAX, "a completion and a cancel's for every record of a run");
_Static_assert(LIO_RUN_RECORDS_MAX <= LIO_OPS_MAX, "a run's records fit user_data's index");
_Static_assert(LIO_MAX_STACK_BYTES_LIMIT == (uint64_t)LIO_MAX_TASKS_LIMIT * LIO_STACK_1M,
               "the most stack bytes: the most tasks, each of the largest class");

/* A.10: the bits of lio_options' modules that this release knows, which
 * add their opcodes to the core's (design.md, 7.4): none yet. The
 * network, the files and lio_ready add theirs (N.1, F.1, O.1). */
#define LIO_MODULES_KNOWN   0u

const uint64_t lio_run_ops = LIO_RING_OP(LIO_IORING_OP_ASYNC_CANCEL) | LIO_RING_OP(LIO_IORING_OP_READ);

#define NIL      UINT32_MAX
#define NIL24    0xFFFFFFu   /* a scope's opener: none, the run's root scope */

/* Task states */
enum {
    TASK_FREE = 0,
    TASK_READY,
    TASK_RUNNING,
    TASK_WAITING,
    TASK_ENDED,
};

/* What a WAITING task waits for */
enum {
    WAIT_NONE = 0,
    WAIT_SCOPE,      /* lio_scope_close: its scope's last task */
    WAIT_SLEEP,      /* lio_sleep_until: its deadline, or a cancel */
    WAIT_OP,         /* lio_task_wait_op: its operation's last completion */
};

/* The most enters a pass makes, beyond its own, to run the kernel's work
 * for the ring's requests that an enter left, before it fires an
 * operation's deadline, as src/lightio.c's LIO_SETTLE_ENTERS: each runs
 * some of it, and a pass that finds work still left after them fires no
 * operation's deadline; the next pass runs more. */
#define LIO_RUN_SETTLE_ENTERS 16

/* The completions a pass reaps at a time, on the loop's stack */
#define LIO_RUN_REAP 64

/* A.6: a cancelled task's grace, and how long the end of a run waits for
 * its tasks before it gives up those left, are lio_options' grace_ms and
 * stop_ms (A.10), kept in nanoseconds as run->grace_ns and run->stop_ns
 * (lio_run_on); each at most LIO_GRACE_MS_LIMIT or LIO_STOP_MS_LIMIT, so
 * the product cannot wrap */
_Static_assert(LIO_GRACE_MS_LIMIT <= INT64_MAX / 1000000LL, "grace_ms in nanoseconds wraps");
_Static_assert(LIO_STOP_MS_LIMIT <= INT64_MAX / 1000000LL, "stop_ms in nanoseconds wraps");

#ifndef MAP_NORESERVE_LIO
#define MAP_NORESERVE_LIO 0x4000   /* MAP_NORESERVE, the same on x86_64 and aarch64 */
#endif

static const uint32_t lio_class_bytes[LIO_STACK_CLASSES] = {
    LIO_STACK_16K, LIO_STACK_64K, LIO_STACK_256K, LIO_STACK_1M,
};

/* ========================================================================
 * Structures
 * ======================================================================== */

/* A scope as it is held in the opener's lio_scope: 32 bytes, may_alias as
 * it is the program's array of words.
 *   check    while open: a word of the scope's address and the run's
 *            cookie (lio_check_word); 0 once closed. A scope whose word is
 *            not its own is not an open scope of this run.
 *   outer    the scope its opener opened before it, still open, or NULL
 *   head     its first task, or NIL; the tasks are linked through their
 *            in_scope links
 *   count    its tasks alive
 *   cancelled how many of them were cancelled
 *   opener   the low 24 bits: the task that opened it, NIL24 for the root;
 *            then SCOPE_CLOSING once its close has begun, and
 *            SCOPE_CANCELLED once it is cancelled */
struct __attribute__((may_alias)) lio_scope_state {
    uint64_t                 check;
    struct lio_scope_state  *outer;
    uint32_t                 head;
    uint32_t                 count;
    uint32_t                 cancelled;
    uint32_t                 opener;
};
typedef struct lio_scope_state lio_scope_state;
_Static_assert(sizeof(lio_scope_state) <= sizeof(lio_scope), "a scope's state fits the program's lio_scope");
_Static_assert(_Alignof(lio_scope_state) <= _Alignof(lio_scope), "and its alignment");

#define SCOPE_OPENER    0x00FFFFFFu
#define SCOPE_CLOSING   (1u << 24)
#define SCOPE_CANCELLED (1u << 25)
_Static_assert(LIO_MAX_TASKS_LIMIT <= SCOPE_OPENER, "a task's index fits a scope's opener, NIL24 aside");

/* A task's record */
typedef struct {
    lc_coroutine_context context;
    void            *map;          /* its stack's mapping, the guard first */
    size_t           map_size;
    lio_task_fn      fn;
    void            *arg;
    lio_scope_state *scope;        /* the scope it is in */
    lio_scope_state *innermost;    /* the last scope it opened, still open, or NULL */
    lio_scope_state *closing;      /* the scope it waits in lio_scope_close for */
    int64_t          deadline;     /* its wait's, while in the heap */
    uint64_t         order;        /* when that went in the heap: equal deadlines fire in that order */
    uint32_t         next;         /* the ready list, or the free list */
    uint32_t         prev_in_scope, next_in_scope;
    uint32_t         work;         /* lio_cancel_scope's list */
    uint32_t         heap_at;      /* its place in the heap, or NIL */
    uint32_t         record;       /* the record of its one operation, or LIO_OPS_NIL (lio_task_hold) */
    uint32_t         prev_cancel, next_cancel;   /* the run's list of operations to cancel */
    int32_t          why;          /* what ended or is ending its wait: LC_ERR_TIMEDOUT, LC_ERR_CANCELED, or 0 */
    uint8_t          state;
    uint8_t          wait;         /* WAIT_*, while WAITING */
    uint8_t          cls;
    bool             cancelled;
    bool             to_cancel;    /* on that list */
    /* A.6 */
    bool             graced;       /* it asked for its grace (lio_grace), which ends at grace_end */
    bool             by_grace;     /* its wait's deadline in the heap is its grace's end */
    bool             cut;          /* a cancel of its operation was staged (the EINTR rule) */
    int64_t          grace_end;
} lio_task;

/* A run's loop: one allocation, on the heap of the thread that runs it */
typedef struct {
    uint64_t kind;                 /* LIO_RUN_KIND, first */
    uint64_t cookie;
    lio_task *tasks;               /* capacity records, those below `used` ever taken */
    uint32_t *heap;                /* the deadlines' heap, capacity places */
    uint32_t capacity, used, live, free_head;
    uint32_t ready_head, ready_tail;
    uint32_t current;              /* the task that runs, or NIL while the loop's own code does */
    uint32_t heap_len;
    uint32_t cancel_head, cancel_tail;   /* the tasks whose operation's cancel is to be staged */
    uint32_t default_class;
    uint64_t heap_order;           /* the next deadline's order */
    int64_t  now;                  /* the clock's last reading */
    int64_t  seen, settled;        /* lio_fire's: a reading, and the last that is settled */
    uint64_t seen_enters;          /* the ring's enters as `seen` was read */
    int64_t  last_fired;           /* the last deadline fired */
    uint64_t stack_bytes, max_stack_bytes;
    size_t   guard;                /* each stack's guard, LIO_STACK_GUARD or a page if larger */
    bool     main_ended;
    /* A.6: the run's end (the comment at the top) */
    bool     ending;               /* begun: every task cancelled */
    bool     gave_up;              /* the tasks left were given up */
    int32_t  failed;               /* the errno of an io_uring_enter that failed for good, or 0 */
    int64_t  end_by;               /* once ending: when the tasks left are given up */
    int64_t  grace_ns, stop_ns;
    lio_scope_state root;          /* the first task's scope, which no task can reach */
    lc_coroutine_context main_context;
    lio_run_counts counts;
    uint64_t spawned_of[LIO_STACK_CLASSES];   /* tasks spawned, by class */
    lio_ring ring;
    lio_ops  ops;
    lio_handles handles;           /* A.8: its sockets and files (src/handle.h) */
    /* A.10: how often each cap was met (lio_caps_met), and the operations
     * of tasks in flight, max_tasks at most */
    lio_caps met;
    uint32_t task_ops;
    /* A.9: the stopper of its options, or NULL; its eventfd, or -1; the
     * record of the eventfd's read while in flight, or LIO_OPS_NIL, and
     * the 8 bytes it reads into; the errno of a read that failed, which
     * ended the run; and whether the read's last completion could not be
     * confirmed, so that the loop's memory, which it names, and the
     * eventfd stay for ever (rule 2) */
    lio_stopper *stopper;
    int32_t  wake_fd;
    uint32_t wake_record;
    uint64_t wake_count;
    int32_t  wake_error;
    bool     wake_kept;
    /* A.10: the records of its table of operations, `ops`, as many as its
     * max_tasks sizes (lio_run_sizes), in the loop's own allocation: last,
     * as an array of no fixed size */
    lio_op   op_records[];
} lio_run_loop;

/* Where the records live (design.md, invariant 2.2): in an array that is
 * the loop's own last member, so in the loop's one allocation, and never
 * in memory of another's, as a task's stack; the table points to that
 * array alone (lio_run_on) */
_Static_assert(__builtin_types_compatible_p(typeof(((lio_run_loop *)0)->ops), lio_ops) &&
               __builtin_types_compatible_p(typeof(((lio_run_loop *)0)->op_records), lio_op[]),
               "the records of a run's table of operations are held in the run's allocation");

/* ========================================================================
 * The switch, the current run, and the checks of each call
 * ======================================================================== */

/* Every switch into or out of a task, so that a sanitizer can be told of
 * the stacks in one place (V.1). */
static void lio_task_switch(lc_coroutine_context *save, lc_coroutine_context *restore) {
    lc_coroutine_switch(save, restore);
}

/* The thread's run, or NULL: none, or a 0.1.x loop's */
static lio_run_loop *lio_this_run(void) {
    if (!lio_current_ready()) return NULL;
    lio_run_loop *run = lio_current_get();
    return run != NULL && run->kind == LIO_RUN_KIND ? run : NULL;
}

/* The run of the calling task, or a panic with `misuse`, which names the
 * call: from no task of a running loop, as from another thread, after the
 * run, from a 0.1.x handler or from the loop's own code, there is no task
 * to suspend, nor one whose scope could be trusted. */
static lio_run_loop *lio_running(const char *misuse) {
    lio_run_loop *run = lio_this_run();
    if (run == NULL || run->current == NIL) lc_panic(misuse);
    return run;
}

#define LIO_OUTSIDE(name) name ": not called from a task of a running loop: tasks and scopes are used " \
                               "from inside the tasks of lio_run, on its thread, while it runs"

static uint64_t lio_mix(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

/* The word an open scope at `s` holds in this run: never 0 */
static uint64_t lio_check_word(const lio_run_loop *run, const lio_scope_state *s) {
    uint64_t word = lio_mix((uint64_t)(uintptr_t)s ^ run->cookie);
    return word != 0 ? word : 1;
}

/* The saved stack pointer of a suspended task */
static uintptr_t lio_saved_sp(const lio_task *t) {
#if defined(__x86_64__)
    return (uintptr_t)t->context.rsp;
#else
    return (uintptr_t)t->context.sp;
#endif
}

/* Whether `at` lies in the stack of the task `task` below where that
 * stack now goes, `sp`: then it is in a frame that has returned, and the
 * memory there is no frame's, or another's. Nothing at `at` is read. */
static bool lio_below(const lio_run_loop *run, uint32_t task, const void *at, uintptr_t sp) {
    const lio_task *t = &run->tasks[task];
    uintptr_t low = (uintptr_t)t->map + run->guard, high = (uintptr_t)t->map + t->map_size;
    uintptr_t a = (uintptr_t)at;
    return a >= low && a < high && a < sp;
}

/* Whether the scope `s`, which is open, lies in the stack of its opener
 * below where that stack now goes, `sp`: then the frame that held it has
 * returned, and its memory is another frame's. */
static bool lio_frame_gone(const lio_run_loop *run, const lio_scope_state *s, uintptr_t sp) {
    uint32_t opener = s->opener & SCOPE_OPENER;
    if (opener == NIL24) return false;
    return lio_below(run, opener, s, sp);
}

#define LIO_NOT_OPEN(name) name ": the scope is not open: never opened, closed already, of another loop, " \
                                "or in a frame that has returned"

/* The open scope of this run at `scope`, or a panic with `misuse`. Where
 * it lies is asked before what it holds: a scope in the calling task's
 * stack below `frame`, the frame of the public call that was given it, is
 * in a frame that has returned, and the frames of this call may by now
 * have written over any word of it, the one that names its opener among
 * them, so none is read to tell. Then its check word must be its own. A
 * frame that returned and whose memory the caller's own frames now hold
 * cannot be told from a live one this way; ASan's stack-use-after-return
 * can. */
static lio_scope_state *lio_scope_get(lio_run_loop *run, lio_scope *scope, uintptr_t frame, const char *misuse) {
    if (scope == NULL) lc_panic(misuse);
    lio_scope_state *s = (lio_scope_state *)scope;
    if (lio_below(run, run->current, s, frame)) lc_panic(misuse);
    if (s->check != lio_check_word(run, s)) lc_panic(misuse);
    return s;
}

/* The frame of the public call that calls it */
#define LIO_FRAME() ((uintptr_t)__builtin_frame_address(0))

/* ========================================================================
 * The clock
 * ======================================================================== */

#define LIO_NO_CLOCK "lightio: the monotonic clock cannot be read any more, and every deadline of the run " \
                     "rests on it"

/* The monotonic clock, through the ring's kernel, whose clock a simulated
 * kernel gives (V.1), in ns; never less than its last reading. The run
 * began with a clock that could be read (lio_run_on): one that fails now
 * stops the program, as no deadline could be kept. */
static int64_t lio_clock(lio_run_loop *run) {
    lc_timespec ts;
    if (lio_ring_clock(&run->ring, &ts) < 0) lc_panic(LIO_NO_CLOCK);
    int64_t now = ts.seconds * 1000000000LL + ts.nanoseconds;
    if (now > run->now) run->now = now;
    return run->now;
}

/* ========================================================================
 * Lists and the heap
 * ======================================================================== */

static void lio_ready_push(lio_run_loop *run, uint32_t index) {
    lio_task *t = &run->tasks[index];
    t->state = TASK_READY;
    t->next = NIL;
    if (run->ready_tail == NIL) run->ready_head = index;
    else run->tasks[run->ready_tail].next = index;
    run->ready_tail = index;
}

/* Nearest first; of two equal deadlines, the one that came first */
static bool lio_heap_before(const lio_run_loop *run, uint32_t a, uint32_t b) {
    const lio_task *x = &run->tasks[a], *y = &run->tasks[b];
    return x->deadline < y->deadline || (x->deadline == y->deadline && x->order < y->order);
}

static void lio_heap_place(lio_run_loop *run, uint32_t at, uint32_t index) {
    run->heap[at] = index;
    run->tasks[index].heap_at = at;
}

static void lio_heap_up(lio_run_loop *run, uint32_t at) {
    uint32_t index = run->heap[at];
    while (at > 0) {
        uint32_t parent = (at - 1) / 2;
        if (!lio_heap_before(run, index, run->heap[parent])) break;
        lio_heap_place(run, at, run->heap[parent]);
        at = parent;
    }
    lio_heap_place(run, at, index);
}

static void lio_heap_down(lio_run_loop *run, uint32_t at) {
    uint32_t index = run->heap[at];
    for (;;) {
        uint32_t child = 2 * at + 1;
        if (child >= run->heap_len) break;
        if (child + 1 < run->heap_len && lio_heap_before(run, run->heap[child + 1], run->heap[child])) child++;
        if (!lio_heap_before(run, run->heap[child], index)) break;
        lio_heap_place(run, at, run->heap[child]);
        at = child;
    }
    lio_heap_place(run, at, index);
}

/* The task at `index`, which is in no wait's heap place, waits until
 * `deadline`: in the heap, unless it is LIO_NO_DEADLINE's, which never
 * comes. A task is in the heap once at most, so it never holds more than
 * the run's tasks. */
static void lio_heap_push(lio_run_loop *run, uint32_t index, int64_t deadline) {
    lio_task *t = &run->tasks[index];
    if (t->heap_at != NIL) lc_panic("lightio: a task waits on two deadlines at once");
    if (deadline == INT64_MAX) return;
    t->deadline = deadline;
    t->order = run->heap_order++;
    lio_heap_place(run, run->heap_len++, index);
    lio_heap_up(run, run->heap_len - 1);
}

/* Take the task at `index` out of the heap, if it is in it */
static void lio_heap_remove(lio_run_loop *run, uint32_t index) {
    uint32_t at = run->tasks[index].heap_at;
    if (at == NIL) return;
    run->tasks[index].heap_at = NIL;
    uint32_t last = run->heap[--run->heap_len];
    if (at == run->heap_len) return;
    lio_heap_place(run, at, last);
    lio_heap_up(run, at);
    lio_heap_down(run, run->tasks[last].heap_at);
}

/* The list of the tasks whose operation's cancel is to be staged, in the
 * order their deadlines fired or their scopes were cancelled: a task goes
 * on it once, and leaves it once the cancel is staged, or its operation
 * completes first. */
static void lio_cancel_push(lio_run_loop *run, uint32_t index) {
    lio_task *t = &run->tasks[index];
    if (t->to_cancel) return;
    t->to_cancel = true;
    t->next_cancel = NIL;
    t->prev_cancel = run->cancel_tail;
    if (run->cancel_tail != NIL) run->tasks[run->cancel_tail].next_cancel = index;
    else run->cancel_head = index;
    run->cancel_tail = index;
}

static void lio_cancel_unlink(lio_run_loop *run, uint32_t index) {
    lio_task *t = &run->tasks[index];
    if (!t->to_cancel) return;
    t->to_cancel = false;
    if (t->prev_cancel != NIL) run->tasks[t->prev_cancel].next_cancel = t->next_cancel;
    else run->cancel_head = t->next_cancel;
    if (t->next_cancel != NIL) run->tasks[t->next_cancel].prev_cancel = t->prev_cancel;
    else run->cancel_tail = t->prev_cancel;
    t->prev_cancel = t->next_cancel = NIL;
}

/* ========================================================================
 * Ending a wait early: a deadline, or a cancel
 * ======================================================================== */

/* End the wait of the WAITING task at `index` for `why`, LC_ERR_TIMEDOUT
 * or LC_ERR_CANCELED: a sleep at once; an operation's once its cancel and
 * it have completed, the cancel marked here and staged by the pass; a
 * scope close not at all, as it waits for its tasks however its deadline
 * goes. The first reason stays. */
static void lio_end_wait(lio_run_loop *run, uint32_t index, int32_t why) {
    lio_task *t = &run->tasks[index];
    if (t->state != TASK_WAITING) return;
    switch (t->wait) {
    case WAIT_SLEEP:
        lio_heap_remove(run, index);
        t->why = why;
        lio_ready_push(run, index);
        break;
    case WAIT_OP:
        if (t->why != 0) break;
        lio_heap_remove(run, index);
        t->why = why;
        lio_cancel_push(run, index);
        break;
    default:
        break;
    }
}

/* ========================================================================
 * Cancelling
 * ======================================================================== */

/* Mark each task of `s` cancelled that is not yet, counting it in the
 * scope, end its wait, and push it on the list `*work` */
static void lio_cancel_members(lio_run_loop *run, lio_scope_state *s, uint32_t *work) {
    s->opener |= SCOPE_CANCELLED;
    for (uint32_t m = s->head; m != NIL; m = run->tasks[m].next_in_scope) {
        lio_task *t = &run->tasks[m];
        if (t->cancelled) continue;
        t->cancelled = true;
        s->cancelled++;
        lio_end_wait(run, m, LC_ERR_CANCELED);
        t->work = *work;
        *work = m;
    }
}

/* Cancel `s`, its tasks, the scopes they opened, theirs, and so on: with
 * a list through the tasks' own work links, not the stack, which may be a
 * small one's. Each task goes on the list once, as it is marked. */
static void lio_cancel_scope(lio_run_loop *run, lio_scope_state *s) {
    if (s->opener & SCOPE_CANCELLED) return;
    uint32_t work = NIL;
    lio_cancel_members(run, s, &work);
    while (work != NIL) {
        lio_task *t = &run->tasks[work];
        work = t->work;
        for (lio_scope_state *inner = t->innermost; inner != NULL; inner = inner->outer)
            if (!(inner->opener & SCOPE_CANCELLED)) lio_cancel_members(run, inner, &work);
    }
}

/* ========================================================================
 * A.6: the grace, and the end of a run
 * ======================================================================== */

/* Whether the cancelled task `t` is in its grace at `now`: it asked for
 * one, which has not ended, and the run's ring has not failed, as no wait
 * could run on it then */
static bool lio_in_grace(const lio_run_loop *run, const lio_task *t, int64_t now) {
    return t->graced && run->failed == 0 && now < t->grace_end;
}

/* Whether the task `t` may wait, `now` being the clock as its call read
 * it, and until when: a task not cancelled, until its own deadline,
 * `*deadline`; a cancelled one only within its grace, until the earlier of
 * its deadline and the grace's end, as `*by_grace` then says; else not at
 * all, and its wait fails at once with LC_ERR_CANCELED (design.md, 3). */
static bool lio_may_wait(const lio_run_loop *run, const lio_task *t, int64_t now, int64_t *deadline,
                         bool *by_grace) {
    *by_grace = false;
    if (!t->cancelled) return true;
    if (!lio_in_grace(run, t, now)) return false;
    if (t->grace_end < *deadline) {
        *deadline = t->grace_end;
        *by_grace = true;
    }
    return true;
}

/* Begin the end of the run: every task cancelled, through the root scope,
 * which reaches each task alive, and the bound set, stop_ns from now, at
 * which the tasks left are given up. Once: a second call, as a stop after
 * the ring failed, changes nothing. */
static void lio_run_end(lio_run_loop *run) {
    if (run->ending) return;
    run->ending = true;
    int64_t now = lio_clock(run);
    run->end_by = now > INT64_MAX - run->stop_ns ? INT64_MAX : now + run->stop_ns;
    lio_cancel_scope(run, &run->root);
}

/* An io_uring_enter that failed with `error`, an error no wait can pass,
 * as it would fail so again: the first such errno kept, and the end begun.
 * The run makes no enter after it (lio_pass), so no deadline could be
 * waited for: each sleep ends at once, as a sleep in a grace, which the
 * end's cancel passes by, the task being cancelled already */
static void lio_ring_failed(lio_run_loop *run, int32_t error) {
    if (run->failed == 0) run->failed = error;
    lio_run_end(run);
    for (uint32_t i = 0; i < run->used; i++)
        if (run->tasks[i].state == TASK_WAITING && run->tasks[i].wait == WAIT_SLEEP)
            lio_end_wait(run, i, LC_ERR_CANCELED);
}

/* The tasks given up: shutdown(2), both ways, on the socket of each handle
 * with an operation still in flight, whose fd stays open (lio_handles_end),
 * as the 0.1.x loop's teardown does: a receive or a send there ends, so
 * that the kernel writes no data that comes later into memory of a task
 * given up, and the peer sees the end. On an fd that is no socket it
 * fails, and changes nothing. */
static void lio_shut_given_up(lio_run_loop *run) {
    for (uint32_t i = 0; i < run->handles.used; i++) {
        const lio_handle_slot *s = &run->handles.slots[i];
        if (s->state != LIO_HANDLE_FREE && s->ops != 0) lio_ring_shutdown(&run->ring, s->fd);
    }
}

/* ========================================================================
 * A.9: stopping: the stopper's protocol (task.h, lio_stop_enter and on)
 *
 * A stopper is the program's struct lio_stopper, read here as
 * lio_stopper_state: a mark, LIO_STOPPER_MARK, that LIO_STOPPER_INIT
 * writes; one 64-bit word that holds all the state stops and runs share;
 * the stopper's own address, as the run that took it last wrote it; and
 * the kernel its run's eventfd is written through. The word:
 *
 *   bits  0..31  the eventfd's number + 1 while a run has it in the
 *                stopper, published; 0 while none is
 *   bit  32      STOP: a stop was made, and no run has cleared it since
 *   bit  33      TAKEN: a run holds the stopper
 *   bits 34..63  WRITING: the stops between their mark and the end of
 *                their write, each having seen the eventfd published
 *
 * Every change of the word is one atomic read-modify-write, sequentially
 * consistent, so that all of them, a stop's and a run's, happen in one
 * order, and each sees the word as the last left it. No step takes a
 * lock, nor waits on another step, but the run's wait for WRITING to go
 * to 0, below, which a stop never makes; a stop is a compare-and-swap that
 * only another stop's, or a run's step, makes it try again, then at most
 * one write(2), then a fetch-and-subtract.
 *
 * A stop (lio_stop_enter): STOP set already, it does nothing: an earlier
 * stop's write, or the run's look at the mark, wakes the run. Else it sets
 * STOP, and, in the same step, when an eventfd is published, adds one to
 * WRITING and takes the number from the word it changed: the number it
 * writes is the one published at that step, never a copy read before or
 * after. It writes 1 to it (lio_stop_write), once, then takes one from
 * WRITING (lio_stop_leave).
 *
 * A run: takes the stopper, TAKEN set where it was not, else a panic: one
 * run at a time; writes the kernel and the stopper's address; makes its
 * eventfd; publishes it, in the step that also reads STOP: a stop that
 * came before is found there, kept, and ends the run before main runs. As
 * it returns, it unpublishes the eventfd, waits until WRITING is 0, then
 * closes it, and last clears STOP and TAKEN in one step.
 *
 * Why no stop writes into a closed fd, or one that has become another
 * file. A stop writes only a number that it took from the word in the
 * step that added one to WRITING, so while it is counted there. The run
 * closes the eventfd only after the step that unpublished it, and after
 * it then read WRITING as 0. Take a stop that writes: its step came before
 * the unpublish, or the number would have been 0 in it; so the unpublish's
 * step, and every read after it, sees the stop counted until its
 * fetch-and-subtract, which comes after its write returned; so the run's
 * read of 0 comes after the write, and the close after that read. Every
 * write of a stop is so before the close of the fd it names. A stop whose
 * step comes after the unpublish sees no number and writes nothing. A
 * stop that stays counted for LIO_STOP_WRITE_WAIT_NS, as one on a thread
 * stopped by a debugger, makes the run leave the eventfd open for ever: a
 * leak of one fd rather than a close under a write.
 *
 * Why no stop is lost (a run that waits in the kernel for ever, a stop
 * made). A stop's step comes before the publish, or between the publish
 * and the unpublish, or after. Before: the publish reads STOP, and the
 * run ends at once. Between: the stop that set STOP writes the eventfd,
 * whose read the run keeps in flight, or has the next pass arm, and a read
 * finds the count the write left, so the run's wait ends, and the next
 * pass reads STOP; a later stop finds STOP set already, made by one that
 * woke the run. After: the run is returning, and clears STOP with TAKEN:
 * the stop was the run's, which is ending; a stop after that step is kept
 * for the next run.
 *
 * Why the unpublish cannot wait on a stop it interrupted. The run waits
 * only for stops counted in WRITING, which saw the eventfd published. A
 * signal handler on the run's thread that calls lio_stop while the run
 * waits finds the eventfd unpublished already, and returns at once. The
 * run's own thread cannot be in the middle of a stop as it waits: a task
 * that stops its own run has returned from lio_stop before the run's code
 * runs again, and no handler that interrupts a stop can run the run's
 * end, which runs only in lio_run's own frame.
 *
 * The eventfd's counter. One stop a run writes it, as STOP stays set until
 * the run clears it, and a run makes a new eventfd: the counter is 1 at
 * most, and the write of a blocking eventfd, which waits only for a
 * counter past UINT64_MAX - 1, never waits. A count the run reads with no
 * STOP set, as from a program that writes the fd itself, wakes a pass,
 * which finds nothing to do, and arms the read again.
 *
 * What is checked of misuse: a stopper whose mark is not LIO_STOPPER_MARK,
 * as one not set up with LIO_STOPPER_INIT (a static object left zero, or a
 * frame's garbage), stops the program at lio_stop and at lio_run; a run
 * whose stopper another holds, at lio_run; a copy of a stopper a run
 * holds, whose word names the eventfd while its own address is not the one
 * the run wrote, at the stop that would write it. A stopper the program
 * writes over while a run holds it, or frees, cannot be told from a sound
 * one, as any memory of the program's that it corrupts.
 * ======================================================================== */

struct __attribute__((may_alias)) lio_stopper_state {
    uint64_t                         mark;
    uint64_t                         word;
    struct lio_stopper_state        *self;
    const lio_ring_kernel           *kernel;
};
typedef struct lio_stopper_state lio_stopper_state;
_Static_assert(sizeof(lio_stopper_state) == sizeof(lio_stopper), "a stopper's state is the program's lio_stopper");
_Static_assert(_Alignof(lio_stopper_state) <= _Alignof(lio_stopper), "and its alignment");
_Static_assert(ATOMIC_LLONG_LOCK_FREE == 2 && sizeof(long long) == sizeof(uint64_t),
               "lio_stop's word must be lock-free, as a signal handler may interrupt a step of it");

#define STOPPER_FD      0xFFFFFFFFULL
#define STOPPER_STOP    (1ULL << 32)
#define STOPPER_TAKEN   (1ULL << 33)
#define STOPPER_WRITING_SHIFT 34
#define STOPPER_ONE_WRITING   (1ULL << STOPPER_WRITING_SHIFT)

#define LIO_STOPPER_NOT_SET_UP(name) name ": the stopper was not set up with LIO_STOPPER_INIT: a stopper is a "  \
                                          "static object of the program's, `static lio_stopper s = "             \
                                          "LIO_STOPPER_INIT;`"

/* The stopper's state, to read, or a panic with `misuse` */
static const lio_stopper_state *lio_stopper_seen(const lio_stopper *stopper, const char *misuse) {
    const lio_stopper_state *s = (const lio_stopper_state *)stopper;
    if (s == NULL || __atomic_load_n(&s->mark, __ATOMIC_RELAXED) != LIO_STOPPER_MARK) lc_panic(misuse);
    return s;
}

/* The same, to change */
static lio_stopper_state *lio_stopper_of(lio_stopper *stopper, const char *misuse) {
    lio_stopper_state *s = (lio_stopper_state *)stopper;
    if (s == NULL || __atomic_load_n(&s->mark, __ATOMIC_RELAXED) != LIO_STOPPER_MARK) lc_panic(misuse);
    return s;
}

static uint64_t lio_word(const lio_stopper_state *s) {
    return __atomic_load_n(&s->word, __ATOMIC_SEQ_CST);
}

static bool lio_word_swap(lio_stopper_state *s, uint64_t *seen, uint64_t next) {
    return __atomic_compare_exchange_n(&s->word, seen, next, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}

bool lio_stop_enter(lio_stopper *stopper, lio_stop_window *window) {
    lio_stopper_state *s = lio_stopper_of(stopper, LIO_STOPPER_NOT_SET_UP("lio_stop"));
    uint64_t word = lio_word(s);
    for (;;) {
        if (word & STOPPER_STOP) return false;
        uint64_t next = word | STOPPER_STOP;
        if (word & STOPPER_FD) next += STOPPER_ONE_WRITING;
        if (lio_word_swap(s, &word, next)) break;
    }
    /* `word` is as this step found it */
    if ((word & STOPPER_FD) == 0) return false;
    if (__atomic_load_n(&s->self, __ATOMIC_ACQUIRE) != s) {
        lio_stop_leave(stopper);
        lc_panic("lio_stop: the stopper is a copy of one a run holds: a stopper stays where it is, a static "
                 "object of the program's");
    }
    window->fd = (int32_t)((word & STOPPER_FD) - 1);
    window->kernel = __atomic_load_n(&s->kernel, __ATOMIC_ACQUIRE);
    return true;
}

void lio_stop_write(const lio_stop_window *window) {
    (void)lio_ring_event_write(window->kernel, window->fd);
}

void lio_stop_leave(lio_stopper *stopper) {
    lio_stopper_state *s = lio_stopper_of(stopper, LIO_STOPPER_NOT_SET_UP("lio_stop"));
    uint64_t before = __atomic_fetch_sub(&s->word, STOPPER_ONE_WRITING, __ATOMIC_SEQ_CST);
    if ((before >> STOPPER_WRITING_SHIFT) == 0)
        lc_panic("lio_stop: the stopper counts no stop in its write: its memory was written over");
}

/* lightio's public stop: design.md, section 6; <lightio/lightio.h> */
void lio_stop(lio_stopper *stopper) {
    lio_stop_window window;
    if (!lio_stop_enter(stopper, &window)) return;
    lio_stop_write(&window);
    lio_stop_leave(stopper);
}

void lio_stopper_take(lio_stopper *stopper, const lio_ring_kernel *kernel) {
    lio_stopper_state *s = lio_stopper_of(stopper, LIO_STOPPER_NOT_SET_UP("lio_run"));
    uint64_t word = lio_word(s);
    do {
        if (word & STOPPER_TAKEN)
            lc_panic("lio_run: the stopper of its options is held by another run: a stopper is of one run "
                     "at a time");
    } while (!lio_word_swap(s, &word, word | STOPPER_TAKEN));
    /* Before the publish, whose step releases them to the stop that reads
     * the number */
    __atomic_store_n(&s->self, s, __ATOMIC_RELEASE);
    __atomic_store_n(&s->kernel, kernel, __ATOMIC_RELEASE);
}

bool lio_stopper_publish(lio_stopper *stopper, int32_t fd) {
    lio_stopper_state *s = lio_stopper_of(stopper, LIO_STOPPER_NOT_SET_UP("lio_run"));
    if (fd < 0) lc_panic("lightio: a run published no eventfd to its stopper");
    uint64_t word = lio_word(s);
    while (!lio_word_swap(s, &word, (word & ~STOPPER_FD) | ((uint64_t)(uint32_t)fd + 1))) {
    }
    return (word & STOPPER_STOP) != 0;
}

bool lio_stopper_stopped(const lio_stopper *stopper) {
    return (lio_word(lio_stopper_seen(stopper, LIO_STOPPER_NOT_SET_UP("lio_run"))) & STOPPER_STOP) != 0;
}

void lio_stopper_unpublish(lio_stopper *stopper) {
    lio_stopper_state *s = lio_stopper_of(stopper, LIO_STOPPER_NOT_SET_UP("lio_run"));
    uint64_t word = lio_word(s);
    while (!lio_word_swap(s, &word, word & ~STOPPER_FD)) {
    }
}

uint32_t lio_stopper_writing(const lio_stopper *stopper) {
    return (uint32_t)(lio_word(lio_stopper_seen(stopper, LIO_STOPPER_NOT_SET_UP("lio_run"))) >> STOPPER_WRITING_SHIFT);
}

void lio_stopper_give_back(lio_stopper *stopper) {
    lio_stopper_state *s = lio_stopper_of(stopper, LIO_STOPPER_NOT_SET_UP("lio_run"));
    uint64_t word = lio_word(s);
    while (!lio_word_swap(s, &word, word & ~(STOPPER_FD | STOPPER_STOP | STOPPER_TAKEN))) {
    }
}

/* ========================================================================
 * Stacks
 * ======================================================================== */

/* Map a stack of class `cls`: its guard, PROT_NONE, then its usable bytes,
 * read and write, each a whole number of pages. 0, or the errno of mmap
 * or mprotect, with nothing left mapped. */
static int32_t lio_stack_map(const lio_run_loop *run, uint8_t cls, void **map, size_t *size) {
    size_t page = lc_runtime_page_size();
    size_t usable = ((size_t)lio_class_bytes[cls] + page - 1) / page * page;
    size_t total = run->guard + usable;
    lc_sysret mapped = lc_syscall6(SYS_mmap, 0, (int64_t)total, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (mapped < 0) return (int32_t)-mapped;
    void *base = (void *)(uintptr_t)mapped;
    lc_sysret opened = lc_kernel_protect_memory((uint8_t *)base + run->guard, usable, PROT_READ | PROT_WRITE);
    if (opened < 0) {
        (void)lc_kernel_unmap_memory(base, total);
        return (int32_t)-opened;
    }
    *map = base;
    *size = total;
    return 0;
}

#ifndef NDEBUG
/* How deep the stack of `t`, which has ended, went: from its top down to
 * its lowest word that is not 0. A stack is all 0 as it is mapped, so
 * that is the deepest a frame of the task's wrote, to the word. Not
 * instrumented by ASan, as it reads below where the task's frames were,
 * which a sanitizer may hold poisoned (V.1's hosted lane). */
__attribute__((no_sanitize_address))
static uint64_t lio_stack_depth(const lio_run_loop *run, const lio_task *t) {
    /* The guard and the mapping are whole pages, so both ends are words */
    const uint64_t *map = t->map;
    const uint64_t *low = map + run->guard / sizeof *map;
    const uint64_t *high = map + t->map_size / sizeof *map;
    const volatile uint64_t *word = low;
    while (word < high && *word == 0) word++;
    return (uint64_t)((uintptr_t)high - (uintptr_t)word);
}
#endif

/* ========================================================================
 * Spawning, running and ending tasks
 * ======================================================================== */

static void lio_task_entry(void);

/* The smallest class that holds `stack` bytes, or -1 */
static int32_t lio_class_of(size_t stack) {
    for (int32_t c = 0; c < LIO_STACK_CLASSES; c++)
        if (stack != 0 && stack <= lio_class_bytes[c]) return c;
    return -1;
}

/* A task in `s`, of class `cls`, that runs fn(arg): ready for the next
 * pass. The scope is open and takes spawns. */
static lc_result lio_spawn_in(lio_run_loop *run, lio_scope_state *s, lio_task_fn fn, void *arg, uint8_t cls) {
    /* At a cap: refused, nothing made, and the cap's count (A.10) */
    if (run->live >= run->capacity) {
        run->met.tasks++;
        return lc_err(LC_ERR_AGAIN);
    }
    uint64_t bytes = lio_class_bytes[cls];
    if (run->stack_bytes > run->max_stack_bytes || bytes > run->max_stack_bytes - run->stack_bytes) {
        run->met.stack_bytes++;
        return lc_err(LC_ERR_AGAIN);
    }
    void *map = NULL;
    size_t size = 0;
    int32_t error = lio_stack_map(run, cls, &map, &size);
    if (error != 0) return lc_err(error);

    uint32_t index;
    if (run->free_head != NIL) {
        index = run->free_head;
        run->free_head = run->tasks[index].next;
    } else {
        index = run->used++;
    }
    lio_task *t = &run->tasks[index];
    *t = (lio_task){ .map = map, .map_size = size, .fn = fn, .arg = arg, .scope = s, .heap_at = NIL,
                     .record = LIO_OPS_NIL, .next = NIL, .prev_in_scope = NIL, .next_in_scope = s->head,
                     .work = NIL, .prev_cancel = NIL, .next_cancel = NIL, .cls = cls };
    lc_coroutine_context_init(&t->context, map, size, lio_task_entry);
    if (s->head != NIL) run->tasks[s->head].prev_in_scope = index;
    s->head = index;
    s->count++;
    lio_ready_push(run, index);

    run->live++;
    run->stack_bytes += bytes;
    run->counts.spawned++;
    run->spawned_of[cls]++;
    run->counts.mapped_bytes += size;
    if (run->live > run->counts.most_live) run->counts.most_live = run->live;
    return lc_ok(0);
}

/* The end of the task at `index`, back from its last switch: its stack
 * unmapped, its record freed, and its scope told, which wakes the scope's
 * closer once its last task has ended. */
static void lio_task_end(lio_run_loop *run, uint32_t index) {
    lio_task *t = &run->tasks[index];
    /* Its stack is unmapped only with no operation of its own that could
     * name it (design.md, 2.3): a task waits for its operation's last
     * completion before it can go on, so one that ends holding a record is
     * a defect, and its stack is never unmapped. */
    if (t->record != LIO_OPS_NIL)
        lc_panic("lightio: a task ended holding the record of an operation, whose memory its stack may be");
    if (t->heap_at != NIL || t->to_cancel)
        lc_panic("lightio: a task ended with a deadline in the heap, or a cancel to stage");
#ifndef NDEBUG
    uint64_t depth = lio_stack_depth(run, t);
    if (depth > run->counts.deepest[t->cls]) run->counts.deepest[t->cls] = depth;
#endif
    lc_coroutine_stack_unmap(t->map, t->map_size);
    run->counts.mapped_bytes -= t->map_size;
    run->stack_bytes -= lio_class_bytes[t->cls];

    /* Its scope: in the frame of its opener, which is suspended, and which
     * cannot have closed it, nor returned past it, with this task alive */
    lio_scope_state *s = t->scope;
    if (s != &run->root) {
        uint32_t opener = s->opener & SCOPE_OPENER;
        if (s->check != lio_check_word(run, s) || opener == NIL24 || opener >= run->used ||
            lio_frame_gone(run, s, lio_saved_sp(&run->tasks[opener])))
            lc_panic("lightio: a task ended into a scope that is not open: its opener's frame returned "
                     "with the scope open, or its memory was overwritten");
    }
    if (t->prev_in_scope != NIL) run->tasks[t->prev_in_scope].next_in_scope = t->next_in_scope;
    else s->head = t->next_in_scope;
    if (t->next_in_scope != NIL) run->tasks[t->next_in_scope].prev_in_scope = t->prev_in_scope;
    s->count--;
    if (s == &run->root) {
        run->main_ended = true;
    } else if (s->count == 0 && (s->opener & SCOPE_CLOSING)) {
        uint32_t opener = s->opener & SCOPE_OPENER;
        lio_task *closer = &run->tasks[opener];
        if (closer->state != TASK_WAITING || closer->wait != WAIT_SCOPE || closer->closing != s)
            lc_panic("lightio: a scope's closer does not wait for it");
        lio_heap_remove(run, opener);
        lio_ready_push(run, opener);
    }

    t->state = TASK_FREE;
    t->next = run->free_head;
    run->free_head = index;
    run->live--;
    run->counts.ended++;
}

/* Where each task starts, on its own stack: it runs its function, then
 * switches back for the last time. */
static void lio_task_entry(void) {
    lio_run_loop *run = lio_current_get();
    lio_task *t = &run->tasks[run->current];
    t->fn(t->arg);
    if (t->innermost != NULL)
        lc_panic("lio_scope_close: a task ended with a scope it opened still open: each scope a task "
                 "opens is closed, by lio_scope_close, before the task returns");
    t->state = TASK_ENDED;
    lio_task_switch(&t->context, &run->main_context);
    __builtin_unreachable();
}

/* Switch into the ready task at `index`, and see to it once it is back */
static void lio_task_run(lio_run_loop *run, uint32_t index) {
    lio_task *t = &run->tasks[index];
    if (t->state != TASK_READY) lc_panic("lightio: a task on the ready list is not ready");
    /* A task resumes only once its operation, if it holds one, has had its
     * last completion reaped, a cancel's included (design.md, 2.1) */
    if (t->record != LIO_OPS_NIL) {
        const lio_op *op = lio_ops_record(&run->ops, t->record);
        if (op->state != LIO_OP_DONE || lio_ops_due(&run->ops, t->record) != 0 || op->owner != index)
            lc_panic("lightio: a task would resume before its operation's last completion was reaped");
    }
    /* Nor with its deadline still in the heap, or a cancel still to stage */
    if (t->heap_at != NIL || t->to_cancel)
        lc_panic("lightio: a task would resume with its wait's deadline still in the heap");
    run->current = index;
    t->state = TASK_RUNNING;
    run->counts.ran++;
    lio_task_switch(&run->main_context, &t->context);
    run->current = NIL;
    if (t->state == TASK_ENDED) lio_task_end(run, index);
    else if (t->state == TASK_RUNNING) lc_panic("lightio: a task came back without waiting or ending");
}

/* Suspend the calling task, whose state its wait has set */
static void lio_task_suspend(lio_run_loop *run) {
    lio_task_switch(&run->tasks[run->current].context, &run->main_context);
}

/* The calling task waits for `wait`, with `deadline` in the heap unless
 * it is LIO_NO_DEADLINE, and resumes once its wait has ended; its record,
 * which it gives back, with `why` saying what ended the wait early, if
 * anything did. A.6: `by_grace` says the deadline is its grace's end. */
static lio_task *lio_task_block(lio_run_loop *run, uint8_t wait, int64_t deadline, bool by_grace) {
    uint32_t index = run->current;
    lio_task *t = &run->tasks[index];
    t->wait = wait;
    t->why = 0;
    t->by_grace = by_grace;
    t->cut = false;
    t->state = TASK_WAITING;
    lio_heap_push(run, index, deadline);
    lio_task_suspend(run);
    t = &run->tasks[run->current];
    t->wait = WAIT_NONE;
    return t;
}

/* ========================================================================
 * Staging
 * ======================================================================== */

#define LIO_RUN_NOT_ALLOWED "lightio: a run staged an opcode its ring does not allow: lio_run_ops lists those " \
                            "it may submit"

/* Stage an SQE on the run's ring, as src/lightio.c's lio_stage stages one
 * on the 0.1.x loop's: with user_data, which only the table of operations
 * writes (ci/user-data.sh); with the submission queue full, an enter
 * submits what is staged, to make room, and the stage is tried again.
 * False when the second try fails too, and then nothing was staged. An
 * opcode the run's ring does not allow stops the program. */
static bool lio_run_stage(lio_run_loop *run, uint8_t opcode, int32_t fd, uint64_t addr, uint32_t len,
                          uint32_t op_flags, uint64_t user_data) {
    if (opcode >= 64 || !(lio_run_ops & LIO_RING_OP(opcode))) lc_panic(LIO_RUN_NOT_ALLOWED);
    if (lio_ring_stage(&run->ring, opcode, fd, addr, len, op_flags, user_data)) return true;
    (void)lio_ring_submit(&run->ring);
    return lio_ring_stage(&run->ring, opcode, fd, addr, len, op_flags, user_data);
}

/* Stage the cancels of the list, IORING_OP_ASYNC_CANCEL, each naming its
 * target by the target's user_data, and carrying a user_data of the
 * target's record, of kind LIO_OP_CANCEL: its completion is one more due
 * on the target's record (design.md, section 2). A task whose operation
 * is no longer in flight as it was, as one whose completion came first,
 * needs none. One that cannot be staged stays on the list, for the next
 * pass. */
static void lio_stage_cancels(lio_run_loop *run) {
    uint32_t next = run->cancel_head;
    while (next != NIL) {
        uint32_t task = next;
        lio_task *t = &run->tasks[task];
        next = t->next_cancel;
        uint32_t index = t->record;
        if (t->state != TASK_WAITING || t->wait != WAIT_OP || index == LIO_OPS_NIL ||
            lio_ops_record(&run->ops, index)->state != LIO_OP_IN_FLIGHT) {
            lio_cancel_unlink(run, task);
            continue;
        }
        if (!lio_run_stage(run, LIO_IORING_OP_ASYNC_CANCEL, -1, lio_ops_user_data(&run->ops, index), 0, 0,
                           lio_ops_cancel_user_data(&run->ops, index)))
            continue;
        lio_ops_cancelled(&run->ops, index);
        lio_cancel_unlink(run, task);
        t->cut = true;   /* A.6: for the EINTR rule (lio_task_wait_op) */
        run->counts.cancels++;
    }
}

/* ========================================================================
 * A pass
 * ======================================================================== */

/* Whether `seen`, a reading of the clock taken before the enters made
 * since, is settled: whether the kernel holds none of its work for the
 * ring's requests that those enters left. When it holds some, and the
 * heap's first deadline is an operation's at or before `seen`, which the
 * pass would fire once `seen` is settled, the pass runs that work, with
 * enters that submit nothing and wait for nothing, until none is left,
 * LIO_RUN_SETTLE_ENTERS at most (src/lightio.c's lio_settle). Without such
 * a deadline it makes none, and the next pass's enter runs more of it. */
static bool lio_settle_run(lio_run_loop *run) {
    if (!lio_ring_deferred(&run->ring)) return true;
    if (run->heap_len == 0) return false;
    const lio_task *first = &run->tasks[run->heap[0]];
    if (first->wait != WAIT_OP || first->deadline > run->seen) return false;
    return lio_ring_run_deferred(&run->ring, LIO_RUN_SETTLE_ENTERS);
}

/* Whether the deadline of the task at `index`, the heap's first, fires
 * now: a sleep's, or a scope close's, once the clock is at or past it; an
 * operation's once `settled` is (the comment at the top). */
static bool lio_due(const lio_run_loop *run, uint32_t index) {
    const lio_task *t = &run->tasks[index];
    return t->deadline <= (t->wait == WAIT_OP ? run->settled : run->now);
}

/* Read the clock, and fire the deadlines that have passed, nearest first */
static void lio_fire(lio_run_loop *run) {
    int64_t now = lio_clock(run);
    if (run->ring.enters != run->seen_enters && lio_settle_run(run)) run->settled = run->seen;
    run->seen = now;
    run->seen_enters = run->ring.enters;
    while (run->heap_len > 0 && lio_due(run, run->heap[0])) {
        uint32_t index = run->heap[0];
        lio_task *t = &run->tasks[index];
        /* Invariant 5.2: deadlines fire in their order */
        if (t->deadline < run->last_fired) lc_panic("lightio: a deadline fired after a later one");
        run->last_fired = t->deadline;
        run->counts.fired++;
        lio_heap_remove(run, index);
        /* A.6: a deadline that is a grace's end ends its wait with
         * LC_ERR_CANCELED, the task's own reason, rather than a timeout */
        if (t->by_grace) {
            run->counts.grace_ended++;
            run->met.grace++;   /* A.10: lio_caps' grace */
        }
        switch (t->wait) {
        case WAIT_SCOPE:
            lio_cancel_scope(run, t->closing);
            break;
        case WAIT_SLEEP:
            if (t->by_grace) t->why = LC_ERR_CANCELED;
            lio_ready_push(run, index);
            break;
        case WAIT_OP:
            lio_end_wait(run, index, t->by_grace ? LC_ERR_CANCELED : LC_ERR_TIMEDOUT);
            break;
        default:
            lc_panic("lightio: a deadline of a task that waits for nothing");
        }
    }
}

#define LIO_WRONG_OWNER "lightio: a completion's record is not the one its owner waits for"

/* ========================================================================
 * A.9: the wake: the read of the run's eventfd (the comment at the top)
 * ======================================================================== */

#define LIO_NO_OWN_RECORD "lightio: the run's table of operations has no record free for the read of its eventfd, " \
                          "though it holds one for the loop's own"

/* A stop begins the run's end, as lio_run_end_now does */
static void lio_run_stopped(lio_run_loop *run) {
    if (run->ending) return;
    run->counts.stops = 1;
    lio_run_end(run);
}

/* Keep a read of the eventfd in flight, so that a stop's write ends the
 * pass's wait: staged here, it goes to the kernel with the pass's enter.
 * Not once the run's end has begun, which a stop changes nothing of, nor
 * on a ring that failed. One that cannot be staged, the submission queue
 * full and the kernel taking none, is tried again by the next pass; the
 * mark of a stop meanwhile is read as each pass begins. Its record is the
 * one the table keeps beside the tasks' (A.10, LIO_RUN_OWN), and the CQ
 * has room for its completion and its cancel's. */
static void lio_wake_arm(lio_run_loop *run) {
    if (run->wake_fd < 0 || run->wake_record != LIO_OPS_NIL || run->ending || run->failed != 0) return;
    lio_op_ask ask = { .kind = LIO_OP_LOOP, .owner = LIO_RUN_WAKE, .opcode = LIO_IORING_OP_READ,
                       .shape = LIO_OP_ONCE, .asked = sizeof run->wake_count, .deadline = INT64_MAX };
    uint32_t index = lio_ops_alloc(&run->ops, &ask);
    if (index == LIO_OPS_NIL) lc_panic(LIO_NO_OWN_RECORD);
    if (!lio_run_stage(run, LIO_IORING_OP_READ, run->wake_fd, (uint64_t)(uintptr_t)&run->wake_count,
                       sizeof run->wake_count, 0, lio_ops_user_data(&run->ops, index))) {
        lio_ops_free(&run->ops, index);
        return;
    }
    lio_ops_submitted(&run->ops, index);
    run->wake_record = index;
}

/* A completion of the read, or of its cancel: at the record's last, the
 * read is no longer in flight, and the next pass arms it again, unless the
 * end has begun. A count, a cancel's -ECANCELED or a signal's -EINTR is
 * nothing more: the pass that follows reads the stop's mark. Any other
 * errno, as -EBADF for a program that closed the fd, ends the run, with
 * that errno for lio_run's .error, as nothing could wake it for a stop any
 * more: as the 0.1.x loop's run does (src/lightio.c, LIO_OWN_WAKE). */
static void lio_wake_event(lio_run_loop *run, const lio_op_event *e) {
    if (e->owner != LIO_RUN_WAKE || e->index != run->wake_record) lc_panic(LIO_WRONG_OWNER);
    if (!e->last) return;
    int32_t got = lio_ops_record(&run->ops, e->index)->result;
    lio_ops_free(&run->ops, e->index);
    run->wake_record = LIO_OPS_NIL;
    run->counts.wakes++;
    if (got >= 0 || got == -LC_ERR_CANCELED || got == -LC_ERR_INTR) return;
    if (run->wake_error == 0) run->wake_error = -got;
    lio_run_end(run);
}

/* A completion, through the table of operations, which stops the program
 * at one that matches nothing (design.md, invariants 3.2 and 3.3), then to
 * its record's owner, which must wait on that very record: at the
 * record's last completion, a cancel's included, the owner is ready. A.8:
 * and the table of handles is told first, which closes the fd of a
 * closing handle once its last operation's last completion is reaped. */
static void lio_deliver(lio_run_loop *run, const lio_uring_cqe *cqe) {
    lio_op_event e = lio_ops_complete(&run->ops, cqe);
    /* A.9: the loop's own record, the read of its eventfd */
    if (e.kind == LIO_OP_LOOP) {
        lio_wake_event(run, &e);
        return;
    }
    if (e.kind != LIO_OP_TASK || e.owner >= run->used) lc_panic(LIO_WRONG_OWNER);
    lio_task *t = &run->tasks[e.owner];
    if (t->state != TASK_WAITING || t->wait != WAIT_OP || t->record != e.index || t->closing != NULL)
        lc_panic(LIO_WRONG_OWNER);
    if (!e.last) return;
    lio_handles_reaped(&run->handles, e.index);
    lio_heap_remove(run, e.owner);
    lio_cancel_unlink(run, e.owner);
    lio_ready_push(run, e.owner);
}

/* Take the completions waiting, the completion queue's entries at most */
static void lio_take(lio_run_loop *run) {
    /* Not filled with zeros as it is declared, as -ftrivial-auto-var-init
     * would (configure): lio_ring_reap writes the first n entries, n its
     * count, and only those are read, so no byte that a write did not put
     * here is ever read or passed on. Its 1 KiB of zeros cost each pass
     * that takes completions about 15 ns, a tenth of an operation's whole
     * cost on a kernel of memory (S.5). */
    __attribute__((uninitialized)) lio_uring_cqe cqes[LIO_RUN_REAP];
    uint32_t taken = 0;
    while (taken < run->ring.cq_entries) {
        uint32_t n = lio_ring_reap(&run->ring, cqes, LIO_RUN_REAP);
        if (n == 0) break;
        for (uint32_t i = 0; i < n; i++) lio_deliver(run, &cqes[i]);
        taken += n;
    }
    run->counts.completions += taken;
}

/* A.9: as the run returns, the read of its eventfd, if it is in flight,
 * is cancelled and its completions reaped, both, for stop_ns at most, so
 * that the kernel holds nothing of the loop's memory nor of the eventfd
 * after; the completions of the tasks' operations that come meanwhile are
 * taken as a pass takes them. Where that cannot be, on a ring that failed,
 * whose kernel takes no enter, or past the bound, the read stays, to be
 * left ABANDONED with the tasks' (2.4), and the loop's memory, into which
 * it would write, and the eventfd stay for ever (rule 2). An enter that
 * fails here with an error no wait can pass is the ring's failure as one
 * of a pass is (lio_ring_failed), but with no task left to end: its errno
 * is kept, for lio_run's .error, so that the program is told of what
 * stays. */
static void lio_wake_cancel(lio_run_loop *run) {
    uint32_t index = run->wake_record;
    if (index == LIO_OPS_NIL) return;
    if (run->failed == 0 && lio_ops_record(&run->ops, index)->state == LIO_OP_IN_FLIGHT &&
        lio_run_stage(run, LIO_IORING_OP_ASYNC_CANCEL, -1, lio_ops_user_data(&run->ops, index), 0, 0,
                      lio_ops_cancel_user_data(&run->ops, index))) {
        lio_ops_cancelled(&run->ops, index);
        run->counts.cancels++;
        int64_t until = lio_clock(run);
        until = until > INT64_MAX - run->stop_ns ? INT64_MAX : until + run->stop_ns;
        while (run->wake_record != LIO_OPS_NIL) {
            int64_t now = lio_clock(run);
            if (now >= until) break;
            lc_sysret entered = lio_ring_wait(&run->ring, until - now);
            lio_take(run);
            if (entered < 0 && entered != -LC_ERR_INTR) {
                if (run->failed == 0) run->failed = (int32_t)-entered;
                break;
            }
        }
    }
    if (run->wake_record != LIO_OPS_NIL) run->wake_kept = true;
}

/* A.9: the eventfd out of the stopper, the stops in the middle of their
 * write waited for, and only then the eventfd closed, then the stopper let
 * go, its mark cleared (the protocol's comment, "A.9: stopping"). With the
 * read still in the kernel's hands (wake_kept), or a stop that stays in its
 * write past LIO_STOP_WRITE_WAIT_NS, the eventfd is left open for ever. */
static void lio_wake_close(lio_run_loop *run) {
    lio_stopper_unpublish(run->stopper);
    bool close = !run->wake_kept;
    if (close && lio_stopper_writing(run->stopper) > 0) {
        int64_t until = lio_clock(run) + LIO_STOP_WRITE_WAIT_NS, nap = LIO_STOP_NAP_FIRST_NS;
        while (lio_stopper_writing(run->stopper) > 0) {
            if (lio_clock(run) >= until) {
                close = false;
                break;
            }
            lio_ring_nap(&run->ring, nap);
            if (nap < LIO_STOP_NAP_MOST_NS) nap *= 2;
        }
    }
    if (close) lio_ring_close_file(&run->ring, run->wake_fd);
    run->handles.own_fd = -1;
    run->wake_fd = -1;
    lio_stopper_give_back(run->stopper);
}

static void lio_pass(lio_run_loop *run) {
    run->counts.passes++;

    /* A.9: a stop of the run's stopper, made since the last pass looked */
    if (run->stopper != NULL && !run->ending && lio_stopper_stopped(run->stopper)) lio_run_stopped(run);

    /* 1. Each task that is ready as the pass begins, once */
    uint32_t batch = run->ready_head;
    run->ready_head = run->ready_tail = NIL;
    while (batch != NIL) {
        uint32_t index = batch;
        batch = run->tasks[index].next;
        run->tasks[index].next = NIL;
        lio_task_run(run, index);
    }
    if (run->main_ended) return;

    /* A.6: a ring that failed takes no enter: what its completion queue
     * still holds is taken, and once no task is ready, which nothing could
     * change, or at the end's bound, the tasks left are given up */
    if (run->failed != 0) {
        lio_take(run);
        if (run->ready_head == NIL || lio_clock(run) >= run->end_by) run->gave_up = true;
        return;
    }
    /* A.6: the end's bound passed: the tasks left are given up */
    if (run->ending && lio_clock(run) >= run->end_by) {
        run->gave_up = true;
        return;
    }

    /* 2. The deadlines passed */
    if (run->heap_len > 0) lio_fire(run);

    /* 3. The cancels they and the tasks made */
    if (run->cancel_head != NIL) lio_stage_cancels(run);

    /* 4. The kernel, once: for nothing with a task ready, and not at all
     * when nothing is in flight or staged either; else until a completion,
     * or the nearest deadline. A.9: the read of the eventfd, armed here,
     * is no reason to enter with a task ready, as the next pass reads the
     * stop's mark; with none ready, it is a reason to wait, for a stop,
     * which can still make a task ready by cancelling it */
    lio_wake_arm(run);
    bool waking = run->wake_record != LIO_OPS_NIL;
    bool ready = run->ready_head != NIL;
    bool kernel = run->ring.in_flight > (waking ? 1u : 0u) || run->cancel_head != NIL;
    if (!kernel && ready) return;
    if (!kernel && run->heap_len == 0 && !run->ending && !waking)
        lc_panic("lightio: no task of the run is ready, and none waits for anything that could make one so");
    int64_t timeout = -1;
    if (ready) {
        timeout = 0;
    } else if (run->heap_len > 0) {
        int64_t first = run->tasks[run->heap[0]].deadline;
        timeout = first > run->now ? first - run->now : 0;
    }
    /* Cancels that could not be staged, the submission queue full and the
     * kernel refusing the enter that would make room: a wait bounded, so
     * that the next pass stages them, the enter having submitted what
     * filled the queue, rather than one that only their completions, not
     * yet asked for, could end */
    if (run->cancel_head != NIL && (timeout < 0 || timeout > LIO_RING_REFUSED_WAIT_NS))
        timeout = LIO_RING_REFUSED_WAIT_NS;
    /* A.6: and no later than the end's bound */
    if (run->ending && timeout != 0) {
        int64_t left = run->end_by > run->now ? run->end_by - run->now : 0;
        if (timeout < 0 || left < timeout) timeout = left;
    }
    lc_sysret entered = lio_ring_wait(&run->ring, timeout);

    /* 5. What completed */
    lio_take(run);

    /* A.6: an enter that failed with an error no wait passes, once the
     * completions it left are taken: the end begins, and no enter follows */
    if (entered < 0 && entered != -LC_ERR_INTR) lio_ring_failed(run, (int32_t)-entered);
}

/* ========================================================================
 * Public API
 * ======================================================================== */

/* Inside a run, by its ring's kernel, whose clock a simulated kernel
 * gives (V.1), and which must be readable; elsewhere, by the kernel's */
lio_deadline lio_now(void) {
    lio_run_loop *run = lio_this_run();
    return (lio_deadline){ run != NULL ? lio_clock(run) : lc_time_now_monotonic() };
}

lio_deadline lio_after_ns(int64_t nanoseconds) {
    int64_t now = lio_now().ns, at;
    if (__builtin_add_overflow(now, nanoseconds, &at)) return nanoseconds > 0 ? LIO_NO_DEADLINE : (lio_deadline){ 0 };
    return (lio_deadline){ at < 0 ? 0 : at };
}

lio_deadline lio_after_ms(int64_t milliseconds) {
    int64_t ns;
    if (__builtin_mul_overflow(milliseconds, (int64_t)1000000, &ns))
        return milliseconds > 0 ? LIO_NO_DEADLINE : (lio_deadline){ 0 };
    return lio_after_ns(ns);
}

lio_options lio_options_default(void) {
    return (lio_options){ .max_tasks = LIO_MAX_TASKS_DEFAULT, .default_stack = LIO_DEFAULT_STACK_DEFAULT,
                          .max_stack_bytes = LIO_MAX_STACK_BYTES_DEFAULT,
                          .max_handles = LIO_MAX_HANDLES_DEFAULT,
                          .max_connections = LIO_MAX_CONNECTIONS_DEFAULT, .max_per_peer = LIO_MAX_PER_PEER_DEFAULT,
                          .buffers = LIO_BUFFERS_DEFAULT, .buffer_size = LIO_BUFFER_SIZE_DEFAULT,
                          .kernel_workers = LIO_KERNEL_WORKERS_DEFAULT, .idle_ms = LIO_IDLE_LIMIT_DEFAULT_MS,
                          .grace_ms = LIO_GRACE_MS_DEFAULT, .stop_ms = LIO_STOP_MS_DEFAULT, .modules = 0 };
}

/* Whether `value` is in [low, high] */
static bool lio_within(uint64_t value, uint64_t low, uint64_t high) {
    return value >= low && value <= high;
}

/* Whether a time of the options in ms is in its range: 1 to `high`, or,
 * for the one bound that may be turned off, the idle limit's,
 * LIO_NO_IDLE_LIMIT */
static bool lio_ms_within(int64_t ms, int64_t high, bool may_be_off) {
    return (ms >= 1 && ms <= high) || (may_be_off && ms == LIO_NO_IDLE_LIMIT);
}

/* Whether each option is in its range, as <lightio/lightio.h> gives them
 * (A.10): every cap 1 or more and none past its limit, the default stack
 * a class, the times 1 ms or more, and modules known. 0 is out of every
 * range. */
static bool lio_options_valid(const lio_options *o) {
    int32_t cls = lio_class_of(o->default_stack);
    return lio_within(o->max_tasks, 1, LIO_MAX_TASKS_LIMIT) &&
           lio_within(o->max_stack_bytes, 1, LIO_MAX_STACK_BYTES_LIMIT) &&
           cls >= 0 && lio_class_bytes[cls] == o->default_stack &&
           lio_within(o->max_handles, 1, LIO_MAX_HANDLES_LIMIT) &&
           lio_within(o->max_connections, 1, LIO_MAX_CONNECTIONS_LIMIT) &&
           lio_within(o->max_per_peer, 1, LIO_MAX_PER_PEER_LIMIT) &&
           lio_within(o->buffers, 1, LIO_BUFFERS_LIMIT) &&
           lio_within(o->buffer_size, 1, LIO_BUFFER_SIZE_LIMIT) &&
           lio_within(o->kernel_workers, 1, LIO_KERNEL_WORKERS_LIMIT) &&
           lio_ms_within(o->idle_ms, LIO_IDLE_LIMIT_MAX_MS, true) &&
           lio_ms_within(o->grace_ms, LIO_GRACE_MS_LIMIT, false) &&
           lio_ms_within(o->stop_ms, LIO_STOP_MS_LIMIT, false) &&
           (o->modules & ~LIO_MODULES_KNOWN) == 0;
}

/* A.10: the sizes of a run's table and ring, for max_tasks, which is in
 * its range (the comment at LIO_RUN_OWN) */
typedef struct {
    uint32_t records, sq_entries, cq_entries;
} lio_run_size;

/* The least power of two at or above n, which is at most LIO_RUN_CQ_MAX */
static uint32_t lio_power_of_two(uint32_t n) {
    uint32_t p = 1;
    while (p < n) p *= 2;
    return p;
}

static lio_run_size lio_run_sizes(uint32_t max_tasks) {
    if (max_tasks < 1 || max_tasks > LIO_MAX_TASKS_LIMIT) lc_panic("lightio: a run sized for tasks out of range");
    uint32_t records = max_tasks + LIO_RUN_OWN;
    uint32_t sq = lio_power_of_two(records);
    return (lio_run_size){ .records = records, .sq_entries = sq < LIO_RUN_SQ_MAX ? sq : LIO_RUN_SQ_MAX,
                           .cq_entries = lio_power_of_two(2 * records) };
}

static uint64_t lio_run_serial;

/* Free what a run made, but its ring, which the caller closes */
static void lio_run_free(lio_run_loop *run) {
    if (run->heap) lc_heap_free(run->heap);
    if (run->tasks) lc_heap_free(run->tasks);
    lc_heap_free(run);
}

#ifndef NDEBUG
static void lio_say(const char *text) {
    lc_print_string(2, text, lc_string_length(text));
}

/* The report of a build without NDEBUG: the deepest stack of each class
 * the run used, to fd 2 */
static void lio_report_depths(const lio_run_loop *run) {
    lio_say("lightio: the deepest stack of each class of the run, in bytes:");
    for (int32_t c = 0; c < LIO_STACK_CLASSES; c++) {
        if (run->spawned_of[c] == 0) continue;
        lio_say(" ");
        lc_print_unsigned(2, lio_class_bytes[c] / 1024);
        lio_say(" KiB: ");
        lc_print_unsigned(2, run->counts.deepest[c]);
        lio_say(" of ");
        lc_print_unsigned(2, lio_class_bytes[c]);
        lio_say(",");
    }
    lio_say(" (debug builds)\n");
}
#endif

lc_result lio_run_on(const lio_ring_kernel *kernel, const lio_options *options, lio_task_fn main, void *arg) {
    if (lio_this_run() != NULL)
        lc_panic("lio_run: called from inside a task: a run inside a task would hold every other task of "
                 "its loop until it returned; a task spawns tasks instead");
    lio_options o = options != NULL ? *options : lio_options_default();
    if (!lio_options_valid(&o) || main == NULL) return lc_err(LC_ERR_INVAL);
    if (!lio_current_ready()) return lc_err(LC_ERR_AGAIN);

    /* The loop with the records of its table of operations, then its
     * tasks' records and its heap, each sized from max_tasks, whose limit
     * keeps every size here far from wrapping (A.10) */
    lio_run_size size = lio_run_sizes(o.max_tasks);
    size_t loop_bytes;
    if (__builtin_mul_overflow((size_t)size.records, sizeof(lio_op), &loop_bytes) ||
        __builtin_add_overflow(loop_bytes, sizeof(lio_run_loop), &loop_bytes))
        return lc_err(LC_ERR_NOMEM);
    lc_result_ptr made = lc_heap_allocate(loop_bytes);
    if (lc_ptr_is_err(made)) return lc_err(made.error);
    lio_run_loop *run = made.value;
    lc_bytes_fill(run, 0, sizeof *run);
    run->kind = LIO_RUN_KIND;
    size_t records, places;
    if (__builtin_mul_overflow((size_t)o.max_tasks, sizeof(lio_task), &records) ||
        __builtin_mul_overflow((size_t)o.max_tasks, sizeof(uint32_t), &places)) {
        lio_run_free(run);
        return lc_err(LC_ERR_NOMEM);
    }
    made = lc_heap_allocate(records);
    if (lc_ptr_is_ok(made)) run->tasks = made.value;
    made = lc_heap_allocate(places);
    if (lc_ptr_is_ok(made)) run->heap = made.value;
    if (run->tasks == NULL || run->heap == NULL) {
        lio_run_free(run);
        return lc_err(LC_ERR_NOMEM);
    }
    run->capacity = o.max_tasks;
    run->free_head = run->ready_head = run->ready_tail = run->current = NIL;
    run->cancel_head = run->cancel_tail = NIL;
    /* A class, 0 to LIO_STACK_CLASSES - 1: lio_options_valid found one */
    run->default_class = (uint32_t)lio_class_of(o.default_stack);
    run->max_stack_bytes = o.max_stack_bytes;
    size_t page = lc_runtime_page_size();
    run->guard = page > LIO_STACK_GUARD ? page : LIO_STACK_GUARD;
    lio_ops_init(&run->ops, run->op_records, size.records);

    /* The ring, of the sizes max_tasks gives, restricted to the core's
     * opcodes (with no module known, options.modules adds none), and this
     * thread's */
    int32_t error = lio_ring_setup(&run->ring, kernel, size.sq_entries, size.cq_entries, lio_run_ops);
    if (error != 0) {
        lio_run_free(run);
        return lc_err(error);
    }
    /* Its wait takes the nearest deadline as its timeout
     * (IORING_ENTER_EXT_ARG, Linux 5.11), as every kernel since 6.1 does;
     * and the clock must be readable, or no deadline could be kept */
    lc_timespec clock;
    lc_sysret read = lio_ring_clock(&run->ring, &clock);
    error = !(run->ring.features & LIO_IORING_FEAT_EXT_ARG) ? LC_ERR_OPNOTSUPP : read < 0 ? (int32_t)-read : 0;
    if (error == 0) error = lio_ring_enable(&run->ring);
    if (error != 0) {
        lio_ring_close(&run->ring);
        lio_run_free(run);
        return lc_err(error);
    }
    run->now = run->seen = clock.seconds * 1000000000LL + clock.nanoseconds;
    run->settled = run->last_fired = INT64_MIN;
    /* A.6: the grace and the end's bound, from lio_options (A.10),
     * validated to 1 .. LIO_GRACE_MS_LIMIT and LIO_STOP_MS_LIMIT */
    run->grace_ns = o.grace_ms * 1000000LL;
    run->stop_ns = o.stop_ms * 1000000LL;

    /* The run's cookie, which each open scope's check word mixes in: from
     * the ring's kernel, whose random bytes and clock a simulated kernel
     * gives (V.1), so that a run repeats from its seed; the address and
     * the count of runs mixed in, should the kernel give no random bytes */
    uint64_t random = 0;
    /* A.8: the run's one draw, which the handles' generations take too:
     * the run fails with its errno where none can be had (4.3) */
    error = lio_handles_random(&run->ring, &random);
    if (error != 0) {
        lio_ring_close(&run->ring);
        lio_run_free(run);
        return lc_err(error);
    }
    run->cookie = lio_mix(random ^ lio_mix((uint64_t)(uintptr_t)run ^ (uint64_t)run->now) ^
                          lio_mix(__atomic_add_fetch(&lio_run_serial, 1, __ATOMIC_RELAXED)));
    run->root.head = NIL;
    run->root.opener = NIL24;
    run->root.check = lio_check_word(run, &run->root);

    /* A.8: the table of handles, whose generations start at random, from
     * the run's draw above (4.3) */
    error = lio_handles_init(&run->handles, &run->ring, o.max_handles, run->ops.capacity, random);
    if (error != 0) {
        lio_ring_close(&run->ring);
        lio_run_free(run);
        return lc_err(error);
    }

    /* A.9: with a stopper, the eventfd a stop writes, which the run reads
     * through its ring, the loop's own (lio_adopt refuses it); where it
     * cannot be made, the run fails with eventfd2's errno, the stopper
     * untouched. Then the stopper taken, a panic if another run holds it,
     * and the eventfd published to it, which says whether a stop came
     * before: kept, it ends the run as soon as main is spawned. */
    run->wake_fd = -1;
    run->wake_record = LIO_OPS_NIL;
    bool stopped_before = false;
    if (o.stopper != NULL) {
        (void)lio_stopper_of(o.stopper, LIO_STOPPER_NOT_SET_UP("lio_run"));
        lc_sysret efd = lio_ring_event_fd(&run->ring);
        if (efd < 0) {
            lio_handles_end(&run->handles);
            lio_ring_close(&run->ring);
            lio_run_free(run);
            return lc_err((int32_t)-efd);
        }
        run->stopper = o.stopper;
        run->wake_fd = (int32_t)efd;
        run->handles.own_fd = run->wake_fd;
        lio_stopper_take(run->stopper, kernel);
        stopped_before = lio_stopper_publish(run->stopper, run->wake_fd);
    }

    /* The first task, then the passes until it ends, or, A.6, until the
     * run's end gives up the tasks left */
    void *outer = lio_current_get();
    lio_current_set(run);
    lc_result first = lio_spawn_in(run, &run->root, main, arg, (uint8_t)run->default_class);
    uint32_t given_up = 0;
    if (lc_is_ok(first)) {
        if (stopped_before) lio_run_stopped(run);   /* A.9: main runs cancelled */
        while (!run->main_ended && !run->gave_up) lio_pass(run);
        /* A.9: the read of the eventfd cancelled and reaped, or kept */
        lio_wake_cancel(run);
        if (run->gave_up) {
            /* A.6: never resumed; each stack stays mapped, as run_free
             * leaves it, and each record in flight ABANDONED, never freed
             * (2.4); a handle's fd with an operation in flight stays open,
             * as lio_handles_end leaves it, but shut down */
            given_up = run->live;
            (void)lio_ops_abandon(&run->ops);
            lio_shut_given_up(run);
        } else {
            if (run->live != 0) lc_panic("lightio: tasks outlived the run's first task");
            if (!run->wake_kept && (run->ring.in_flight != 0 || lio_ops_busy(&run->ops)))
                lc_panic("lightio: the run's tasks have ended with an operation of theirs still in flight");
            /* A.9: the read of the eventfd, which the kernel may still
             * complete into the loop's memory: ABANDONED, never freed */
            if (run->wake_kept) (void)lio_ops_abandon(&run->ops);
        }
    }
    lio_current_set(outer);
#ifndef NDEBUG
    if (lc_is_ok(first)) lio_report_depths(run);
#endif

    /* A.8: the fds of the handles still open are the loop's to close */
    lio_handles_end(&run->handles);
    /* A.9: the eventfd out of the stopper, closed once no stop writes it,
     * and the stopper let go, before lio_run returns */
    if (run->stopper != NULL) lio_wake_close(run);
    lio_ring_close(&run->ring);
    /* A.6: the errno of an enter that failed for good, in a pass or, A.9,
     * under the cancel of the eventfd's read, and the tasks given up,
     * before the run's memory goes; A.9: or the errno of the read of the
     * eventfd, which ended the run. The memory stays, for ever, where
     * that read's last completion could not be confirmed (rule 2) */
    int32_t failed = run->failed != 0 ? run->failed : run->wake_error;
    if (!run->wake_kept) lio_run_free(run);
    if (lc_is_err(first)) return first;
    return (lc_result){ .value = given_up, .error = failed };
}

lc_result lio_run(const lio_options *options, lio_task_fn main, void *arg) {
    return lio_run_on(&lio_ring_linux, options, main, arg);
}

void lio_scope_open(lio_scope *scope) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_scope_open"));
    if (scope == NULL) lc_panic("lio_scope_open: a NULL scope");
    lio_scope_state *s = (lio_scope_state *)scope;
    if (s->check == lio_check_word(run, s)) lc_panic("lio_scope_open: the scope is open already");
    lio_task *t = &run->tasks[run->current];
    *s = (lio_scope_state){ .check = lio_check_word(run, s), .outer = t->innermost, .head = NIL,
                            .opener = run->current | (t->cancelled ? SCOPE_CANCELLED : 0) };
    t->innermost = s;
}

static lc_result lio_spawn_at(lio_run_loop *run, lio_scope *scope, lio_task_fn fn, void *arg, size_t stack,
                              uintptr_t frame) {
    lio_scope_state *s = lio_scope_get(run, scope, frame, LIO_NOT_OPEN("lio_spawn"));
    int32_t cls = lio_class_of(stack);
    if (fn == NULL || cls < 0) return lc_err(LC_ERR_INVAL);
    if (s->opener & (SCOPE_CLOSING | SCOPE_CANCELLED)) return lc_err(LC_ERR_CANCELED);
    return lio_spawn_in(run, s, fn, arg, (uint8_t)cls);
}

lc_result lio_spawn_sized(lio_scope *scope, lio_task_fn fn, void *arg, size_t stack) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_spawn"));
    return lio_spawn_at(run, scope, fn, arg, stack, LIO_FRAME());
}

lc_result lio_spawn(lio_scope *scope, lio_task_fn fn, void *arg) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_spawn"));
    return lio_spawn_at(run, scope, fn, arg, lio_class_bytes[run->default_class], LIO_FRAME());
}

void lio_scope_cancel(lio_scope *scope) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_scope_cancel"));
    lio_cancel_scope(run, lio_scope_get(run, scope, LIO_FRAME(), LIO_NOT_OPEN("lio_scope_cancel")));
}

lc_result lio_scope_close(lio_scope *scope, lio_deadline by) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_scope_close"));
    lio_scope_state *s = lio_scope_get(run, scope, LIO_FRAME(), LIO_NOT_OPEN("lio_scope_close"));
    lio_task *t = &run->tasks[run->current];
    if ((s->opener & SCOPE_OPENER) != run->current)
        lc_panic("lio_scope_close: the scope was opened by another task: a scope is closed by the task "
                 "that opened it");
    if (t->innermost != s)
        lc_panic("lio_scope_close: not the scope its task opened last: scopes close in the reverse order "
                 "of their opening");
    s->opener |= SCOPE_CLOSING;
    if (s->count > 0) {
        int64_t deadline = by.ns;
        if (deadline != INT64_MAX && deadline <= lio_clock(run)) {
            lio_cancel_scope(run, s);
            deadline = INT64_MAX;
        }
        t->closing = s;
        t = lio_task_block(run, WAIT_SCOPE, deadline, false);
        t->closing = NULL;
    }
    uint32_t cancelled = s->cancelled;
    t->innermost = s->outer;
    *s = (lio_scope_state){ .check = 0, .head = NIL };
    if (cancelled > 0 || t->cancelled) return (lc_result){ .value = cancelled, .error = LC_ERR_CANCELED };
    return lc_ok(0);
}

lc_result lio_yield(void) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_yield"));
    lio_ready_push(run, run->current);
    lio_task_suspend(run);
    /* A.6: a cancelled task's yield lets the others run all the same, so
     * that the run keeps its thread, and gives LC_ERR_CANCELED but within
     * its grace */
    const lio_task *t = &run->tasks[run->current];
    if (!t->cancelled || (t->graced && lio_in_grace(run, t, lio_clock(run)))) return lc_ok(0);
    return lc_err(LC_ERR_CANCELED);
}

lc_result lio_sleep_until(lio_deadline by) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_sleep_until"));
    lio_task *t = &run->tasks[run->current];
    /* A.6: a cancelled task sleeps only within its grace, and until its
     * end at the latest, which gives LC_ERR_CANCELED */
    int64_t until = by.ns;
    bool by_grace = false;
    if (t->cancelled && !lio_may_wait(run, t, lio_clock(run), &until, &by_grace)) return lc_err(LC_ERR_CANCELED);
    if (by.ns != INT64_MAX && by.ns <= lio_clock(run)) return lc_ok(0);
    run->counts.sleeps++;
    t = lio_task_block(run, WAIT_SLEEP, until, by_grace);
    int32_t why = t->why;
    t->why = 0;
    return why != 0 ? lc_err(why) : lc_ok(0);
}

/* A.6: design.md, section 6; <lightio/lightio.h> says what it gives */
lc_result lio_grace(void) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_grace"));
    lio_task *t = &run->tasks[run->current];
    if (!t->cancelled) return lc_ok(0);
    /* Once; and not on a ring that failed, where no wait can run */
    if (t->graced || run->failed != 0) return lc_err(LC_ERR_CANCELED);
    int64_t now = lio_clock(run);
    t->graced = true;
    t->grace_end = now > INT64_MAX - run->grace_ns ? INT64_MAX : now + run->grace_ns;
    run->counts.graces++;
    return lc_ok(0);
}

/* ========================================================================
 * For the modules: a task's operation
 * ======================================================================== */

#define LIO_SECOND_OP "lightio: a task made a second operation while its first is in flight: a task waits for " \
                      "one thing at a time"
#define LIO_NO_RECORD "lightio: the run's table of operations has no record free, though it holds one for each " \
                      "task and the loop's own"

lc_result lio_task_wait_op(const lio_task_op *op, lio_deadline by) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("a wait for an operation"));
    uint32_t self = run->current;
    lio_task *t = &run->tasks[self];
    if (t->record != LIO_OPS_NIL) lc_panic(LIO_SECOND_OP);
    if (op->opcode >= 64 || !(lio_run_ops & LIO_RING_OP(op->opcode))) lc_panic(LIO_RUN_NOT_ALLOWED);
    /* A.8: an operation on a handle takes the fd of the handle, which must
     * be open: else LC_ERR_BADF, before any other error, and nothing is
     * staged (4.2) */
    int32_t fd = op->fd;
    uint32_t on = LIO_HANDLE_NIL;
    if (op->on_handle) {
        if (!lio_handles_find(&run->handles, op->handle, &on)) return lc_err(LC_ERR_BADF);
        fd = run->handles.slots[on].fd;
    }
    /* A cancelled task's wait fails at once (design.md, section 3), and so
     * does one whose deadline has passed by the run's last reading of the
     * clock: neither stages anything, so nothing was moved. A.6: but for a
     * cancelled task's within its grace, which bounds the wait */
    int64_t until = by.ns;
    bool by_grace = false;
    if (!lio_may_wait(run, t, run->now, &until, &by_grace)) return lc_err(LC_ERR_CANCELED);
    if (by.ns != INT64_MAX && by.ns <= run->now) return lc_err(LC_ERR_TIMEDOUT);

    lio_op_ask ask = { .kind = LIO_OP_TASK, .owner = self, .opcode = op->opcode, .shape = LIO_OP_ONCE,
                       .asked = op->asked, .deadline = by.ns };
    /* A.10: the table has a record for each task's one operation, and the
     * loop's own: none free is a defect of the run's (6.4) */
    uint32_t index = lio_ops_alloc(&run->ops, &ask);
    if (index == LIO_OPS_NIL) lc_panic(LIO_NO_RECORD);
    if (!lio_run_stage(run, op->opcode, fd, op->addr, op->len, op->op_flags,
                       lio_ops_user_data(&run->ops, index))) {
        lio_ops_free(&run->ops, index);
        return lc_err(LC_ERR_AGAIN);
    }
    lio_ops_submitted(&run->ops, index);
    t->record = index;
    run->counts.waits++;
    /* A.10: the cap on operations, which is max_tasks, reached */
    if (++run->task_ops == run->capacity) run->met.operations++;
    /* A.8: on the handle's list until its last completion is reaped */
    if (on != LIO_HANDLE_NIL) lio_handles_attach(&run->handles, on, index);

    /* Until its last completion, a cancel's included (2.1): one result */
    t = lio_task_block(run, WAIT_OP, until, by_grace);
    int32_t got = lio_ops_record(&run->ops, index)->result;
    int32_t why = t->why;
    lio_ops_free(&run->ops, index);
    run->task_ops--;
    t->record = LIO_OPS_NIL;
    t->why = 0;
    /* A.6, the EINTR rule (task.h): an -EINTR of an operation whose cancel
     * the loop staged is that cancel's cut, and the wait gives its reason */
    if (LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT && why != 0 && t->cut && got == -LC_ERR_INTR) {
        got = -LC_ERR_CANCELED;
        run->counts.eintr_cut++;
    }
    if (why != 0 && got == -LC_ERR_CANCELED) {
        if (why == LC_ERR_TIMEDOUT) run->counts.timed_out++;
        return (lc_result){ .value = 0, .error = why };
    }
    return got < 0 ? lc_err(-got) : lc_ok(got);
}

/* ========================================================================
 * For the table of handles (A.8; task.h says what each does)
 * ======================================================================== */

struct lio_handles *lio_run_handles(const char *misuse) {
    return &lio_running(misuse)->handles;
}

/* A close is a third reason to end an operation's wait early, beside a
 * deadline and a cancel of the task's scope, and takes their path: the
 * wait's deadline leaves the heap, its cancel goes on the run's list, which
 * the pass stages, keeping one it cannot stage for the next pass, and the
 * wait gives LC_ERR_BADF once the cancel has cut the operation (lio_end_wait,
 * lio_task_wait_op). The record must be the one its owner waits on: the
 * table attaches one as it is staged, and lets it go as its last
 * completion is reaped, before its owner is ready. */
bool lio_run_close_op(uint32_t record) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_close"));
    const lio_op *op = lio_ops_record(&run->ops, record);
    if (op->kind != LIO_OP_TASK || op->owner >= run->used) lc_panic(LIO_WRONG_OWNER);
    lio_task *t = &run->tasks[op->owner];
    if (t->state != TASK_WAITING || t->wait != WAIT_OP || t->record != record) lc_panic(LIO_WRONG_OWNER);
    if (t->why != 0) return false;
    lio_end_wait(run, op->owner, LC_ERR_BADF);
    return true;
}

/* ========================================================================
 * A.6: the end of a run, for A.9's stop and the tests (task.h)
 * ======================================================================== */

void lio_run_end_now(void) {
    lio_run_end(lio_running(LIO_OUTSIDE("the end of a run")));
}

/* ========================================================================
 * The counts of the caps (A.10)
 * ======================================================================== */

/* A copy of the run's counts: the handles' is their table's own */
lio_caps lio_caps_met(void) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_caps_met"));
    lio_caps met = run->met;
    met.handles = run->handles.counts.met_cap;
    return met;
}

/* ========================================================================
 * For the tests
 * ======================================================================== */

const lio_ring *lio_run_ring(void) {
    return &lio_running(LIO_OUTSIDE("lio_run_ring"))->ring;
}

lio_run_counts lio_run_counts_now(void) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_run_counts_now"));
    lio_run_counts c = run->counts;
    c.live = run->live;
    c.records_used = run->used;
    c.deadlines = run->heap_len;
    c.stack_bytes = run->stack_bytes;
    c.enters = run->ring.enters;
    c.last_fired = run->last_fired;
    return c;
}

lio_ops *lio_run_table(void) {
    return &lio_running(LIO_OUTSIDE("lio_run_table"))->ops;
}

uint32_t lio_task_index(void) {
    return lio_running(LIO_OUTSIDE("lio_task_index"))->current;
}

void lio_task_hold(uint32_t record) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_task_hold"));
    lio_task *t = &run->tasks[run->current];
    if (t->record != LIO_OPS_NIL) lc_panic(LIO_SECOND_OP);
    const lio_op *op = lio_ops_record(&run->ops, record);
    if (op->kind != LIO_OP_TASK || op->owner != run->current)
        lc_panic("lightio: a task held a record that is not its own");
    t->record = record;
}

uint32_t lio_task_let_go(void) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_task_let_go"));
    lio_task *t = &run->tasks[run->current];
    uint32_t record = t->record;
    t->record = LIO_OPS_NIL;
    return record;
}

void lio_task_stack(void **low, size_t *usable) {
    lio_run_loop *run = lio_running(LIO_OUTSIDE("lio_task_stack"));
    const lio_task *t = &run->tasks[run->current];
    *low = (uint8_t *)t->map + run->guard;
    *usable = t->map_size - run->guard;
}
