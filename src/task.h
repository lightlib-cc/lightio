/*
 * task.h — the tasks and scopes of lio_run, private to the library and its
 * tests.
 *
 * A run (src/task.c) holds, in one allocation of its own, its ring, its
 * table of operations, and the records of its tasks, max_tasks of them,
 * with the one heap of the deadlines of the tasks that wait: in
 * lio_scope_close, lio_sleep_until or an operation (lio_task_wait_op).
 * Nothing scans them:
 *
 *   - the ready tasks are on a list, in the order they became ready; a
 *     pass takes the list as it begins and runs each of those once, so
 *     that a task made ready meanwhile, as by lio_yield or lio_spawn, runs
 *     in the next pass;
 *   - the free records are on a list, and those never used yet past a
 *     mark, so that a spawn takes one, and an end gives one back, at once;
 *   - the tasks of a scope are on a list of the scope's, for its cancel;
 *   - the tasks waiting for a deadline are in a binary heap, the nearest
 *     first, equal ones in the order they came, which a pass looks at only
 *     while it is not empty, and whose first deadline is the timeout of
 *     the pass's wait in the kernel (IORING_ENTER_EXT_ARG);
 *   - the tasks whose operation is to be cancelled, by its deadline or
 *     their scope's cancel, are on a list until the pass stages each
 *     cancel.
 *
 * A task's stack is of a class, 16 KiB to 1 MiB, mapped above a guard of
 * 64 KiB as the task is spawned, and unmapped as it ends: nothing of the
 * kernel's can name it then, as a task's operation has had its last
 * completion reaped before the task goes on (2.1, 2.3 below). In a build without NDEBUG, as debug, ubsan and faultinject, the
 * depth each stack reached is measured as its task ends, by the lowest
 * word of the stack that is not 0, as a stack is all 0 when mapped, and
 * the run prints the deepest of each class as it returns.
 *
 * The switch is lightc's lc_coroutine_switch, through one function of
 * task.c's, lio_task_switch, where the stacks can be announced to a
 * sanitizer, as V.1 does.
 */

#ifndef LIGHTIO_SRC_TASK_H
#define LIGHTIO_SRC_TASK_H

#include <lightio/lightio.h>
#include "ring.h"
#include "ops.h"

/* The ops a run's ring allows, the core's own: a cancel, and the read of
 * an eventfd (design.md, section 4, after rule 8). */
extern const uint64_t lio_run_ops;

/* lio_run on `kernel`, through the ring's seam, as a test runs it */
[[nodiscard]] lc_result lio_run_on(const lio_ring_kernel *kernel, const lio_options *options, lio_task_fn main,
                                   void *arg);

/* The four classes, by index, smallest first */
#define LIO_STACK_CLASSES 4

/* What a run has done, for its tests: read from inside one of its tasks.
 *   passes        the passes of the loop
 *   ran           the tasks a pass has switched into, over all passes
 *   spawned,ended tasks spawned, the first included, and tasks ended
 *   live          tasks alive now
 *   most_live     the most alive at once
 *   records_used  the records of the table ever taken, its mark
 *   stack_bytes   usable bytes of the stacks of the tasks alive
 *   mapped_bytes  bytes mapped for them, guards included
 *   deepest       by class, the deepest a stack of the class went, of the
 *                 tasks ended; 0 in a build with NDEBUG, which measures
 *                 none
 *   enters        the ring's enters
 *   deadlines     tasks in the heap of deadlines
 *   fired         deadlines fired: sleeps', scope closes' and operations'
 *   last_fired    the last deadline fired, INT64_MIN before the first;
 *                 a pass that would fire one before it stops the program
 *   sleeps        lio_sleep_until calls that waited
 *   waits         operations of tasks submitted (lio_task_wait_op)
 *   cancels       cancels staged, IORING_OP_ASYNC_CANCEL
 *   timed_out     operations whose result was their deadline's
 *   completions   completions reaped
 * A.6's:
 *   graces        graces granted (lio_grace)
 *   grace_ended   waits whose deadline was their grace's end, which ended
 *                 them, LC_ERR_CANCELED
 *   eintr_cut     operations whose -EINTR, after a cancel of the loop's,
 *                 the EINTR rule took as the cancel's cut (below)
 * A.9's:
 *   wakes         reads of the run's eventfd completed (lio_stop's wake)
 *   stops         1 once a stop of the run's stopper began its end, else 0 */
typedef struct {
    uint64_t passes;
    uint64_t ran;
    uint64_t spawned;
    uint64_t ended;
    uint32_t live;
    uint32_t most_live;
    uint32_t records_used;
    uint32_t deadlines;
    uint64_t stack_bytes;
    uint64_t mapped_bytes;
    uint64_t deepest[LIO_STACK_CLASSES];
    uint64_t enters;
    uint64_t fired;
    int64_t  last_fired;
    uint64_t sleeps;
    uint64_t waits;
    uint64_t cancels;
    uint64_t timed_out;
    uint64_t completions;
    /* A.6 */
    uint64_t graces;
    uint64_t grace_ended;
    uint64_t eintr_cut;
    /* A.9 */
    uint64_t wakes;
    uint64_t stops;
} lio_run_counts;

/* The running loop's counts: from inside a task, else a panic */
lio_run_counts lio_run_counts_now(void);

/* The calling task's stack: the lowest usable byte, and how many there
 * are; the guard is the LIO_STACK_GUARD bytes below. From inside a task. */
void lio_task_stack(void **low, size_t *usable);

/* The record a task holds, of the run's table of operations, for its one
 * operation in flight (design.md, sections 1 and 4): for the modules, from
 * A.6 on, and the tests, from inside a task. The checks that rest on it:
 *   - 6.4: a task holds one record at most; a second is a panic;
 *   - 2.1: a task holding one is resumed only once that record is DONE,
 *     with no completion due, its own nor a cancel's; else a panic;
 *   - 2.3: a task that ends holding one panics, before its stack is
 *     unmapped, which then never is.
 * lio_run_table is the run's table; lio_task_index the calling task's
 * index, a record's owner; lio_task_hold gives the calling task `record`,
 * which must be of kind LIO_OP_TASK and owned by it; lio_task_let_go takes
 * it back, once its owner has taken its result, and gives its index. */
lio_ops *lio_run_table(void);
uint32_t lio_task_index(void);
void lio_task_hold(uint32_t record);
uint32_t lio_task_let_go(void);

/* An operation of a task's, for the modules (A.6 on) and the tests: its
 * opcode, which the run's ring must allow (lio_run_ops), the fields of
 * its SQE, and the largest count its result may give (lio_op_ask). */
typedef struct {
    uint8_t  opcode;
    int32_t  fd;
    uint64_t addr;
    uint32_t len;
    uint32_t op_flags;
    uint32_t asked;
    /* A.8: with on_handle, the operation is on `handle`, whose fd it takes,
     * and fd is not read (rule 4) */
    bool       on_handle;
    lio_handle handle;
} lio_task_op;

/* Submit `op` for the calling task, and wait for it until `by`: the task
 * holds the record of a table's (6.4), and resumes once the record's last
 * completion, a cancel's included, has been reaped (2.1). One result
 * (design.md, invariant 5.3): the kernel's, a count or LC_ERR_*, when the
 * operation completed on its own, though its deadline or a cancel came
 * too; LC_ERR_TIMEDOUT when its deadline cancelled it, LC_ERR_CANCELED
 * when its scope's cancel did, each with nothing moved (value 0). At
 * once, with nothing staged: LC_ERR_CANCELED for a cancelled task,
 * LC_ERR_TIMEDOUT for a deadline the run's clock has passed, LC_ERR_AGAIN
 * with no room in the submission queue, as when the kernel will not take
 * what is staged. A.10: the table has a record for each task's one
 * operation, so none free stops the program. The memory `op` names must
 * outlive the call, as a frame of the calling task's does. */
[[nodiscard]] lc_result lio_task_wait_op(const lio_task_op *op, lio_deadline by);

/* A.8: an operation on a handle (op->on_handle), the shape of the modules'
 * calls (N.3, F.2, O.1): a handle that is not open gives LC_ERR_BADF at
 * once, with nothing staged (invariant 4.2), before the errors above; one
 * that is open has the operation on its list (src/handle.h) from its stage
 * until its last completion is reaped, so that lio_close cancels it, and
 * closes the fd only after (2.5). A wait the close so ended gives
 * LC_ERR_BADF, with nothing moved, as the other reasons give theirs: the
 * kernel's result when the operation completed on its own, and the first
 * reason when two came. */

/* A.8: the running loop's table of handles (src/handle.h), for handle.c's
 * calls, which give `misuse` to lc_panic outside a task of a running loop */
struct lio_handles *lio_run_handles(const char *misuse);

/* A.8: lio_close's end of the wait of the task whose operation is `record`,
 * on the handle it closes: as a deadline's, through the run's one list of
 * cancels, which the pass stages (design.md, section 6). True when the
 * close ended it; false when a deadline or a cancel of its scope had
 * already, whose reason it keeps. A record whose owner does not wait on it
 * stops the program. */
bool lio_run_close_op(uint32_t record);

/* A.6: a cancelled task's wait (lio_task_wait_op, lio_sleep_until,
 * lio_yield) fails at once with LC_ERR_CANCELED, but within its grace
 * (lio_grace): then it runs, until the earlier of its deadline and the
 * grace's end, which ends it with LC_ERR_CANCELED, its cancel cut once
 * reaped, as a deadline ends one with LC_ERR_TIMEDOUT.
 *
 * The EINTR rule, a decision put to the maintainer (A.8's open question):
 * when a cancel finds its operation running in a kernel worker, Linux
 * answers the cancel -EALREADY and interrupts the worker, and the
 * operation then ends with -EINTR. 1: an -EINTR of an operation whose
 * cancel the loop staged counts as the cancel's cut, so the wait gives its
 * reason, LC_ERR_CANCELED, LC_ERR_TIMEDOUT or LC_ERR_BADF, with nothing
 * moved; an -EINTR with no cancel of the loop's stays LC_ERR_INTR. 0: every
 * -EINTR stays LC_ERR_INTR. The suites and the simulator's model read it
 * too, so that the other answer is this one line. */
#define LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT 1

/* A.6: begin the end of the calling task's run, as a stop does (A.9):
 * every task of the run cancelled, the calling one too, and those not
 * ended within the run's stop bound given up (src/task.c, the comment at
 * the top), lio_run then giving their number in .value. It returns at
 * once; a second call does nothing more, nor does a stop after it. From a
 * task of the running loop, else a panic. A stop takes the same path
 * (src/task.c, "A.9: stopping"), from any thread, through the stopper. */
void lio_run_end_now(void);

/* A.9: the stopper's protocol, in its steps (src/task.c, "A.9: stopping",
 * says it whole, and why no stop writes into a closed fd), for lio_stop
 * and lio_run, and for the tests and the simulator, which run the steps of
 * a stop on "another thread" between those of a run, in every order.
 *
 * A stop: lio_stop_enter marks the stop, and when a run's eventfd is in
 * the stopper, and this is the stop that marked it, counts the stop as in
 * its write and gives the fd and the kernel to write it through, true;
 * lio_stop_write writes it; lio_stop_leave counts the stop out. lio_stop
 * is the three, the last two only after a true. Each panics with a
 * stopper not set up with LIO_STOPPER_INIT, and lio_stop_enter with a
 * copy of a stopper a run holds.
 *
 * A run: lio_stopper_take takes the stopper, with the kernel its stops
 * are to write through, panicking where another run holds it;
 * lio_stopper_publish puts the run's eventfd in it, and says whether a
 * stop was made already; lio_stopper_stopped says whether one has been;
 * lio_stopper_unpublish takes the eventfd out; lio_stopper_writing gives
 * how many stops are in their write; lio_stopper_give_back clears the
 * stop and lets the stopper go, for the next run. */
typedef struct {
    int32_t                fd;
    const lio_ring_kernel *kernel;
} lio_stop_window;

bool lio_stop_enter(lio_stopper *stopper, lio_stop_window *window);
void lio_stop_write(const lio_stop_window *window);
void lio_stop_leave(lio_stopper *stopper);
void lio_stopper_take(lio_stopper *stopper, const lio_ring_kernel *kernel);
bool lio_stopper_publish(lio_stopper *stopper, int32_t fd);
bool lio_stopper_stopped(const lio_stopper *stopper);
void lio_stopper_unpublish(lio_stopper *stopper);
uint32_t lio_stopper_writing(const lio_stopper *stopper);
void lio_stopper_give_back(lio_stopper *stopper);

/* A.9: how long the end of a run waits for a stop in the middle of its
 * write before it leaves the eventfd open rather than close it under the
 * write, in ns, and the first and the longest nap of that wait */
#define LIO_STOP_WRITE_WAIT_NS 1000000000LL
#define LIO_STOP_NAP_FIRST_NS  10000LL
#define LIO_STOP_NAP_MOST_NS   1000000LL

/* lightio.c's: the key of each thread's current loop, made once, which
 * the 0.1.x loop and the run share. lio_current_ready makes it, and is
 * false when it cannot be made. The value under it is a lio_loop * while
 * a 0.1.x run goes on the thread, and the run's own while lio_run goes;
 * each starts with a word that says which (task.c's LIO_RUN_KIND). */
bool lio_current_ready(void);
void *lio_current_get(void);
void lio_current_set(void *value);

/* A.10: the running loop's ring, for the tests: its queues' entries, as
 * the run's max_tasks sized them (src/task.c, lio_run_sizes). From inside
 * a task. */
const lio_ring *lio_run_ring(void);

#endif /* LIGHTIO_SRC_TASK_H */
