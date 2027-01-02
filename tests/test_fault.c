/*
 * test_fault.c — V.3: each system call lio_run makes, and each completion
 * of each kind of operation it has in flight, fails in turn, with each
 * error that matters; and after each, nothing is leaked and nothing spins.
 *
 * A failure is given in one of three ways:
 *   - on a kernel of the suite's own under the ring's seam (src/ring.h),
 *     in every mode and with no io_uring: its set-up, each io_uring_register
 *     call and each mapping of the ring fail as it is told; each enter
 *     fails, the nth or from the nth on, with each errno; or it refuses to
 *     submit, as Linux does when it cannot allocate a request; and each
 *     completion is the one it is told: a read's, each errno and a short
 *     count, a cancel's (-ENOENT, -EALREADY and the cut, an errno), and the
 *     read of the run's eventfd's (A.9). What lightc's fault rules cannot
 *     reach, a completion's res, is given only here, and in V.1's
 *     simulated kernel (tests/sim/);
 *   - with lightc's fault rules (<lightc/fault.h>), in the faultinject
 *     build: the nth call of each system call the run makes, for every n
 *     the scenario reaches, with each errno, on the suite's kernel (the
 *     calls beside the ring: mmap, mprotect, munmap, getrandom, eventfd2,
 *     fcntl, close) and on Linux (those and io_uring_setup, _register,
 *     _enter, madvise and clock_gettime). Each case runs in a child of its
 *     own, whose fds and mappings are counted as it ends;
 *   - with a seccomp filter on Linux: lightc's tests/uring_fault.h, which
 *     fails each enter that submits a full queue and waits for nothing
 *     with EAGAIN, as Linux under memory pressure does, and a filter of
 *     the suite's that fails every enter that submits anything, so; and
 *     the errors Linux itself gives a read (EBADF, EISDIR, EINVAL,
 *     EFAULT, the end of the stream, a short count, ECANCELED).
 *
 * The scenarios cover the core: a run made and ended at once; tasks in
 * scopes, nested, with yields and sleeps; a read with a deadline that
 * passes and one that completes; a scope cancelled under a task that then
 * gives back its lock, its memory and its handle; a handle closed under a
 * read; tasks and handles at their caps (A.10) and back below; and, with a
 * stopper, a stop from another thread (A.9).
 *
 * After each failure the suite checks:
 *   - the documented result reached the caller: lio_run's .error is 0, the
 *     injected errno where the call that failed is one whose errno the
 *     header says it gives (set-up, restrictions, the enable, a mapping,
 *     getrandom, the eventfd, main's stack, an enter that failed for good),
 *     or LC_ERR_OPNOTSUPP or LC_ERR_NOMEM where it says so; each task's
 *     result is its own (the count read, LC_ERR_TIMEDOUT, LC_ERR_BADF,
 *     LC_ERR_CANCELED), or LC_ERR_CANCELED as the run ends on a ring that
 *     failed, or the injected errno from lio_spawn or lio_adopt;
 *   - no task is left: every task spawned has ended, but those lio_run's
 *     .value counts as given up, and only an enter that failed for good
 *     gives any up;
 *   - no fd is left: the process's fds are those it had, but the fd of a
 *     handle whose task was given up with its read in flight (2.4), the
 *     run's eventfd, with its memory, where an enter that failed for good
 *     left the eventfd's read in the kernel's hands (rule 2), and those
 *     whose close(2) the fault itself withheld; and a run that keeps its
 *     eventfd says so: lio_run's .error is that enter's errno, whether it
 *     failed in a pass or, main ended, under the cancel of the read;
 *   - no mapping is left: each task's stack that ended is unmapped and
 *     each given up stays mapped (2.4); the ring's mappings are gone; and
 *     the process's mapped pages, counted from /proc/self/maps once
 *     lightc's heap has given back its cache, grow by the stacks given up
 *     and nothing more, but those whose munmap(2) the fault withheld;
 *   - nothing spins: the run's io_uring_enter calls, counted under the
 *     ring's seam, stay within a bound of those of the same scenario
 *     without the failure, and a child runs under a watchdog too.
 *
 * The suite's own kernel's calls beside the ring are Linux's (the clock,
 * getrandom, the eventfd, close), so lightc's fault rules reach them on it
 * too, as they reach Linux's ring on Linux.
 */

#define TEST_TIMEOUT_MS 120000
#include "test.h"
#include "uring_fault.h"   /* refuse_flushes_of, in_child, uring_fault_works, the filter's parts */
#include "../src/ops.h"
#include "../src/ring.h"
#include "../src/task.h"
#include <lightio/lightio.h>
#include <lightc/assert.h>
#include <lightc/event.h>
#include <lightc/fault.h>
#include <lightc/heap.h>
#include <lightc/memory.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static void say_number(const char *text, int64_t n) {
    say(text);
    lc_print_signed(TEST_FD, n);
}

/* ========================================================================
 * Measures: fds, mappings
 * ======================================================================== */

#define FD_SCAN 4096

/* Whether fd is open in this process */
static bool fd_open(int32_t fd) {
    return fd >= 0 && lc_kernel_fcntl(fd, F_GETFD, 0) >= 0;
}

/* The fds the process has open, of the first FD_SCAN */
static uint32_t open_fds(void) {
    uint32_t n = 0;
    for (int32_t fd = 0; fd < FD_SCAN; fd++) n += fd_open(fd);
    return n;
}

#define MAP_FIXED_NOREPLACE_FLAG 0x100000   /* <linux/mman.h>, Linux 4.17 */

/* Whether the page of `at` is mapped: MAP_FIXED_NOREPLACE maps a page
 * there only where none is */
static bool page_mapped(uintptr_t at) {
    size_t page = lc_runtime_page_size();
    void *base = (void *)(at & ~(uintptr_t)(page - 1));
    void *got = lc_kernel_map_memory(base, page, PROT_READ | PROT_WRITE,
                                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE_FLAG, -1, 0);
    if (got == MAP_FAILED) return true;
    lc_kernel_unmap_memory(got, page);
    return got != base;
}

static uint64_t read_hex(const char *text, size_t *at, size_t len) {
    uint64_t n = 0;
    for (; *at < len; (*at)++) {
        char c = text[*at];
        if (c >= '0' && c <= '9') n = n * 16 + (uint64_t)(c - '0');
        else if (c >= 'a' && c <= 'f') n = n * 16 + (uint64_t)(c - 'a' + 10);
        else break;
    }
    if (*at < len) (*at)++;
    return n;
}

/* The pages the process has mapped, from /proc/self/maps, once lightc's
 * heap has given back what it keeps for reuse; 0 if the file cannot be
 * read */
static uint64_t mapped_pages(void) {
    static char buf[1 << 17];
    (void)lc_heap_collect();
    (void)lc_heap_trim(0);
    size_t len = 0;
    lc_sysret fd = lc_kernel_open_file("/proc/self/maps", O_RDONLY | O_CLOEXEC, 0);
    if (fd < 0) return 0;
    for (;;) {
        lc_sysret n = lc_kernel_read_bytes((int32_t)fd, buf + len, sizeof buf - len);
        if (n <= 0) break;
        len += (size_t)n;
    }
    lc_kernel_close_file((int32_t)fd);
    if (len >= sizeof buf) return 0;
    uint64_t bytes = 0;
    for (size_t at = 0; at < len;) {
        uint64_t start = read_hex(buf, &at, len), end = read_hex(buf, &at, len);
        bytes += end - start;
        while (at < len && buf[at] != '\n') at++;
        at++;
    }
    return bytes / lc_runtime_page_size();
}

/* The suite's kernel, under the ring's seam: tests/regress/lio-fault-kernel.h */
#include "regress/lio-fault-kernel.h"

/* ========================================================================
 * Counting the enters of a run on any kernel: a table that is the kernel's
 * own, but for its two enters, which count, and exit with SPIN_EXIT past
 * the cap
 * ======================================================================== */

static const lio_ring_kernel *counted_base;
static lio_ring_kernel counted;
static uint64_t counted_enters, counted_cap;

static void counted_check(void) {
    if (++counted_enters <= counted_cap) return;
    say("\n  the run spins, past ");
    lc_print_unsigned(TEST_FD, counted_cap);
    say(" enters\n");
    lc_kernel_exit(SPIN_EXIT);
}

static lc_sysret counted_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    counted_check();
    return counted_base->enter(fd, to_submit, min_complete, flags);
}

static lc_sysret counted_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                     const lio_timespec *timeout) {
    counted_check();
    return counted_base->enter_timed(fd, to_submit, min_complete, flags, timeout);
}

/* The table that counts the enters of `base`, from 0, up to `cap` */
static const lio_ring_kernel *counting(const lio_ring_kernel *base, uint64_t cap) {
    counted_base = base;
    counted = *base;
    counted.enter = counted_enter;
    counted.enter_timed = base->enter_timed != NULL ? counted_enter_timed : NULL;
    counted_enters = 0;
    counted_cap = cap;
    return &counted;
}

/* ========================================================================
 * The scenarios, on any kernel
 *
 * Each task notes itself as it begins (where its stack is, and how large)
 * and as it ends, and whether it waits on an operation, and on which fd,
 * so that after the run the suite can tell what lio_run's .value counts,
 * which stacks must be gone and which must stay, and which fds.
 * ======================================================================== */

#define SC_TASKS    64
#define SC_PIPES    16
#define SC_NONE     (-9999)   /* a result no task gave: it did not get that far */
#define CORE_TASKS  24        /* the core scenario's max_tasks */
#define CORE_HANDLES 10       /* and its max_handles */
#define SC_RUN_PAGES 1024     /* the most pages of a run's memory, kept with the read of its eventfd */
#define SC_BLOCK_PAGES 4      /* the most pages lightc's heap keeps for one block of 4 KiB */

enum { PIPE_TIMED, PIPE_DATA, PIPE_CLOSED, PIPE_CANCELLED, PIPE_SPARE, PIPE_EXTRA };   /* the extra ones last */

static struct {
    /* the pipes, made before the run: the read ends are adopted, the write
     * ends the suite's */
    int32_t  pipes[SC_PIPES][2];
    uint32_t pipe_count;
    bool     adopted[SC_PIPES];
    /* the tasks */
    uint32_t  tasks;                      /* those that began */
    uint32_t  spawned;                    /* spawns that succeeded, main's included */
    uintptr_t stack[SC_TASKS];
    uint64_t  stack_pages[SC_TASKS];
    bool      ended[SC_TASKS];
    bool      in_op[SC_TASKS];
    int32_t   op_fd[SC_TASKS];
    bool      main_ran;
    uintptr_t queues;                     /* the ring's mapping of its queues */
    int32_t   wake_fd;                    /* A.9: the run's eventfd, with a stopper; else -1 */
    /* what the fault may make a call give */
    int32_t   injected;
    /* the results */
    int32_t   sleep_r, timed_r, timed_close_r, data_r, data_close_r, closed_r, close_r, cancelled_r,
              cancel_close_r, cancelled_handle_r, waiter_r, stop_sleep_r, main_close_r;
    int64_t   data_n;
    int64_t   cancel_close_n;
    uint32_t  spawn_refused, spawn_cancelled, spawn_failed, adopt_failed, handles_met, recovered;
    uint32_t  limits_spawns;
    bool      limits_done;                /* t_limits ran to its end */
    int32_t   locks, blocks;
    uint32_t  unexpected;                 /* a result no rule allows, noted where it came */
    int64_t   given_up;                   /* lio_run's .value */
    uint64_t  enters;                     /* the run's, under the seam */
} sc;

static lio_stopper sc_stopper = LIO_STOPPER_INIT;
static _Atomic(bool) sc_stop_go, sc_stop_done;

static void sc_unexpected(const char *what, int64_t got) {
    say_number("\n  unexpected: ", got);
    say(" from ");
    say(what);
    say("\n");
    sc.unexpected++;
}

/* Make the scene's pipes, `count` of them, the first PIPE_DATA's holding
 * three bytes */
static void sc_reset(uint32_t count) {
    lc_bytes_fill(&sc, 0, sizeof sc);
    int32_t *results[] = { &sc.sleep_r, &sc.timed_r, &sc.timed_close_r, &sc.data_r, &sc.data_close_r,
                           &sc.closed_r, &sc.close_r, &sc.cancelled_r, &sc.cancel_close_r,
                           &sc.cancelled_handle_r, &sc.waiter_r, &sc.stop_sleep_r, &sc.main_close_r };
    for (size_t i = 0; i < sizeof results / sizeof results[0]; i++) *results[i] = SC_NONE;
    sc.data_n = sc.cancel_close_n = SC_NONE;
    sc.wake_fd = -1;
    for (uint32_t i = 0; i < count; i++) {
        if (lc_kernel_create_pipe(sc.pipes[i], O_CLOEXEC) != 0) lc_panic("test_fault: no pipe");
        sc.pipe_count++;
    }
    if (count > PIPE_DATA && lc_kernel_write_bytes(sc.pipes[PIPE_DATA][1], "abc", 3) != 3)
        lc_panic("test_fault: the data pipe takes no bytes");
    lio_stopper fresh = LIO_STOPPER_INIT;
    sc_stopper = fresh;
    atomic_store(&sc_stop_go, false);
    atomic_store(&sc_stop_done, false);
}

/* What the first task notes of its run: the ring's queues, and, A.9, the
 * eventfd, whose number + 1 the stopper holds in its second word once the
 * run has published it, before main runs */
static void sc_note_run(void) {
    sc.queues = (uintptr_t)lio_run_ring()->queues;
    if (sc_stopper.opaque[1] != 0) sc.wake_fd = (int32_t)(sc_stopper.opaque[1] & 0xFFFFFFFFu) - 1;
}

static uint32_t task_begin(void) {
    if (sc.tasks == SC_TASKS) lc_panic("test_fault: more tasks than the scene notes");
    uint32_t me = sc.tasks++;
    void *low;
    size_t usable;
    lio_task_stack(&low, &usable);
    size_t page = lc_runtime_page_size();
    size_t guard = page > LIO_STACK_GUARD ? page : LIO_STACK_GUARD;
    sc.stack[me] = (uintptr_t)low;
    sc.stack_pages[me] = (usable + guard) / page;
    sc.op_fd[me] = -1;
    return me;
}

static void task_end(uint32_t me) {
    sc.ended[me] = true;
}

/* Spawn fn into scope; a refusal at the cap, or the injected errno, is
 * counted, and any other error is unexpected. Whether it was spawned. */
static bool sc_spawn(lio_scope *scope, lio_task_fn fn, void *arg) {
    lc_result r = lio_spawn(scope, fn, arg);
    if (r.error == 0) {
        sc.spawned++;
        return true;
    }
    if (r.error == LC_ERR_AGAIN) sc.spawn_refused++;
    else if (r.error == LC_ERR_CANCELED) sc.spawn_cancelled++;
    else if (r.error == sc.injected) sc.spawn_failed++;
    else sc_unexpected("lio_spawn", r.error);
    return false;
}

/* Adopt the read end of pipe i: the handle, or the all-zero one, the
 * refusal at the cap or the injected errno counted */
static lio_handle sc_adopt(uint32_t i) {
    lio_handle_result h = lio_adopt(sc.pipes[i][0]);
    if (h.error == 0) {
        sc.adopted[i] = true;
        return h.value;
    }
    if (h.error == LC_ERR_MFILE) sc.handles_met++;
    else if (h.error == sc.injected) sc.adopt_failed++;
    else sc_unexpected("lio_adopt", h.error);
    return (lio_handle){ 0 };
}

/* A read of up to len bytes on handle h, which names pipe i's read end,
 * until `by`, noted as the task's wait */
static lc_result sc_read(uint32_t me, lio_handle h, uint32_t i, void *buf, uint32_t len, lio_deadline by) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = len, .asked = len,
                       .on_handle = true, .handle = h };
    sc.op_fd[me] = sc.pipes[i][0];
    sc.in_op[me] = true;
    lc_result r = lio_task_wait_op(&op, by);
    sc.in_op[me] = false;
    return r;
}

/* Yield until *flag, or a bound of yields; whether it became so */
static bool yield_until(const bool *flag) {
    for (int32_t i = 0; i < 200 && !*flag; i++) (void)lio_yield();
    return *flag;
}

/* --- The core scenario's tasks --- */

static void t_sleeper(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    sc.sleep_r = lio_sleep_until(lio_after_ms(2)).error;
    task_end(me);
}

static void t_timed(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    lio_handle h = sc_adopt(PIPE_TIMED);
    if (h.bits != 0) {
        char buf[16];
        sc.timed_r = sc_read(me, h, PIPE_TIMED, buf, sizeof buf, lio_after_ms(5)).error;
        sc.timed_close_r = lio_close(h).error;
    }
    task_end(me);
}

static void t_data(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    lio_handle h = sc_adopt(PIPE_DATA);
    if (h.bits != 0) {
        char buf[64];
        lc_result r = sc_read(me, h, PIPE_DATA, buf, sizeof buf, LIO_NO_DEADLINE);
        sc.data_r = r.error;
        sc.data_n = r.value;
        sc.data_close_r = lio_close(h).error;
    }
    task_end(me);
}

static bool closed_reader_waits;

static void t_closed_reader(void *arg) {
    uint32_t me = task_begin();
    char buf[16];
    closed_reader_waits = true;
    sc.closed_r = sc_read(me, *(lio_handle *)arg, PIPE_CLOSED, buf, sizeof buf, LIO_NO_DEADLINE).error;
    task_end(me);
}

static void t_closer(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    closed_reader_waits = false;
    lio_handle h = sc_adopt(PIPE_CLOSED);
    if (h.bits != 0) {
        lio_scope scope;
        lio_scope_open(&scope);
        if (sc_spawn(&scope, t_closed_reader, &h)) (void)yield_until(&closed_reader_waits);
        (void)lio_yield();
        sc.close_r = lio_close(h).error;
        (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    }
    task_end(me);
}

static bool cancelled_reader_waits;

static void t_cancelled_reader(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    sc.locks++;
    lc_result_ptr block = lc_heap_allocate(4096);
    if (lc_ptr_is_ok(block)) sc.blocks++;
    lio_handle h = sc_adopt(PIPE_CANCELLED);
    if (h.bits != 0) {
        char buf[16];
        cancelled_reader_waits = true;
        sc.cancelled_r = sc_read(me, h, PIPE_CANCELLED, buf, sizeof buf, LIO_NO_DEADLINE).error;
        sc.cancelled_handle_r = lio_close(h).error;
    }
    cancelled_reader_waits = true;
    if (lc_ptr_is_ok(block)) {
        lc_heap_free(block.value);
        sc.blocks--;
    }
    sc.locks--;
    task_end(me);
}

static void t_canceller(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    cancelled_reader_waits = false;
    lio_scope scope;
    lio_scope_open(&scope);
    if (sc_spawn(&scope, t_cancelled_reader, NULL)) (void)yield_until(&cancelled_reader_waits);
    (void)lio_yield();
    lio_scope_cancel(&scope);
    lc_result r = lio_scope_close(&scope, LIO_NO_DEADLINE);
    sc.cancel_close_r = r.error;
    sc.cancel_close_n = r.value;
    task_end(me);
}

static void t_noop(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    task_end(me);
}

/* Spawns until the cap of tasks refuses one, then, once those have ended,
 * one more; adopts until the cap of handles refuses one, which it meets
 * alone, having more pipes than the cap, then closes one and adopts
 * again */
static void t_limits(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    lio_scope scope;
    lio_scope_open(&scope);
    uint32_t refused = sc.spawn_refused;
    for (int32_t i = 0; i < CORE_TASKS + 8 && sc.spawn_refused == refused; i++) {
        sc.limits_spawns++;
        (void)sc_spawn(&scope, t_noop, NULL);
    }
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    lio_scope_open(&scope);
    if (sc_spawn(&scope, t_noop, NULL)) sc.recovered++;
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);

    lio_handle held[SC_PIPES];
    uint32_t count = 0, met = sc.handles_met;
    for (uint32_t i = PIPE_EXTRA; i < sc.pipe_count && sc.handles_met == met; i++) {
        lio_handle h = sc_adopt(i);
        if (h.bits != 0) held[count++] = h;
    }
    if (sc.handles_met > met && count > 0) {
        if (lio_close(held[--count]).error != 0) sc_unexpected("lio_close at the cap", 0);
        lio_handle h = sc_adopt(PIPE_SPARE);
        if (h.bits != 0) {
            sc.recovered++;
            held[count++] = h;
        }
    }
    while (count > 0)
        if (lio_close(held[--count]).error != 0) sc_unexpected("lio_close", 0);
    sc.limits_done = true;
    task_end(me);
}

static void core_main(void *arg) {
    (void)arg;
    sc.main_ran = true;
    uint32_t me = task_begin();
    sc_note_run();
    lio_scope scope;
    lio_scope_open(&scope);
    lio_task_fn tasks[] = { t_sleeper, t_timed, t_data, t_closer, t_canceller, t_limits };
    for (size_t i = 0; i < sizeof tasks / sizeof tasks[0]; i++) (void)sc_spawn(&scope, tasks[i], NULL);
    sc.main_close_r = lio_scope_close(&scope, lio_after_ms(60000)).error;
    task_end(me);
}

/* --- The stop scenario: a stopper, and a stop from another thread --- */

static bool waiter_waits;

static void t_waiter(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    lio_handle h = sc_adopt(PIPE_TIMED);
    if (h.bits != 0) {
        char buf[16];
        waiter_waits = true;
        sc.waiter_r = sc_read(me, h, PIPE_TIMED, buf, sizeof buf, LIO_NO_DEADLINE).error;
        (void)lio_close(h);
    }
    waiter_waits = true;
    task_end(me);
}

static void t_stop_sleeper(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    sc.stop_sleep_r = lio_sleep_until(LIO_NO_DEADLINE).error;
    task_end(me);
}

static void stop_main(void *arg) {
    (void)arg;
    sc.main_ran = true;
    uint32_t me = task_begin();
    sc_note_run();
    waiter_waits = false;
    lio_scope scope;
    lio_scope_open(&scope);
    (void)sc_spawn(&scope, t_stop_sleeper, NULL);
    if (sc_spawn(&scope, t_waiter, NULL)) (void)yield_until(&waiter_waits);
    atomic_store(&sc_stop_go, true);
    sc.main_close_r = lio_scope_close(&scope, LIO_NO_DEADLINE).error;
    task_end(me);
}

/* The other thread: once the run says so, one lio_stop; it ends as the
 * run has returned, stopped or not */
static int32_t stopping_thread(void *arg) {
    (void)arg;
    while (!atomic_load(&sc_stop_done)) {
        if (atomic_load(&sc_stop_go)) {
            lio_stop(&sc_stopper);
            return 0;
        }
        (void)lc_syscall0(SYS_sched_yield);
    }
    return 0;
}

/* --- The empty scenario: a run made and ended at once --- */

static void empty_main(void *arg) {
    (void)arg;
    sc.main_ran = true;
    uint32_t me = task_begin();
    sc_note_run();
    task_end(me);
}

/* A scenario: its first task, its options, its pipes, and whether a
 * thread stops it */
typedef struct {
    const char  *name;
    lio_task_fn  main;
    uint32_t     pipes;
    bool         stopper;
} scenario;

static const scenario sc_core = { "core", core_main, PIPE_EXTRA + CORE_HANDLES + 1, false };
static const scenario sc_core_stopper = { "core with a stopper", core_main, PIPE_EXTRA + CORE_HANDLES + 1, true };
static const scenario sc_stop = { "stop", stop_main, PIPE_TIMED + 1, true };
static const scenario sc_empty = { "empty", empty_main, 0, false };
static const scenario sc_empty_stopper = { "empty with a stopper", empty_main, 0, true };

static lio_options sc_options(const scenario *s) {
    lio_options o = lio_options_default();
    if (s->main == core_main) {
        o.max_tasks = CORE_TASKS;
        o.max_handles = CORE_HANDLES;
    }
    if (s->stopper) o.stopper = &sc_stopper;
    return o;
}

/* ========================================================================
 * The checks after a run
 * ======================================================================== */

/* What the failure given may change of a run's outcome */
typedef struct {
    int32_t  error;            /* the errno injected, 0 for none */
    uint64_t hits;             /* the calls it failed */
    bool     ring_may_fail;    /* an enter that failed for good may end the run, and give tasks up */
    bool     closes_withheld;  /* close(2) itself failed: as many fds as hits may stay open */
    bool     unmaps_withheld;  /* munmap(2) itself failed: as many mappings as hits may stay */
    bool     bound_gives_up;   /* the run's end is begun by a task, and its bound may give tasks up */
    int32_t  run_errors[4];    /* what lio_run's .error may be, besides 0, when hits > 0 */
} sc_expect;

static bool sc_run_error_allowed(const sc_expect *e, int32_t error) {
    if (error == 0) return true;
    if (e->hits == 0) return false;
    for (int32_t i = 0; i < 4; i++)
        if (e->run_errors[i] != 0 && e->run_errors[i] == error) return true;
    return false;
}

static uint32_t sc_broken;

static void sc_break(const char *what, int64_t got) {
    say_number("\n  broken: ", got);
    say(": ");
    say(what);
    say("\n");
    sc_broken++;
}

/* A task's result, which must be `normal`, or LC_ERR_CANCELED as the run
 * ends on a ring that failed, or SC_NONE when it never got that far */
static void sc_result(const char *what, int32_t got, int32_t normal, bool ring_failed) {
    if (got == SC_NONE || got == normal || (ring_failed && got == LC_ERR_CANCELED)) return;
    sc_break(what, got);
}

/* What the process holds before a run: its fds and its mapped pages */
typedef struct {
    uint32_t fds;
    uint64_t pages;
} sc_before;

/* Check the run `r` of scenario s against what e allows; close what the
 * suite owns (its write ends, the read ends never adopted, and those a
 * task given up left open, 2.4), and count the fds and pages left against
 * `before`, taken before the pipes were made. How many checks broke. */
static uint32_t sc_check(const scenario *s, lc_result r, const sc_expect *e, sc_before before) {
    sc_broken = 0;
    if (!sc_run_error_allowed(e, r.error)) sc_break("lio_run's .error", r.error);
    if (sc.unexpected != 0) sc_break("results that no rule allows", sc.unexpected);
    bool ring_failed = false;
    uint64_t kept_pages = 0;
    uint32_t kept_fds = 0;
    if (!sc.main_ran) {
        if (r.error == 0) sc_break("lio_run's .error, with main not run", 0);
        if (r.value != 0) sc_break("tasks given up, with main not run", r.value);
    } else {
        ring_failed = r.error != 0;
        if (ring_failed && !e->ring_may_fail) sc_break("lio_run's .error once main ran", r.error);
        uint32_t ended = 0;
        for (uint32_t t = 0; t < sc.tasks; t++) ended += sc.ended[t];
        if (r.value != (int64_t)sc.spawned + 1 - ended) sc_break("lio_run's .value, the tasks given up", r.value);
        /* a spawn refused as the run ends, its ring failed */
        if (sc.spawn_cancelled != 0 && !ring_failed && !e->bound_gives_up)
            sc_break("spawns cancelled, on a ring that did not fail", sc.spawn_cancelled);
        if (r.value != 0 && !ring_failed && !e->bound_gives_up)
            sc_break("tasks given up, on a ring that did not fail", r.value);
        /* each stack: gone once its task ended, kept while given up */
        uint32_t stacks_left = 0;
        for (uint32_t t = 0; t < sc.tasks; t++) {
            bool mapped = page_mapped(sc.stack[t]);
            /* a stack is counted once, though a later task had it again */
            bool again = false;
            for (uint32_t later = t + 1; later < sc.tasks; later++) again |= sc.stack[later] == sc.stack[t];
            if (sc.ended[t] && mapped && !again) stacks_left++;
            if (!sc.ended[t]) {
                if (!mapped) sc_break("a given-up task's stack is unmapped", t);
                kept_pages += sc.stack_pages[t];
                if (sc.in_op[t]) {
                    if (!fd_open(sc.op_fd[t])) sc_break("the fd a given-up task's read names is closed", sc.op_fd[t]);
                    kept_fds++;
                }
            }
        }
        if (stacks_left > (e->unmaps_withheld ? e->hits : 0)) sc_break("stacks of tasks that ended still mapped", stacks_left);
        if (page_mapped(sc.queues) && !e->unmaps_withheld) sc_break("the ring's queues still mapped", 0);
        /* each task's result */
        if (s->main == core_main) {
            sc_result("the sleep", sc.sleep_r, 0, ring_failed);
            sc_result("the read with a deadline", sc.timed_r, LC_ERR_TIMEDOUT, ring_failed);
            sc_result("its close", sc.timed_close_r, 0, false);
            sc_result("the read of three bytes", sc.data_r, 0, ring_failed);
            if (sc.data_r == 0 && sc.data_n != 3) sc_break("the count read", sc.data_n);
            sc_result("its close", sc.data_close_r, 0, false);
            sc_result("the read whose handle is closed", sc.closed_r, LC_ERR_BADF, ring_failed);
            sc_result("the close under it", sc.close_r, 0, false);
            sc_result("the read whose scope is cancelled", sc.cancelled_r, LC_ERR_CANCELED, false);
            sc_result("its close", sc.cancelled_handle_r, 0, false);
            /* LC_ERR_CANCELED, or 0 where its reader never came to its read */
            if (sc.cancelled_r != SC_NONE || sc.cancel_close_r != 0)
                sc_result("the cancelled scope's close", sc.cancel_close_r, LC_ERR_CANCELED, false);
            if (sc.cancel_close_r == LC_ERR_CANCELED && sc.cancel_close_n != 1 && !ring_failed)
                sc_break("the tasks the cancelled scope's close counts", sc.cancel_close_n);
            if (sc.locks != 0 && !ring_failed) sc_break("the lock a cancelled task held", sc.locks);
            if (sc.blocks != 0 && !ring_failed) sc_break("the memory a cancelled task held", sc.blocks);
            if (sc.limits_done && sc.spawn_failed == 0 && sc.adopt_failed == 0) {
                /* the caps met, and recovery below them, unless the run ended first */
                if (sc.spawn_refused == 0 && sc.limits_spawns > 0 && !ring_failed)
                    sc_break("the cap of tasks never met", (int64_t)sc.limits_spawns);
                if (sc.handles_met == 0 && sc.adopt_failed == 0 && !ring_failed)
                    sc_break("the cap of handles never met", 0);
            }
        } else if (s->main == stop_main) {
            sc_result("the waiter's read, stopped", sc.waiter_r, LC_ERR_CANCELED, false);
            sc_result("the sleep, stopped", sc.stop_sleep_r, LC_ERR_CANCELED, false);
        }
    }
    /* the fds: the suite's own closed, then the count */
    uint32_t left_open = 0;
    for (uint32_t i = 0; i < sc.pipe_count; i++) {
        int32_t fd = sc.pipes[i][0];
        bool kept = false;
        for (uint32_t t = 0; t < sc.tasks; t++)
            if (!sc.ended[t] && sc.in_op[t] && sc.op_fd[t] == fd) kept = true;
        if (sc.adopted[i] && !kept && fd_open(fd)) left_open++;
        if (!sc.adopted[i] || kept || fd_open(fd)) lc_kernel_close_file(fd);
        lc_kernel_close_file(sc.pipes[i][1]);
    }
    if (left_open > (e->closes_withheld ? e->hits : 0)) sc_break("adopted fds left open", left_open);
    (void)kept_fds;
    uint32_t fds = open_fds();
    uint32_t allowed = before.fds;
    if (e->closes_withheld) allowed += (uint32_t)e->hits;
    /* A.9: the eventfd, and the run's memory, kept with their read in the
     * kernel's hands, which only an enter that failed for good leaves so
     * (rule 2) */
    bool wake_kept = sc.wake_fd >= 0 && fd_open(sc.wake_fd);
    if (wake_kept) {
        if (!e->closes_withheld) {
            if (!e->ring_may_fail || e->hits == 0) sc_break("the eventfd kept, with no enter failed for good", sc.wake_fd);
            /* and the program is told: that enter's errno is lio_run's
             * .error, main ended or not */
            if (r.error == 0) sc_break("the eventfd and the run's memory kept, with lio_run's .error 0", sc.wake_fd);
            allowed += 1;
        }
    }
    if (fds > allowed) sc_break("fds open after the run, more than before", (int64_t)fds - before.fds);
    /* the pages: those the stacks given up keep, and no more */
    uint64_t pages = mapped_pages();
    if (pages != 0 && before.pages != 0 && !e->unmaps_withheld) {
        int64_t grew = (int64_t)pages - (int64_t)before.pages - (int64_t)kept_pages;
        /* and the heap's pages for the block a task given up holds */
        if (sc.blocks > 0) grew -= SC_BLOCK_PAGES * sc.blocks;
        if (wake_kept) grew -= SC_RUN_PAGES;
        if (grew > 0) sc_break("pages mapped after the run, beyond the stacks given up", grew);
    }
    sc.given_up = r.value;
    return sc_broken;
}

/* ========================================================================
 * A failure, and a run of a scenario under it
 * ======================================================================== */

/* Where a failure is given: a system call, by lightc's fault rules (its
 * number, 0 or more); or a call of the suite's kernel */
#define AT_SETUP    (-1)   /* io_uring_setup */
#define AT_REGISTER (-2)   /* io_uring_register */
#define AT_MAP      (-3)   /* the ring's mappings */
#define AT_ENTER    (-4)   /* io_uring_enter */
#define AT_NONE     (-9)   /* none: the scenario as it is */

typedef struct {
    const char *call;      /* its name, for the messages */
    int64_t     at;        /* AT_*, or a system call's number */
    uint32_t    nth;       /* the first call that fails, from 1 */
    uint32_t    count;     /* how many from there; 0 for every one */
    int32_t     error;     /* the errno */
    uint64_t    hits;      /* the calls it failed, once the run is over */
} fault;

/* Whether an enter that fails with `error` fails for good, as lio_run
 * takes it (src/task.c, lio_pass; src/ring.c, lio_ring_wait) */
static bool enter_error_for_good(int32_t error) {
    return error != LC_ERR_INTR && error != LC_ERR_AGAIN && error != LC_ERR_BUSY && error != LC_ERR_TIME;
}

/* What the failure f, which has run, may change of the outcome */
static sc_expect expect_of(const fault *f) {
    sc_expect e = { .error = f->error, .hits = f->hits };
    int64_t at = f->at;
    if (at == AT_SETUP || at == AT_REGISTER) {
        e.run_errors[0] = f->error;
        e.run_errors[1] = LC_ERR_OPNOTSUPP;
    } else if (at == AT_MAP) {
        e.run_errors[0] = f->error;
    } else if (at == AT_ENTER) {
        e.ring_may_fail = enter_error_for_good(f->error);
        e.run_errors[0] = e.ring_may_fail ? f->error : 0;
    }
#ifdef LC_FAULTINJECT
    if (at == SYS_io_uring_setup || at == SYS_io_uring_register) {
        e.run_errors[0] = f->error;
        e.run_errors[1] = LC_ERR_OPNOTSUPP;
    } else if (at == SYS_io_uring_enter) {
        e.ring_may_fail = enter_error_for_good(f->error);
        e.run_errors[0] = e.ring_may_fail ? f->error : 0;
    } else if (at == SYS_mmap) {
        e.run_errors[0] = f->error;
        e.run_errors[1] = LC_ERR_NOMEM;   /* lightc's heap's */
    } else if (at == SYS_mprotect || at == SYS_madvise || at == SYS_clock_gettime || at == SYS_eventfd2) {
        e.run_errors[0] = f->error;
    } else if (at == SYS_getrandom) {
        e.run_errors[0] = f->error;
        e.run_errors[1] = LC_ERR_AGAIN;   /* getrandom interrupted again and again */
    } else if (at == SYS_close) {
        e.closes_withheld = true;
    } else if (at == SYS_munmap) {
        e.unmaps_withheld = true;
    }
#endif
    return e;
}

/* Arm f on the suite's kernel, which fk_reset has made new */
static void fk_arm(const fault *f) {
    switch (f->at) {
    case AT_SETUP:
        fk.setup_error = f->error;
        break;
    case AT_REGISTER:
        fk.register_at = f->nth;
        fk.register_error = f->error;
        break;
    case AT_MAP:
        fk.map_at = f->nth;
        fk.map_error = f->error;
        break;
    case AT_ENTER:
        fk.enter_at = f->nth;
        fk.enter_count = f->count;
        fk.enter_error = f->error;
        break;
    default:
        break;
    }
}

/* The calls of the suite's kernel that f failed */
static uint64_t fk_hits(const fault *f) {
    switch (f->at) {
    case AT_SETUP:
        return fk.setups > 0;
    case AT_REGISTER:
        return fk.registers >= f->nth;
    case AT_MAP:
        return fk.maps >= f->nth;
    case AT_ENTER:
        return fk.enter_failed;
    default:
        return 0;
    }
}

/* Run scenario s on kernel k under f, counting the enters up to `cap`,
 * and check it; how many checks broke */
static uint32_t sc_run(const scenario *s, const lio_ring_kernel *k, fault *f, uint64_t cap) {
    sc_before before = { .fds = open_fds() };
    sc_reset(s->pipes);
    lc_thread thread;
    bool threaded = s->stopper && lc_is_ok(lc_thread_create(&thread, stopping_thread, NULL));
    if (k == &fk_kernel) fk_reset();
    sc.injected = f->error;
    before.pages = mapped_pages();
    lio_options options = sc_options(s);
    const lio_ring_kernel *table = counting(k, cap);
    if (k == &fk_kernel) fk_arm(f);
#ifdef LC_FAULTINJECT
    lc_result rule = { 0 };
    if (f->at >= 0) {
        lc_fault_rule r = { .nr = f->at, .nth = f->nth, .count = f->count, .error = f->error };
        rule = lc_fault_arm(&r);
        if (lc_is_err(rule)) lc_panic("test_fault: the fault rule is not armed");
    }
#endif
    lc_result r = lio_run_on(table, &options, s->main, NULL);
#ifdef LC_FAULTINJECT
    if (f->at >= 0) {
        f->hits = lc_fault_hits(rule.value);
        lc_fault_disarm(rule.value);
    }
#endif
    if (k == &fk_kernel && f->at < 0) f->hits = fk_hits(f);
    sc.enters = counted_enters;
    atomic_store(&sc_stop_done, true);
    if (threaded) lc_thread_join(&thread);
    sc_expect e = expect_of(f);
    return sc_check(s, r, &e, before);
}

/* What a child that ran a case reports, in memory shared with the suite */
typedef struct {
    uint64_t enters, hits;
    int64_t  given_up;
    int32_t  error;
} case_report;

static case_report *report_page;

static case_report *shared_report(void) {
    if (report_page == NULL) {
        void *at = lc_kernel_map_memory(NULL, lc_runtime_page_size(), PROT_READ | PROT_WRITE,
                                        MAP_SHARED | MAP_ANONYMOUS, -1, 0);
        if (at == MAP_FAILED) lc_panic("test_fault: no shared page");
        report_page = at;
    }
    return report_page;
}

#define CASE_HIT     0     /* the failure was given, and every check held */
#define CASE_MISSED  3     /* the scenario made fewer calls: none was failed, and every check held */
#define CASE_BROKEN  1
#define CASE_WATCHDOG_S 60

/* Run one case in a child, under a watchdog: its exit status, or 128 and
 * the signal that killed it; the child's report in *report */
static int32_t run_case(const scenario *s, const lio_ring_kernel *k, const fault *f, uint64_t cap,
                        case_report *report) {
    case_report *shared = shared_report();
    lc_bytes_fill(shared, 0, sizeof *shared);
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        int64_t watchdog[4] = { 0, 0, CASE_WATCHDOG_S, 0 };   /* struct itimerval, once */
        (void)lc_syscall3(SYS_setitimer, UF_ITIMER_REAL, (int64_t)watchdog, 0);
        fault mine = *f;
        uint32_t broken = sc_run(s, k, &mine, cap);
        shared->enters = sc.enters;
        shared->hits = mine.hits;
        shared->given_up = sc.given_up;
        lc_kernel_exit(broken != 0 ? CASE_BROKEN : mine.hits > 0 ? CASE_HIT : CASE_MISSED);
    }
    if (pid < 0) return -1;
    int32_t status = 0;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    *report = *shared;
    return (status & 0x7f) ? 128 + (status & 0x7f) : (status >> 8) & 0xff;
}

/* The enters of scenario s on kernel k with no failure, in a child, which
 * must pass every check: the base of the bound on enters */
[[maybe_unused]] static uint64_t base_enters(const scenario *s, const lio_ring_kernel *k) {
    fault none = { .call = "nothing", .at = AT_NONE };
    case_report report;
    int32_t status = run_case(s, k, &none, 1000000, &report);
    TEST_ASSERT_EQ(status, CASE_MISSED);
    return report.enters;
}

/* Fail call f->at with f->error, the nth call for every n from 1 until the
 * scenario makes fewer calls, each in a child, and check each: nth calls
 * of clock_gettime past the first stop the program, as lio_run's header
 * says, and no other case may. The bound on enters: four times the
 * scenario's own and 64 more, an enter that fails taking at most one more
 * enter and one pass. How many cases ran. */
[[maybe_unused]] static uint32_t sweep(const scenario *s, const lio_ring_kernel *k, const char *call, int64_t at, int32_t error,
                      uint64_t base, uint32_t max_n) {
    uint64_t cap = 4 * base + 64, most = 0;
    uint32_t n = 1;
    for (; max_n == 0 || n <= max_n; n++) {
        fault f = { .call = call, .at = at, .nth = n, .count = 1, .error = error };
        case_report report;
        int32_t status = run_case(s, k, &f, cap, &report);
        if (report.enters > most) most = report.enters;
        if (status == CASE_MISSED) break;
        if (n > 4000) {
            say("\n  more than 4,000 calls failed in turn: a scenario that never ends\n");
            TEST_ASSERT(false);
            break;
        }
        bool panics = false;
#ifdef LC_FAULTINJECT
        panics = at == SYS_clock_gettime && n >= 2;
#endif
        if (status == CASE_HIT && !panics) continue;
        if (panics && status == 128 + LC_SIGABRT) continue;
        say("\n  ");
        say(s->name);
        say(": ");
        say(call);
        say_number(" call ", n);
        say(" failing with ");
        say(lc_error_name(error));
        say_number(": status ", status);
        say(status == SPIN_EXIT ? " (the run spins)" : status == 142 ? " (the watchdog)" : "");
        say("\n");
        TEST_ASSERT(false);
    }
    say("  ");
    say(s->name);
    say(": ");
    say(call);
    say(" ");
    say(lc_error_name(error));
    say_number(": ", n - 1);
    say_number(" calls failed in turn, enters at most ", (int64_t)most);
    say_number(" (base ", (int64_t)base);
    say(")\n");
    return n;
}

/* ========================================================================
 * On the suite's kernel, in every mode: each completion of each kind of
 * operation, each failure of the ring's set-up, each enter
 * ======================================================================== */

/* A run of `main` on the suite's kernel, which the caller has set, with
 * `options`, counting its enters up to `cap`; checks that it leaves the
 * fds and pages it found, the read ends of `pipes` pipes made for it, the
 * first holding `data` bytes, closed by the run or by the suite */
static int32_t one_pipe[2];
static lc_result small_run(lio_task_fn main, const lio_options *options, uint64_t cap) {
    uint32_t fds = open_fds();
    if (lc_kernel_create_pipe(one_pipe, O_CLOEXEC) != 0) lc_panic("test_fault: no pipe");
    uint64_t pages = mapped_pages();
    lc_result r = lio_run_on(counting(&fk_kernel, cap), options, main, NULL);
    TEST_ASSERT(!fd_open(one_pipe[0]));   /* the run's, closed by lio_close */
    lc_kernel_close_file(one_pipe[1]);
    TEST_ASSERT_EQ(open_fds(), fds);
    uint64_t after = mapped_pages();
    TEST_ASSERT(after <= pages);
    TEST_ASSERT(!fk.open);
    return r;
}

/* --- Each completion of a task's read --- */

static int32_t read_res;
static lc_result read_got;
static lc_result read_closed;
static uint32_t read_live_records;

static void reads_once(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(one_pipe[0]);
    if (h.error != 0) lc_panic("test_fault: adopt");
    fk.forced_fd = one_pipe[0];
    fk.forced_res = read_res;
    char buf[16];
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = sizeof buf,
                       .asked = sizeof buf, .on_handle = true, .handle = h.value };
    read_got = lio_task_wait_op(&op, lio_after_ms(60000));
    read_live_records = lio_run_table()->live;
    read_closed = lio_close(h.value);
}

static void test_fault_each_completion_of_a_task_read(void) {
    static const int32_t results[] = {
        -LC_ERR_INTR, -LC_ERR_AGAIN, -LC_ERR_CANCELED, -LC_ERR_TIME, -LC_ERR_BADF, -LC_ERR_NOMEM,
        -LC_ERR_NOBUFS, -LC_ERR_INVAL, -LC_ERR_OPNOTSUPP, -LC_ERR_FAULT, -LC_ERR_IO, -LC_ERR_CONNRESET,
        -LC_ERR_PIPE, -LC_ERR_ISDIR, -4095, 0, 1, 15, 16,
    };
    for (size_t i = 0; i < sizeof results / sizeof results[0]; i++) {
        fk_reset();
        read_res = results[i];
        read_got = read_closed = (lc_result){ .value = -1, .error = -1 };
        lc_result r = small_run(reads_once, NULL, 32);
        TEST_ASSERT_EQ(r.error, 0);
        TEST_ASSERT_EQ(r.value, 0);
        /* the kernel's result, as it gave it: a count, or its errno, with
         * nothing moved; -EINTR and -ECANCELED with no cancel of the loop's
         * are the kernel's too */
        if (read_res < 0) {
            TEST_ASSERT_EQ(read_got.error, -read_res);
            TEST_ASSERT_EQ(read_got.value, 0);
        } else {
            TEST_ASSERT_EQ(read_got.error, 0);
            TEST_ASSERT_EQ(read_got.value, read_res);
        }
        TEST_ASSERT_EQ(read_live_records, 0u);
        TEST_ASSERT_EQ(read_closed.error, 0);
        TEST_ASSERT(counted_enters <= 4);   /* a pass and its wait; no pass is made again for nothing */
        TEST_ASSERT_EQ(fk.reads, 1u);
    }
}

/* --- A read cut by each reason, with each answer of a cancel --- */

enum { CUT_DEADLINE, CUT_SCOPE, CUT_CLOSE, CUT_END, CUT_REASONS };

static uint32_t cut_reason;
static lc_result cut_got;
static bool cut_waits;
static lio_handle cut_handle;
static int32_t cut_closed;

static void cut_reader(void *arg) {
    (void)arg;
    char buf[16];
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buf, .len = sizeof buf,
                       .asked = sizeof buf, .on_handle = true, .handle = cut_handle };
    cut_waits = true;
    cut_got = lio_task_wait_op(&op, cut_reason == CUT_DEADLINE ? lio_after_ms(5) : LIO_NO_DEADLINE);
    if (cut_reason != CUT_CLOSE) cut_closed = lio_close(cut_handle).error;
}

/* Writes two bytes once the read has been cut and its cancel refused,
 * for the answers that leave the read in the kernel */
static void cut_writer(void *arg) {
    (void)arg;
    (void)lio_sleep_until(lio_after_ms(30));
    if (lc_kernel_write_bytes(one_pipe[1], "xy", 2) != 2) lc_panic("test_fault: write");
}

static void cuts(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(one_pipe[0]);
    if (h.error != 0) lc_panic("test_fault: adopt");
    cut_handle = h.value;
    cut_waits = false;
    lio_scope scope;
    lio_scope_open(&scope);
    if (lio_spawn(&scope, cut_reader, NULL).error != 0) lc_panic("test_fault: spawn");
    if (fk.cancel_mode == FK_REFUSED && lio_spawn(&scope, cut_writer, NULL).error != 0) lc_panic("test_fault: spawn");
    (void)yield_until(&cut_waits);
    (void)lio_yield();
    if (cut_reason == CUT_SCOPE) lio_scope_cancel(&scope);
    if (cut_reason == CUT_CLOSE) cut_closed = lio_close(cut_handle).error;
    if (cut_reason == CUT_END) lio_run_end_now();
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_fault_a_read_cut_by_each_reason_and_each_answer_of_its_cancel(void) {
    static const int32_t why[CUT_REASONS] = { LC_ERR_TIMEDOUT, LC_ERR_CANCELED, LC_ERR_BADF, LC_ERR_CANCELED };
    /* how the cancel answers, what the read then gives the kernel's way,
     * and what the wait gives: its reason, or the kernel's result */
    static const struct {
        uint32_t mode;
        int32_t  cut_res, cancel_res;
        bool     reason;
        int32_t  error;
        int64_t  value;
    } answers[] = {
        { FK_CUT, -LC_ERR_CANCELED, 0, true, 0, 0 },
        { FK_ALREADY, -LC_ERR_INTR, 0, true, 0, 0 },              /* the EINTR rule (src/task.h) */
        { FK_ALREADY, -LC_ERR_CANCELED, 0, true, 0, 0 },
        { FK_ALREADY, 5, 0, false, 0, 5 },                         /* it completed as it was cut */
        { FK_ALREADY, -LC_ERR_IO, 0, false, LC_ERR_IO, 0 },
        { FK_REFUSED, 0, -LC_ERR_NOENT, false, 0, 2 },             /* the bytes complete it */
        { FK_REFUSED, 0, -LC_ERR_INVAL, false, 0, 2 },
        { FK_REFUSED, 0, -LC_ERR_BADF, false, 0, 2 },
    };
    for (uint32_t reason = 0; reason < CUT_REASONS; reason++) {
        for (size_t a = 0; a < sizeof answers / sizeof answers[0]; a++) {
            fk_reset();
            fk.cancel_mode = answers[a].mode;
            fk.cut_res = answers[a].cut_res;
            fk.cancel_res = answers[a].cancel_res;
            cut_reason = reason;
            cut_got = (lc_result){ .value = -1, .error = -1 };
            cut_closed = -1;
            lc_result r = small_run(cuts, NULL, 200);
            TEST_ASSERT_EQ(r.error, 0);
            TEST_ASSERT_EQ(r.value, 0);
            int32_t error = answers[a].reason ? why[reason] : answers[a].error;
            if (cut_got.error != error || cut_got.value != answers[a].value) {
                say_number("\n  reason ", reason);
                say_number(", answer ", (int64_t)a);
                say_number(": got error ", cut_got.error);
                say_number(", value ", cut_got.value);
                say("\n");
            }
            TEST_ASSERT_EQ(cut_got.error, error);
            TEST_ASSERT_EQ(cut_got.value, answers[a].value);
            TEST_ASSERT_EQ(cut_closed, 0);
            TEST_ASSERT_EQ(fk.cancels, 1u);
            TEST_ASSERT_EQ(fk.held_count, 0u);
        }
    }
}

/* --- Each completion of the read of the run's eventfd (A.9) --- */

static int32_t wake_res;
static int32_t wake_slept;

static void wakes(void *arg) {
    (void)arg;
    /* the stopper holds the eventfd's number + 1 in its second word, the
     * run having published it before main ran (src/task.c, A.9) */
    fk.forced_fd = (int32_t)(sc_stopper.opaque[1] & 0xFFFFFFFFu) - 1;
    fk.forced_res = wake_res;
    wake_slept = lio_sleep_until(lio_after_ms(20)).error;
}

static void test_fault_each_completion_of_the_read_of_the_eventfd(void) {
    static const int32_t results[] = {
        8, 4, 0, -LC_ERR_INTR, -LC_ERR_CANCELED,
        -LC_ERR_AGAIN, -LC_ERR_BADF, -LC_ERR_INVAL, -LC_ERR_NOMEM, -LC_ERR_IO, -LC_ERR_FAULT,
    };
    for (size_t i = 0; i < sizeof results / sizeof results[0]; i++) {
        fk_reset();
        lio_stopper fresh = LIO_STOPPER_INIT;
        sc_stopper = fresh;
        wake_res = results[i];
        wake_slept = -1;
        lio_options options = lio_options_default();
        options.stopper = &sc_stopper;
        uint32_t fds = open_fds();
        lc_result r = lio_run_on(counting(&fk_kernel, 64), &options, wakes, NULL);
        TEST_ASSERT_EQ(open_fds(), fds);   /* the eventfd closed */
        TEST_ASSERT(!fk.open);
        TEST_ASSERT_EQ(r.value, 0);
        TEST_ASSERT_EQ(fk.reads, 1u);
        bool nothing = wake_res >= 0 || wake_res == -LC_ERR_INTR || wake_res == -LC_ERR_CANCELED;
        if (nothing) {
            /* nothing more than a wake: the sleep ends at its time */
            TEST_ASSERT_EQ(r.error, 0);
            TEST_ASSERT_EQ(wake_slept, 0);
        } else {
            /* the run ends, with the read's errno, as nothing could wake it
             * for a stop any more */
            TEST_ASSERT_EQ(r.error, -wake_res);
            TEST_ASSERT_EQ(wake_slept, LC_ERR_CANCELED);
        }
        TEST_ASSERT(counted_enters <= 16);
    }
}

/* --- An enter that fails under the cancel of that read, as the run returns (A.9) --- */

static int32_t under_error;
static uint32_t under_count;
static int32_t under_fd;

static void ends_under_a_failing_enter(void *arg) {
    (void)arg;
    under_fd = (int32_t)(sc_stopper.opaque[1] & 0xFFFFFFFFu) - 1;
    /* wait until the kernel holds the read of the eventfd: each sleep
     * that waits makes an enter, which submits it */
    while (fk.held_count == 0) (void)lio_sleep_until(lio_after_ms(1));
    /* main ends here, so the next enter is the one that carries the
     * read's cancel: it fails, alone or with every one after it */
    fk.enter_at = (uint32_t)fk.enters + 1;
    fk.enter_count = under_count;
    fk.enter_error = under_error;
}

static void test_fault_an_enter_that_fails_under_the_cancel_of_the_eventfds_read_is_the_runs_error(void) {
    static const int32_t errors[] = { LC_ERR_BADF, LC_ERR_NXIO, LC_ERR_NOMEM, LC_ERR_FAULT };
    for (size_t i = 0; i < sizeof errors / sizeof errors[0]; i++) {
        for (uint32_t count = 0; count < 2; count++) {
            fk_reset();
            lio_stopper fresh = LIO_STOPPER_INIT;
            sc_stopper = fresh;
            under_error = errors[i];
            under_count = count;
            under_fd = -1;
            lio_options options = lio_options_default();
            options.max_tasks = 2;
            options.stopper = &sc_stopper;
            uint32_t fds = open_fds();
            lc_result r = lio_run_on(counting(&fk_kernel, 64), &options, ends_under_a_failing_enter, NULL);
            /* main ended, and no task was given up: the enter's errno is
             * what tells the program that something stays */
            TEST_ASSERT_EQ(r.value, 0);
            TEST_ASSERT_EQ(r.error, errors[i]);
            TEST_ASSERT_EQ(fk.enter_failed, 1u);   /* and no enter after it */
            /* the read is the kernel's still, so the eventfd stays open,
             * and the run's memory, which the read would write, mapped
             * (rule 2) */
            TEST_ASSERT_EQ(fk.held_count, 1u);
            TEST_ASSERT(fd_open(under_fd));
            TEST_ASSERT_EQ(open_fds(), fds + 1);
            TEST_ASSERT(!fk.open);
            /* the stopper is the program's again: the next run takes it */
            TEST_ASSERT_EQ(sc_stopper.opaque[1], 0u);
            lc_kernel_close_file(under_fd);
        }
    }
}

/* --- The ring's set-up: each call, each errno --- */

static void sweep_set_up(const scenario *s, int64_t at, uint32_t calls, int32_t error) {
    for (uint32_t n = 1; n <= calls; n++) {
        fault f = { .call = "set-up", .at = at, .nth = n, .count = 1, .error = error };
        uint32_t broken = sc_run(s, &fk_kernel, &f, 1000);
        TEST_ASSERT_EQ(f.hits, 1u);
        TEST_ASSERT_EQ(broken, 0u);
        TEST_ASSERT(!fk.open);
        TEST_ASSERT(!sc.main_ran || (at == AT_REGISTER && n == 3 && error == LC_ERR_ACCES));
        if (broken != 0) {
            say_number("\n  at ", at);
            say_number(", call ", n);
            say(", ");
            say(lc_error_name(error));
            say("\n");
        }
    }
}

static void test_fault_each_call_of_the_ring_set_up_fails(void) {
    static const int32_t setup[] = { LC_ERR_NOMEM, LC_ERR_MFILE, LC_ERR_NFILE, LC_ERR_PERM, LC_ERR_NOSYS,
                                     LC_ERR_INVAL, LC_ERR_FAULT };
    static const int32_t reg[] = { LC_ERR_INVAL, LC_ERR_NOMEM, LC_ERR_BUSY, LC_ERR_FAULT, LC_ERR_PERM,
                                   LC_ERR_ACCES, LC_ERR_BADFD, LC_ERR_EXIST };
    static const int32_t map[] = { LC_ERR_NOMEM, LC_ERR_INVAL, LC_ERR_PERM, LC_ERR_AGAIN, LC_ERR_NODEV };
    const scenario *scenes[] = { &sc_empty, &sc_empty_stopper, &sc_core };
    for (size_t s = 0; s < 3; s++) {
        for (size_t i = 0; i < sizeof setup / sizeof setup[0]; i++) sweep_set_up(scenes[s], AT_SETUP, 1, setup[i]);
        /* the restrictions, the enable, and the check that the kernel
         * refuses what they do not allow, which a refusal for EACCES passes */
        for (size_t i = 0; i < sizeof reg / sizeof reg[0]; i++) sweep_set_up(scenes[s], AT_REGISTER, 3, reg[i]);
        for (size_t i = 0; i < sizeof map / sizeof map[0]; i++) sweep_set_up(scenes[s], AT_MAP, 2, map[i]);
    }
}

/* --- Each enter fails in turn --- */

static uint32_t sweep_enters(const scenario *s, int32_t error, uint32_t count, uint64_t base) {
    uint32_t n = 1, most = 0;
    for (;; n++) {
        fault f = { .call = "io_uring_enter", .at = AT_ENTER, .nth = n, .count = count, .error = error };
        uint32_t broken = sc_run(s, &fk_kernel, &f, 4 * base + 64);
        if (broken != 0) {
            say("\n  ");
            say(s->name);
            say_number(": enter ", n);
            say(" failing with ");
            say(lc_error_name(error));
            say_number(count == 0 ? " from then on" : " once", 0);
            say("\n");
        }
        TEST_ASSERT_EQ(broken, 0u);
        if (sc.enters > most) most = (uint32_t)sc.enters;
        if (f.hits == 0 || n > 2000) break;
    }
    say("  ");
    say(s->name);
    say(": io_uring_enter ");
    say(lc_error_name(error));
    say(count == 0 ? " from the nth on" : "");
    say_number(": ", n - 1);
    say_number(" enters failed in turn, enters at most ", most);
    say_number(" (base ", (int64_t)base);
    say(")\n");
    return n;
}

static uint64_t fk_base(const scenario *s) {
    fault none = { .call = "nothing", .at = AT_NONE };
    TEST_ASSERT_EQ(sc_run(s, &fk_kernel, &none, 100000), 0u);
    return sc.enters;
}

static void test_fault_each_enter_fails_in_turn_with_each_errno(void) {
    static const int32_t errors[] = { LC_ERR_INTR, LC_ERR_AGAIN, LC_ERR_BUSY, LC_ERR_TIME, LC_ERR_BADF,
                                      LC_ERR_NOMEM, LC_ERR_FAULT, LC_ERR_INVAL, LC_ERR_NXIO, LC_ERR_OPNOTSUPP,
                                      LC_ERR_EXIST };
    const scenario *scenes[] = { &sc_core, &sc_core_stopper, &sc_stop, &sc_empty_stopper };
    for (size_t s = 0; s < 4; s++) {
        uint64_t base = fk_base(scenes[s]);
        for (size_t i = 0; i < sizeof errors / sizeof errors[0]; i++) (void)sweep_enters(scenes[s], errors[i], 1, base);
    }
}

static void test_fault_every_enter_fails_from_each_one_on(void) {
    const scenario *scenes[] = { &sc_core, &sc_core_stopper, &sc_stop };
    for (size_t s = 0; s < 3; s++) {
        uint64_t base = fk_base(scenes[s]);
        (void)sweep_enters(scenes[s], LC_ERR_BADF, 0, base);
        (void)sweep_enters(scenes[s], LC_ERR_NXIO, 0, base);
    }
}

/* --- A kernel that refuses to submit, a few times or for ever --- */

static void test_fault_a_kernel_that_refuses_to_submit_a_few_times(void) {
    static const uint32_t times[] = { 1, 2, 5, 50 };
    static const int32_t errors[] = { LC_ERR_AGAIN, LC_ERR_BUSY };
    uint64_t base = fk_base(&sc_core);
    for (size_t e = 0; e < 2; e++) {
        for (size_t i = 0; i < sizeof times / sizeof times[0]; i++) {
            fault f = { .call = "refused", .at = AT_NONE };
            /* sc_run resets the kernel: the refusals are given through a
             * fault of no call, then set before the run by the hook below */
            sc_before before = { .fds = open_fds() };
            sc_reset(sc_core.pipes);
            fk_reset();
            fk.refusals = times[i];
            fk.refuse_error = errors[e];
            sc.injected = 0;
            before.pages = mapped_pages();
            lio_options options = sc_options(&sc_core);
            lc_result r = lio_run_on(counting(&fk_kernel, 4 * base + 64 + 4 * times[i]), &options, core_main, NULL);
            sc.enters = counted_enters;
            sc_expect e0 = expect_of(&f);
            TEST_ASSERT_EQ(sc_check(&sc_core, r, &e0, before), 0u);
            TEST_ASSERT_EQ(fk.refused, times[i]);
            /* each refusal costs the enter refused, one that runs the work
             * the kernel holds, and one that waits, a while at most */
            TEST_ASSERT(sc.enters <= base + 3 * times[i] + 16);
        }
    }
}

/* A kernel that refuses every enter that submits, for ever, as Linux does
 * while it cannot allocate a request: the run cannot submit its read, and
 * must wait for the kernel, each wait bounded so that it asks again, not
 * ask again at once, which spins; a task that sleeps then ends the run,
 * whose bound gives up the reader, and the first task, which waits for it */
static bool refused_reads;

static void refused_reader(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    lio_handle h = sc_adopt(0);
    char buf[16];
    refused_reads = true;
    if (h.bits != 0) (void)sc_read(me, h, 0, buf, sizeof buf, lio_after_ms(10));
    task_end(me);
}

static void refused_ender(void *arg) {
    (void)arg;
    uint32_t me = task_begin();
    (void)lio_sleep_until(lio_after_ms(50));
    lio_run_end_now();
    task_end(me);
}

static void refused_main(void *arg) {
    (void)arg;
    sc.main_ran = true;
    uint32_t me = task_begin();
    sc_note_run();
    lio_scope scope;
    lio_scope_open(&scope);
    (void)sc_spawn(&scope, refused_reader, NULL);
    (void)sc_spawn(&scope, refused_ender, NULL);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    task_end(me);
}

static const scenario sc_refused = { "refused", refused_main, 1, false };

static void test_fault_a_kernel_that_refuses_to_submit_for_ever_is_not_asked_again_at_once(void) {
    static const int32_t errors[] = { LC_ERR_AGAIN, LC_ERR_BUSY };
    for (size_t e = 0; e < 2; e++) {
        sc_before before = { .fds = open_fds() };
        sc_reset(1);
        fk_reset();
        fk.refusals = UINT32_MAX;
        fk.refuse_error = errors[e];
        before.pages = mapped_pages();
        lio_options options = lio_options_default();
        options.stop_ms = 50;
        lc_result r = lio_run_on(counting(&fk_kernel, 1000), &options, refused_main, NULL);
        sc.enters = counted_enters;
        say_number("  refused with ", errors[e]);
        say_number(": enters ", (int64_t)sc.enters);
        say_number(", refused ", (int64_t)fk.refused);
        say("\n");
        /* the run's end gave up the reader, whose read the kernel never
         * took, and the first task; the ring did not fail */
        TEST_ASSERT_EQ(r.error, 0);
        TEST_ASSERT_EQ(r.value, 2);
        sc_expect expect = { .bound_gives_up = true };
        TEST_ASSERT_EQ(sc_check(&sc_refused, r, &expect, before), 0u);
        TEST_ASSERT(sc.enters < 1000);
    }
}

/* A full submission queue that the kernel will not take, as
 * tests/uring_fault.h's filter refuses it on Linux: a task whose read
 * finds no room gets LC_ERR_AGAIN, and nothing of it is left */
#define FULL_TASKS 600
static uint32_t full_waiting, full_again, full_cancelled, full_other;
static int32_t full_fd;

static void full_reader(void *arg) {
    (void)arg;
    char buf[8];
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .fd = full_fd, .addr = (uint64_t)(uintptr_t)buf,
                       .len = sizeof buf, .asked = sizeof buf };
    full_waiting++;
    lc_result r = lio_task_wait_op(&op, LIO_NO_DEADLINE);
    full_waiting--;
    if (r.error == LC_ERR_AGAIN) full_again++;
    else if (r.error == LC_ERR_CANCELED) full_cancelled++;
    else full_other++;
}

static void full_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (int32_t i = 0; i < FULL_TASKS; i++)
        if (lio_spawn_sized(&scope, full_reader, NULL, LIO_STACK_16K).error != 0) full_other++;
    for (int32_t i = 0; i < 20 && full_again + full_waiting < FULL_TASKS; i++) (void)lio_yield();
    lio_scope_cancel(&scope);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

/* The run of full_main on kernel k; how many reads were refused */
static lc_result full_run(const lio_ring_kernel *k, int32_t fd) {
    full_waiting = full_again = full_cancelled = full_other = 0;
    full_fd = fd;
    lio_options options = lio_options_default();
    options.max_tasks = FULL_TASKS + 1;
    return lio_run_on(counting(k, 10000), &options, full_main, NULL);
}

/* The suite's kernel refuses the enter that submits a full queue and
 * waits for nothing, once, as uring_fault.h's filter does every time */
static lc_sysret flush_refusing_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    if (min_complete == 0 && to_submit == fk.sq) return -LC_ERR_AGAIN;
    return fk_enter(fd, to_submit, min_complete, flags);
}

static void test_fault_a_full_submission_queue_the_kernel_will_not_take(void) {
    fk_reset();
    lio_ring_kernel k = fk_kernel;
    k.enter = flush_refusing_enter;
    int32_t p[2];
    TEST_REQUIRE(lc_kernel_create_pipe(p, O_CLOEXEC) == 0);
    uint32_t fds = open_fds();
    lc_result r = full_run(&k, p[0]);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(full_again, FULL_TASKS - 512u);   /* past the 512 the queue holds */
    TEST_ASSERT_EQ(full_cancelled, 512u);
    TEST_ASSERT_EQ(full_other, 0u);
    TEST_ASSERT_EQ(open_fds(), fds);
    TEST_ASSERT(!fk.open);
    lc_kernel_close_file(p[0]);
    lc_kernel_close_file(p[1]);
}

/* ========================================================================
 * Linux: the errors its reads give, and its enters refused by a filter;
 * these need io_uring, in every mode
 * ======================================================================== */

static void quick_main(void *arg) {
    (void)arg;
}

/* Whether lio_run has io_uring here; false, having said why, when not */
static bool have_io_uring(void) {
    lc_result r = lio_run(NULL, quick_main, NULL);
    if (r.error != LC_ERR_NOSYS && r.error != LC_ERR_PERM && r.error != LC_ERR_OPNOTSUPP) return true;
    say("  lio_run on Linux: ");
    say(lc_error_name(r.error));
    say("\n");
    return false;
}

#define NO_IO_URING "io_uring not available"

/* Each errno Linux gives a read through the ring, on a handle of each
 * kind of fd that gives it, reaches the task as its LC_ERR_*, and the fd
 * is closed by lio_close: EBADF (a pipe's write end), EISDIR (a
 * directory), EINVAL (an eventfd read of fewer than 8 bytes), EFAULT (a
 * buffer the process may not write), the end of the stream (a pipe whose write end is closed), a
 * short count, and ECANCELED cut by a scope's cancel, LC_ERR_CANCELED */
enum { LR_BADF, LR_ISDIR, LR_INVAL, LR_FAULT, LR_EOF, LR_SHORT, LR_CANCELED, LR_CASES };

static int32_t lr_fd[LR_CASES];
static lc_result lr_got[LR_CASES];
static int32_t lr_closed[LR_CASES];
static void *lr_forbidden;
static bool lr_cancel_waits;

static void lr_read(uint32_t c) {
    lio_handle_result h = lio_adopt(lr_fd[c]);
    if (h.error != 0) {
        lr_got[c] = lc_err(1000 + h.error);
        return;
    }
    char buf[16];
    uint32_t len = c == LR_INVAL ? 4 : sizeof buf;
    void *at = c == LR_FAULT ? lr_forbidden : buf;
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)at, .len = len, .asked = len,
                       .on_handle = true, .handle = h.value };
    if (c == LR_CANCELED) lr_cancel_waits = true;
    lr_got[c] = lio_task_wait_op(&op, lio_after_ms(20000));
    lr_closed[c] = lio_close(h.value).error;
}

static void lr_task(void *arg) {
    lr_read((uint32_t)(uintptr_t)arg);
}

static void lr_main(void *arg) {
    (void)arg;
    lio_scope scope, cancelled;
    lio_scope_open(&scope);
    for (uint32_t c = 0; c < LR_CANCELED; c++)
        if (lio_spawn(&scope, lr_task, (void *)(uintptr_t)c).error != 0) lc_panic("test_fault: spawn");
    (void)lio_scope_close(&scope, lio_after_ms(30000));
    lio_scope_open(&cancelled);
    if (lio_spawn(&cancelled, lr_task, (void *)(uintptr_t)LR_CANCELED).error != 0) lc_panic("test_fault: spawn");
    (void)yield_until(&lr_cancel_waits);
    (void)lio_yield();
    lio_scope_cancel(&cancelled);
    (void)lio_scope_close(&cancelled, lio_after_ms(30000));
}

static void test_fault_each_error_linux_gives_a_read(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    int32_t p[6][2];
    for (int32_t i = 0; i < 6; i++) TEST_REQUIRE(lc_kernel_create_pipe(p[i], O_CLOEXEC) == 0);
    lc_sysret dir = lc_kernel_open_file("/", O_RDONLY | O_DIRECTORY | O_CLOEXEC, 0);
    TEST_REQUIRE(dir >= 0);
    lc_sysret efd = lc_kernel_create_event_fd(1, EFD_CLOEXEC);
    TEST_REQUIRE(efd >= 0);
    size_t page = lc_runtime_page_size();
    lr_forbidden = lc_kernel_map_memory(NULL, page, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    TEST_REQUIRE(lr_forbidden != MAP_FAILED);
    TEST_REQUIRE(lc_kernel_write_bytes(p[1][1], "abcd", 4) == 4);   /* for the bad buffer */
    TEST_REQUIRE(lc_kernel_write_bytes(p[2][1], "xyz", 3) == 3);    /* the short count */
    lc_kernel_close_file(p[0][1]);                                  /* the end of the stream */
    lr_fd[LR_BADF] = p[4][1];          /* a write end, read */
    lr_fd[LR_ISDIR] = (int32_t)dir;
    lr_fd[LR_INVAL] = (int32_t)efd;
    lr_fd[LR_FAULT] = p[1][0];
    lr_fd[LR_EOF] = p[0][0];
    lr_fd[LR_SHORT] = p[2][0];
    lr_fd[LR_CANCELED] = p[5][0];
    for (int32_t c = 0; c < LR_CASES; c++) lr_closed[c] = -1;
    lr_cancel_waits = false;
    uint32_t fds = open_fds();
    lc_result r = lio_run(NULL, lr_main, NULL);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT_EQ(lr_got[LR_BADF].error, LC_ERR_BADF);
    TEST_ASSERT_EQ(lr_got[LR_ISDIR].error, LC_ERR_ISDIR);
    TEST_ASSERT_EQ(lr_got[LR_INVAL].error, LC_ERR_INVAL);
    TEST_ASSERT_EQ(lr_got[LR_FAULT].error, LC_ERR_FAULT);
    TEST_ASSERT_EQ(lr_got[LR_EOF].error, 0);
    TEST_ASSERT_EQ(lr_got[LR_EOF].value, 0);
    TEST_ASSERT_EQ(lr_got[LR_SHORT].error, 0);
    TEST_ASSERT_EQ(lr_got[LR_SHORT].value, 3);
    TEST_ASSERT_EQ(lr_got[LR_CANCELED].error, LC_ERR_CANCELED);
    for (int32_t c = 0; c < LR_CASES; c++) {
        TEST_ASSERT_EQ(lr_closed[c], 0);
        TEST_ASSERT(!fd_open(lr_fd[c]));
    }
    TEST_ASSERT_EQ(open_fds(), fds - LR_CASES);
    lc_kernel_close_file(p[1][1]);
    lc_kernel_close_file(p[2][1]);
    lc_kernel_close_file(p[3][0]);
    lc_kernel_close_file(p[3][1]);
    lc_kernel_close_file(p[4][0]);
    lc_kernel_close_file(p[5][1]);
}

/* tests/uring_fault.h's filter on Linux: each enter that submits a full
 * queue, 512 SQEs, and waits for nothing fails with EAGAIN; a run of 600
 * readers gives the 88 that find no room LC_ERR_AGAIN, cancels the rest,
 * and leaves nothing */
static int32_t full_on_linux(void) {
    int32_t p[2];
    if (lc_kernel_create_pipe(p, O_CLOEXEC) != 0) return 10;
    uint32_t fds = open_fds();
    if (!refuse_flushes_of(512)) return 11;
    lc_result r = full_run(&lio_ring_linux, p[0]);
    if (r.error != 0 || r.value != 0) return 12;
    if (full_again != FULL_TASKS - 512u || full_cancelled != 512u || full_other != 0) {
        say_number("  refused ", full_again);
        say_number(", cancelled ", full_cancelled);
        say_number(", other ", full_other);
        say("\n");
        return 13;
    }
    if (open_fds() != fds) return 14;
    return 0;
}

static void test_fault_a_full_submission_queue_linux_will_not_take(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    if (!uring_fault_works()) TEST_SKIP("seccomp filters do not work here");
    TEST_ASSERT_EQ(in_child(full_on_linux, 60), 0);
}

/* A filter that fails every io_uring_enter that submits anything, its
 * to_submit, args[1] at 24 in struct seccomp_data, not 0, with EAGAIN, as
 * Linux does while it cannot allocate a request; an enter that submits
 * nothing gets through */
static bool refuse_every_submit(void) {
    static uf_bpf_insn filter[8];
    static uf_bpf_program program = { 8, filter };
    uf_bpf_insn f[8] = {
        { UF_BPF_LD_W_ABS, 0, 0, 4 },
        { UF_BPF_JEQ_K, 0, 5, UF_AUDIT_ARCH },
        { UF_BPF_LD_W_ABS, 0, 0, 0 },
        { UF_BPF_JEQ_K, 0, 3, (uint32_t)SYS_io_uring_enter },
        { UF_BPF_LD_W_ABS, 0, 0, 24 },
        { UF_BPF_JEQ_K, 1, 0, 0 },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ERRNO | LC_ERR_AGAIN },
        { UF_BPF_RET_K, 0, 0, UF_SECCOMP_RET_ALLOW },
    };
    for (int i = 0; i < 8; i++) filter[i] = f[i];
    (void)lc_kernel_prctl(UF_PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0);
    return lc_kernel_seccomp(UF_SECCOMP_SET_MODE_FILTER, 0, &program) == 0;
}

static int32_t refused_on_linux(void) {
    sc_before before = { .fds = open_fds() };
    sc_reset(1);
    before.pages = mapped_pages();
    if (!refuse_every_submit()) return 10;
    lio_options options = lio_options_default();
    options.stop_ms = 50;
    lc_result r = lio_run_on(counting(&lio_ring_linux, 1000), &options, refused_main, NULL);
    sc.enters = counted_enters;
    say_number("  enters ", (int64_t)sc.enters);
    say("\n");
    if (r.error != 0 || r.value != 2) return 11;
    sc_expect expect = { .bound_gives_up = true };
    if (sc_check(&sc_refused, r, &expect, before) != 0) return 12;
    return 0;
}

static void test_fault_linux_refusing_every_submit_is_not_asked_again_at_once(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    if (!uring_fault_works()) TEST_SKIP("seccomp filters do not work here");
    TEST_ASSERT_EQ(in_child(refused_on_linux, 60), 0);
}

/* ========================================================================
 * lightc's fault rules (./configure faultinject): the nth call of each
 * system call, every n, each errno
 * ======================================================================== */

#ifdef LC_FAULTINJECT

typedef struct {
    const char *name;
    int64_t     nr;
    int32_t     errors[8];
    bool        ring_only;   /* a call of Linux's ring, which the suite's kernel does not make */
    uint32_t    max_n;       /* the most n swept, 0 for every one */
} call_errors;

static const call_errors fi_calls[] = {
    { "io_uring_setup", SYS_io_uring_setup,
      { LC_ERR_NOMEM, LC_ERR_MFILE, LC_ERR_NFILE, LC_ERR_PERM, LC_ERR_NOSYS, LC_ERR_INVAL, LC_ERR_FAULT }, true, 0 },
    { "io_uring_register", SYS_io_uring_register,
      { LC_ERR_INVAL, LC_ERR_NOMEM, LC_ERR_BUSY, LC_ERR_FAULT, LC_ERR_INTR, LC_ERR_ACCES, LC_ERR_PERM }, true, 0 },
    { "io_uring_enter", SYS_io_uring_enter,
      { LC_ERR_INTR, LC_ERR_AGAIN, LC_ERR_BUSY, LC_ERR_TIME, LC_ERR_BADF, LC_ERR_NOMEM, LC_ERR_FAULT, LC_ERR_NXIO },
      true, 0 },
    { "madvise", SYS_madvise, { LC_ERR_NOMEM, LC_ERR_INVAL }, true, 0 },
    { "clock_gettime", SYS_clock_gettime, { LC_ERR_PERM }, true, 0 },
    { "clock_gettime", SYS_clock_gettime, { LC_ERR_INVAL }, true, 2 },
    { "mmap", SYS_mmap, { LC_ERR_NOMEM, LC_ERR_PERM }, false, 0 },
    { "mprotect", SYS_mprotect, { LC_ERR_NOMEM, LC_ERR_ACCES }, false, 0 },
    { "munmap", SYS_munmap, { LC_ERR_NOMEM, LC_ERR_INVAL }, false, 0 },
    { "getrandom", SYS_getrandom, { LC_ERR_INTR, LC_ERR_AGAIN, LC_ERR_NOSYS, LC_ERR_PERM }, false, 0 },
    { "eventfd2", SYS_eventfd2, { LC_ERR_MFILE, LC_ERR_NFILE, LC_ERR_NOMEM, LC_ERR_NODEV }, false, 0 },
    { "fcntl", SYS_fcntl, { LC_ERR_BADF }, false, 0 },
    { "close", SYS_close, { LC_ERR_INTR, LC_ERR_IO }, false, 0 },
};

static void sweep_every_call(const scenario *s, const lio_ring_kernel *k) {
    uint64_t base = base_enters(s, k);
    uint32_t cases = 0;
    for (size_t c = 0; c < sizeof fi_calls / sizeof fi_calls[0]; c++) {
        if (fi_calls[c].ring_only && k == &fk_kernel) continue;
        for (int32_t i = 0; i < 8 && fi_calls[c].errors[i] != 0; i++)
            cases += sweep(s, k, fi_calls[c].name, fi_calls[c].nr, fi_calls[c].errors[i], base, fi_calls[c].max_n);
    }
    say_number("  ", cases);
    say(" cases\n");
}

static void test_fault_each_call_beside_the_ring_fails_in_turn_on_the_suites_kernel(void) {
    const scenario *scenes[] = { &sc_empty, &sc_empty_stopper, &sc_core, &sc_core_stopper, &sc_stop };
    for (size_t s = 0; s < 5; s++) sweep_every_call(scenes[s], &fk_kernel);
}

static void test_fault_each_system_call_fails_in_turn_on_linux_empty(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    sweep_every_call(&sc_empty, &lio_ring_linux);
    sweep_every_call(&sc_empty_stopper, &lio_ring_linux);
}

static void test_fault_each_system_call_fails_in_turn_on_linux_core(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    sweep_every_call(&sc_core, &lio_ring_linux);
}

static void test_fault_each_system_call_fails_in_turn_on_linux_core_with_a_stopper(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    sweep_every_call(&sc_core_stopper, &lio_ring_linux);
}

static void test_fault_each_system_call_fails_in_turn_on_linux_stop(void) {
    if (!have_io_uring()) TEST_SKIP(NO_IO_URING);
    sweep_every_call(&sc_stop, &lio_ring_linux);
}

/* A call that fails every time from the first: getrandom interrupted for
 * ever gives LC_ERR_AGAIN after a bound of tries (src/handle.c), mmap
 * refused for ever LC_ERR_NOMEM, every enter EBADF the ring's failure;
 * none spins, none leaks */
static void test_fault_calls_that_fail_for_ever(void) {
    bool linux = have_io_uring();
    const lio_ring_kernel *kernels[] = { &fk_kernel, &lio_ring_linux };
    static const struct {
        int64_t nr;
        int32_t error;
    } cases[] = {
        { SYS_getrandom, LC_ERR_INTR }, { SYS_mmap, LC_ERR_NOMEM }, { SYS_io_uring_enter, LC_ERR_BADF },
        { SYS_clock_gettime, LC_ERR_PERM }, { SYS_eventfd2, LC_ERR_MFILE },
    };
    for (size_t k = 0; k < 2; k++) {
        if (k == 1 && !linux) continue;
        const scenario *scenes[] = { &sc_core_stopper, &sc_stop };
        for (size_t s = 0; s < 2; s++) {
            for (size_t c = 0; c < sizeof cases / sizeof cases[0]; c++) {
                if (k == 0 && (cases[c].nr == SYS_io_uring_enter || cases[c].nr == SYS_clock_gettime)) continue;
                fault f = { .call = "for ever", .at = cases[c].nr, .nth = 1, .count = 0, .error = cases[c].error };
                case_report report;
                int32_t status = run_case(scenes[s], kernels[k], &f, 1000, &report);
                if (status != CASE_HIT) {
                    say_number("\n  for ever: call ", cases[c].nr);
                    say_number(", kernel ", (int64_t)k);
                    say_number(", status ", status);
                    say("\n");
                }
                TEST_ASSERT_EQ(status, CASE_HIT);
                if (cases[c].nr == SYS_getrandom) TEST_ASSERT_EQ(report.hits, 16u);
            }
        }
    }
}

#endif /* LC_FAULTINJECT */

static void test_fault_rules_need_the_faultinject_build(void) {
#ifndef LC_FAULTINJECT
    TEST_SKIP("lightc's fault rules are in the faultinject build only: ./configure faultinject");
#endif
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    /* the suite's kernel: every mode */
    TEST_RUN(test_fault_each_completion_of_a_task_read);
    TEST_RUN(test_fault_a_read_cut_by_each_reason_and_each_answer_of_its_cancel);
    TEST_RUN(test_fault_each_completion_of_the_read_of_the_eventfd);
    TEST_RUN(test_fault_an_enter_that_fails_under_the_cancel_of_the_eventfds_read_is_the_runs_error);
    TEST_RUN(test_fault_each_call_of_the_ring_set_up_fails);
    TEST_RUN(test_fault_each_enter_fails_in_turn_with_each_errno);
    TEST_RUN(test_fault_every_enter_fails_from_each_one_on);
    TEST_RUN(test_fault_a_kernel_that_refuses_to_submit_a_few_times);
    TEST_RUN(test_fault_a_kernel_that_refuses_to_submit_for_ever_is_not_asked_again_at_once);
    TEST_RUN(test_fault_a_full_submission_queue_the_kernel_will_not_take);
    /* Linux, io_uring needed: every mode */
    TEST_RUN(test_fault_each_error_linux_gives_a_read);
    TEST_RUN(test_fault_a_full_submission_queue_linux_will_not_take);
    TEST_RUN(test_fault_linux_refusing_every_submit_is_not_asked_again_at_once);
    /* lightc's fault rules: the faultinject build */
    TEST_RUN(test_fault_rules_need_the_faultinject_build);
#ifdef LC_FAULTINJECT
    TEST_RUN(test_fault_each_call_beside_the_ring_fails_in_turn_on_the_suites_kernel);
    TEST_RUN(test_fault_each_system_call_fails_in_turn_on_linux_empty);
    TEST_RUN(test_fault_each_system_call_fails_in_turn_on_linux_core);
    TEST_RUN(test_fault_each_system_call_fails_in_turn_on_linux_core_with_a_stopper);
    TEST_RUN(test_fault_each_system_call_fails_in_turn_on_linux_stop);
    TEST_RUN(test_fault_calls_that_fail_for_ever);
#endif
    return test_main();
}
