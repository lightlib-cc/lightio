/*
 * test_handle.c — the handles of lio_run (src/handle.c): lio_adopt,
 * lio_release and lio_close.
 *
 * Each run is on a kernel of the suite's own, through the ring's seam, as
 * test_task's are, so the suite needs no io_uring. It does what A.8 asks of
 * a kernel: it reads the SQEs at each enter; does an IORING_OP_READ on the
 * fd it names, which the suite makes a non-blocking pipe's, with read(2),
 * at once or at a later enter once there is data; does an
 * IORING_OP_ASYNC_CANCEL as the test asks, as Linux may (the target's
 * completion before the cancel's, or after it; the target completing
 * first, with the cancel finding nothing; or -EALREADY, the target
 * completing later); posts the completions; and closes a handle's fd for
 * the loop (the seam's close_file), recording the order of all of it.
 *
 * At each close it checks design.md's 2.5: that no read the kernel holds,
 * no SQE published and not yet taken, and no completion posted and not yet
 * reaped names the fd. Each test asserts that none of those checks failed.
 *
 * What it checks, as A.8's "Done when" asks:
 *   - a stale, forged or closed handle gives LC_ERR_BADF from every call
 *     that takes a handle, and changes nothing: a table of the calls (each
 *     one later added joins it) against a table of bad handles (all-zero,
 *     random 64-bit values, an index past the table, each wrong generation,
 *     a closed one, a released one, one of an earlier run, one of a loop on
 *     another thread);
 *   - a close during a read ends the read, with LC_ERR_BADF, before the fd
 *     is closed: with each order the kernel may complete a cancel in, with
 *     two reads, and with a close whose cancels the ring cannot take yet,
 *     which wait on the run's list of cancels (A.7's) for a later pass.
 * And lio_release's LC_ERR_BUSY, the index taken again only once its fd is
 * closed (4.4), LC_ERR_MFILE at the cap, the generations' start at random
 * (4.3), and each misuse a death test. And how a close meets A.7's
 * deadlines: it takes the wait's deadline out of the heap; a deadline, or a
 * cancel of the scope, that ended the wait first keeps its reason (one
 * result, 5.3); and a read whose deadline cut it leaves the handle as it was.
 *
 * No public call waits on a handle in this release (lio_ready is O.1's), so
 * the reads are made through lio_task_wait_op with a handle (src/task.h's
 * lio_task_op, on_handle), the shape of each such call to come.
 */

#include "test.h"
#include "../src/handle.h"
#include "../src/ops.h"
#include "../src/task.h"
#include <lightc/heap.h>
#include <lightc/print.h>
#include <lightc/signal.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <lightio/version.h>
#include <stdatomic.h>

/* ===== A kernel of the suite's own ===== */

#define FAKE_FD    1000   /* the first ring's fd: none of the process's */
#define FAKE_RINGS 64
#define FAKE_SQ    512    /* the most entries of a run's queues (A.10: its max_tasks gives them, src/task.c) */
#define FAKE_CQ    65536
#define FAKE_OPS   4096
#define FAKE_FDS   4096
#define FAKE_EVENTS 16384

typedef struct {
    _Atomic(bool) enabled;
    uint8_t      *queues;
    lio_uring_sqe *sqes;
    uint32_t      sq, cq;    /* A.10: its entries, as the run asked */
} fake_ring;

static fake_ring fake_rings[FAKE_RINGS];
static _Atomic(uint32_t) fake_setups, fake_open_rings;
static fake_ring *fake_active;   /* the ring of the run whose reads the kernel does */

/* A read the kernel holds, or has completed */
typedef struct {
    uint64_t user_data;
    int32_t  fd;
    uint64_t addr;
    uint32_t len;
    int32_t  later;       /* its result, once a cancel found it running (-EALREADY) */
    bool     live;
    bool     ends_later;
} fake_op;

static fake_op  fake_ops[FAKE_OPS];
static uint32_t fake_op_count;

/* What the kernel did, in order */
typedef enum { EV_READ = 1, EV_CANCEL, EV_DONE, EV_CLOSE } fake_event_kind;
typedef struct {
    uint8_t  kind;
    int32_t  fd;
    uint64_t user_data;
    int32_t  res;
} fake_event;

static fake_event fake_events[FAKE_EVENTS];
static _Atomic(uint32_t) fake_event_count;
static _Atomic(uint32_t) fake_violations;
static bool fake_closed[FAKE_FDS];    /* closed by a loop, and not opened again by the suite */
static int32_t fake_cq_fd[FAKE_CQ];   /* the fd of each completion posted */

/* How the kernel answers a cancel */
typedef enum {
    CANCEL_FINDS,          /* the target's -ECANCELED, then the cancel's 0 */
    CANCEL_FINDS_REVERSED, /* the cancel's 0, then the target's -ECANCELED */
    CANCEL_RACES_DATA,     /* the target completes first, where it has data; the cancel finds nothing */
    CANCEL_ALREADY,        /* -EALREADY: the target completes at the next enter, with fake_later */
} cancel_mode;

static cancel_mode fake_cancel_mode;
static int32_t fake_later = -LC_ERR_INTR;
static uint32_t fake_hold_enters;     /* enters to come that take no SQE */
static void (*fake_on_wait)(void);    /* what "another process" does while the run waits */
static uint32_t fake_stuck;
static _Atomic(uint32_t) fake_enters;

/* The random bytes the kernel gives: Linux's, or the suite's */
static _Atomic(int32_t) fake_random_error;   /* an errno to give, or 0 */
static _Atomic(uint32_t) fake_random_short;  /* give this many bytes, at most, a call */
static _Atomic(bool) fake_random_fixed;
static uint64_t fake_random_value;

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static void violation(const char *what, int32_t fd) {
    say("  fake kernel: ");
    say(what);
    say(", fd ");
    lc_print_signed(TEST_FD, fd);
    say("\n");
    atomic_fetch_add(&fake_violations, 1);
}

static void note(uint8_t kind, int32_t fd, uint64_t user_data, int32_t res) {
    uint32_t at = atomic_fetch_add(&fake_event_count, 1);
    if (at < FAKE_EVENTS) fake_events[at] = (fake_event){ kind, fd, user_data, res };
}

static uint32_t *word(const fake_ring *r, uint32_t offset) {
    return (uint32_t *)(r->queues + offset);
}

static lio_uring_cqe *fake_cqes(const fake_ring *r) {
    return (lio_uring_cqe *)(r->queues + 64);
}

static uint32_t *fake_sq_array(const fake_ring *r) {
    return (uint32_t *)(r->queues + 64 + r->cq * sizeof(lio_uring_cqe));
}

static uint32_t fake_cq_ready(const fake_ring *r) {
    return __atomic_load_n(word(r, 12), __ATOMIC_ACQUIRE) - __atomic_load_n(word(r, 8), __ATOMIC_ACQUIRE);
}

static lc_sysret fake_setup(uint32_t entries, lio_uring_params *params) {
    uint32_t flags = params->flags, cq = params->cq_entries;
    lc_bytes_fill(params, 0, sizeof *params);
    params->flags = flags;
    params->sq_entries = entries;
    params->cq_entries = cq;
    params->features = 0xffff;
    params->sq_off.head = 0;
    params->sq_off.tail = 4;
    params->cq_off.head = 8;
    params->cq_off.tail = 12;
    params->sq_off.ring_mask = 16;
    params->cq_off.ring_mask = 20;
    params->sq_off.ring_entries = 24;
    params->cq_off.ring_entries = 28;
    params->sq_off.dropped = 32;
    params->sq_off.flags = 36;
    params->cq_off.flags = 40;
    params->cq_off.overflow = 44;
    params->cq_off.cqes = 64;
    params->sq_off.array = 64 + cq * (uint32_t)sizeof(lio_uring_cqe);
    uint32_t n = atomic_fetch_add(&fake_setups, 1);
    if (n >= FAKE_RINGS || entries > FAKE_SQ || cq > FAKE_CQ || cq < entries) return -LC_ERR_NOMEM;
    fake_rings[n].sq = entries;
    fake_rings[n].cq = cq;
    atomic_fetch_add(&fake_open_rings, 1);
    return FAKE_FD + (int32_t)n;
}

static lc_result_ptr fake_map(int32_t fd, size_t length, uint64_t offset) {
    void *at = lc_kernel_map_memory(NULL, length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (at == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    fake_ring *r = &fake_rings[fd - FAKE_FD];
    if (offset == LIO_IORING_OFF_SQES) {
        r->sqes = at;
    } else {
        r->queues = at;
        uint32_t *w = at;
        w[16 / 4] = r->sq - 1;
        w[20 / 4] = r->cq - 1;
        w[24 / 4] = r->sq;
        w[28 / 4] = r->cq;
    }
    return lc_ok_ptr(at);
}

static void fake_unmap(void *address, size_t length) {
    (void)lc_kernel_unmap_memory(address, length);
}

static void fake_close(int32_t fd) {
    if (fake_active == &fake_rings[fd - FAKE_FD]) fake_active = NULL;
    atomic_fetch_sub(&fake_open_rings, 1);
}

static lc_sysret fake_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)arg;
    (void)nr_args;
    fake_ring *r = &fake_rings[fd - FAKE_FD];
    if (atomic_load(&r->enabled)) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) atomic_store(&r->enabled, true);
    return 0;
}

/* Post a completion; `fd` is the fd of the read it is of, or of the read
 * a cancel named */
static void post(fake_ring *r, uint64_t user_data, int32_t res, int32_t fd) {
    uint32_t tail = __atomic_load_n(word(r, 12), __ATOMIC_RELAXED);
    if (tail - __atomic_load_n(word(r, 8), __ATOMIC_ACQUIRE) >= r->cq) {
        violation("the completion queue overflows", fd);
        return;
    }
    fake_cqes(r)[tail & (r->cq - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    fake_cq_fd[tail & (r->cq - 1)] = fd;
    __atomic_store_n(word(r, 12), tail + 1, __ATOMIC_RELEASE);
    note(EV_DONE, fd, user_data, res);
}

static fake_op *fake_find(uint64_t user_data, bool live) {
    for (uint32_t i = fake_op_count; i-- > 0;)
        if (fake_ops[i].user_data == user_data && (!live || fake_ops[i].live)) return &fake_ops[i];
    return NULL;
}

/* A read held: done now where its fd has data, or an end, or an error */
static bool fake_try(fake_ring *r, fake_op *op) {
    lc_sysret n;
    if (op->ends_later) n = op->later;
    else n = lc_kernel_read_bytes(op->fd, (void *)(uintptr_t)op->addr, op->len);
    if (n == -LC_ERR_AGAIN) return false;
    op->live = false;
    post(r, op->user_data, (int32_t)n, op->fd);
    return true;
}

static void fake_progress(fake_ring *r) {
    for (uint32_t i = 0; i < fake_op_count; i++)
        if (fake_ops[i].live) (void)fake_try(r, &fake_ops[i]);
}

static void fake_take(fake_ring *r, const lio_uring_sqe *sqe) {
    if (sqe->opcode == LIO_IORING_OP_READ) {
        note(EV_READ, sqe->fd, sqe->user_data, 0);
        if (sqe->fd >= 0 && sqe->fd < FAKE_FDS && fake_closed[sqe->fd])
            violation("a read of an fd a loop has closed", sqe->fd);
        if (fake_op_count == FAKE_OPS) {
            violation("too many reads", sqe->fd);
            return;
        }
        fake_ops[fake_op_count++] = (fake_op){ .user_data = sqe->user_data, .fd = sqe->fd, .addr = sqe->addr,
                                               .len = sqe->len, .live = true };
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL) {
        violation("an opcode the run's ring does not allow", sqe->fd);
        post(r, sqe->user_data, -LC_ERR_ACCES, -1);
        return;
    }
    fake_op *target = fake_find(sqe->addr, true);
    const fake_op *named = target != NULL ? target : fake_find(sqe->addr, false);
    int32_t fd = named != NULL ? named->fd : -1;
    note(EV_CANCEL, fd, sqe->addr, 0);
    if (target == NULL || target->ends_later) {
        post(r, sqe->user_data, target == NULL ? -LC_ERR_NOENT : -LC_ERR_ALREADY, fd);
        return;
    }
    switch (fake_cancel_mode) {
    case CANCEL_RACES_DATA:
        if (fake_try(r, target)) {
            post(r, sqe->user_data, -LC_ERR_NOENT, fd);
            return;
        }
        [[fallthrough]];
    case CANCEL_FINDS:
        target->live = false;
        post(r, target->user_data, -LC_ERR_CANCELED, fd);
        post(r, sqe->user_data, 0, fd);
        return;
    case CANCEL_FINDS_REVERSED:
        target->live = false;
        post(r, sqe->user_data, 0, fd);
        post(r, target->user_data, -LC_ERR_CANCELED, fd);
        return;
    case CANCEL_ALREADY:
        target->ends_later = true;
        target->later = fake_later;
        post(r, sqe->user_data, -LC_ERR_ALREADY, fd);
        return;
    }
}

static lc_sysret fake_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)flags;
    fake_ring *r = &fake_rings[fd - FAKE_FD];
    fake_active = r;
    atomic_fetch_add(&fake_enters, 1);
    uint32_t taken = 0;
    if (fake_hold_enters > 0) {
        fake_hold_enters--;
    } else {
        uint32_t head = __atomic_load_n(word(r, 0), __ATOMIC_RELAXED);
        uint32_t tail = __atomic_load_n(word(r, 4), __ATOMIC_ACQUIRE);
        taken = to_submit < tail - head ? to_submit : tail - head;
        for (uint32_t i = 0; i < taken; i++) {
            uint32_t index = fake_sq_array(r)[(head + i) & (r->sq - 1)];
            fake_take(r, &r->sqes[index & (r->sq - 1)]);
        }
        __atomic_store_n(word(r, 0), head + taken, __ATOMIC_RELEASE);
    }
    fake_progress(r);
    if (min_complete > 0 && fake_cq_ready(r) == 0) {
        if (fake_on_wait != NULL) {
            fake_on_wait();
            fake_progress(r);
        }
        if (fake_cq_ready(r) == 0) {
            if (++fake_stuck >= 64) {
                say("  fake kernel: the run waits for what nothing will complete\n");
                lc_kernel_exit(97);
            }
            return -LC_ERR_INTR;
        }
    }
    fake_stuck = 0;
    return (lc_sysret)taken;
}

/* The loop closes a handle's fd: 2.5, checked; then closed for real */
static lc_sysret fake_close_file(int32_t fd) {
    note(EV_CLOSE, fd, 0, 0);
    for (uint32_t i = 0; i < fake_op_count; i++)
        if (fake_ops[i].live && fake_ops[i].fd == fd) violation("an fd closed while a read the kernel holds names it", fd);
    fake_ring *r = fake_active;
    if (r != NULL && r->queues != NULL) {
        uint32_t head = __atomic_load_n(word(r, 0), __ATOMIC_RELAXED);
        uint32_t tail = __atomic_load_n(word(r, 4), __ATOMIC_ACQUIRE);
        for (uint32_t at = head; at != tail; at++) {
            const lio_uring_sqe *sqe = &r->sqes[fake_sq_array(r)[at & (r->sq - 1)] & (r->sq - 1)];
            if (sqe->opcode == LIO_IORING_OP_READ && sqe->fd == fd)
                violation("an fd closed while an SQE not yet taken names it", fd);
        }
        uint32_t cq_head = __atomic_load_n(word(r, 8), __ATOMIC_ACQUIRE);
        uint32_t cq_tail = __atomic_load_n(word(r, 12), __ATOMIC_RELAXED);
        for (uint32_t at = cq_head; at != cq_tail; at++)
            if (fake_cq_fd[at & (r->cq - 1)] == fd)
                violation("an fd closed before a completion that names it was reaped", fd);
    }
    if (fd >= 0 && fd < FAKE_FDS) fake_closed[fd] = true;
    return lc_kernel_close_file(fd);
}

static lc_sysret fake_random(void *buffer, size_t length) {
    int32_t error = atomic_load(&fake_random_error);
    if (error != 0) return -error;
    size_t most = atomic_load(&fake_random_short);
    if (most != 0 && length > most) length = most;
    if (atomic_load(&fake_random_fixed)) {
        uint8_t bytes[sizeof fake_random_value];
        lc_bytes_copy(bytes, &fake_random_value, sizeof bytes);
        lc_bytes_copy(buffer, bytes, length < sizeof bytes ? length : sizeof bytes);
        return (lc_sysret)(length < sizeof bytes ? length : sizeof bytes);
    }
    return lc_kernel_get_random(buffer, length, 0);
}

static const lio_ring_kernel fake_kernel = {
    .setup = fake_setup, .enter = fake_enter, .register_ring = fake_register,
    .map = fake_map, .unmap = fake_unmap, .close = fake_close,
    .random = fake_random, .close_file = fake_close_file,
};

/* For loops on two threads at once: Linux's close(2) and getrandom */
static const lio_ring_kernel fake_kernel_plain = {
    .setup = fake_setup, .enter = fake_enter, .register_ring = fake_register,
    .map = fake_map, .unmap = fake_unmap, .close = fake_close,
};

static lc_result run(const lio_options *options, lio_task_fn main, void *arg) {
    return lio_run_on(&fake_kernel, options, main, arg);
}

static lio_options with_max_handles(uint32_t max) {
    lio_options o = lio_options_default();
    o.max_handles = max;
    return o;
}

/* A non-blocking pipe: [0] to read, [1] to write */
static void make_pipe(int32_t fds[2]) {
    TEST_REQUIRE(lc_kernel_create_pipe(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    TEST_REQUIRE(fds[0] < FAKE_FDS && fds[1] < FAKE_FDS);
    fake_closed[fds[0]] = fake_closed[fds[1]] = false;
}

static bool fd_open(int32_t fd) {
    return lc_kernel_fcntl(fd, F_GETFD, 0) >= 0;
}

static uint32_t index_of(lio_handle h) {
    return (uint32_t)(h.bits & LIO_HANDLE_INDEX_MASK);
}

static uint64_t generation_of(lio_handle h) {
    return h.bits >> LIO_HANDLE_INDEX_BITS;
}

static lio_handle handle_at(uint32_t index, uint64_t generation) {
    return (lio_handle){ (generation & LIO_HANDLE_GENERATION_MASK) << LIO_HANDLE_INDEX_BITS | index };
}

/* A read of up to `len` bytes into `buffer`, through the handle, until
 * `by`, as a module's call on a handle will make it */
static lc_result read_by(lio_handle h, void *buffer, uint32_t len, lio_deadline by) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buffer, .len = len,
                       .asked = len, .on_handle = true, .handle = h };
    return lio_task_wait_op(&op, by);
}

static lc_result read_on(lio_handle h, void *buffer, uint32_t len) {
    return read_by(h, buffer, len, LIO_NO_DEADLINE);
}

/* The position in the kernel's record of the close of fd, which must be
 * there once; and that every completion naming fd came before it */
static uint32_t close_of(int32_t fd) {
    uint32_t count = atomic_load(&fake_event_count), at = UINT32_MAX, closes = 0;
    for (uint32_t i = 0; i < count; i++)
        if (fake_events[i].kind == EV_CLOSE && fake_events[i].fd == fd) {
            at = i;
            closes++;
        }
    TEST_ASSERT_EQ(closes, 1u);
    for (uint32_t i = at + 1; i < count && at != UINT32_MAX; i++)
        TEST_ASSERT(!((fake_events[i].kind == EV_DONE || fake_events[i].kind == EV_READ) && fake_events[i].fd == fd));
    return at;
}

static uint32_t events_of(uint8_t kind, int32_t fd) {
    uint32_t count = atomic_load(&fake_event_count), n = 0;
    for (uint32_t i = 0; i < count; i++) n += fake_events[i].kind == kind && fake_events[i].fd == fd;
    return n;
}

static bool counts_equal(lio_handle_counts a, lio_handle_counts b) {
    return lc_bytes_compare(&a, &b, sizeof a) == 0;
}

static void dies(void) {
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
}

/* ===== Adopt, release, close ===== */

static int32_t pipe_a[2], pipe_b[2], pipe_c[2];

static void adopts_releases_and_closes(void *arg) {
    (void)arg;
    lio_handle_result a = lio_adopt(pipe_a[0]);
    lio_handle_result b = lio_adopt(pipe_b[0]);
    TEST_ASSERT_EQ(a.error, 0);
    TEST_ASSERT_EQ(b.error, 0);
    TEST_ASSERT(a.value.bits != 0 && b.value.bits != 0 && a.value.bits != b.value.bits);
    TEST_ASSERT_EQ(index_of(a.value), 0u);
    TEST_ASSERT_EQ(index_of(b.value), 1u);
    TEST_ASSERT(generation_of(a.value) != 0 && generation_of(b.value) != 0);

    /* A close with nothing in flight closes the fd before it returns */
    TEST_ASSERT_OK(lio_close(a.value));
    TEST_ASSERT(!fd_open(pipe_a[0]));
    TEST_ASSERT_EQ(events_of(EV_CLOSE, pipe_a[0]), 1u);

    /* A release gives the fd back, open, and the loop closes it never */
    lc_result fd = lio_release(b.value);
    TEST_ASSERT_OK(fd);
    TEST_ASSERT_EQ(fd.value, pipe_b[0]);
    TEST_ASSERT(fd_open(pipe_b[0]));

    lio_handle_counts c = lio_handles_counts_now();
    TEST_ASSERT_EQ(c.adopted, 2u);
    TEST_ASSERT_EQ(c.closed, 1u);
    TEST_ASSERT_EQ(c.released, 1u);
    TEST_ASSERT_EQ(c.fds_closed, 1u);
    TEST_ASSERT_EQ(c.deferred, 0u);
}

static void test_handle_adopt_release_and_close(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    TEST_REQUIRE_OK(run(NULL, adopts_releases_and_closes, NULL));
    TEST_ASSERT(fd_open(pipe_b[0]));
    TEST_ASSERT_EQ(events_of(EV_CLOSE, pipe_b[0]), 0u);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
    TEST_ASSERT_EQ(atomic_load(&fake_open_rings), 0u);
}

static void keeps_three_open(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_adopt(pipe_a[0]).error, 0);
    TEST_ASSERT_EQ(lio_adopt(pipe_b[0]).error, 0);
    lio_handle_result c = lio_adopt(pipe_c[0]);
    TEST_ASSERT_EQ(c.error, 0);
    TEST_ASSERT_OK(lio_release(c.value));
}

static void test_handle_the_end_of_the_run_closes_what_is_open(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    make_pipe(pipe_c);
    TEST_REQUIRE_OK(run(NULL, keeps_three_open, NULL));
    TEST_ASSERT(!fd_open(pipe_a[0]));
    TEST_ASSERT(!fd_open(pipe_b[0]));
    TEST_ASSERT(fd_open(pipe_c[0]));   /* released: the program's again */
    TEST_ASSERT_EQ(events_of(EV_CLOSE, pipe_a[0]), 1u);
    TEST_ASSERT_EQ(events_of(EV_CLOSE, pipe_b[0]), 1u);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

static int32_t ring_fd;

static void adopts_what_it_must_not(void *arg) {
    (void)arg;
    lio_handle_counts before = lio_handles_counts_now();
    TEST_ASSERT_EQ(lio_adopt(-1).error, LC_ERR_BADF);
    TEST_ASSERT_EQ(lio_adopt(INT32_MIN).error, LC_ERR_BADF);
    TEST_ASSERT_EQ(lio_adopt(pipe_c[0]).error, LC_ERR_BADF);   /* closed */
    lio_handle_result a = lio_adopt(pipe_a[0]);
    TEST_ASSERT_EQ(a.error, 0);
    lio_handle_result again = lio_adopt(pipe_a[0]);
    TEST_ASSERT_EQ(again.error, LC_ERR_EXIST);
    TEST_ASSERT_EQ(again.value.bits, 0u);
    TEST_ASSERT_EQ(lio_adopt(ring_fd).error, LC_ERR_EXIST);    /* the loop's own ring */
    lio_handle_counts after = lio_handles_counts_now();
    TEST_ASSERT_EQ(after.adopted, before.adopted + 1);
    /* Released, it may be adopted again, under a handle of its own */
    TEST_ASSERT_OK(lio_release(a.value));
    lio_handle_result b = lio_adopt(pipe_a[0]);
    TEST_ASSERT_EQ(b.error, 0);
    TEST_ASSERT(b.value.bits != a.value.bits);
    TEST_ASSERT_OK(lio_release(b.value));
}

static void test_handle_adopt_refuses_what_is_not_an_fd_of_its_own(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_c);
    (void)lc_kernel_close_file(pipe_c[0]);
    /* The ring's fd of the next run, made a real fd of the process's, as
     * a ring's is on Linux */
    ring_fd = FAKE_FD + (int32_t)atomic_load(&fake_setups);
    TEST_REQUIRE(lc_kernel_duplicate_fd(pipe_a[1], ring_fd, O_CLOEXEC) == ring_fd);
    TEST_REQUIRE_OK(run(NULL, adopts_what_it_must_not, NULL));
    TEST_ASSERT(fd_open(pipe_a[0]));
}

static void keeps_flags(void *arg) {
    (void)arg;
    lio_handle_result a = lio_adopt(pipe_a[0]);   /* non-blocking, close-on-exec */
    lio_handle_result b = lio_adopt(pipe_b[0]);   /* neither */
    TEST_ASSERT_EQ(a.error, 0);
    TEST_ASSERT_EQ(b.error, 0);
    TEST_ASSERT_OK(lio_release(a.value));
    TEST_ASSERT_OK(lio_release(b.value));
}

static void test_handle_adopt_and_release_keep_the_fds_flags(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE(lc_kernel_create_pipe(pipe_b, 0) == 0);
    TEST_REQUIRE_OK(run(NULL, keeps_flags, NULL));
    TEST_ASSERT(lc_kernel_fcntl(pipe_a[0], F_GETFL, 0) & O_NONBLOCK);
    TEST_ASSERT(lc_kernel_fcntl(pipe_a[0], F_GETFD, 0) & FD_CLOEXEC);
    TEST_ASSERT(!(lc_kernel_fcntl(pipe_b[0], F_GETFL, 0) & O_NONBLOCK));
    TEST_ASSERT(!(lc_kernel_fcntl(pipe_b[0], F_GETFD, 0) & FD_CLOEXEC));
}

/* ===== Bad handles, against every call that takes one ===== */

typedef struct {
    const char *name;
    lc_result (*call)(lio_handle handle);
} handle_call;

static lc_result call_close(lio_handle h) {
    return lio_close(h);
}

static lc_result call_release(lio_handle h) {
    return lio_release(h);
}

static lc_result call_read(lio_handle h) {
    char buffer[8];
    return read_on(h, buffer, sizeof buffer);
}

/* Every call that takes a handle: each one a later item adds joins it */
static const handle_call every_call[] = {
    { "lio_close", call_close },
    { "lio_release", call_release },
    { "lio_task_wait_op on a handle", call_read },
};
#define CALLS (sizeof every_call / sizeof every_call[0])

#define BAD_MAX 1024
static lio_handle bad[BAD_MAX];
static uint32_t bad_count;
static lio_handle earlier_run[3];   /* the handles of a run before this one */

static void add_bad(lio_handle h) {
    if (bad_count < BAD_MAX) bad[bad_count++] = h;
}

static uint64_t xorshift(uint64_t *s) {
    *s ^= *s << 13;
    *s ^= *s >> 7;
    *s ^= *s << 17;
    return *s;
}

static void keeps_earlier(void *arg) {
    (void)arg;
    int32_t *fds[3] = { pipe_a, pipe_b, pipe_c };
    for (uint32_t i = 0; i < 3; i++) {
        lio_handle_result h = lio_adopt(fds[i][0]);
        TEST_ASSERT_EQ(h.error, 0);
        earlier_run[i] = h.value;
        TEST_ASSERT_OK(lio_release(h.value));
    }
}

static void every_call_refuses_bad_handles(void *arg) {
    (void)arg;
    int32_t extra[2][2];
    make_pipe(extra[0]);
    make_pipe(extra[1]);
    /* Three open, on the indexes the earlier run used too */
    lio_handle good[3];
    int32_t *fds[3] = { pipe_a, pipe_b, pipe_c };
    for (uint32_t i = 0; i < 3; i++) {
        lio_handle_result h = lio_adopt(fds[i][0]);
        TEST_REQUIRE(h.error == 0);
        good[i] = h.value;
        TEST_ASSERT_EQ(index_of(good[i]), i);
        TEST_ASSERT(good[i].bits != earlier_run[i].bits);
    }
    /* One closed, one released: indexes 3 and 4, free now */
    lio_handle_result closed = lio_adopt(extra[0][0]);
    lio_handle_result released = lio_adopt(extra[1][0]);
    TEST_REQUIRE(closed.error == 0 && released.error == 0);
    TEST_ASSERT_OK(lio_close(closed.value));
    TEST_ASSERT_OK(lio_release(released.value));

    bad_count = 0;
    add_bad((lio_handle){ 0 });
    add_bad(closed.value);
    add_bad(released.value);
    for (uint32_t i = 0; i < 3; i++) add_bad(earlier_run[i]);
    /* Each wrong generation of an open one: one bit of it flipped, one
     * more, one less, and 0; and its generation on every other index */
    for (uint32_t i = 0; i < 3; i++) {
        uint64_t g = generation_of(good[i]);
        for (uint32_t b = 0; b < LIO_HANDLE_GENERATION_BITS; b++) add_bad(handle_at(i, g ^ (1ULL << b)));
        add_bad(handle_at(i, g + 1));
        add_bad(handle_at(i, g - 1));
        add_bad(handle_at(i, 0));
        for (uint32_t j = 0; j < 5; j++)
            if (j != i) add_bad(handle_at(j, g));
    }
    /* Indexes past the table's used part, and past the table */
    uint64_t g0 = generation_of(good[0]);
    uint32_t past[] = { 5, 6, 100, LIO_MAX_HANDLES_DEFAULT - 1, LIO_MAX_HANDLES_DEFAULT, LIO_MAX_HANDLES_LIMIT,
                        (uint32_t)LIO_HANDLE_INDEX_MASK };
    for (uint32_t i = 0; i < sizeof past / sizeof past[0]; i++) add_bad(handle_at(past[i], g0));
    /* Random 64-bit values */
    uint64_t s = 0x9E3779B97F4A7C15ULL;
    while (bad_count < BAD_MAX) {
        lio_handle h = { xorshift(&s) };
        bool is_good = false;
        for (uint32_t i = 0; i < 3; i++) is_good |= h.bits == good[i].bits;
        if (!is_good) add_bad(h);
    }

    lio_handle_counts before = lio_handles_counts_now();
    uint32_t events = atomic_load(&fake_event_count);
    for (uint32_t c = 0; c < CALLS; c++) {
        uint32_t refused = 0;
        for (uint32_t i = 0; i < bad_count; i++) refused += every_call[c].call(bad[i]).error == LC_ERR_BADF;
        if (refused != bad_count) {
            say("  ");
            say(every_call[c].name);
            say(" took a bad handle\n");
        }
        TEST_ASSERT_EQ(refused, bad_count);
    }
    /* And touched nothing: no count, no operation, no close */
    TEST_ASSERT(counts_equal(before, lio_handles_counts_now()));
    TEST_ASSERT(!lio_ops_busy(lio_run_table()));
    TEST_ASSERT_OK(lio_yield());
    TEST_ASSERT_EQ(atomic_load(&fake_event_count), events);
    TEST_ASSERT(fd_open(pipe_a[0]) && fd_open(pipe_b[0]) && fd_open(pipe_c[0]));

    /* The open ones work as before: a read with data, then a release */
    TEST_REQUIRE(lc_kernel_write_bytes(pipe_b[1], "hey", 3) == 3);
    char got[8];
    lc_result r = read_on(good[1], got, sizeof got);
    TEST_ASSERT_OK(r);
    TEST_ASSERT_EQ(r.value, 3);
    TEST_ASSERT_EQ(events_of(EV_READ, pipe_b[0]), 1u);
    for (uint32_t i = 0; i < 3; i++) {
        lc_result fd = lio_release(good[i]);
        TEST_ASSERT_OK(fd);
        TEST_ASSERT_EQ(fd.value, fds[i][0]);
    }
}

static void test_handle_a_stale_forged_or_closed_handle_is_badf_from_every_call(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    make_pipe(pipe_c);
    TEST_REQUIRE_OK(run(NULL, keeps_earlier, NULL));
    TEST_REQUIRE_OK(run(NULL, every_call_refuses_bad_handles, NULL));
    TEST_ASSERT_EQ(bad_count, (uint32_t)BAD_MAX);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* Two loops at once, on two threads: each one's handle is BADF in the
 * other, at the same index */
static _Atomic(uint64_t) thread_handle;   /* the first loop's, once adopted */
static _Atomic(int32_t) thread_step;
static _Atomic(int32_t) thread_refused;

static void first_loop(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_ASSERT_EQ(h.error, 0);
    atomic_store(&thread_handle, h.value.bits);
    atomic_store(&thread_step, 1);
    while (atomic_load(&thread_step) != 2) {
        TEST_ASSERT_OK(lio_yield());
        lc_time_sleep_milliseconds(1);
    }
    TEST_ASSERT_OK(lio_close(h.value));
}

static void second_loop(void *arg) {
    (void)arg;
    lio_handle_result own = lio_adopt(pipe_b[0]);
    TEST_ASSERT_EQ(own.error, 0);
    lio_handle other = { atomic_load(&thread_handle) };
    TEST_ASSERT_EQ(index_of(other), index_of(own.value));
    int32_t refused = 0;
    for (uint32_t c = 0; c < CALLS; c++) refused += every_call[c].call(other).error == LC_ERR_BADF;
    atomic_store(&thread_refused, refused);
    TEST_ASSERT_OK(lio_release(own.value));
}

static int32_t runs_first(void *arg) {
    (void)arg;
    return lio_run_on(&fake_kernel_plain, NULL, first_loop, NULL).error;
}

static int32_t runs_second(void *arg) {
    (void)arg;
    while (atomic_load(&thread_step) != 1) lc_time_sleep_milliseconds(1);
    lc_result r = lio_run_on(&fake_kernel_plain, NULL, second_loop, NULL);
    atomic_store(&thread_step, 2);
    return r.error;
}

static void test_handle_a_handle_of_a_loop_on_another_thread_is_badf(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    lc_thread a, b;
    TEST_REQUIRE_OK(lc_thread_create(&a, runs_first, NULL));
    TEST_REQUIRE_OK(lc_thread_create(&b, runs_second, NULL));
    lc_thread_join(&a);
    lc_thread_join(&b);
    TEST_ASSERT_EQ(atomic_load(&thread_refused), (int32_t)CALLS);
    TEST_ASSERT(!fd_open(pipe_a[0]));
    TEST_ASSERT(fd_open(pipe_b[0]));
    TEST_ASSERT_EQ(atomic_load(&fake_open_rings), 0u);
}

/* ===== A close during a read ===== */

typedef struct {
    lio_handle handle;
    lc_result  result;
    bool       done;
    char       buffer[16];
} reader;

static reader readers[600];
static reader one_reader;
static lio_handle shared;
static uint32_t reader_count;

static void reads(void *arg) {
    reader *r = arg;
    r->result = read_on(r->handle, r->buffer, sizeof r->buffer);
    r->done = true;
}

static void writes_then_closes(void *arg) {
    (void)arg;
    TEST_REQUIRE(lc_kernel_write_bytes(pipe_a[1], "abcd", 4) == 4);
    TEST_ASSERT_OK(lio_close(shared));
}

static uint64_t staged_by_one_pass;

static void closes(void *arg) {
    (void)arg;
    /* The readers wait: their reads are in flight, or staged */
    for (uint32_t i = 0; i < reader_count; i++) TEST_ASSERT(!readers[i].done);
    lio_handle_counts before = lio_handles_counts_now();
    TEST_ASSERT_OK(lio_close(shared));
    lio_handle_counts after = lio_handles_counts_now();
    TEST_ASSERT_EQ(after.deferred, before.deferred + 1);
    TEST_ASSERT_EQ(after.cancels, before.cancels + reader_count);   /* each wait ended by the close */
    /* lio_close does not wait: the fd is open until the reads are reaped */
    TEST_ASSERT(fd_open(pipe_a[0]));
    TEST_ASSERT_EQ(events_of(EV_CLOSE, pipe_a[0]), 0u);
    /* and the handle is closed for every call at once */
    for (uint32_t c = 0; c < CALLS; c++) TEST_ASSERT_EQ(every_call[c].call(shared).error, LC_ERR_BADF);
}

/* The same, once the kernel holds the read: a pass has submitted it */
static void yields_then_closes(void *arg) {
    TEST_ASSERT_OK(lio_yield());
    uint32_t held = 0;
    for (uint32_t i = 0; i < fake_op_count; i++) held += fake_ops[i].live && fake_ops[i].fd == pipe_a[0];
    TEST_ASSERT_EQ(held, reader_count);
    closes(arg);
}

/* The same, then one pass: the cancels it staged, of all the run's */
static void closes_then_counts(void *arg) {
    closes(arg);
    TEST_ASSERT_OK(lio_yield());
    staged_by_one_pass = lio_run_counts_now().cancels;
}

static lio_task_fn closer;

static void reads_and_closes(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    shared = h.value;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t i = 0; i < reader_count; i++) {
        readers[i] = (reader){ .handle = shared };
        TEST_REQUIRE_OK(lio_spawn(&scope, reads, &readers[i]));
    }
    TEST_REQUIRE_OK(lio_spawn(&scope, closer, NULL));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    lio_handle_counts c = lio_handles_counts_now();
    TEST_ASSERT_EQ(c.fds_closed, 1u);
    TEST_ASSERT_EQ(c.leaked, 0u);
}

/* Readers on one handle, a close while they wait, with `mode`; each
 * reader's result must be `expect`: a count, or -errno */
static void close_during_read(cancel_mode mode, uint32_t count, int32_t expect) {
    make_pipe(pipe_a);
    fake_cancel_mode = mode;
    reader_count = count;
    if (closer == NULL) closer = closes;
    TEST_REQUIRE_OK(run(NULL, reads_and_closes, NULL));
    for (uint32_t i = 0; i < count; i++) {
        TEST_ASSERT(readers[i].done);
        if (expect > 0) {
            TEST_ASSERT_OK(readers[i].result);
            TEST_ASSERT_EQ(readers[i].result.value, expect);
        } else {
            TEST_ASSERT_EQ(readers[i].result.error, -expect);
        }
    }
    /* The fd was closed once, after every read naming it, and every
     * completion of theirs, a cancel's included, was reaped */
    uint32_t at = close_of(pipe_a[0]);
    TEST_ASSERT(at != UINT32_MAX);
    TEST_ASSERT_EQ(events_of(EV_READ, pipe_a[0]), count);
    TEST_ASSERT(!fd_open(pipe_a[0]));
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

static void test_handle_a_close_ends_a_read_before_the_fd_is_closed(void) {
    close_during_read(CANCEL_FINDS, 1, -LC_ERR_BADF);
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_a[0]), 1u);
}

static void test_handle_a_close_ends_a_read_the_kernel_holds(void) {
    closer = yields_then_closes;
    close_during_read(CANCEL_FINDS, 1, -LC_ERR_BADF);
    closer = NULL;
}

static void test_handle_a_close_whose_cancel_completes_first(void) {
    close_during_read(CANCEL_FINDS_REVERSED, 1, -LC_ERR_BADF);
}

static void test_handle_a_close_ends_two_reads_on_one_handle(void) {
    close_during_read(CANCEL_FINDS, 2, -LC_ERR_BADF);
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_a[0]), 2u);
}

static void test_handle_a_close_after_the_cancel_was_too_late(void) {
    /* -EALREADY: the read ends at a later enter, by itself; the fd is
     * closed only once it has. The cancel did not cut it, so the wait
     * gives what the kernel gave, as a deadline's wait does (5.3). A.6: but
     * an -EINTR there is the cancel's cut, by the EINTR rule (src/task.h),
     * and gives the close's reason */
    fake_later = -LC_ERR_INTR;
    close_during_read(CANCEL_ALREADY, 1, LIO_EINTR_AFTER_OUR_CANCEL_IS_CUT ? -LC_ERR_BADF : -LC_ERR_INTR);
}

static void test_handle_a_close_that_races_a_read_with_progress_gives_its_count(void) {
    /* The read completes with 3 bytes as the cancel comes, too late: the
     * count is the read's result, as design.md's race rule says */
    fake_later = 3;
    close_during_read(CANCEL_ALREADY, 1, 3);
}

static void test_handle_a_close_racing_data_gives_the_data(void) {
    closer = writes_then_closes;
    close_during_read(CANCEL_RACES_DATA, 1, 4);
    closer = NULL;
    TEST_ASSERT_EQ(lc_bytes_compare(readers[0].buffer, "abcd", 4), 0);
}

static void test_handle_a_close_whose_cancels_the_ring_cannot_take_yet(void) {
    /* 511 reads fill the 512 SQEs but one; the close puts 511 cancels on
     * the run's list, and the pass stages one, the ring's enter takes
     * nothing for a while, and those it cannot stage stay on the list, for
     * later passes: the fd is closed after all */
    fake_hold_enters = 3;
    closer = closes_then_counts;
    close_during_read(CANCEL_FINDS, 511, -LC_ERR_BADF);
    closer = NULL;
    TEST_ASSERT(staged_by_one_pass > 0 && staged_by_one_pass < 511);
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_a[0]), 511u);
}

/* ===== A close and A.7's deadlines: one result each (5.3) ===== */

static lio_deadline read_deadline;

static void reads_by(void *arg) {
    reader *r = arg;
    r->result = read_by(r->handle, r->buffer, sizeof r->buffer, read_deadline);
    r->done = true;
}

/* A read with a deadline far off: the close ends it with LC_ERR_BADF, and
 * takes its deadline out of the heap, so that nothing waits for it */
static void closes_a_read_with_a_deadline(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    one_reader = (reader){ .handle = h.value };
    read_deadline = lio_after_ms(60000);
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, reads_by, &one_reader));
    TEST_ASSERT_OK(lio_yield());   /* the read is in flight, its deadline in the heap */
    TEST_ASSERT_EQ(lio_run_counts_now().deadlines, 1u);
    TEST_ASSERT_OK(lio_close(h.value));
    TEST_ASSERT_EQ(lio_run_counts_now().deadlines, 0u);
    TEST_ASSERT_EQ(lio_handles_counts_now().cancels, 1u);
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_BADF);
    TEST_ASSERT_EQ(one_reader.result.value, 0);
    TEST_ASSERT_EQ(lio_run_counts_now().timed_out, 0u);
    TEST_ASSERT(!fd_open(pipe_a[0]));
}

static void test_handle_a_close_ends_a_read_with_a_deadline_and_takes_the_deadline_out(void) {
    make_pipe(pipe_a);
    int64_t began = lc_time_now_monotonic();
    TEST_REQUIRE_OK(run(NULL, closes_a_read_with_a_deadline, NULL));
    TEST_ASSERT(lc_time_now_monotonic() - began < 30000000000LL);   /* well before the deadline */
    TEST_ASSERT(close_of(pipe_a[0]) != UINT32_MAX);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* A deadline that fired first: its cancel is staged, and the kernel takes
 * no SQE for now; the close that comes then keeps the deadline's reason,
 * and stages no second cancel, and the fd is closed once both completions
 * are reaped */
static void closes_after_a_deadline_fired(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    one_reader = (reader){ .handle = h.value };
    read_deadline = lio_after_ms(3);
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, reads_by, &one_reader));
    TEST_ASSERT_OK(lio_yield());   /* the read is staged */
    TEST_ASSERT_OK(lio_yield());   /* and in the kernel */
    TEST_ASSERT_EQ(events_of(EV_READ, pipe_a[0]), 1u);
    fake_hold_enters = UINT32_MAX;
    /* Later than the read's, which fires once its pass's enter has settled */
    TEST_ASSERT_OK(lio_sleep_until((lio_deadline){ read_deadline.ns + 5000000 }));
    TEST_ASSERT(!one_reader.done);
    TEST_ASSERT_EQ(lio_run_counts_now().cancels, 1u);   /* the deadline's, staged */
    TEST_ASSERT_OK(lio_close(h.value));
    lio_handle_counts c = lio_handles_counts_now();
    TEST_ASSERT_EQ(c.cancels, 0u);
    TEST_ASSERT_EQ(c.deferred, 1u);
    TEST_ASSERT(fd_open(pipe_a[0]));
    fake_hold_enters = 0;
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_TIMEDOUT);
    TEST_ASSERT_EQ(lio_run_counts_now().cancels, 1u);
    TEST_ASSERT_EQ(lio_run_counts_now().timed_out, 1u);
    TEST_ASSERT(!fd_open(pipe_a[0]));
}

static void test_handle_a_close_after_a_deadline_fired_keeps_the_timeout(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE_OK(run(NULL, closes_after_a_deadline_fired, NULL));
    TEST_ASSERT(close_of(pipe_a[0]) != UINT32_MAX);
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_a[0]), 1u);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* A cancel of the reader's scope, then a close, in one turn: the wait
 * keeps the cancel's reason, and one cancel is staged */
static void cancels_then_closes(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    one_reader = (reader){ .handle = h.value };
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, reads, &one_reader));
    TEST_ASSERT_OK(lio_yield());
    lio_scope_cancel(&scope);
    TEST_ASSERT_OK(lio_close(h.value));
    TEST_ASSERT_EQ(lio_handles_counts_now().cancels, 0u);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
    TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(lio_run_counts_now().cancels, 1u);
    TEST_ASSERT(!fd_open(pipe_a[0]));
}

static void test_handle_a_close_after_a_scope_cancel_keeps_the_cancel(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE_OK(run(NULL, cancels_then_closes, NULL));
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_a[0]), 1u);
    TEST_ASSERT(close_of(pipe_a[0]) != UINT32_MAX);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* A read whose deadline cuts it leaves the handle as it was: open, with
 * nothing in flight, so that a release takes, and a close closes at once */
static void times_out_and_goes_on(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    char b[8];
    lc_result r = read_by(h.value, b, sizeof b, lio_after_ms(2));
    TEST_ASSERT_EQ(r.error, LC_ERR_TIMEDOUT);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_REQUIRE(lc_kernel_write_bytes(pipe_a[1], "xyz", 3) == 3);
    r = read_by(h.value, b, sizeof b, lio_after_ms(60000));
    TEST_ASSERT_OK(r);
    TEST_ASSERT_EQ(r.value, 3);
    TEST_ASSERT_EQ(lio_run_counts_now().deadlines, 0u);
    TEST_ASSERT_OK(lio_close(h.value));
    TEST_ASSERT(!fd_open(pipe_a[0]));
    lio_handle_counts c = lio_handles_counts_now();
    TEST_ASSERT_EQ(c.deferred, 0u);
    TEST_ASSERT_EQ(c.fds_closed, 1u);
}

static void test_handle_a_read_whose_deadline_cut_it_leaves_the_handle_as_it_was(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE_OK(run(NULL, times_out_and_goes_on, NULL));
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_a[0]), 1u);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* ===== Release while a read is in flight ===== */

static void releases_while_read(void *arg) {
    (void)arg;
    lio_handle_counts before = lio_handles_counts_now();
    TEST_ASSERT_EQ(lio_release(shared).error, LC_ERR_BUSY);
    TEST_ASSERT(counts_equal(before, lio_handles_counts_now()));
    TEST_REQUIRE(lc_kernel_write_bytes(pipe_a[1], "xy", 2) == 2);
}

static void reads_and_releases(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    shared = h.value;
    one_reader = (reader){ .handle = shared };
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, reads, &one_reader));
    TEST_REQUIRE_OK(lio_spawn(&scope, releases_while_read, NULL));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_OK(one_reader.result);
    TEST_ASSERT_EQ(one_reader.result.value, 2);
    /* The read is done: now the release takes */
    lc_result fd = lio_release(shared);
    TEST_ASSERT_OK(fd);
    TEST_ASSERT_EQ(fd.value, pipe_a[0]);
}

static void test_handle_release_refuses_while_a_read_is_in_flight(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE_OK(run(NULL, reads_and_releases, NULL));
    TEST_ASSERT(fd_open(pipe_a[0]));
    TEST_ASSERT_EQ(events_of(EV_CLOSE, pipe_a[0]), 0u);
}

/* ===== The index, taken again only once its fd is closed (4.4) ===== */

static void reuses_after_close(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    shared = h.value;
    one_reader = (reader){ .handle = shared };
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, reads, &one_reader));
    TEST_ASSERT_OK(lio_yield());   /* the reader waits */
    TEST_ASSERT_OK(lio_close(shared));
    /* Its index is held until the read is reaped: the cap of 1 is met */
    lio_handle_result b = lio_adopt(pipe_b[0]);
    TEST_ASSERT_EQ(b.error, LC_ERR_MFILE);
    TEST_ASSERT(fd_open(pipe_a[0]));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_BADF);
    TEST_ASSERT(!fd_open(pipe_a[0]));
    /* Now it is free: the same index, another generation */
    b = lio_adopt(pipe_b[0]);
    TEST_ASSERT_EQ(b.error, 0);
    TEST_ASSERT_EQ(index_of(b.value), index_of(shared));
    TEST_ASSERT(generation_of(b.value) != generation_of(shared));
    for (uint32_t c = 0; c < CALLS; c++) TEST_ASSERT_EQ(every_call[c].call(shared).error, LC_ERR_BADF);
    TEST_ASSERT_EQ(lio_handles_counts_now().met_cap, 1u);
    TEST_ASSERT_OK(lio_release(b.value));
}

static void test_handle_an_index_is_taken_again_only_once_its_fd_is_closed(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    lio_options o = with_max_handles(1);
    TEST_REQUIRE_OK(run(&o, reuses_after_close, NULL));
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

static void meets_the_cap(void *arg) {
    (void)arg;
    lio_handle h[3];
    int32_t *fds[3] = { pipe_a, pipe_b, pipe_c };
    for (uint32_t i = 0; i < 3; i++) {
        lio_handle_result r = lio_adopt(fds[i][0]);
        TEST_REQUIRE(r.error == 0);
        h[i] = r.value;
    }
    int32_t more[2];
    make_pipe(more);
    lio_handle_result r = lio_adopt(more[0]);
    TEST_ASSERT_EQ(r.error, LC_ERR_MFILE);
    TEST_ASSERT_EQ(r.value.bits, 0u);
    TEST_ASSERT_EQ(lio_handles_counts_now().met_cap, 1u);
    TEST_ASSERT_OK(lio_close(h[1]));
    r = lio_adopt(more[0]);
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(index_of(r.value), 1u);
}

static void test_handle_adopt_at_the_cap_is_mfile(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    make_pipe(pipe_c);
    lio_options o = with_max_handles(3);
    TEST_REQUIRE_OK(run(&o, meets_the_cap, NULL));
}

/* ===== Generations ===== */

static void cycles(void *arg) {
    uint32_t times = (uint32_t)(uintptr_t)arg;
    uint64_t last = 0;
    for (uint32_t i = 0; i < times; i++) {
        lio_handle_result h = lio_adopt(pipe_a[0]);
        TEST_REQUIRE(h.error == 0);
        TEST_ASSERT(h.value.bits != 0);
        TEST_ASSERT_EQ(index_of(h.value), 0u);
        TEST_ASSERT(generation_of(h.value) != last);
        last = generation_of(h.value);
        TEST_ASSERT_OK(lio_release(h.value));
    }
    /* The generation wraps past 0, to 1: no handle of generation 0 */
    lio_handles *t = lio_run_handles("cycles");
    t->slots[0].generation = LIO_HANDLE_GENERATION_MASK;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_ASSERT_EQ(generation_of(h.value), LIO_HANDLE_GENERATION_MASK);
    TEST_ASSERT_OK(lio_release(h.value));
    h = lio_adopt(pipe_a[0]);
    TEST_ASSERT_EQ(generation_of(h.value), 1u);
    TEST_ASSERT_OK(lio_release(h.value));
}

static void test_handle_generations_never_give_a_zero_handle(void) {
    make_pipe(pipe_a);
    lio_options o = with_max_handles(1);
    TEST_REQUIRE_OK(run(&o, cycles, (void *)(uintptr_t)10000));
}

static lio_handle first_handles[4];

static void notes_handles(void *arg) {
    lio_handle *out = arg;
    int32_t *fds[2] = { pipe_a, pipe_b };
    for (uint32_t i = 0; i < 2; i++) {
        lio_handle_result h = lio_adopt(fds[i][0]);
        TEST_REQUIRE(h.error == 0);
        out[i] = h.value;
    }
    for (uint32_t i = 0; i < 2; i++) TEST_ASSERT_OK(lio_release(out[i]));
}

static void test_handle_generations_start_at_random_from_the_rings_kernel(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    atomic_store(&fake_random_fixed, true);
    fake_random_value = 0x0123456789abcdefULL;
    lio_handle again[2], other[2];
    TEST_REQUIRE_OK(run(NULL, notes_handles, first_handles));
    TEST_REQUIRE_OK(run(NULL, notes_handles, again));
    /* The same random bytes, the same handles: a simulated kernel's run
     * repeats from its seed */
    TEST_ASSERT_EQ(first_handles[0].bits, again[0].bits);
    TEST_ASSERT_EQ(first_handles[1].bits, again[1].bits);
    /* Each index its own start */
    TEST_ASSERT(generation_of(first_handles[0]) != generation_of(first_handles[1]));
    /* Other bytes, other handles; short counts are asked again */
    fake_random_value = 0x0123456789abcdeeULL;
    atomic_store(&fake_random_short, 3);
    TEST_REQUIRE_OK(run(NULL, notes_handles, other));
    TEST_ASSERT(other[0].bits != first_handles[0].bits);
    TEST_ASSERT(other[1].bits != first_handles[1].bits);
    TEST_ASSERT_EQ(index_of(other[0]), 0u);
}

static int32_t main_ran;

static void notes_main(void *arg) {
    (void)arg;
    main_ran++;
}

static void test_handle_a_run_without_random_bytes_fails_with_their_errno(void) {
    int32_t errors[] = { LC_ERR_NOSYS, LC_ERR_PERM, LC_ERR_FAULT };
    for (uint32_t i = 0; i < 3; i++) {
        atomic_store(&fake_random_error, errors[i]);
        lc_result r = run(NULL, notes_main, NULL);
        TEST_ASSERT_EQ(r.error, errors[i]);
    }
    TEST_ASSERT_EQ(main_ran, 0);
    TEST_ASSERT_EQ(atomic_load(&fake_open_rings), 0u);   /* its ring closed */
    atomic_store(&fake_random_error, 0);
    TEST_ASSERT_OK(run(NULL, notes_main, NULL));
    TEST_ASSERT_EQ(main_ran, 1);
}

/* ===== Options and the feature macro ===== */

static void test_handle_max_handles_has_a_default_and_a_range(void) {
    TEST_ASSERT_EQ(LIO_HAS_HANDLES, 20099);
    lio_options d = lio_options_default();
    TEST_ASSERT_EQ(d.max_handles, 4096u);
    TEST_ASSERT_EQ(LIO_MAX_HANDLES_LIMIT, (1u << 24) - 1);
    uint32_t setups = atomic_load(&fake_setups);
    lio_options o = with_max_handles(0);
    TEST_ASSERT_EQ(run(&o, notes_main, NULL).error, LC_ERR_INVAL);
    o = with_max_handles(LIO_MAX_HANDLES_LIMIT + 1);
    TEST_ASSERT_EQ(run(&o, notes_main, NULL).error, LC_ERR_INVAL);
    TEST_ASSERT_EQ(atomic_load(&fake_setups), setups);
    o = with_max_handles(1);
    TEST_ASSERT_OK(run(&o, notes_main, NULL));
    TEST_ASSERT_EQ(main_ran, 1);
}

/* A cancelled task's read fails at once, with nothing staged */
static void cancelled_reader(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    uint32_t events = atomic_load(&fake_event_count);
    char b[4];
    TEST_ASSERT_EQ(read_on(h.value, b, sizeof b).error, LC_ERR_CANCELED);
    TEST_ASSERT(!lio_ops_busy(lio_run_table()));
    TEST_ASSERT_OK(lio_release(h.value));
    TEST_ASSERT_EQ(atomic_load(&fake_event_count), events);
}

static void cancels_a_reader(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, cancelled_reader, NULL));
    lio_scope_cancel(&scope);
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void test_handle_a_cancelled_tasks_read_fails_at_once(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE_OK(run(NULL, cancels_a_reader, NULL));
}

/* ===== On Linux ===== */

static int32_t linux_read;

static void reads_on_linux(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    TEST_REQUIRE(lc_kernel_write_bytes(pipe_a[1], "ok", 2) == 2);
    char b[4];
    lc_result r = read_on(h.value, b, sizeof b);
    TEST_ASSERT_OK(r);
    linux_read = (int32_t)r.value;
    TEST_ASSERT_OK(lio_close(h.value));
    TEST_ASSERT_EQ(read_on(h.value, b, sizeof b).error, LC_ERR_BADF);

    /* A close during a read of a pipe with nothing in it: the read ends
     * with LC_ERR_BADF, and the fd is closed only after, by the loop */
    lio_handle_result q = lio_adopt(pipe_b[0]);
    TEST_REQUIRE(q.error == 0);
    shared = q.value;
    one_reader = (reader){ .handle = shared };
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_REQUIRE_OK(lio_spawn(&scope, reads, &one_reader));
    TEST_ASSERT_OK(lio_yield());   /* the reader's read is staged */
    TEST_ASSERT_OK(lio_close(shared));
    TEST_ASSERT(fd_open(pipe_b[0]));
    TEST_ASSERT_OK(lio_scope_close(&scope, LIO_NO_DEADLINE));
    TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_BADF);
    TEST_ASSERT(!fd_open(pipe_b[0]));
}

/* lio_run on the kernel's own io_uring, a read and a close during a read
 * (2.5): it runs, or says why it cannot */
static void test_handle_on_linux_runs_or_says_why_not(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    lc_result r = lio_run(NULL, reads_on_linux, NULL);
    if (r.error == 0) {
        TEST_ASSERT_EQ(linux_read, 2);
        TEST_ASSERT(!fd_open(pipe_a[0]));
        TEST_ASSERT(!fd_open(pipe_b[0]));
        TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_BADF);
    } else {
        say("  lio_run on Linux: ");
        lc_print_signed(TEST_FD, r.error);
        say("\n");
        TEST_ASSERT(r.error == LC_ERR_NOSYS || r.error == LC_ERR_PERM || r.error == LC_ERR_OPNOTSUPP);
        TEST_ASSERT(fd_open(pipe_a[0]));
    }
}

/* The same program on the suite's kernel, where it must pass: so that on
 * Linux, a failure is the kernel's or the loop's, not the test's */
static void test_handle_the_linux_tests_program_passes_on_the_suites_kernel(void) {
    make_pipe(pipe_a);
    make_pipe(pipe_b);
    TEST_REQUIRE_OK(run(NULL, reads_on_linux, NULL));
    TEST_ASSERT_EQ(linux_read, 2);
    TEST_ASSERT(!fd_open(pipe_a[0]));
    TEST_ASSERT(!fd_open(pipe_b[0]));
    TEST_ASSERT_EQ(one_reader.result.error, LC_ERR_BADF);
    TEST_ASSERT_EQ(events_of(EV_CANCEL, pipe_b[0]), 1u);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* ===== A.6: a task cancelled at each of its waits gives back its lock,
 * its memory and its handle =====
 *
 * Each worker takes a lock (a count of the suite's), a block of the heap
 * and a handle, the read end of a pipe of its own, then waits: in a sleep,
 * a sleep for ever, a read of its handle, a read with a deadline, a loop
 * of lio_yield, or the close of a scope of its own. It is cancelled there,
 * by its scope's cancel, by its scope's close at a deadline, or by the end
 * of the run, and resumes with LC_ERR_CANCELED, once its read, if any, is
 * cut and reaped; then it closes its handle, frees its block, gives back
 * its lock and ends. Once the run has returned, every lock is free, every
 * block freed, every handle's fd closed, by the worker's lio_close. The
 * same program runs on the suite's kernel, which checks 2.5 at each close,
 * and on Linux, with blocking pipes, where a read waits in the kernel. */

enum { AT_SLEEP, AT_SLEEP_FOR_EVER, AT_READ, AT_READ_BY, AT_YIELD, AT_CLOSE, AT_WAITS };
enum { BY_SCOPE_CANCEL, BY_CLOSE_DEADLINE, BY_RUN_END, BY_HOW };

static int32_t cl_pipes[AT_WAITS][2];
static int32_t cl_locks, cl_blocks;
static uint32_t cl_how, cl_waiting, cl_ended;
static lc_result cl_result[AT_WAITS];
static int32_t cl_later[AT_WAITS];
static lio_handle_counts cl_counts;

static void cl_sleeps_for_ever(void *arg) {
    (void)arg;
    TEST_ASSERT_EQ(lio_sleep_until(LIO_NO_DEADLINE).error, LC_ERR_CANCELED);
}

static void cl_holds_then_waits(void *arg) {
    uint32_t k = (uint32_t)(uintptr_t)arg;
    cl_locks++;
    lc_result_ptr block = lc_heap_allocate(512);
    TEST_ASSERT(lc_ptr_is_ok(block));
    cl_blocks++;
    lio_handle_result h = lio_adopt(cl_pipes[k][0]);
    TEST_ASSERT_EQ(h.error, 0);
    cl_waiting++;
    char buffer[16];
    lc_result r = { 0 };
    switch (k) {
    case AT_SLEEP: r = lio_sleep_until(lio_after_ms(60000)); break;
    case AT_SLEEP_FOR_EVER: r = lio_sleep_until(LIO_NO_DEADLINE); break;
    case AT_READ: r = read_on(h.value, buffer, sizeof buffer); break;
    case AT_READ_BY: r = read_by(h.value, buffer, sizeof buffer, lio_after_ms(60000)); break;
    case AT_YIELD:
        do r = lio_yield();
        while (lc_is_ok(r));
        break;
    case AT_CLOSE: {
        lio_scope inner;
        lio_scope_open(&inner);
        TEST_ASSERT_OK(lio_spawn(&inner, cl_sleeps_for_ever, NULL));
        r = lio_scope_close(&inner, LIO_NO_DEADLINE);
        r.value = 0;
        break;
    }
    }
    cl_result[k] = r;
    /* A later wait fails at once: a read, with nothing submitted */
    cl_later[k] = read_on(h.value, buffer, sizeof buffer).error;
    /* What it holds, given back */
    TEST_ASSERT_OK(lio_close(h.value));
    lc_heap_free(block.value);
    cl_blocks--;
    cl_locks--;
    cl_ended++;
}

/* Until every worker waits, and its read, if any, has gone to the kernel */
static void cl_until_all_wait(void) {
    while (cl_waiting < AT_WAITS) TEST_ASSERT_OK(lio_yield());
    for (int32_t i = 0; i < 3; i++) TEST_ASSERT_OK(lio_yield());
}

static void cl_ends_the_run(void *arg) {
    (void)arg;
    cl_until_all_wait();
    lio_run_end_now();
    TEST_ASSERT_EQ(lio_yield().error, LC_ERR_CANCELED);
}

static void cl_main(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    for (uint32_t k = 0; k < AT_WAITS; k++) TEST_ASSERT_OK(lio_spawn(&scope, cl_holds_then_waits, (void *)(uintptr_t)k));
    lc_result closed;
    if (cl_how == BY_RUN_END) {
        TEST_ASSERT_OK(lio_spawn(&scope, cl_ends_the_run, NULL));
        closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    } else if (cl_how == BY_CLOSE_DEADLINE) {
        closed = lio_scope_close(&scope, lio_after_ms(20));
    } else {
        cl_until_all_wait();
        lio_scope_cancel(&scope);
        closed = lio_scope_close(&scope, LIO_NO_DEADLINE);
    }
    TEST_ASSERT_EQ(closed.error, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(closed.value, AT_WAITS + (cl_how == BY_RUN_END ? 1 : 0));
    cl_counts = lio_handles_counts_now();
}

/* One run of the program for each cancel, with pipes of `pipe_flags`, by
 * `runs`; lio_run's error, the first that is not 0, in cl_error */
static int32_t cl_error;

static void cl_runs(int32_t pipe_flags, lc_result (*runs)(const lio_options *, lio_task_fn, void *)) {
    cl_error = 0;
    for (cl_how = 0; cl_how < BY_HOW; cl_how++) {
        for (uint32_t k = 0; k < AT_WAITS; k++) {
            TEST_REQUIRE(lc_kernel_create_pipe(cl_pipes[k], pipe_flags) == 0);
            TEST_REQUIRE(cl_pipes[k][0] < FAKE_FDS && cl_pipes[k][1] < FAKE_FDS);
            fake_closed[cl_pipes[k][0]] = fake_closed[cl_pipes[k][1]] = false;
        }
        cl_locks = cl_blocks = 0;
        cl_waiting = cl_ended = 0;
        lc_bytes_fill(cl_result, 0xff, sizeof cl_result);
        lc_result r = runs(NULL, cl_main, NULL);
        if (r.error != 0) {
            for (uint32_t k = 0; k < AT_WAITS; k++) {
                lc_kernel_close_file(cl_pipes[k][0]);
                lc_kernel_close_file(cl_pipes[k][1]);
            }
            cl_error = r.error;
            return;
        }
        TEST_ASSERT_EQ(r.value, 0);   /* none given up */
        TEST_ASSERT_EQ(cl_ended, (uint32_t)AT_WAITS);
        TEST_ASSERT_EQ(cl_locks, 0);
        TEST_ASSERT_EQ(cl_blocks, 0);
        for (uint32_t k = 0; k < AT_WAITS; k++) {
            TEST_ASSERT_EQ(cl_result[k].error, LC_ERR_CANCELED);
            TEST_ASSERT_EQ(cl_result[k].value, 0);
            TEST_ASSERT_EQ(cl_later[k], LC_ERR_CANCELED);
            TEST_ASSERT(!fd_open(cl_pipes[k][0]));   /* by its worker's lio_close */
            lc_kernel_close_file(cl_pipes[k][1]);
        }
        /* each closed by its worker, before the run's end: none leaked */
        TEST_ASSERT_EQ(cl_counts.fds_closed, (uint64_t)AT_WAITS);
        TEST_ASSERT_EQ(cl_counts.leaked, 0u);
    }
}

static void test_handle_a_task_cancelled_at_each_wait_gives_back_its_handle(void) {
    cl_runs(O_NONBLOCK | O_CLOEXEC, run);
    TEST_ASSERT_EQ(cl_error, 0);
    /* the two reads of each run, cut by their cancel, and none other */
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 0u);
}

/* The same on Linux, with pipes that block, so that each read waits in the
 * kernel (an O_NONBLOCK one would end at once, -EAGAIN): it runs, or says
 * why it cannot */
static void test_handle_a_task_cancelled_at_each_wait_on_linux_gives_back_its_handle(void) {
    cl_runs(O_CLOEXEC, lio_run);
    if (cl_error != 0) {
        say("  lio_run on Linux: ");
        lc_print_signed(TEST_FD, cl_error);
        say("\n");
        TEST_ASSERT(cl_error == LC_ERR_NOSYS || cl_error == LC_ERR_PERM || cl_error == LC_ERR_OPNOTSUPP);
    }
}

/* ===== Misuse: each a death test, by lc_panic's SIGABRT ===== */

static void test_handle_adopt_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_adopt(0);
}

static void test_handle_close_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_close((lio_handle){ 1u << LIO_HANDLE_INDEX_BITS });
}

static void test_handle_release_outside_a_task_stops_the_program(void) {
    dies();
    (void)lio_release((lio_handle){ 1u << LIO_HANDLE_INDEX_BITS });
}

static lio_handle kept;

static void keeps_one(void *arg) {
    (void)arg;
    lio_handle_result h = lio_adopt(pipe_a[0]);
    TEST_REQUIRE(h.error == 0);
    kept = h.value;
}

static void test_handle_close_after_the_run_stops_the_program(void) {
    make_pipe(pipe_a);
    TEST_REQUIRE_OK(run(NULL, keeps_one, NULL));
    dies();
    (void)lio_close(kept);
}

static int32_t adopts_from_a_thread(void *arg) {
    (void)arg;
    (void)lio_adopt(0);
    return 0;
}

static void adopts_on_another_thread(void *arg) {
    (void)arg;
    dies();
    lc_thread thread;
    TEST_ASSERT_OK(lc_thread_create(&thread, adopts_from_a_thread, NULL));
    lc_thread_join(&thread);
}

static void test_handle_adopt_from_another_thread_stops_the_program(void) {
    (void)run(NULL, adopts_on_another_thread, NULL);
}

/* The suite's own kernel finds an fd closed under a read: the check that
 * every test above relies on, itself checked */
static void test_handle_the_kernels_close_check_finds_a_close_under_a_read(void) {
    make_pipe(pipe_a);
    fake_ops[0] = (fake_op){ .user_data = 1, .fd = pipe_a[0], .live = true };
    fake_op_count = 1;
    (void)fake_close_file(pipe_a[0]);
    TEST_ASSERT_EQ(atomic_load(&fake_violations), 1u);
}

int main(void) {
    TEST_RUN(test_handle_adopt_release_and_close);
    TEST_RUN(test_handle_the_end_of_the_run_closes_what_is_open);
    TEST_RUN(test_handle_adopt_refuses_what_is_not_an_fd_of_its_own);
    TEST_RUN(test_handle_adopt_and_release_keep_the_fds_flags);
    TEST_RUN(test_handle_a_stale_forged_or_closed_handle_is_badf_from_every_call);
    TEST_RUN(test_handle_a_handle_of_a_loop_on_another_thread_is_badf);
    TEST_RUN(test_handle_a_close_ends_a_read_before_the_fd_is_closed);
    TEST_RUN(test_handle_a_close_ends_a_read_the_kernel_holds);
    TEST_RUN(test_handle_a_close_whose_cancel_completes_first);
    TEST_RUN(test_handle_a_close_ends_two_reads_on_one_handle);
    TEST_RUN(test_handle_a_close_after_the_cancel_was_too_late);
    TEST_RUN(test_handle_a_close_that_races_a_read_with_progress_gives_its_count);
    TEST_RUN(test_handle_a_close_racing_data_gives_the_data);
    TEST_RUN(test_handle_a_close_whose_cancels_the_ring_cannot_take_yet);
    TEST_RUN(test_handle_a_close_ends_a_read_with_a_deadline_and_takes_the_deadline_out);
    TEST_RUN(test_handle_a_close_after_a_deadline_fired_keeps_the_timeout);
    TEST_RUN(test_handle_a_close_after_a_scope_cancel_keeps_the_cancel);
    TEST_RUN(test_handle_a_read_whose_deadline_cut_it_leaves_the_handle_as_it_was);
    TEST_RUN(test_handle_release_refuses_while_a_read_is_in_flight);
    TEST_RUN(test_handle_an_index_is_taken_again_only_once_its_fd_is_closed);
    TEST_RUN(test_handle_adopt_at_the_cap_is_mfile);
    TEST_RUN(test_handle_generations_never_give_a_zero_handle);
    TEST_RUN(test_handle_generations_start_at_random_from_the_rings_kernel);
    TEST_RUN(test_handle_a_run_without_random_bytes_fails_with_their_errno);
    TEST_RUN(test_handle_max_handles_has_a_default_and_a_range);
    TEST_RUN(test_handle_a_cancelled_tasks_read_fails_at_once);
    TEST_RUN(test_handle_on_linux_runs_or_says_why_not);
    TEST_RUN(test_handle_the_linux_tests_program_passes_on_the_suites_kernel);
    TEST_RUN(test_handle_the_kernels_close_check_finds_a_close_under_a_read);
    TEST_RUN(test_handle_a_task_cancelled_at_each_wait_gives_back_its_handle);                /* A.6 */
    TEST_RUN(test_handle_a_task_cancelled_at_each_wait_on_linux_gives_back_its_handle);       /* A.6 */

    TEST_RUN(test_handle_adopt_outside_a_task_stops_the_program);
    TEST_RUN(test_handle_close_outside_a_task_stops_the_program);
    TEST_RUN(test_handle_release_outside_a_task_stops_the_program);
    TEST_RUN(test_handle_close_after_the_run_stops_the_program);
    TEST_RUN(test_handle_adopt_from_another_thread_stops_the_program);

    return test_main();
}
