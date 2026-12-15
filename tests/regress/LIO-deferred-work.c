/*
 * LIO-deferred-work — the idle limit must not cut a wait whose bytes came
 * before the loop acted on its deadline, however much of the kernel's
 * deferred work an enter runs.
 *
 * The ring is set up with IORING_SETUP_DEFER_TASKRUN, so the kernel's work
 * for a request, as a receive's once its bytes have come, waits for an
 * enter of the loop's, and an enter submits what is staged before it runs
 * that work. The loop acted on a deadline once a clock read before an enter
 * was past it, taking the enter to have run all of the work that was
 * there: true of Linux 6.1 to 6.12, whose enter runs all of it, but not of
 * a kernel whose enter runs a part, and leaves the rest for the next. Then
 * the loop's thread, busy in a handler past the deadlines of waits whose
 * bytes came meanwhile, found after one enter most of those waits still
 * waiting, past a settled time, and cancelled them: the next enter
 * submitted the cancels before it ran the work for their bytes, and each
 * such read ended with -ETIMEDOUT, its byte left unread. Now a time is
 * settled only once the kernel says, with IORING_SQ_TASKRUN, that it holds
 * none of that work, and a pass that would act on a deadline while it
 * holds some first runs it, with enters that submit nothing.
 *
 * Each test runs the loop on a kernel of its own, through the ring's seam,
 * so it needs no io_uring: one that runs, in each enter, all of the work it
 * holds, as Linux 6.12 does, 20 of it, or 1. READERS handlers each wait in
 * lio_read under a limit of IDLE_MS, and one more, the blocker, busies the
 * loop's thread from before their deadlines to after them; meanwhile each
 * reader's byte comes, as work the kernel holds. Each reader's read must
 * give its byte. With the defect, every test but the first failed, with
 * dozens of reads cut.
 */

#include "test.h"
#include "../../src/ring.h"
#include <lightc/assert.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define SQ          512
#define CQ          4096
#define FAKE_FD     999          /* the ring's fd: none of the process's */
#define CONN_FD     700          /* the first connection's fd: none of the process's */
#define READERS     100
#define BLOCKER     READERS      /* the blocker's connection, after the readers' */
#define BLOCKER_BYTE 0xFF        /* a reader's byte is its index */
#define IDLE_MS     300
#define NS_PER_MS   1000000LL
#define TASKRUN     (1U << 2)    /* IORING_SQ_TASKRUN, as src/lightio_kernel.h has it since the fix */

/* ===== A kernel of the test's own =====
 *
 * It takes the SQEs the loop submits and completes them as Linux would:
 * an accept with the next connection, a receive with its connection's
 * byte, once that has come, a send in full, a timeout once its time has
 * passed, and a cancel by the request's tag: a request still in flight is
 * cut, with -ECANCELED, and the cancel gives 0; one that has completed
 * gives -ENOENT. The byte of a connection that comes, and a timeout that
 * expires, are work it holds for an enter, which sets IORING_SQ_TASKRUN,
 * and an enter with IORING_ENTER_GETEVENTS runs `runs` of that work, oldest
 * first, or all of it for 0. An enter that waits, with nothing to complete,
 * gives -EINTR after 3 ms, as a signal would, so that the loop sees its
 * stop. Only the loop's thread calls it; the test's thread hands it
 * connections and bytes through the atomics below. */

static _Alignas(4096) uint8_t fake_queues[LIO_RING_HEADER_MAX + CQ * sizeof(lio_uring_cqe) +
                                          LIO_RING_ALIGN_MAX + SQ * sizeof(uint32_t)];
static _Alignas(4096) lio_uring_sqe fake_sqes[SQ];

/* Where Linux 6.12 puts each field of the queues of such a ring */
#define LINUX_CQES   64
#define LINUX_ARRAY  (LINUX_CQES + CQ * 16)

static lio_uring_params linux_report(void) {
    lio_uring_params p;
    lc_bytes_fill(&p, 0, sizeof p);
    p.sq_entries = SQ;
    p.cq_entries = CQ;
    p.features = 0xffff;
    p.sq_off.head = 0;
    p.sq_off.tail = 4;
    p.cq_off.head = 8;
    p.cq_off.tail = 12;
    p.sq_off.ring_mask = 16;
    p.cq_off.ring_mask = 20;
    p.sq_off.ring_entries = 24;
    p.cq_off.ring_entries = 28;
    p.sq_off.dropped = 32;
    p.sq_off.flags = 36;
    p.cq_off.flags = 40;
    p.cq_off.overflow = 44;
    p.cq_off.cqes = LINUX_CQES;
    p.sq_off.array = LINUX_ARRAY;
    return p;
}

static uint32_t *field(uint32_t offset) {
    return (uint32_t *)(fake_queues + offset);
}

typedef enum { FREE, ACCEPT, RECV, READ, TIMEOUT } pending_op;

typedef struct {
    pending_op op;
    uint64_t   user_data;
    int32_t    conn;         /* RECV: the connection */
    uint64_t   addr;         /* RECV: where its byte goes */
    int64_t    expires;      /* TIMEOUT: when, by the monotonic clock */
    bool       queued;       /* TIMEOUT: its expiry is work held */
} pending;

#define PENDING_MAX 512
#define WORK_MAX    1024

typedef struct {
    bool     timer;          /* a timeout's expiry, or a connection's byte */
    int32_t  conn;
    uint64_t user_data;
} work;

static struct {
    lio_uring_params report;
    uint32_t runs;                   /* work an enter runs, 0 for all */
    pending  pending[PENDING_MAX];
    work     work[WORK_MAX];
    uint32_t work_head, work_tail;
    int32_t  accepted;
    int32_t  buffered[READERS + 1];  /* bytes come with no receive to take them */
    uint32_t taken;                  /* of arrivals */
    int64_t  posted;
    bool     enabled;                /* the ring, by IORING_REGISTER_ENABLE_RINGS */

    /* From the test's thread */
    _Atomic(int32_t)  connections;   /* how many it may accept */
    int32_t           arrivals[READERS + 1];
    _Atomic(uint32_t) arrived;

    /* To the test's thread */
    _Atomic(int32_t)  receiving;     /* receives in flight */
    _Atomic(int32_t)  overflowed;
} fake;

static uint8_t conn_byte(int32_t conn) {
    return conn == BLOCKER ? BLOCKER_BYTE : (uint8_t)conn;
}

static void post(uint64_t user_data, int32_t res) {
    uint32_t *tail = field(fake.report.cq_off.tail);
    uint32_t head = __atomic_load_n(field(fake.report.cq_off.head), __ATOMIC_ACQUIRE);
    uint32_t at = *tail;
    if (at - head >= CQ) {
        atomic_store(&fake.overflowed, 1);
        return;
    }
    lio_uring_cqe *cqes = (lio_uring_cqe *)(fake_queues + fake.report.cq_off.cqes);
    cqes[at & (CQ - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(tail, at + 1, __ATOMIC_RELEASE);
    fake.posted++;
}

static bool completions_waiting(void) {
    return __atomic_load_n(field(fake.report.cq_off.tail), __ATOMIC_ACQUIRE) !=
           __atomic_load_n(field(fake.report.cq_off.head), __ATOMIC_ACQUIRE);
}

static pending *find(uint64_t user_data) {
    for (int32_t i = 0; i < PENDING_MAX; i++)
        if (fake.pending[i].op != FREE && fake.pending[i].user_data == user_data) return &fake.pending[i];
    return NULL;
}

static pending *add(pending_op op, uint64_t user_data) {
    for (int32_t i = 0; i < PENDING_MAX; i++) {
        if (fake.pending[i].op == FREE) {
            fake.pending[i] = (pending){ .op = op, .user_data = user_data };
            return &fake.pending[i];
        }
    }
    lc_panic("LIO-deferred-work: the test's kernel holds too many requests");
}

static void forget(pending *p) {
    if (p->op == RECV) atomic_fetch_sub(&fake.receiving, 1);
    p->op = FREE;
}

static pending *receive_of(int32_t conn) {
    for (int32_t i = 0; i < PENDING_MAX; i++)
        if (fake.pending[i].op == RECV && fake.pending[i].conn == conn) return &fake.pending[i];
    return NULL;
}

static void complete_receive(pending *p) {
    *(uint8_t *)(uintptr_t)p->addr = conn_byte(p->conn);
    post(p->user_data, 1);
    forget(p);
}

/* An accept with the next connection, if the test has let one come */
static void accept_next(void) {
    pending *p = NULL;
    for (int32_t i = 0; i < PENDING_MAX && !p; i++)
        if (fake.pending[i].op == ACCEPT) p = &fake.pending[i];
    if (!p || fake.accepted >= atomic_load(&fake.connections)) return;
    post(p->user_data, CONN_FD + fake.accepted++);
    forget(p);
}

static void submit(const lio_uring_sqe *sqe) {
    switch (sqe->opcode) {
    case LIO_IORING_OP_ACCEPT:
        (void)add(ACCEPT, sqe->user_data);
        accept_next();
        break;
    case LIO_IORING_OP_RECV: {
        int32_t conn = sqe->fd - CONN_FD;
        pending *p = add(RECV, sqe->user_data);
        p->conn = conn;
        p->addr = sqe->addr;
        atomic_fetch_add(&fake.receiving, 1);
        if (fake.buffered[conn] > 0) {
            fake.buffered[conn]--;
            complete_receive(p);
        }
        break;
    }
    case LIO_IORING_OP_SEND:
        post(sqe->user_data, (int32_t)sqe->len);
        break;
    case LIO_IORING_OP_READ:
        (void)add(READ, sqe->user_data);
        break;
    case LIO_IORING_OP_TIMEOUT: {
        const lio_timespec *ts = (const lio_timespec *)(uintptr_t)sqe->addr;
        pending *p = add(TIMEOUT, sqe->user_data);
        p->expires = lc_time_now_monotonic() + ts->tv_sec * 1000000000LL + ts->tv_nsec;
        break;
    }
    case LIO_IORING_OP_ASYNC_CANCEL: {
        pending *p = find(sqe->addr);
        if (p) {
            post(p->user_data, -LC_ERR_CANCELED);
            forget(p);
        }
        post(sqe->user_data, p ? 0 : -LC_ERR_NOENT);
        break;
    }
    default:
        post(sqe->user_data, -LC_ERR_INVAL);
        break;
    }
}

static void hold(work w) {
    if (fake.work_tail - fake.work_head >= WORK_MAX) lc_panic("LIO-deferred-work: the test's kernel holds too much work");
    fake.work[fake.work_tail++ % WORK_MAX] = w;
}

/* The work that has come since the last run: the bytes the test's thread
 * sent, in their order, and the timeouts expired */
static bool gather(void) {
    bool came = false;
    uint32_t arrived = atomic_load_explicit(&fake.arrived, memory_order_acquire);
    for (; fake.taken < arrived; fake.taken++, came = true)
        hold((work){ .timer = false, .conn = fake.arrivals[fake.taken] });
    int64_t now = lc_time_now_monotonic();
    for (int32_t i = 0; i < PENDING_MAX; i++) {
        pending *p = &fake.pending[i];
        if (p->op == TIMEOUT && !p->queued && p->expires <= now) {
            p->queued = true;
            hold((work){ .timer = true, .user_data = p->user_data });
            came = true;
        }
    }
    return came;
}

/* An enter's run of the work held: `runs` of it, oldest first, or all.
 * IORING_SQ_TASKRUN is cleared as it starts, and set again if some is
 * left, as Linux does. A byte whose receive was cut stays in its socket,
 * for the next receive. */
static void run_work(void) {
    uint32_t *flags = field(fake.report.sq_off.flags);
    __atomic_fetch_and(flags, ~TASKRUN, __ATOMIC_SEQ_CST);
    (void)gather();
    uint32_t ran = 0;
    while (fake.work_head != fake.work_tail && (fake.runs == 0 || ran < fake.runs)) {
        work w = fake.work[fake.work_head++ % WORK_MAX];
        ran++;
        if (w.timer) {
            pending *p = find(w.user_data);
            if (p && p->op == TIMEOUT) {
                post(p->user_data, -LC_ERR_TIME);
                forget(p);
            }
        } else {
            pending *p = receive_of(w.conn);
            if (p) complete_receive(p);
            else fake.buffered[w.conn]++;
        }
    }
    if (fake.work_head != fake.work_tail ||
        fake.taken != atomic_load_explicit(&fake.arrived, memory_order_acquire))
        __atomic_fetch_or(flags, TASKRUN, __ATOMIC_SEQ_CST);
}

static lc_sysret fake_setup(uint32_t entries, lio_uring_params *params) {
    (void)entries;
    uint32_t flags = params->flags;
    *params = fake.report;
    params->flags = flags;
    fake.enabled = false;
    return FAKE_FD;
}

static lc_sysret fake_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)fd;
    uint32_t *head = field(fake.report.sq_off.head);
    uint32_t at = *head;
    for (uint32_t i = 0; i < to_submit; i++) submit(&fake_sqes[(at + i) & (SQ - 1)]);
    __atomic_store_n(head, at + to_submit, __ATOMIC_RELEASE);
    accept_next();
    if (!(flags & LIO_IORING_ENTER_GETEVENTS)) return (lc_sysret)to_submit;
    run_work();
    for (int32_t waited = 0; min_complete > 0 && !completions_waiting(); waited++) {
        if (waited == 3) return -LC_ERR_INTR;
        lc_time_sleep_milliseconds(1);
        accept_next();
        if (gather() || fake.work_head != fake.work_tail) run_work();
    }
    return (lc_sysret)to_submit;
}

/* io_uring_register, as Linux answers it on a ring restricted as the
 * loop's is: each call is taken while the ring is disabled; once it is
 * enabled, the enable, which the restrictions allow, is refused with
 * -EBADFD, and every other call with -EACCES. */
static lc_sysret fake_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    (void)arg;
    (void)nr_args;
    if (fake.enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) fake.enabled = true;
    return 0;
}

static lc_result_ptr fake_map(int32_t fd, size_t length, uint64_t offset) {
    (void)fd;
    if (offset == LIO_IORING_OFF_SQES) return lc_ok_ptr(fake_sqes);
    if (length > sizeof fake_queues) return lc_err_ptr(LC_ERR_NOMEM);
    const lio_uring_params *p = &fake.report;
    lc_bytes_fill(fake_queues, 0, sizeof fake_queues);
    *field(p->sq_off.ring_mask) = SQ - 1;
    *field(p->sq_off.ring_entries) = SQ;
    *field(p->cq_off.ring_mask) = CQ - 1;
    *field(p->cq_off.ring_entries) = CQ;
    return lc_ok_ptr(fake_queues);
}

static void fake_unmap(void *address, size_t length) {
    (void)address;
    (void)length;
}

static void fake_close(int32_t fd) {
    (void)fd;
}

static const lio_ring_kernel fake_kernel = {
    .setup         = fake_setup,
    .enter         = fake_enter,
    .register_ring = fake_register,
    .map           = fake_map,
    .unmap         = fake_unmap,
    .close         = fake_close,
};

/* The test's thread: a connection's byte comes, as work the kernel holds */
static void send_byte(int32_t conn) {
    uint32_t n = atomic_load(&fake.arrived);
    fake.arrivals[n] = conn;
    atomic_store_explicit(&fake.arrived, n + 1, memory_order_release);
    __atomic_fetch_or(field(fake.report.sq_off.flags), TASKRUN, __ATOMIC_SEQ_CST);
}

/* ===== The loop ===== */

static _Atomic(int32_t) done, blocking, release;
static int32_t results[READERS];
static uint8_t bytes[READERS];

static void reader(lio_stream *stream) {
    int32_t conn = lio_stream_fd(stream) - CONN_FD;
    uint8_t byte = 0;
    int32_t got = lio_read(stream, &byte, 1);
    if (conn == BLOCKER) {
        atomic_store(&blocking, 1);
        int64_t until = lc_time_now_monotonic() + 3000 * NS_PER_MS;
        while (!atomic_load(&release) && lc_time_now_monotonic() < until) { }
        return;
    }
    if (conn < 0 || conn >= READERS) return;
    results[conn] = got;
    bytes[conn] = byte;
    atomic_fetch_add(&done, 1);
}

static int32_t run_loop(void *arg) {
    lio_loop_run(arg);
    return 0;
}

static bool wait_for(_Atomic(int32_t) *value, int32_t at_least, int32_t wait_ms) {
    for (int32_t i = 0; i < wait_ms && atomic_load(value) < at_least; i++) lc_time_sleep_milliseconds(1);
    return atomic_load(value) >= at_least;
}

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* READERS reads whose bytes come while the loop's thread is busy past
 * their deadlines, on a kernel whose enter runs `runs` of the work it
 * holds, or all of it for 0: each must give its byte. */
static void reads_whose_bytes_came(uint32_t runs) {
    fake.report = linux_report();
    fake.runs = runs;
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    TEST_REQUIRE_PTR_OK(made);
    lio_loop *loop = made.value;
    TEST_REQUIRE_OK(lio_loop_set_idle_limit(loop, IDLE_MS));
    TEST_REQUIRE_OK(lio_tcp_serve(loop, 0, reader));
    lc_thread server;
    TEST_REQUIRE_OK(lc_thread_create(&server, run_loop, loop));

    /* Every connection waits in its read */
    atomic_store(&fake.connections, READERS + 1);
    TEST_REQUIRE(wait_for(&fake.receiving, READERS + 1, 2000));
    int64_t all_began = lc_time_now_monotonic();

    /* The blocker busies the loop's thread before the first deadline */
    send_byte(BLOCKER);
    TEST_REQUIRE(wait_for(&blocking, 1, 1000));

    /* Past the last deadline, each reader's byte, then the loop goes on */
    int64_t past = all_began + (IDLE_MS + 100) * NS_PER_MS - lc_time_now_monotonic();
    if (past > 0) lc_time_sleep_milliseconds(past / NS_PER_MS + 1);
    for (int32_t i = 0; i < READERS; i++) send_byte(i);
    lc_time_sleep_milliseconds(20);
    atomic_store(&release, 1);
    bool all = wait_for(&done, READERS, 3000);

    lio_loop_stop(loop);
    lc_thread_join(&server);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);

    int32_t cut = 0, wrong = 0;
    for (int32_t i = 0; i < READERS; i++) {
        if (results[i] == -LC_ERR_TIMEDOUT) cut++;
        else if (results[i] != 1 || bytes[i] != (uint8_t)i) wrong++;
    }
    say("  reads cut: ");
    lc_print_signed(TEST_FD, cut);
    say(", reads wrong: ");
    lc_print_signed(TEST_FD, wrong);
    say("\n");
    TEST_ASSERT(all);
    TEST_ASSERT_EQ(cut, 0);
    TEST_ASSERT_EQ(wrong, 0);
    TEST_ASSERT_EQ(atomic_load(&fake.overflowed), 0);
}

static void test_a_kernel_that_runs_all_of_it(void) {
    reads_whose_bytes_came(0);
}

static void test_a_kernel_that_runs_20_an_enter(void) {
    reads_whose_bytes_came(20);
}

static void test_a_kernel_that_runs_1_an_enter(void) {
    reads_whose_bytes_came(1);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_a_kernel_that_runs_all_of_it);
    TEST_RUN(test_a_kernel_that_runs_20_an_enter);
    TEST_RUN(test_a_kernel_that_runs_1_an_enter);
    return test_main();
}
