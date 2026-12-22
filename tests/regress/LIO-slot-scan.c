/*
 * LIO-slot-scan — a pass of the 0.1.x loop must not look at the slots of
 * connections it does not run.
 *
 * Each pass looked at every one of the loop's 1,024 slots to find those
 * ready to run, and each accept at the slots from the first until a free
 * one: a slot is over a hundred bytes, so a pass with one connection read
 * a cache line for each of 1,024 slots, 64 KiB and more, twice an L1
 * cache. Now the ready slots are on a list, which a pass takes as it
 * begins, and the free ones on another, which an accept takes the first
 * of: a pass touches the slots it runs, and no other.
 *
 * The loop runs on a kernel of the test's own, through the ring's seam,
 * so the test needs no io_uring. Four connections come: one paces the
 * loop, with lio_sleep(0), a pass each, and three wait in lio_read for
 * bytes that never come. Their slots are the first four, and the slots
 * from the eighth to the last are then made PROT_NONE: the memory of the
 * slots no connection holds, as the handlers' streams, which are in their
 * slots, say where the slots are. The pacer's 300 passes must not touch
 * it. With the defect, the first pass's scan faulted, and the test died of
 * SIGSEGV.
 */

#include "test.h"
#include "../../src/ring.h"
#include <lightc/assert.h>
#include <lightc/memory.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define SQ        512
#define CQ        4096
#define FAKE_FD   999          /* the ring's fd: none of the process's */
#define CONN_FD   700          /* the first connection's fd: none of the process's */
#define CONNS     4            /* the pacer, then three readers */
#define PASSES    300
#define FIRST_OFF 8            /* the first slot made PROT_NONE */
#define SLOTS     1024         /* the loop's, as <lightio/lightio.h> says */

/* ===== A kernel of the test's own =====
 *
 * It completes an accept with the next connection while the test lets one
 * come, a timeout once its time has passed, as an enter finds it, and a
 * cancel by its target's user_data; a receive and the read of the loop's
 * eventfd it never completes but by a cancel. An enter that waits, with
 * nothing to complete, gives -EINTR after 1 ms, as a signal would. Only
 * the loop's thread calls it. */

static _Alignas(4096) uint8_t fake_queues[LIO_RING_HEADER_MAX + CQ * sizeof(lio_uring_cqe) +
                                          LIO_RING_ALIGN_MAX + SQ * sizeof(uint32_t)];
static _Alignas(4096) lio_uring_sqe fake_sqes[SQ];

#define LINUX_CQES   64
#define LINUX_ARRAY  (LINUX_CQES + CQ * 16)

static lio_uring_params report(void) {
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

typedef enum { FREE, ACCEPT, WAITS, TIMEOUT } pending_op;

typedef struct {
    pending_op op;
    uint64_t   user_data;
    int64_t    expires;
} pending;

#define PENDING_MAX 64

static struct {
    lio_uring_params report;
    pending pending[PENDING_MAX];
    int32_t accepted;
    bool    enabled;
    _Atomic(int32_t) connections;   /* how many it may accept, from the test's thread */
} fake;

static void post(uint64_t user_data, int32_t res) {
    uint32_t *tail = field(fake.report.cq_off.tail);
    uint32_t at = *tail;
    lio_uring_cqe *cqes = (lio_uring_cqe *)(fake_queues + fake.report.cq_off.cqes);
    cqes[at & (CQ - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(tail, at + 1, __ATOMIC_RELEASE);
}

static bool completions_waiting(void) {
    return __atomic_load_n(field(fake.report.cq_off.tail), __ATOMIC_ACQUIRE) !=
           __atomic_load_n(field(fake.report.cq_off.head), __ATOMIC_ACQUIRE);
}

static pending *add(pending_op op, uint64_t user_data) {
    for (int32_t i = 0; i < PENDING_MAX; i++) {
        if (fake.pending[i].op == FREE) {
            fake.pending[i] = (pending){ .op = op, .user_data = user_data };
            return &fake.pending[i];
        }
    }
    lc_panic("LIO-slot-scan: the test's kernel holds too many requests");
}

static void accept_next(void) {
    if (fake.accepted >= atomic_load(&fake.connections)) return;
    for (int32_t i = 0; i < PENDING_MAX; i++) {
        if (fake.pending[i].op == ACCEPT) {
            post(fake.pending[i].user_data, CONN_FD + fake.accepted++);
            fake.pending[i].op = FREE;
            return;
        }
    }
}

static void expire(void) {
    int64_t now = lc_time_now_monotonic();
    for (int32_t i = 0; i < PENDING_MAX; i++) {
        if (fake.pending[i].op == TIMEOUT && fake.pending[i].expires <= now) {
            post(fake.pending[i].user_data, -LC_ERR_TIME);
            fake.pending[i].op = FREE;
        }
    }
}

static void submit(const lio_uring_sqe *sqe) {
    switch (sqe->opcode) {
    case LIO_IORING_OP_ACCEPT:
        (void)add(ACCEPT, sqe->user_data);
        break;
    case LIO_IORING_OP_RECV:
    case LIO_IORING_OP_READ:
        (void)add(WAITS, sqe->user_data);
        break;
    case LIO_IORING_OP_SEND:
        post(sqe->user_data, (int32_t)sqe->len);
        break;
    case LIO_IORING_OP_TIMEOUT: {
        const lio_timespec *ts = (const lio_timespec *)(uintptr_t)sqe->addr;
        pending *p = add(TIMEOUT, sqe->user_data);
        p->expires = lc_time_now_monotonic() + ts->tv_sec * 1000000000LL + ts->tv_nsec;
        break;
    }
    case LIO_IORING_OP_ASYNC_CANCEL: {
        pending *p = NULL;
        for (int32_t i = 0; i < PENDING_MAX && !p; i++)
            if (fake.pending[i].op != FREE && fake.pending[i].user_data == sqe->addr) p = &fake.pending[i];
        if (p) {
            post(p->user_data, -LC_ERR_CANCELED);
            p->op = FREE;
        }
        post(sqe->user_data, p ? 0 : -LC_ERR_NOENT);
        break;
    }
    default:
        post(sqe->user_data, -LC_ERR_INVAL);
        break;
    }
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
    if (!(flags & LIO_IORING_ENTER_GETEVENTS)) return (lc_sysret)to_submit;
    accept_next();
    expire();
    if (min_complete > 0 && !completions_waiting()) {
        lc_time_sleep_milliseconds(1);
        accept_next();
        expire();
        if (!completions_waiting()) return -LC_ERR_INTR;
    }
    return (lc_sysret)to_submit;
}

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
    .setup = fake_setup, .enter = fake_enter, .register_ring = fake_register,
    .map = fake_map, .unmap = fake_unmap, .close = fake_close,
};

/* ===== The loop ===== */

static lio_stream *_Atomic streams[CONNS];
static _Atomic(int32_t) arrived, go, paced;

static void handler(lio_stream *stream) {
    int32_t conn = lio_stream_fd(stream) - CONN_FD;
    if (conn < 0 || conn >= CONNS) return;
    atomic_store(&streams[conn], stream);
    atomic_fetch_add(&arrived, 1);
    if (conn != 0) {
        uint8_t byte;
        (void)lio_read(stream, &byte, 1);   /* never comes, but at the run's end */
        return;
    }
    while (!atomic_load(&go)) (void)lio_sleep(stream, 1);
    for (int32_t i = 0; i < PASSES; i++) {
        (void)lio_sleep(stream, 0);
        atomic_fetch_add(&paced, 1);
    }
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

static void test_a_pass_touches_no_slot_it_does_not_run(void) {
    fake.report = report();
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    TEST_REQUIRE_PTR_OK(made);
    lio_loop *loop = made.value;
    TEST_REQUIRE_OK(lio_loop_set_idle_limit(loop, LIO_NO_IDLE_LIMIT));
    TEST_REQUIRE_OK(lio_tcp_serve(loop, 0, handler));
    lc_thread server;
    TEST_REQUIRE_OK(lc_thread_create(&server, run_loop, loop));

    atomic_store(&fake.connections, CONNS);
    bool all = wait_for(&arrived, CONNS, 2000);
    lc_time_sleep_milliseconds(20);   /* the readers in their reads */

    /* The slots, from the streams, which are in them: a slot's size is the
     * distance between the first two, and the slots from FIRST_OFF on lie
     * within [stream 0 + FIRST_OFF slots, stream 0 + 1,023 slots] */
    uintptr_t s0 = (uintptr_t)atomic_load(&streams[0]), s1 = (uintptr_t)atomic_load(&streams[1]);
    uintptr_t slot = s1 > s0 ? s1 - s0 : s0 - s1;
    uintptr_t base = s0 < s1 ? s0 : s1;
    size_t page = lc_runtime_page_size();
    uintptr_t from = (base + FIRST_OFF * slot + page - 1) / page * page;
    uintptr_t to = (base + (SLOTS - 1) * slot) / page * page;
    bool sane = all && slot >= 64 && slot < 4096 && to > from + page;
    if (sane) TEST_REQUIRE_EQ(lc_kernel_protect_memory((void *)from, to - from, PROT_NONE), 0);

    say("  a slot is ");
    lc_print_unsigned(TEST_FD, slot);
    say(" bytes; ");
    lc_print_unsigned(TEST_FD, sane ? (to - from) / 1024 : 0);
    say(" KiB of them made PROT_NONE\n");

    /* The pacer's passes, none of which may touch them */
    atomic_store(&go, 1);
    bool paced_all = wait_for(&paced, PASSES, 5000);
    if (sane) TEST_REQUIRE_EQ(lc_kernel_protect_memory((void *)from, to - from, PROT_READ | PROT_WRITE), 0);

    lio_loop_stop(loop);
    lc_thread_join(&server);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    lio_loop_destroy(loop);

    TEST_ASSERT(all);
    TEST_ASSERT(sane);
    TEST_ASSERT(paced_all);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_a_pass_touches_no_slot_it_does_not_run);
    return test_main();
}
