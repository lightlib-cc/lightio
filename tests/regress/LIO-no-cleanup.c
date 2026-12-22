/*
 * LIO-no-cleanup — a task that waits as its run ends must be resumed, so
 * that it gives back what it holds.
 *
 * The 0.1.x loop never resumes a handler that waits as the loop ends: its
 * locks, its memory and its fds stay, for the life of the process, as
 * lio_loop_destroy's comment says. lio_run kept that shape until A.6: a run
 * ended only once every task had, and an io_uring_enter that failed for
 * good, as with EBADF, stopped the program, with every waiting task's
 * lock, memory and handle in it. Now the end of a run cancels every task:
 * each wait ends with LC_ERR_CANCELED, an operation's once it is cut and
 * reaped, and the task resumes, gives back what it holds and ends; a task
 * that cannot be resumed, as its operation cannot be reaped on a ring that
 * failed, is given up, its stack left mapped and its fd open, and lio_run
 * says how many, with the enter's errno.
 *
 * The first test runs on a kernel of the test's own, through the ring's
 * seam, so it needs no io_uring. A holder takes a lock (a count of the
 * test's), a block of memory and a handle, the read end of a pipe, and
 * sleeps; a reader reads its own pipe, through its handle, into a buffer
 * on its stack, and nothing completes the read; then every io_uring_enter
 * fails with EBADF. The holder must resume with LC_ERR_CANCELED and give
 * back its lock, its memory and its handle, whose fd its lio_close closes;
 * the reader, whose read cannot be reaped any more, is given up, with the
 * first task, which waits for it: lio_run returns EBADF and 2, without
 * waiting for its bound, and no enter follows the one that failed; the
 * reader's fd stays open, and its stack mapped. With the defect, the
 * failed enter stopped the program, SIGABRT.
 *
 * The second runs the same tasks on Linux, and ends the run from a task,
 * by src/task.h's lio_run_end_now (A.9's stop to come): the reader too
 * resumes, with LC_ERR_CANCELED, once its read is cut and reaped, and
 * gives back its handle; it is compiled where the library has A.6's end
 * of a run (LIO_HAS_GRACE). The faultinject build adds a third, on Linux,
 * whose rule fails every io_uring_enter, as the first test's kernel does.
 * Those two need io_uring, and skip where the kernel has none.
 */

#include "test.h"
#include "../../src/ring.h"
#include "../../src/task.h"
#include <lightio/lightio.h>
#include <lightc/fault.h>
#include <lightc/heap.h>
#include <lightc/memory.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/time.h>

#define FAKE_FD      999        /* the ring's fd: none of the process's */
#define FAKE_OPS     64
#define MAP_FIXED_NOREPLACE_FLAG 0x100000   /* <linux/mman.h>, Linux 4.17 */

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* ===== A kernel of the test's own =====
 *
 * It sets up a ring of the sizes it is asked for, in anonymous memory,
 * takes the restrictions and the enable, holds each read it is given, and
 * completes nothing but a cancel, which cuts its target, -ECANCELED, and
 * then completes itself, 0. An enter that would wait, with nothing to
 * complete, gives -EINTR, as a signal would. Once `failing`, every enter
 * fails with EBADF, and takes nothing. */

static struct {
    uint8_t       *queues;
    lio_uring_sqe *sqes;
    uint32_t       sq_entries, cq_entries;
    bool           enabled, open, failing;
    uint64_t       enters;
    uint64_t       pending[FAKE_OPS];   /* the user_data of each read held */
    uint32_t       held;
} fk;

static uint32_t *fk_word(uint32_t offset) {
    return (uint32_t *)(fk.queues + offset);
}

static lc_sysret fk_setup(uint32_t entries, lio_uring_params *params) {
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
    fk.sq_entries = entries;
    fk.cq_entries = cq;
    fk.open = true;
    return FAKE_FD;
}

static lc_result_ptr fk_map(int32_t fd, size_t length, uint64_t offset) {
    (void)fd;
    void *at = lc_kernel_map_memory(NULL, length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (at == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    if (offset == LIO_IORING_OFF_SQES) {
        fk.sqes = at;
    } else {
        fk.queues = at;
        *fk_word(16) = fk.sq_entries - 1;
        *fk_word(20) = fk.cq_entries - 1;
        *fk_word(24) = fk.sq_entries;
        *fk_word(28) = fk.cq_entries;
    }
    return lc_ok_ptr(at);
}

static void fk_unmap(void *address, size_t length) {
    (void)lc_kernel_unmap_memory(address, length);
}

static void fk_close(int32_t fd) {
    (void)fd;
    fk.open = false;
}

static lc_sysret fk_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    (void)arg;
    (void)nr_args;
    if (fk.enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) fk.enabled = true;
    return 0;
}

static void fk_post(uint64_t user_data, int32_t res) {
    uint32_t tail = *fk_word(12);
    lio_uring_cqe *cqes = (lio_uring_cqe *)(fk.queues + 64);
    cqes[tail & (fk.cq_entries - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(fk_word(12), tail + 1, __ATOMIC_RELEASE);
}

static void fk_take(const lio_uring_sqe *sqe) {
    if (sqe->opcode == LIO_IORING_OP_READ) {
        if (fk.held < FAKE_OPS) fk.pending[fk.held++] = sqe->user_data;
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL) {
        fk_post(sqe->user_data, -LC_ERR_INVAL);
        return;
    }
    for (uint32_t i = 0; i < fk.held; i++) {
        if (fk.pending[i] != sqe->addr) continue;
        fk_post(fk.pending[i], -LC_ERR_CANCELED);
        fk_post(sqe->user_data, 0);
        fk.pending[i] = fk.pending[--fk.held];
        return;
    }
    fk_post(sqe->user_data, -LC_ERR_NOENT);
}

static lc_sysret fk_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)fd;
    (void)flags;
    fk.enters++;
    if (fk.failing) return -LC_ERR_BADF;
    uint32_t head = *fk_word(0);
    uint32_t tail = __atomic_load_n(fk_word(4), __ATOMIC_ACQUIRE);
    uint32_t taken = to_submit < tail - head ? to_submit : tail - head;
    uint32_t *array = (uint32_t *)(fk.queues + 64 + fk.cq_entries * sizeof(lio_uring_cqe));
    for (uint32_t i = 0; i < taken; i++)
        fk_take(&fk.sqes[array[(head + i) & (fk.sq_entries - 1)] & (fk.sq_entries - 1)]);
    __atomic_store_n(fk_word(0), head + taken, __ATOMIC_RELEASE);
    bool ready = __atomic_load_n(fk_word(12), __ATOMIC_ACQUIRE) != __atomic_load_n(fk_word(8), __ATOMIC_ACQUIRE);
    if (min_complete > 0 && !ready) return -LC_ERR_INTR;
    return (lc_sysret)taken;
}

static const lio_ring_kernel fk_kernel = {
    .setup = fk_setup, .enter = fk_enter, .register_ring = fk_register,
    .map = fk_map, .unmap = fk_unmap, .close = fk_close,
};

/* ===== The tasks ===== */

enum { BREAK_SEAM, BREAK_FAULT, BREAK_END };

static uint32_t breaking;          /* how the breaker ends the run */
static int32_t holder_pipe[2], reader_pipe[2];
static int32_t locks, blocks;      /* held, and not freed */
static bool holder_waits, holder_ended, reader_resumed, reader_ended;
static int32_t holder_result, reader_result;
static uintptr_t reader_stack;
static uint64_t enters_at_break;
#ifdef LC_FAULTINJECT
static lc_result enter_rule;
#endif

static lc_result read_handle(lio_handle h, void *buffer, uint32_t len) {
    lio_task_op op = { .opcode = LIO_IORING_OP_READ, .addr = (uint64_t)(uintptr_t)buffer, .len = len,
                       .asked = len, .on_handle = true, .handle = h };
    return lio_task_wait_op(&op, LIO_NO_DEADLINE);
}

static void holds_and_sleeps(void *arg) {
    (void)arg;
    locks++;
    lc_result_ptr block = lc_heap_allocate(4096);
    TEST_ASSERT(lc_ptr_is_ok(block));
    blocks++;
    lio_handle_result h = lio_adopt(holder_pipe[0]);
    TEST_ASSERT_EQ(h.error, 0);
    holder_waits = true;
    holder_result = lio_sleep_until(lio_after_ms(60000)).error;
    TEST_ASSERT_OK(lio_close(h.value));
    lc_heap_free(block.value);
    blocks--;
    locks--;
    holder_ended = true;
}

static void reads_on_its_stack(void *arg) {
    (void)arg;
    char buffer[64];
    reader_stack = (uintptr_t)buffer;
    lio_handle_result h = lio_adopt(reader_pipe[0]);
    TEST_ASSERT_EQ(h.error, 0);
    reader_result = read_handle(h.value, buffer, sizeof buffer).error;
    reader_resumed = true;
    TEST_ASSERT_OK(lio_close(h.value));
    reader_ended = true;
}

static void breaks(void *arg) {
    (void)arg;
    /* Until the holder sleeps and the reader's read has gone to the kernel */
    while (!holder_waits || reader_stack == 0) TEST_ASSERT_OK(lio_yield());
    for (int32_t i = 0; i < 3; i++) TEST_ASSERT_OK(lio_yield());
    if (breaking == BREAK_SEAM) {
        TEST_ASSERT_EQ(fk.held, 1u);
        fk.failing = true;
        enters_at_break = fk.enters;
    }
#ifdef LC_FAULTINJECT
    if (breaking == BREAK_FAULT) {
        lc_fault_rule every_enter = { .nr = SYS_io_uring_enter, .nth = 1, .count = 0, .error = LC_ERR_BADF };
        enter_rule = lc_fault_arm(&every_enter);
    }
#endif
#ifdef LIO_HAS_GRACE
    if (breaking == BREAK_END) lio_run_end_now();
#endif
}

static void first_task(void *arg) {
    (void)arg;
    lio_scope scope;
    lio_scope_open(&scope);
    TEST_ASSERT_OK(lio_spawn(&scope, holds_and_sleeps, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, reads_on_its_stack, NULL));
    TEST_ASSERT_OK(lio_spawn(&scope, breaks, NULL));
    (void)lio_scope_close(&scope, LIO_NO_DEADLINE);
}

static void reset(uint32_t how) {
    breaking = how;
    locks = blocks = 0;
    holder_waits = holder_ended = reader_resumed = reader_ended = false;
    holder_result = reader_result = -1;
    reader_stack = 0;
    TEST_REQUIRE(lc_kernel_create_pipe(holder_pipe, O_CLOEXEC) == 0);
    TEST_REQUIRE(lc_kernel_create_pipe(reader_pipe, O_CLOEXEC) == 0);
}

static bool fd_open(int32_t fd) {
    return lc_kernel_fcntl(fd, F_GETFD, 0) >= 0;
}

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

/* What the run must show when its ring failed: the holder resumed and
 * gave back all it held; the reader given up, with the first task */
static void the_ring_failed(lc_result r, int64_t took_ns) {
    say("  lio_run: error ");
    lc_print_signed(TEST_FD, r.error);
    say(", tasks given up ");
    lc_print_signed(TEST_FD, r.value);
    say(", in ");
    lc_print_signed(TEST_FD, took_ns / 1000);
    say(" us\n");
    TEST_ASSERT_EQ(r.error, LC_ERR_BADF);
    TEST_ASSERT_EQ(r.value, 2);
    TEST_ASSERT(took_ns < 500 * 1000000LL);   /* at once, not at the run's bound */
    TEST_ASSERT(holder_ended);
    TEST_ASSERT_EQ(holder_result, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(locks, 0);
    TEST_ASSERT_EQ(blocks, 0);
    TEST_ASSERT(!fd_open(holder_pipe[0]));    /* by the holder's lio_close */
    TEST_ASSERT(!reader_resumed);
    TEST_ASSERT(fd_open(reader_pipe[0]));     /* the kernel may hold it still */
    TEST_ASSERT(page_mapped(reader_stack));
}

static void test_a_ring_that_fails_resumes_what_can_be_and_gives_up_the_rest(void) {
    reset(BREAK_SEAM);
    int64_t start = lc_time_now_monotonic();
    lc_result r = lio_run_on(&fk_kernel, NULL, first_task, NULL);
    int64_t took = lc_time_now_monotonic() - start;
    the_ring_failed(r, took);
    TEST_ASSERT_EQ(fk.enters, enters_at_break + 1);   /* no enter after the one that failed */
    TEST_ASSERT(!fk.open);
}

/* lio_run on Linux: true, having said why, when the kernel has no
 * io_uring for it */
[[maybe_unused]] static bool not_here(lc_result r) {
    if (r.error != LC_ERR_NOSYS && r.error != LC_ERR_PERM && r.error != LC_ERR_OPNOTSUPP) return false;
    say("  lio_run on Linux: ");
    say(lc_error_name(r.error));
    say("\n");
    return true;
}

#ifdef LIO_HAS_GRACE
static void test_the_end_of_a_run_resumes_every_task_on_linux(void) {
    reset(BREAK_END);
    lc_result r = lio_run(NULL, first_task, NULL);
    if (not_here(r)) TEST_SKIP("io_uring not available");
    TEST_ASSERT_EQ(r.error, 0);
    TEST_ASSERT_EQ(r.value, 0);
    TEST_ASSERT(holder_ended && reader_ended);
    TEST_ASSERT_EQ(holder_result, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(reader_result, LC_ERR_CANCELED);
    TEST_ASSERT_EQ(locks, 0);
    TEST_ASSERT_EQ(blocks, 0);
    TEST_ASSERT(!fd_open(holder_pipe[0]));
    TEST_ASSERT(!fd_open(reader_pipe[0]));
}
#endif

#ifdef LC_FAULTINJECT
static void test_a_ring_that_fails_on_linux(void) {
    reset(BREAK_FAULT);
    int64_t start = lc_time_now_monotonic();
    lc_result r = lio_run(NULL, first_task, NULL);
    int64_t took = lc_time_now_monotonic() - start;
    if (not_here(r)) TEST_SKIP("io_uring not available");
    TEST_REQUIRE_OK(enter_rule);
    uint64_t failed = lc_fault_hits(enter_rule.value);
    lc_fault_disarm(enter_rule.value);
    the_ring_failed(r, took);
    TEST_ASSERT_EQ(failed, 1u);   /* no enter after the one that failed */
}
#endif

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_a_ring_that_fails_resumes_what_can_be_and_gives_up_the_rest);
#ifdef LIO_HAS_GRACE
    TEST_RUN(test_the_end_of_a_run_resumes_every_task_on_linux);
#endif
#ifdef LC_FAULTINJECT
    TEST_RUN(test_a_ring_that_fails_on_linux);
#endif
    return test_main();
}
