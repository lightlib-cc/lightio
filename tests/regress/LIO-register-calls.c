/*
 * LIO-register-calls — once the loop's ring is enabled, no
 * io_uring_register call may change it, on any kernel the loop runs on.
 *
 * The ring is restricted before it is enabled. Up to Linux 6.12, a ring
 * with any restriction, once enabled, refuses every register call its
 * restrictions do not allow, and the ring's allowed none. Linux 7.0 was
 * seen to hold an enabled ring's register calls to its restrictions only
 * when they allow at least one, with an IORING_RESTRICTION_REGISTER_OP
 * entry: there the loop's ring, which had none, took every register call
 * once enabled. Now its restrictions allow one, the enable, which the
 * kernel refuses an enabled ring with -EBADFD, so that under either rule
 * no call can change it; and as a run enables its ring it makes one
 * register call the restrictions do not allow, a probe with no arg, and
 * keeps the ring only if the kernel refuses it with -EACCES.
 *
 * Each test runs the loop on a kernel of its own, through the ring's
 * seam, so it needs no io_uring: one with Linux 7.0's rule, on which the
 * ring, once a run has enabled it, must refuse every register call but the
 * enable; and one that holds no ring's register calls, on which the run
 * must not go on: it returns at once with LC_ERR_OPNOTSUPP, and leaves the
 * loop no ring. With the defect, both failed.
 */

#include "test.h"
#include "../../src/ring.h"
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/thread.h>

#define SQ            512
#define CQ            4096
#define FAKE_FD       999        /* the ring's fd: none of the process's */
#define REGISTER_LAST 31         /* the register calls the kernel knows, as Linux 6.12 */
#define REGISTER_OP   0          /* IORING_RESTRICTION_REGISTER_OP, as src/lightio_kernel.h has it since the fix */

/* ===== A kernel of the test's own =====
 *
 * It sets the ring up as Linux 6.12 would, and answers io_uring_register
 * as Linux does but for its rule: once the ring is enabled, a call the
 * restrictions do not allow is refused with -EACCES on a ring they hold,
 * which, by Linux 7.0's rule, is one whose restrictions allow some call,
 * and by the other rule here none is. Restrictions are taken once, on a
 * ring not yet enabled, and the enable once; a probe with no arg is
 * refused with -EINVAL; any other call is taken. The loop's runs here
 * have no listener and no connection, and return without an enter. */

typedef enum { RULE_7_0, RULE_NONE } kernel_rule;

static _Alignas(4096) uint8_t fake_queues[LIO_RING_HEADER_MAX + CQ * sizeof(lio_uring_cqe) +
                                          LIO_RING_ALIGN_MAX + SQ * sizeof(uint32_t)];
static _Alignas(4096) lio_uring_sqe fake_sqes[SQ];

/* Where Linux 6.12 puts each field of the queues of such a ring */
#define LINUX_CQES   64
#define LINUX_ARRAY  (LINUX_CQES + CQ * 16)

static struct {
    lio_uring_params report;
    kernel_rule rule;
    bool     restricted, enabled;
    uint64_t register_ops;           /* the register calls the restrictions allow */
    uint32_t register_op_entries;
    int32_t  maps, unmaps, closes;
} fake;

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

static lc_sysret fake_setup(uint32_t entries, lio_uring_params *params) {
    (void)entries;
    uint32_t flags = params->flags;
    *params = fake.report;
    params->flags = flags;
    fake.restricted = false;
    fake.enabled = false;
    fake.register_ops = 0;
    fake.register_op_entries = 0;
    return FAKE_FD;
}

static lc_sysret fake_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)fd;
    (void)to_submit;
    (void)min_complete;
    (void)flags;
    return -LC_ERR_INTR;
}

static lc_sysret fake_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    if (opcode >= REGISTER_LAST) return -LC_ERR_INVAL;
    bool held = fake.rule == RULE_7_0 && fake.restricted && fake.register_op_entries > 0;
    if (fake.enabled && held && !(fake.register_ops & (1ULL << opcode))) return -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_RESTRICTIONS) {
        if (fake.enabled) return -LC_ERR_BADFD;
        if (fake.restricted) return -LC_ERR_BUSY;
        const lio_uring_restriction *r = arg;
        for (uint32_t i = 0; i < nr_args; i++) {
            if (r[i].opcode != REGISTER_OP) continue;
            if (r[i].value < 64) fake.register_ops |= 1ULL << r[i].value;
            fake.register_op_entries++;
        }
        fake.restricted = true;
        return 0;
    }
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) {
        if (fake.enabled) return -LC_ERR_BADFD;
        fake.enabled = true;
        return 0;
    }
    if (opcode == LIO_IORING_REGISTER_PROBE && arg == NULL) return -LC_ERR_INVAL;
    return 0;
}

static lc_result_ptr fake_map(int32_t fd, size_t length, uint64_t offset) {
    (void)fd;
    fake.maps++;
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
    fake.unmaps++;
}

static void fake_close(int32_t fd) {
    (void)fd;
    fake.closes++;
}

static const lio_ring_kernel fake_kernel = {
    .setup         = fake_setup,
    .enter         = fake_enter,
    .register_ring = fake_register,
    .map           = fake_map,
    .unmap         = fake_unmap,
    .close         = fake_close,
};

/* ===== The tests ===== */

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static int32_t run_loop(void *arg) {
    lio_loop_run(arg);
    return 0;
}

/* A loop made on the test's kernel, with rule, and run once on a thread
 * of its own, which enables its ring */
static lio_loop *made_and_run(kernel_rule rule) {
    lc_bytes_fill(&fake, 0, sizeof fake);
    fake.report = linux_report();
    fake.rule = rule;
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    if (lc_ptr_is_err(made)) return NULL;
    lc_thread thread;
    if (lc_is_err(lc_thread_create(&thread, run_loop, made.value))) {
        lio_loop_destroy(made.value);
        return NULL;
    }
    lc_thread_join(&thread);
    return made.value;
}

static void test_by_linux_7_0s_rule_the_enabled_ring_takes_no_register_call(void) {
    lio_loop *loop = made_and_run(RULE_7_0);
    TEST_REQUIRE_NOT_NULL(loop);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    TEST_ASSERT_EQ(lio_loop_ring(loop)->fd, FAKE_FD);
    TEST_ASSERT(fake.enabled);

    /* Every call the kernel knows, made on the enabled ring: the enable is
     * refused as on an enabled ring, each other by the restrictions */
    int32_t taken = 0;
    for (uint32_t op = 0; op < REGISTER_LAST; op++) {
        lc_sysret got = fake_kernel.register_ring(FAKE_FD, op, NULL, 0);
        lc_sysret due = op == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
        if (got != due) taken++;
    }
    say("  register calls the enabled ring did not refuse: ");
    lc_print_signed(TEST_FD, taken);
    say("\n");
    TEST_ASSERT_EQ(taken, 0);
    lio_loop_destroy(loop);
}

static void test_on_a_kernel_that_holds_no_register_call_the_loop_does_not_run(void) {
    lio_loop *loop = made_and_run(RULE_NONE);
    TEST_REQUIRE_NOT_NULL(loop);
    TEST_ASSERT_EQ(lio_loop_error(loop), LC_ERR_OPNOTSUPP);
    TEST_ASSERT_EQ(lio_loop_ring(loop)->fd, -1);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(fake.unmaps, fake.maps);
    lio_loop_destroy(loop);
    TEST_ASSERT_EQ(fake.closes, 1);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_by_linux_7_0s_rule_the_enabled_ring_takes_no_register_call);
    TEST_RUN(test_on_a_kernel_that_holds_no_register_call_the_loop_does_not_run);
    return test_main();
}
