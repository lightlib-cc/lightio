/*
 * test_ring.c — tests for lightio's io_uring ring, src/ring.c, through its
 * private header, src/ring.h.
 *
 * Most run the ring on a kernel of the test's own, through the ring's seam
 * (lio_ring_kernel): one that reports, at set-up, the layout Linux gives a
 * ring of 512 SQEs and 4,096 completions, in memory of the test's, and
 * then writes the indexes of the queues as the test tells it. So each
 * bound the ring checks is tried on both sides of it:
 *
 *   - At set-up, each size, feature, offset and value the kernel reports
 *     that does not fit the ring's mappings is refused, with
 *     LC_ERR_OPNOTSUPP, and the ring closed: its fd closed, and each
 *     mapping it made unmapped. So is a loop made on such a kernel.
 *   - As the ring runs, an index the kernel writes out of bounds stops the
 *     program with lc_panic: a completion queue tail that says more
 *     completions wait than the queue has entries, or that is behind its
 *     head, and a submission queue head that passes the tail the ring
 *     published, or moves back. Each is a death test; the indexes at the
 *     bound, and across the wrap of 2^32, are taken.
 *   - Once enabled, the ring takes no io_uring_register call that could
 *     change it, under either rule by which a kernel holds an enabled
 *     ring's register calls to its restrictions, Linux 6.12's or 7.0's;
 *     and on a kernel that holds it to neither, the enable fails closed,
 *     and no loop runs.
 *   - The ring stages nothing past the completion queue's room, and enters
 *     the kernel once a pass, to submit and wait together, and not at all
 *     when completions wait.
 *
 * The last tests run the ring on Linux, as lio_ring_linux calls it: it
 * reads a pipe and times out; it takes enters of its issuer only, the
 * thread that enabled it; a child of fork has none of its mappings; it
 * refuses every opcode, SQE flag and register call its restrictions do not
 * allow; and, in the faultinject build, a mapping that cannot be made
 * MADV_DONTFORK is not kept. Those need io_uring with the flags of Linux
 * 6.1, and skip where it is not there, as under qemu-user.
 */

#include "test.h"
#include "../src/ring.h"
#ifdef LC_FAULTINJECT
#include <lightc/fault.h>
#endif
#include <lightc/print.h>
#include <lightc/signal.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/thread.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define SQ       512
#define CQ       4096
#define FAKE_FD  999              /* the fd the test's kernel gives: none of the process's */
#define RESTRICTIONS_MAX 80       /* more than a ring of 64 opcodes registers */
#define REGISTERS_SEEN   16       /* the register calls whose opcode the test's kernel keeps */
#define FAKE_REGISTER_LAST 31     /* the register calls it knows, as Linux 6.12 */

/* ===== A kernel of the test's own ===== */

/* Its memory: the queues' mapping, as large as a layout the ring takes
 * can be, and the SQEs */
static _Alignas(4096) uint8_t fake_queues[LIO_RING_HEADER_MAX + CQ * sizeof(lio_uring_cqe) +
                                          LIO_RING_ALIGN_MAX + SQ * sizeof(uint32_t)];
static _Alignas(4096) lio_uring_sqe fake_sqes[SQ];

/* A value it writes in the mapping wrong, as it sets the ring up */
typedef enum {
    WRONG_NONE,
    WRONG_SQ_MASK,
    WRONG_SQ_ENTRIES,
    WRONG_CQ_MASK,
    WRONG_CQ_ENTRIES,
    WRONG_SQ_TAIL,      /* a submission queue that holds SQEs already */
    WRONG_CQ_TAIL,      /* a completion queue that holds completions already */
} fake_wrong;

/* Which of an enabled ring's io_uring_register calls it refuses, with
 * -EACCES: those its restrictions do not allow, on a ring with any
 * restriction, as Linux 6.12 does; the same, but only on a ring whose
 * restrictions have an IORING_RESTRICTION_REGISTER_OP entry, as Linux 7.0
 * was seen to do; or none. */
typedef enum {
    RULE_ANY_RESTRICTION,
    RULE_REGISTER_OP,
    RULE_NONE,
} fake_rule;

static struct {
    lio_uring_params report;    /* what io_uring_setup reports */
    lc_sysret        setup_result;   /* an error, or 0 for FAKE_FD */
    fake_rule        rule;
    bool             check_answered; /* IORING_REGISTER_PROBE answered with check_answer */
    lc_sysret        check_answer;
    fake_wrong       wrong;
    uint32_t         first_index;    /* each queue's head and tail at set-up */
    int32_t          map_fails;      /* the map that fails, 1 or 2, and with what */
    int32_t          map_error;
    lc_sysret        enter_result;   /* what each enter gives, but -1 for its to_submit */
    bool             consume;        /* an enter takes every SQE offered */
    uint32_t         deferred;       /* work it holds for an enter, a completion each */
    uint32_t         runs;           /* how much of that an enter runs */

    /* What it saw */
    int32_t  setups;
    uint32_t setup_entries, setup_flags, setup_cq_entries;
    int32_t  maps, unmaps, closes, closed_fd;
    void    *mapped[2];
    size_t   mapped_length[2];
    uint64_t mapped_offset[2];
    void    *unmapped[2];
    size_t   unmapped_length[2];
    int32_t  enters;
    uint32_t enter_args[8][3];       /* to_submit, min_complete, flags, of the first eight */
    int32_t  registers;
    uint32_t register_opcodes[REGISTERS_SEEN];   /* of the first ones */
    uint8_t  sqe_flags_taken;        /* of every SQE it took, with consume */

    /* The restrictions registered last, what registering them gives, and
     * how many mappings had been made by then */
    lio_uring_restriction restrictions[RESTRICTIONS_MAX];
    uint32_t              restriction_count;
    lc_sysret             restrict_result;
    int32_t               maps_at_restrict;

    /* The ring set up last: whether its restrictions were taken, the
     * register calls they allow and their entries that allow one, and
     * whether it is enabled */
    bool     restricted;
    uint64_t register_ops;
    uint32_t register_op_entries;
    bool     enabled;
} fake;

/* Where Linux 6.12 on x86_64 puts each field of the queues of a ring of
 * 512 SQEs and 4,096 completions, as it reports them: the heads and tails,
 * the masks, the entries and the flags in the first cache line, the
 * completions from the second, and the submission queue's array after
 * them. */
#define LINUX_CQES   64
#define LINUX_ARRAY  (LINUX_CQES + CQ * 16)
#define LINUX_SIZE   (LINUX_ARRAY + SQ * 4)

static lio_uring_params linux_report(void) {
    lio_uring_params p;
    lc_bytes_fill(&p, 0, sizeof p);
    p.sq_entries = SQ;
    p.cq_entries = CQ;
    p.features = 0xffff;   /* each feature to Linux 6.12's */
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

static void fake_reset(void) {
    lc_bytes_fill(&fake, 0, sizeof fake);
    fake.report = linux_report();
    fake.rule = RULE_REGISTER_OP;
    fake.enter_result = -1;
    fake.closed_fd = -1;
}

static uint32_t *fake_field(uint32_t offset) {
    return (uint32_t *)(fake_queues + offset);
}

static lc_sysret fake_setup(uint32_t entries, lio_uring_params *params) {
    fake.setups++;
    fake.setup_entries = entries;
    fake.setup_flags = params->flags;
    fake.setup_cq_entries = params->cq_entries;
    if (fake.setup_result < 0) return fake.setup_result;
    uint32_t flags = params->flags;
    *params = fake.report;
    params->flags = flags;
    fake.restricted = false;   /* a new ring */
    fake.register_ops = 0;
    fake.register_op_entries = 0;
    fake.enabled = false;
    return FAKE_FD;
}

/* The queues as the kernel writes them at set-up, where the report puts
 * them, and the one value it is told to get wrong */
static void fake_write_queues(void) {
    const lio_uring_params *p = &fake.report;
    lc_bytes_fill(fake_queues, 0, sizeof fake_queues);
    *fake_field(p->sq_off.ring_mask) = SQ - 1;
    *fake_field(p->sq_off.ring_entries) = SQ;
    *fake_field(p->cq_off.ring_mask) = CQ - 1;
    *fake_field(p->cq_off.ring_entries) = CQ;
    *fake_field(p->sq_off.head) = fake.first_index;
    *fake_field(p->sq_off.tail) = fake.first_index;
    *fake_field(p->cq_off.head) = fake.first_index;
    *fake_field(p->cq_off.tail) = fake.first_index;
    switch (fake.wrong) {
    case WRONG_NONE:       break;
    case WRONG_SQ_MASK:    *fake_field(p->sq_off.ring_mask) = 2 * SQ - 1; break;
    case WRONG_SQ_ENTRIES: *fake_field(p->sq_off.ring_entries) = 2 * SQ; break;
    case WRONG_CQ_MASK:    *fake_field(p->cq_off.ring_mask) = 2 * CQ - 1; break;
    case WRONG_CQ_ENTRIES: *fake_field(p->cq_off.ring_entries) = CQ / 2; break;
    case WRONG_SQ_TAIL:    *fake_field(p->sq_off.tail) = fake.first_index + 1; break;
    case WRONG_CQ_TAIL:    *fake_field(p->cq_off.tail) = fake.first_index + 1; break;
    }
}

static lc_result_ptr fake_map(int32_t fd, size_t length, uint64_t offset) {
    (void)fd;
    int32_t which = fake.maps++;
    if (which < 2) {
        fake.mapped_length[which] = length;
        fake.mapped_offset[which] = offset;
    }
    if (fake.map_fails == which + 1) return lc_err_ptr(fake.map_error);
    void *at = NULL;
    if (offset == LIO_IORING_OFF_SQ_RING && length <= sizeof fake_queues) {
        fake_write_queues();
        at = fake_queues;
    } else if (offset == LIO_IORING_OFF_SQES && length <= sizeof fake_sqes) {
        at = fake_sqes;
    } else {
        return lc_err_ptr(LC_ERR_NOMEM);   /* more than a kernel's ring maps */
    }
    if (which < 2) fake.mapped[which] = at;
    return lc_ok_ptr(at);
}

static void fake_unmap(void *address, size_t length) {
    int32_t which = fake.unmaps++;
    if (which < 2) {
        fake.unmapped[which] = address;
        fake.unmapped_length[which] = length;
    }
}

static void fake_close(int32_t fd) {
    fake.closes++;
    fake.closed_fd = fd;
}

static void fake_post(uint32_t count, uint64_t tag);

/* Work for an enter, which the kernel says it holds with
 * IORING_SQ_TASKRUN in the submission queue's flags, as Linux does */
static void fake_defer(uint32_t count) {
    fake.deferred += count;
    __atomic_fetch_or(fake_field(fake.report.sq_off.flags), LIO_IORING_SQ_TASKRUN, __ATOMIC_RELEASE);
}

/* An enter's run of that work: fake.runs of it at most, as a kernel that
 * runs a part of it in each enter, each posting a completion, and the
 * flag set again while some is left */
static void fake_run_deferred(void) {
    uint32_t *flags = fake_field(fake.report.sq_off.flags);
    __atomic_fetch_and(flags, ~LIO_IORING_SQ_TASKRUN, __ATOMIC_RELEASE);
    uint32_t ran = fake.deferred < fake.runs ? fake.deferred : fake.runs;
    fake.deferred -= ran;
    if (ran > 0) fake_post(ran, 1000);
    if (fake.deferred > 0) __atomic_fetch_or(flags, LIO_IORING_SQ_TASKRUN, __ATOMIC_RELEASE);
}

/* An enter: it takes what it is offered, when it is told to, runs some of
 * the work it holds, and gives what it is told to, or the count it was
 * offered */
static lc_sysret fake_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)fd;
    if (fake.enters < 8) {
        fake.enter_args[fake.enters][0] = to_submit;
        fake.enter_args[fake.enters][1] = min_complete;
        fake.enter_args[fake.enters][2] = flags;
    }
    fake.enters++;
    if (fake.consume) {
        uint32_t *head = fake_field(fake.report.sq_off.head);
        const uint32_t *array = fake_field(fake.report.sq_off.array);
        for (uint32_t i = 0; i < to_submit; i++) {
            fake.sqe_flags_taken |= fake_sqes[array[(*head + i) & (SQ - 1)] & (SQ - 1)].flags;
        }
        __atomic_store_n(head, *head + to_submit, __ATOMIC_RELEASE);
    }
    if (fake.enter_result != -1 && fake.enter_result != -LC_ERR_INTR) return fake.enter_result;
    if (flags & LIO_IORING_ENTER_GETEVENTS) fake_run_deferred();
    return fake.enter_result != -1 ? fake.enter_result : (lc_sysret)to_submit;
}

/* Restrictions registered: kept, for the test to read, and, unless it is
 * told to refuse them, taken for the ring, with the register calls they
 * allow */
static lc_sysret fake_restrict(const lio_uring_restriction *arg, uint32_t nr_args) {
    uint32_t count = nr_args < RESTRICTIONS_MAX ? nr_args : RESTRICTIONS_MAX;
    lc_bytes_copy(fake.restrictions, arg, count * sizeof(lio_uring_restriction));
    fake.restriction_count = nr_args;
    fake.maps_at_restrict = fake.maps;
    if (fake.restrict_result != 0) return fake.restrict_result;
    for (uint32_t i = 0; i < count; i++) {
        if (arg[i].opcode != LIO_IORING_RESTRICTION_REGISTER_OP) continue;
        if (arg[i].value < 64) fake.register_ops |= LIO_RING_OP(arg[i].value);
        fake.register_op_entries++;
    }
    fake.restricted = true;
    return 0;
}

/* Whether the ring's restrictions hold its register calls once it is
 * enabled, by the kernel's rule */
static bool fake_holds_register_calls(void) {
    switch (fake.rule) {
    case RULE_ANY_RESTRICTION: return fake.restricted;
    case RULE_REGISTER_OP:     return fake.restricted && fake.register_op_entries > 0;
    case RULE_NONE:            return false;
    }
    return false;
}

/* io_uring_register, as Linux 6.12 answers each call the ring makes or
 * the tests try, but for the rule of fake.rule: one it does not know is
 * refused with -EINVAL; on an enabled ring that its restrictions hold, one
 * they do not allow with -EACCES; restrictions are taken once, on a ring
 * not yet enabled, and the enable once; a probe with no arg is refused
 * with -EINVAL; and any other call is taken, as if it changed the ring. */
static lc_sysret fake_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    if (fake.registers < REGISTERS_SEEN) fake.register_opcodes[fake.registers] = opcode;
    fake.registers++;
    if (opcode == LIO_IORING_REGISTER_PROBE && fake.check_answered) return fake.check_answer;
    if (opcode >= FAKE_REGISTER_LAST) return -LC_ERR_INVAL;
    if (fake.enabled && fake_holds_register_calls() && !(fake.register_ops & LIO_RING_OP(opcode)))
        return -LC_ERR_ACCES;
    switch (opcode) {
    case LIO_IORING_REGISTER_RESTRICTIONS:
        if (fake.enabled) return -LC_ERR_BADFD;
        if (fake.restricted) return -LC_ERR_BUSY;
        return fake_restrict(arg, nr_args);
    case LIO_IORING_REGISTER_ENABLE_RINGS:
        if (fake.enabled) return -LC_ERR_BADFD;
        fake.enabled = true;
        return 0;
    case LIO_IORING_REGISTER_PROBE:
        return arg == NULL ? -LC_ERR_INVAL : 0;
    default:
        return 0;
    }
}

/* What the restrictions registered last allow: the opcodes, in *ops, the
 * SQE flags, in *flags, and the io_uring_register calls, in
 * *register_ops. False if they are anything else, as one of an opcode
 * past 63, or flags allowed twice. */
static bool fake_restrictions(uint64_t *ops, uint32_t *flags, uint64_t *register_ops) {
    *ops = 0;
    *flags = 0;
    *register_ops = 0;
    int32_t flag_entries = 0;
    for (uint32_t i = 0; i < fake.restriction_count && i < RESTRICTIONS_MAX; i++) {
        const lio_uring_restriction *r = &fake.restrictions[i];
        if (r->resv != 0 || r->resv2[0] != 0 || r->resv2[1] != 0 || r->resv2[2] != 0) return false;
        if (r->opcode == LIO_IORING_RESTRICTION_SQE_OP && r->value < 64) {
            *ops |= LIO_RING_OP(r->value);
        } else if (r->opcode == LIO_IORING_RESTRICTION_SQE_FLAGS_ALLOWED) {
            *flags = r->value;
            flag_entries++;
        } else if (r->opcode == LIO_IORING_RESTRICTION_REGISTER_OP && r->value < 64) {
            *register_ops |= LIO_RING_OP(r->value);
        } else {
            return false;
        }
    }
    return fake.restriction_count > 0 && fake.restriction_count <= RESTRICTIONS_MAX && flag_entries == 1;
}

/* The one register call the ring's restrictions allow */
#define ENABLE_ONLY LIO_RING_OP(LIO_IORING_REGISTER_ENABLE_RINGS)

static const lio_ring_kernel fake_kernel = {
    .setup         = fake_setup,
    .enter         = fake_enter,
    .register_ring = fake_register,
    .map           = fake_map,
    .unmap         = fake_unmap,
    .close         = fake_close,
};

/* Completions the kernel posts: count of them, tagged from tag up */
static void fake_post(uint32_t count, uint64_t tag) {
    const lio_uring_params *p = &fake.report;
    lio_uring_cqe *cqes = (lio_uring_cqe *)(fake_queues + p->cq_off.cqes);
    uint32_t *tail = fake_field(p->cq_off.tail);
    uint32_t at = *tail;
    for (uint32_t i = 0; i < count; i++)
        cqes[(at + i) & (CQ - 1)] = (lio_uring_cqe){ .user_data = tag + i, .res = (int32_t)i, .flags = 0 };
    __atomic_store_n(tail, at + count, __ATOMIC_RELEASE);
}

/* A ring on the test's kernel, set up as Linux would */
static void fake_ring(lio_ring *ring) {
    TEST_REQUIRE_EQ(lio_ring_setup(ring, &fake_kernel, SQ, CQ, lio_loop_ops), 0);
}

/* ===== Set-up on a report that fits ===== */

static void test_ring_is_set_up_as_reported(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    const uint32_t flags = LIO_IORING_SETUP_SINGLE_ISSUER | LIO_IORING_SETUP_DEFER_TASKRUN |
                           LIO_IORING_SETUP_TASKRUN_FLAG | LIO_IORING_SETUP_SUBMIT_ALL |
                           LIO_IORING_SETUP_CQSIZE | LIO_IORING_SETUP_R_DISABLED;
    TEST_ASSERT_EQ(fake.setup_flags, flags);
    TEST_ASSERT_EQ(fake.setup_entries, (uint32_t)SQ);
    TEST_ASSERT_EQ(fake.setup_cq_entries, (uint32_t)CQ);
    TEST_ASSERT_EQ(ring.fd, FAKE_FD);
    TEST_ASSERT(!ring.enabled);
    TEST_ASSERT_EQ(fake.maps, 2);
    TEST_ASSERT_EQ(fake.mapped_offset[0], LIO_IORING_OFF_SQ_RING);
    TEST_ASSERT_EQ(fake.mapped_length[0], (size_t)LINUX_SIZE);
    TEST_ASSERT_EQ(fake.mapped_offset[1], LIO_IORING_OFF_SQES);
    TEST_ASSERT_EQ(fake.mapped_length[1], (size_t)(SQ * 64));
    const uint32_t *array = fake_field(fake.report.sq_off.array);
    int32_t not_identity = 0;
    for (uint32_t i = 0; i < SQ; i++)
        if (array[i] != i) not_identity++;
    TEST_ASSERT_EQ(not_identity, 0);   /* each entry names the SQE of its index */

    /* Restricted, before anything was mapped, to the loop's opcodes, with
     * no SQE flag, and no io_uring_register call but the enable */
    TEST_ASSERT_EQ(fake.registers, 1);
    TEST_ASSERT_EQ(fake.register_opcodes[0], (uint32_t)LIO_IORING_REGISTER_RESTRICTIONS);
    TEST_ASSERT_EQ(fake.maps_at_restrict, 0);
    uint64_t ops = 0, register_ops = 0;
    uint32_t sqe_flags = 1;
    TEST_ASSERT(fake_restrictions(&ops, &sqe_flags, &register_ops));
    TEST_ASSERT_EQ(ops, lio_loop_ops);
    TEST_ASSERT_EQ(sqe_flags, 0u);
    TEST_ASSERT_EQ(register_ops, ENABLE_ONLY);
    TEST_ASSERT_EQ(fake.restriction_count, (uint32_t)__builtin_popcountll(lio_loop_ops) + 2);

    /* Enabled, and then the check that the kernel refuses a register call
     * the restrictions do not allow, a probe with no arg */
    TEST_ASSERT_EQ(lio_ring_enable(&ring), 0);
    TEST_ASSERT(ring.enabled);
    TEST_ASSERT_EQ(ring.issuer, lc_kernel_get_thread_id());
    TEST_ASSERT_EQ(fake.registers, 3);
    TEST_ASSERT_EQ(fake.register_opcodes[1], (uint32_t)LIO_IORING_REGISTER_ENABLE_RINGS);
    TEST_ASSERT_EQ(fake.register_opcodes[2], (uint32_t)LIO_IORING_REGISTER_PROBE);

    lio_ring_close(&ring);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(fake.closed_fd, FAKE_FD);
    TEST_ASSERT_EQ(fake.unmaps, 2);
    TEST_ASSERT(fake.unmapped[0] == (void *)fake_sqes && fake.unmapped_length[0] == (size_t)(SQ * 64));
    TEST_ASSERT(fake.unmapped[1] == (void *)fake_queues && fake.unmapped_length[1] == fake.mapped_length[0]);
    TEST_ASSERT_EQ(ring.fd, -1);
    lio_ring_close(&ring);   /* a second close does nothing */
    TEST_ASSERT_EQ(fake.closes, 1);
}

/* ===== Set-up on a report that does not fit =====
 *
 * Each case changes one thing of what the kernel reports, or of what it
 * writes in the mapping, and the set-up must refuse it with
 * LC_ERR_OPNOTSUPP, close the fd once, and leave nothing mapped: a report
 * is checked before the ring maps anything, and the values in the mapping
 * before the ring uses any. */

typedef struct {
    const char *name;
    void (*change)(lio_uring_params *p);
    fake_wrong wrong;
} bad_case;

static void no_nodrop(lio_uring_params *p)          { p->features &= ~LIO_IORING_FEAT_NODROP; }
static void no_single_mmap(lio_uring_params *p)     { p->features &= ~LIO_IORING_FEAT_SINGLE_MMAP; }
static void fewer_sqes(lio_uring_params *p)         { p->sq_entries = SQ / 2; }
static void more_sqes(lio_uring_params *p)          { p->sq_entries = SQ * 2; }
static void fewer_cqes(lio_uring_params *p)         { p->cq_entries = CQ / 2; }
static void more_cqes(lio_uring_params *p)          { p->cq_entries = CQ * 2; }
static void sq_head_unaligned(lio_uring_params *p)  { p->sq_off.head = 2; }
static void sq_tail_at_the_end(lio_uring_params *p) { p->sq_off.tail = p->sq_off.array + SQ * 4; }
static void cq_tail_far_off(lio_uring_params *p)    { p->cq_off.tail = 0xFFFFFFFC; }
static void cq_head_far_off(lio_uring_params *p)    { p->cq_off.head = 0x7FFFFFFC; }
static void sq_mask_in_the_cqes(lio_uring_params *p) { p->sq_off.ring_mask = p->cq_off.cqes + 64; }
static void cq_head_in_the_array(lio_uring_params *p) { p->cq_off.head = p->sq_off.array + 8; }
static void sq_head_on_cq_tail(lio_uring_params *p) { p->sq_off.head = p->cq_off.tail; }
static void mask_on_entries(lio_uring_params *p)    { p->cq_off.ring_entries = p->cq_off.ring_mask; }
static void array_unaligned(lio_uring_params *p)    { p->sq_off.array += 2; }
static void cqes_unaligned(lio_uring_params *p)     { p->cq_off.cqes += 4; p->sq_off.array += 8; }
static void array_in_the_cqes(lio_uring_params *p)  { p->sq_off.array = p->cq_off.cqes + 1024; }
static void array_far_off(lio_uring_params *p)      { p->sq_off.array = 0xFFFFF000; }
static void cqes_far_off(lio_uring_params *p)       { p->cq_off.cqes = 0x80000000; }
static void sq_flags_far_off(lio_uring_params *p)  { p->sq_off.flags = 0xFFFFFFF0; }
static void sq_flags_in_the_cqes(lio_uring_params *p) { p->sq_off.flags = p->cq_off.cqes + 16; }
static void header_too_large(lio_uring_params *p) {
    p->cq_off.cqes = LIO_RING_HEADER_MAX + 64;
    p->sq_off.array = p->cq_off.cqes + CQ * 16 + LIO_RING_ALIGN_MAX;
}

static const bad_case bad_cases[] = {
    { "no IORING_FEAT_NODROP", no_nodrop, WRONG_NONE },
    { "no IORING_FEAT_SINGLE_MMAP", no_single_mmap, WRONG_NONE },
    { "fewer SQEs than asked", fewer_sqes, WRONG_NONE },
    { "more SQEs than asked", more_sqes, WRONG_NONE },
    { "fewer completions than asked", fewer_cqes, WRONG_NONE },
    { "more completions than asked", more_cqes, WRONG_NONE },
    { "the SQ head unaligned", sq_head_unaligned, WRONG_NONE },
    { "the SQ tail past the mapping's end", sq_tail_at_the_end, WRONG_NONE },
    { "the CQ tail 4 GiB off", cq_tail_far_off, WRONG_NONE },
    { "the CQ head 2 GiB off", cq_head_far_off, WRONG_NONE },
    { "the SQ mask inside the completions", sq_mask_in_the_cqes, WRONG_NONE },
    { "the CQ head inside the SQ array", cq_head_in_the_array, WRONG_NONE },
    { "the SQ head where the CQ tail is", sq_head_on_cq_tail, WRONG_NONE },
    { "the CQ entries where the CQ mask is", mask_on_entries, WRONG_NONE },
    { "the SQ array unaligned", array_unaligned, WRONG_NONE },
    { "the completions unaligned", cqes_unaligned, WRONG_NONE },
    { "the SQ array inside the completions", array_in_the_cqes, WRONG_NONE },
    { "the SQ array 4 GiB off", array_far_off, WRONG_NONE },
    { "the completions 2 GiB off", cqes_far_off, WRONG_NONE },
    { "the SQ flags 4 GiB off", sq_flags_far_off, WRONG_NONE },
    { "the SQ flags inside the completions", sq_flags_in_the_cqes, WRONG_NONE },
    { "a header larger than a page", header_too_large, WRONG_NONE },
    { "the SQ mask written wrong", NULL, WRONG_SQ_MASK },
    { "the SQ entries written wrong", NULL, WRONG_SQ_ENTRIES },
    { "the CQ mask written wrong", NULL, WRONG_CQ_MASK },
    { "the CQ entries written wrong", NULL, WRONG_CQ_ENTRIES },
    { "SQEs in the queue already", NULL, WRONG_SQ_TAIL },
    { "completions in the queue already", NULL, WRONG_CQ_TAIL },
};

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

static void test_ring_refuses_each_report_that_does_not_fit(void) {
    int32_t wrong = 0;
    for (size_t i = 0; i < sizeof bad_cases / sizeof bad_cases[0]; i++) {
        const bad_case *c = &bad_cases[i];
        fake_reset();
        if (c->change) c->change(&fake.report);
        fake.wrong = c->wrong;
        lio_ring ring;
        int32_t got = lio_ring_setup(&ring, &fake_kernel, SQ, CQ, lio_loop_ops);
        bool mapped_before_the_check = c->change != NULL && fake.maps != 0;
        bool refused = got == LC_ERR_OPNOTSUPP && fake.closes == 1 && fake.closed_fd == FAKE_FD &&
                       fake.unmaps == fake.maps && !mapped_before_the_check && ring.fd == -1;
        if (fake.maps == 2)
            refused = refused && fake.unmapped[0] == fake.mapped[1] && fake.unmapped[1] == fake.mapped[0];
        if (!refused) {
            wrong++;
            say("  not refused as it should be: ");
            say(c->name);
            say(": got ");
            lc_print_signed(TEST_FD, got);
            say(", fd closed ");
            lc_print_signed(TEST_FD, fake.closes);
            say(" times, ");
            lc_print_signed(TEST_FD, fake.maps);
            say(" mapped, ");
            lc_print_signed(TEST_FD, fake.unmaps);
            say(" unmapped\n");
        }
    }
    TEST_ASSERT_EQ(wrong, 0);
}

/* What io_uring_setup refuses, and a mapping that cannot be made */
static void test_ring_set_up_errors(void) {
    lio_ring ring;
    fake_reset();
    fake.setup_result = -LC_ERR_INVAL;   /* a flag before its kernel */
    TEST_ASSERT_EQ(lio_ring_setup(&ring, &fake_kernel, SQ, CQ, lio_loop_ops), LC_ERR_OPNOTSUPP);
    TEST_ASSERT_EQ(fake.maps, 0);
    TEST_ASSERT_EQ(fake.closes, 0);
    const int32_t passed[] = { LC_ERR_NOSYS, LC_ERR_PERM, LC_ERR_MFILE, LC_ERR_NOMEM };
    for (size_t i = 0; i < 4; i++) {
        fake_reset();
        fake.setup_result = -passed[i];
        TEST_ASSERT_EQ(lio_ring_setup(&ring, &fake_kernel, SQ, CQ, lio_loop_ops), passed[i]);
        TEST_ASSERT_EQ(fake.closes, 0);
        TEST_ASSERT_EQ(ring.fd, -1);
    }

    fake_reset();
    fake.map_fails = 1;
    fake.map_error = LC_ERR_NOMEM;
    TEST_ASSERT_EQ(lio_ring_setup(&ring, &fake_kernel, SQ, CQ, lio_loop_ops), LC_ERR_NOMEM);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(fake.unmaps, 0);

    fake_reset();
    fake.map_fails = 2;
    fake.map_error = LC_ERR_AGAIN;   /* as madvise(MADV_DONTFORK) can */
    TEST_ASSERT_EQ(lio_ring_setup(&ring, &fake_kernel, SQ, CQ, lio_loop_ops), LC_ERR_AGAIN);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(fake.unmaps, 1);
    TEST_ASSERT(fake.unmapped[0] == (void *)fake_queues);
    TEST_ASSERT_EQ(ring.fd, -1);
}

/* The fds open, of the first 256 */
static int32_t open_fds(void) {
    int32_t count = 0;
    for (int32_t fd = 0; fd < 256; fd++)
        if (lc_kernel_fcntl(fd, F_GETFD, 0) >= 0) count++;
    return count;
}

/* A loop made on such a kernel is not made, and holds nothing; one made
 * on a kernel that fits closes its ring as it is destroyed. */
static void test_ring_a_loop_on_a_report_that_does_not_fit(void) {
    int32_t before = open_fds();
    fake_reset();
    array_in_the_cqes(&fake.report);
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    TEST_ASSERT_EQ(made.error, LC_ERR_OPNOTSUPP);
    TEST_ASSERT_NULL(made.value);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(open_fds(), before);

    fake_reset();
    made = lio_loop_create_on(&fake_kernel);
    TEST_REQUIRE_PTR_OK(made);
    TEST_ASSERT_EQ(lio_loop_ring(made.value)->fd, FAKE_FD);
    TEST_ASSERT_EQ(open_fds(), before + 1);   /* its eventfd */
    lio_loop_destroy(made.value);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(fake.unmaps, 2);
    TEST_ASSERT_EQ(open_fds(), before);
}

/* ===== Restrictions =====
 *
 * A kernel that refuses the ring's restrictions leaves no ring: the set-up
 * gives LC_ERR_OPNOTSUPP for EINVAL, restrictions or an opcode the kernel
 * does not know, and the errno for any other, with the fd closed and
 * nothing mapped; and no loop is made on such a kernel, with nothing left
 * open. */
static void test_ring_without_its_restrictions_there_is_no_ring(void) {
    const lc_sysret refused[] = { -LC_ERR_INVAL, -LC_ERR_NOMEM, -LC_ERR_PERM, -LC_ERR_FAULT, -LC_ERR_BUSY };
    const int32_t gives[] = { LC_ERR_OPNOTSUPP, LC_ERR_NOMEM, LC_ERR_PERM, LC_ERR_FAULT, LC_ERR_BUSY };
    for (size_t i = 0; i < sizeof refused / sizeof refused[0]; i++) {
        fake_reset();
        fake.restrict_result = refused[i];
        lio_ring ring;
        TEST_ASSERT_EQ(lio_ring_setup(&ring, &fake_kernel, SQ, CQ, lio_loop_ops), gives[i]);
        TEST_ASSERT_EQ(fake.registers, 1);
        TEST_ASSERT_EQ(fake.maps, 0);
        TEST_ASSERT_EQ(fake.closes, 1);
        TEST_ASSERT_EQ(fake.closed_fd, FAKE_FD);
        TEST_ASSERT_EQ(ring.fd, -1);
    }

    int32_t before = open_fds();
    fake_reset();
    fake.restrict_result = -LC_ERR_INVAL;
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    TEST_ASSERT_EQ(made.error, LC_ERR_OPNOTSUPP);
    TEST_ASSERT_NULL(made.value);
    TEST_ASSERT_EQ(fake.maps, 0);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(open_fds(), before);
}

/* Whether the register calls from the `first`th on are the restrictions
 * of the loop's opcodes, with no SQE flag and no register call but the
 * enable, then the enable, then the check that the kernel refuses a probe,
 * and no other */
static bool restricted_then_enabled(int32_t first) {
    uint64_t ops = 0, register_ops = 0;
    uint32_t sqe_flags = 1;
    return fake.registers == first + 3 && first + 2 < REGISTERS_SEEN &&
           fake.register_opcodes[first] == LIO_IORING_REGISTER_RESTRICTIONS &&
           fake.register_opcodes[first + 1] == LIO_IORING_REGISTER_ENABLE_RINGS &&
           fake.register_opcodes[first + 2] == LIO_IORING_REGISTER_PROBE &&
           fake_restrictions(&ops, &sqe_flags, &register_ops) && ops == lio_loop_ops && sqe_flags == 0 &&
           register_ops == ENABLE_ONLY;
}

static int32_t run_the_loop(void *loop) {
    lio_loop_run(loop);
    return 0;
}

/* A ring made again, as for a run on another thread, or in a child of
 * fork, is restricted before it is enabled, as the first was. A run with
 * no listener and no connection returns at once, having taken the ring. */
static void test_ring_a_ring_made_again_is_restricted_too(void) {
    fake_reset();
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    TEST_REQUIRE_PTR_OK(made);
    lio_loop *loop = made.value;
    TEST_ASSERT_EQ(fake.registers, 1);   /* restricted as it is made */
    lc_thread thread;
    TEST_REQUIRE_OK(lc_thread_create(&thread, run_the_loop, loop));
    lc_thread_join(&thread);
    TEST_ASSERT(restricted_then_enabled(0));   /* and enabled by the first run */
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);

    /* A run on another thread: a ring of its own */
    fake.restriction_count = 0;
    TEST_REQUIRE_OK(lc_thread_create(&thread, run_the_loop, loop));
    lc_thread_join(&thread);
    TEST_ASSERT_EQ(fake.setups, 2);
    TEST_ASSERT(restricted_then_enabled(3));
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);

    /* A run in a child of fork: a ring of the child's */
    fake.restriction_count = 0;
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        lio_loop_run(loop);
        lc_kernel_exit(fake.setups == 3 && restricted_then_enabled(6) && lio_loop_error(loop) == 0 ? 0 : 10);
    }
    TEST_REQUIRE(pid > 0);
    int32_t status = -1;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, 0);
    TEST_ASSERT_EQ((status >> 8) & 0xff, 0);
    lio_loop_destroy(loop);
}

/* ===== Register calls once the ring is enabled =====
 *
 * The kernel holds an enabled ring's io_uring_register calls to its
 * restrictions by one of two rules: up to Linux 6.12, any restriction
 * makes it refuse every call they do not allow; Linux 7.0 was seen to do
 * so only for a ring whose restrictions allow at least one call, with an
 * IORING_RESTRICTION_REGISTER_OP entry. The ring's allow the enable, which
 * the kernel refuses an enabled ring with -EBADFD, so that under either
 * rule no call can change it: each other is refused with -EACCES.
 *
 * Under a kernel that holds the ring to neither, or that answers the
 * check, a probe with no arg, anything but -EACCES, the enable fails
 * closed: LC_ERR_OPNOTSUPP, as for restrictions the kernel refuses, with
 * nothing left mapped, the fd closed once and no ring; and a loop on such
 * a kernel does not run, with its first ring, one made again for a run on
 * another thread, or one made in a child of fork. */

static const char *rule_name(fake_rule rule) {
    switch (rule) {
    case RULE_ANY_RESTRICTION: return "Linux 6.12's rule";
    case RULE_REGISTER_OP:     return "Linux 7.0's rule";
    case RULE_NONE:            return "no rule";
    }
    return "?";
}

static void test_ring_once_enabled_takes_no_register_call_under_either_rule(void) {
    const fake_rule rules[] = { RULE_ANY_RESTRICTION, RULE_REGISTER_OP };
    for (size_t r = 0; r < sizeof rules / sizeof rules[0]; r++) {
        fake_reset();
        fake.rule = rules[r];
        lio_ring ring;
        fake_ring(&ring);
        int32_t enabled = lio_ring_enable(&ring);
        if (enabled != 0) {
            say("  under ");
            say(rule_name(rules[r]));
            say(", the enable gave ");
            lc_print_signed(TEST_FD, enabled);
            say("\n");
        }
        TEST_ASSERT_EQ(enabled, 0);
        TEST_ASSERT(ring.enabled);
        TEST_ASSERT_EQ(ring.fd, FAKE_FD);
        TEST_ASSERT_EQ(fake.closes, 0);

        /* Every call the kernel knows: the enable refused as on an enabled
         * ring, each other as one the restrictions do not allow */
        int32_t taken = 0;
        for (uint32_t op = 0; op < FAKE_REGISTER_LAST; op++) {
            lc_sysret got = fake_kernel.register_ring(FAKE_FD, op, NULL, 0);
            lc_sysret due = op == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
            if (got == due) continue;
            taken++;
            say("  under ");
            say(rule_name(rules[r]));
            say(", io_uring_register ");
            lc_print_unsigned(TEST_FD, op);
            say(" gave ");
            lc_print_signed(TEST_FD, got);
            say("\n");
        }
        TEST_ASSERT_EQ(taken, 0);
        lio_ring_close(&ring);
    }
}

/* A kernel's rule, and what it answers the check, a probe with no arg,
 * when it is told to answer it otherwise than its rule has it */
typedef struct {
    fake_rule rule;
    bool      answered;
    lc_sysret answer;
} check_case;

/* Each such kernel's answer but -EACCES makes the enable close the ring,
 * once, and give LC_ERR_OPNOTSUPP */
static void test_ring_on_a_kernel_that_takes_register_calls_there_is_no_ring(void) {
    const check_case cases[] = {
        { RULE_NONE, false, 0 },                     /* refused for its arg: -EINVAL */
        { RULE_NONE, true, 0 },                      /* taken */
        { RULE_NONE, true, 1 },
        { RULE_NONE, true, -LC_ERR_EXIST },          /* as from a thread not the issuer */
        { RULE_NONE, true, -LC_ERR_PERM },
        { RULE_NONE, true, -LC_ERR_BADFD },
        { RULE_ANY_RESTRICTION, true, -LC_ERR_INVAL },
        { RULE_REGISTER_OP, true, -LC_ERR_INVAL },
    };
    int32_t wrong = 0;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        fake_reset();
        fake.rule = cases[i].rule;
        fake.check_answered = cases[i].answered;
        fake.check_answer = cases[i].answer;
        lio_ring ring;
        fake_ring(&ring);
        int32_t got = lio_ring_enable(&ring);
        bool closed = got == LC_ERR_OPNOTSUPP && fake.registers == 3 &&
                      fake.register_opcodes[1] == LIO_IORING_REGISTER_ENABLE_RINGS &&
                      fake.register_opcodes[2] == LIO_IORING_REGISTER_PROBE && fake.maps == 2 &&
                      fake.unmaps == 2 && fake.unmapped[0] == fake.mapped[1] &&
                      fake.unmapped[1] == fake.mapped[0] && fake.closes == 1 && fake.closed_fd == FAKE_FD &&
                      ring.fd == -1 && !ring.enabled;
        lio_ring_close(&ring);   /* a second close does nothing */
        closed = closed && fake.closes == 1 && fake.unmaps == 2;
        if (!closed) {
            wrong++;
            say("  kept, or not closed as it should be: under ");
            say(rule_name(cases[i].rule));
            say(", the check answered ");
            if (cases[i].answered) lc_print_signed(TEST_FD, cases[i].answer);
            else say("as the rule has it");
            say(": the enable gave ");
            lc_print_signed(TEST_FD, got);
            say(", fd closed ");
            lc_print_signed(TEST_FD, fake.closes);
            say(" times, ");
            lc_print_signed(TEST_FD, fake.maps);
            say(" mapped, ");
            lc_print_signed(TEST_FD, fake.unmaps);
            say(" unmapped\n");
        }
    }
    TEST_ASSERT_EQ(wrong, 0);

    /* And a kernel that refuses it with -EACCES, whatever its rule, keeps
     * the ring */
    fake_reset();
    fake.rule = RULE_NONE;
    fake.check_answered = true;
    fake.check_answer = -LC_ERR_ACCES;
    lio_ring ring;
    fake_ring(&ring);
    TEST_ASSERT_EQ(lio_ring_enable(&ring), 0);
    TEST_ASSERT_EQ(ring.fd, FAKE_FD);
    TEST_ASSERT_EQ(fake.closes, 0);
    lio_ring_close(&ring);
}

/* A run whose ring the kernel does not hold: it returns at once, with
 * LC_ERR_OPNOTSUPP, having made no pass and no enter, and leaves the loop
 * no ring, its own closed, with nothing mapped */
static bool ran_without_a_ring(lio_loop *loop, uint64_t passes, int32_t enters) {
    return lio_loop_error(loop) == LC_ERR_OPNOTSUPP && lio_loop_ring(loop)->fd == -1 &&
           lio_loop_counts_of(loop).passes == passes && fake.enters == enters;
}

static void test_ring_no_loop_runs_on_a_kernel_that_takes_register_calls(void) {
    int32_t before = open_fds();
    fake_reset();
    fake.rule = RULE_NONE;
    lc_result_ptr made = lio_loop_create_on(&fake_kernel);
    TEST_REQUIRE_PTR_OK(made);   /* made disabled: no register call is checked yet */
    lio_loop *loop = made.value;

    /* The first ring, which the first run enables */
    lc_thread thread;
    TEST_REQUIRE_OK(lc_thread_create(&thread, run_the_loop, loop));
    lc_thread_join(&thread);
    TEST_ASSERT(ran_without_a_ring(loop, 0, 0));
    TEST_ASSERT_EQ(fake.setups, 1);
    TEST_ASSERT_EQ(fake.closes, 1);
    TEST_ASSERT_EQ(fake.unmaps, fake.maps);

    /* A ring made again for a run on another thread: the loop has a ring,
     * enabled by a run on a kernel that holds it, and the next run, on
     * another thread, is on one that does not */
    fake.rule = RULE_REGISTER_OP;
    TEST_REQUIRE_OK(lc_thread_create(&thread, run_the_loop, loop));
    lc_thread_join(&thread);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    TEST_ASSERT_EQ(lio_loop_ring(loop)->fd, FAKE_FD);
    TEST_ASSERT_EQ(fake.setups, 2);
    uint64_t passes = lio_loop_counts_of(loop).passes;
    int32_t enters = fake.enters;
    fake.rule = RULE_NONE;
    TEST_REQUIRE_OK(lc_thread_create(&thread, run_the_loop, loop));
    lc_thread_join(&thread);
    TEST_ASSERT(ran_without_a_ring(loop, passes, enters));
    TEST_ASSERT_EQ(fake.setups, 3);
    TEST_ASSERT_EQ(fake.closes, 3);   /* the old ring, and the new one */
    TEST_ASSERT_EQ(fake.unmaps, fake.maps);

    /* A ring made in a child of fork: the parent's ring is held, and the
     * child's kernel does not hold the child's */
    fake.rule = RULE_REGISTER_OP;
    TEST_REQUIRE_OK(lc_thread_create(&thread, run_the_loop, loop));
    lc_thread_join(&thread);
    TEST_ASSERT_EQ(lio_loop_error(loop), 0);
    TEST_ASSERT_EQ(lio_loop_ring(loop)->fd, FAKE_FD);
    passes = lio_loop_counts_of(loop).passes;
    enters = fake.enters;
    int32_t closes = fake.closes, maps = fake.maps;
    fake.rule = RULE_NONE;
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        lio_loop_run(loop);
        /* The copy of the parent's ring closed, its mappings the parent's,
         * and the child's own closed and unmapped */
        bool closed = fake.setups == 5 && fake.closes == closes + 2 && fake.maps == maps + 2 &&
                      fake.unmaps == maps;
        lc_kernel_exit(ran_without_a_ring(loop, passes, enters) && closed ? 0 : 10);
    }
    TEST_REQUIRE(pid > 0);
    int32_t status = -1;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, 0);
    TEST_ASSERT_EQ((status >> 8) & 0xff, 0);

    lio_loop_destroy(loop);
    TEST_ASSERT_EQ(fake.closes, closes + 1);
    TEST_ASSERT_EQ(fake.unmaps, fake.maps);
    TEST_ASSERT_EQ(open_fds(), before);
}

/* ===== The indexes the kernel writes ===== */

static uint32_t *cq_tail(void) {
    return fake_field(fake.report.cq_off.tail);
}

static uint32_t *sq_head(void) {
    return fake_field(fake.report.sq_off.head);
}

/* Completions waiting up to the queue's entries are taken; one more stops
 * the program. */
static void test_ring_completions_up_to_the_queues_entries(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    fake_post(CQ, 1);
    TEST_ASSERT_EQ(lio_ring_ready(&ring), (uint32_t)CQ);
    lio_uring_cqe got[64];
    TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 64), 64u);
    TEST_ASSERT_EQ(got[0].user_data, 1u);
    TEST_ASSERT_EQ(got[63].user_data, 64u);
    TEST_ASSERT_EQ(got[63].res, 63);
    TEST_ASSERT_EQ(*fake_field(fake.report.cq_off.head), 64u);   /* given back */
    TEST_ASSERT_EQ(lio_ring_ready(&ring), (uint32_t)(CQ - 64));
}

static void test_ring_a_cq_tail_past_the_entries_stops_the_program(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    *cq_tail() = CQ + 1;
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    (void)lio_ring_ready(&ring);
}

static void test_ring_a_cq_tail_behind_the_head_stops_the_program(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    fake_post(8, 1);
    lio_uring_cqe got[8];
    TEST_REQUIRE_EQ(lio_ring_reap(&ring, got, 8), 8u);
    *cq_tail() = 7;
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    lio_uring_cqe more[1];
    (void)lio_ring_reap(&ring, more, 1);
}

/* Each SQE staged, published and taken: the head moves up to the tail
 * the ring published, and no further. */
static void test_ring_an_sq_head_up_to_the_tail(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    for (uint32_t i = 0; i < 3; i++) TEST_ASSERT(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, i));
    TEST_ASSERT_EQ(lio_ring_submit(&ring), (lc_sysret)3);
    *sq_head() = 3;   /* the kernel took them */
    TEST_ASSERT(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 3));
    TEST_ASSERT_EQ(ring.head, 3u);
    const lio_uring_sqe *sqe = &fake_sqes[3];
    TEST_ASSERT_EQ(sqe->opcode, LIO_IORING_OP_READ);
    TEST_ASSERT_EQ(sqe->fd, 5);
    TEST_ASSERT_EQ(sqe->len, 8u);
    TEST_ASSERT_EQ(sqe->user_data, 3u);
}

static void test_ring_an_sq_head_past_the_tail_stops_the_program(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 1));
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 2));
    TEST_REQUIRE_EQ(lio_ring_submit(&ring), (lc_sysret)2);
    *sq_head() = 3;   /* one past what was published */
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    (void)lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 3);
}

static void test_ring_an_sq_head_that_moves_back_stops_the_program(void) {
    fake_reset();
    fake.consume = true;
    lio_ring ring;
    fake_ring(&ring);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 1));
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 2));
    TEST_REQUIRE_EQ(lio_ring_submit(&ring), (lc_sysret)2);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 3));   /* reads the head, 2 */
    *sq_head() = 1;
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    (void)lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 4);
}

/* Indexes that wrap past 2^32: a ring whose queues start just below it
 * stages, submits and reaps across it as anywhere else. */
static void test_ring_indexes_wrap(void) {
    fake_reset();
    fake.consume = true;
    fake.first_index = 0xFFFFFFF0;
    lio_ring ring;
    fake_ring(&ring);
    for (uint32_t round = 0; round < 4; round++) {
        for (uint32_t i = 0; i < 16; i++) TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, i));
        TEST_REQUIRE_EQ(lio_ring_submit(&ring), (lc_sysret)16);
        fake_post(16, 100);
        lio_uring_cqe got[16];
        TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 16), 16u);
        TEST_ASSERT_EQ(got[15].user_data, 115u);
    }
    TEST_ASSERT_EQ(ring.in_flight, 0u);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 0));   /* reads the head */
    TEST_ASSERT_EQ(ring.head, 0xFFFFFFF0u + 64);
}

/* ===== Room ===== */

/* The submission queue holds 512 SQEs between enters; the ring stages no
 * more than the completion queue's 4,096 entries have room for, however
 * many the kernel has taken, until completions are reaped. */
static void test_ring_stages_what_its_queues_have_room_for(void) {
    fake_reset();
    fake.consume = true;
    lio_ring ring;
    fake_ring(&ring);
    lc_bytes_fill(fake_sqes, 0xFF, sizeof fake_sqes);
    for (uint32_t i = 0; i < SQ; i++) TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, i));
    TEST_ASSERT(!lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, SQ));   /* the SQ is full */
    TEST_ASSERT_EQ(lio_ring_submit(&ring), (lc_sysret)SQ);
    uint32_t staged = SQ;
    while (staged < CQ) {
        if (!lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, staged)) {
            TEST_REQUIRE_EQ(lio_ring_submit(&ring), (lc_sysret)SQ);
            continue;
        }
        staged++;
    }
    TEST_ASSERT_EQ(lio_ring_submit(&ring), (lc_sysret)SQ);
    TEST_ASSERT_EQ(ring.in_flight, (uint32_t)CQ);
    TEST_ASSERT(!lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, CQ));   /* no room for its completion */
    fake_post(1, 0);
    lio_uring_cqe got[1];
    TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 1), 1u);
    TEST_ASSERT(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, CQ));
    TEST_ASSERT(!lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, CQ + 1));
    /* Each SQE the kernel took carried no flag, IOSQE_ASYNC and
     * IOSQE_CQE_SKIP_SUCCESS among them, though its memory held every
     * flag before it was staged: a stage writes the whole SQE, and the
     * loop's requests are all staged so */
    TEST_ASSERT_EQ(fake.sqe_flags_taken, 0);
}

/* A completion that no SQE of the ring's made, as another ring can send
 * one, is reaped, and the count of what is in flight does not wrap. */
static void test_ring_counts_no_completion_it_did_not_ask_for(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 1));
    fake_post(3, 1);
    lio_uring_cqe got[4];
    TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 4), 3u);
    TEST_ASSERT_EQ(ring.in_flight, 0u);
}

/* ===== Enters ===== */

static void test_ring_enters_once_to_submit_and_wait(void) {
    fake_reset();
    fake.consume = true;
    lio_ring ring;
    fake_ring(&ring);
    for (uint32_t i = 0; i < 3; i++) TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, i));
    TEST_ASSERT_EQ(lio_ring_submit_and_wait(&ring), 0);
    TEST_ASSERT_EQ(fake.enters, 1);
    TEST_ASSERT_EQ(fake.enter_args[0][0], 3u);   /* submits what is staged */
    TEST_ASSERT_EQ(fake.enter_args[0][1], 1u);   /* and waits for one */
    TEST_ASSERT_EQ(fake.enter_args[0][2], LIO_IORING_ENTER_GETEVENTS);
    TEST_ASSERT_EQ(ring.enters, 1u);

    /* With a completion waiting, none: what is staged waits for the next */
    fake_post(1, 7);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 3));
    TEST_ASSERT_EQ(lio_ring_submit_and_wait(&ring), 0);
    TEST_ASSERT_EQ(fake.enters, 1);
    lio_uring_cqe got[1];
    TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 1), 1u);
    TEST_ASSERT_EQ(lio_ring_submit_and_wait(&ring), 0);
    TEST_ASSERT_EQ(fake.enters, 2);
    TEST_ASSERT_EQ(fake.enter_args[1][0], 1u);

    /* A signal: its error, and no other enter */
    fake.enter_result = -LC_ERR_INTR;
    TEST_ASSERT_EQ(lio_ring_submit_and_wait(&ring), -LC_ERR_INTR);
    TEST_ASSERT_EQ(fake.enters, 3);

    /* A submission the kernel refuses: one more enter, which submits
     * nothing and waits for nothing, to run the completions due */
    fake.consume = false;
    fake.enter_result = -LC_ERR_AGAIN;
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 4));
    TEST_ASSERT_EQ(lio_ring_submit_and_wait(&ring), -LC_ERR_AGAIN);
    TEST_ASSERT_EQ(fake.enters, 5);
    TEST_ASSERT_EQ(fake.enter_args[3][0], 1u);
    TEST_ASSERT_EQ(fake.enter_args[4][0], 0u);
    TEST_ASSERT_EQ(fake.enter_args[4][1], 0u);
    TEST_ASSERT_EQ(fake.enter_args[4][2], LIO_IORING_ENTER_GETEVENTS);
    TEST_ASSERT_EQ(ring.enters, 5u);
}

/* lio_ring_submit makes room: it submits what is staged, without
 * waiting, or makes no enter with nothing staged; lio_ring_probe submits
 * nothing and waits for nothing. */
static void test_ring_submits_without_waiting(void) {
    fake_reset();
    fake.consume = true;
    lio_ring ring;
    fake_ring(&ring);
    TEST_ASSERT_EQ(lio_ring_submit(&ring), 0);
    TEST_ASSERT_EQ(fake.enters, 0);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 1));
    TEST_ASSERT_EQ(lio_ring_submit(&ring), (lc_sysret)1);
    TEST_ASSERT_EQ(fake.enters, 1);
    TEST_ASSERT_EQ(fake.enter_args[0][0], 1u);
    TEST_ASSERT_EQ(fake.enter_args[0][1], 0u);
    TEST_ASSERT_EQ(lio_ring_probe(&ring), 0);
    TEST_ASSERT_EQ(fake.enter_args[1][0], 0u);
    TEST_ASSERT_EQ(fake.enter_args[1][1], 0u);
    TEST_ASSERT_EQ(fake.enter_args[1][2], LIO_IORING_ENTER_GETEVENTS);
}

/* ===== The kernel's work that waits for an enter =====
 *
 * The ring says when the kernel holds work for an enter, and runs it with
 * enters that submit nothing and wait for nothing, until none is left: on
 * a kernel that runs all of it in one enter, one; on kernels that run 20,
 * or 1, of it in each, as many as that takes, up to the most it is given.
 * An enter interrupted by a signal goes on; one that fails otherwise ends
 * the runs. */
static void test_ring_runs_the_work_an_enter_left(void) {
    fake_reset();
    lio_ring ring;
    fake_ring(&ring);
    TEST_ASSERT(!lio_ring_deferred(&ring));
    TEST_ASSERT(lio_ring_run_deferred(&ring, 16));
    TEST_ASSERT_EQ(fake.enters, 0);   /* none held: no enter */

    const uint32_t runs[] = { 1000, 20, 1 };
    const int32_t enters[] = { 1, 3, 16 };
    for (size_t i = 0; i < 3; i++) {
        fake_reset();
        fake.runs = runs[i];
        fake_ring(&ring);
        fake_defer(50);
        TEST_ASSERT(lio_ring_deferred(&ring));
        TEST_ASSERT_EQ(lio_ring_ready(&ring), 0u);
        bool none_left = lio_ring_run_deferred(&ring, 16);
        TEST_ASSERT_EQ(fake.enters, enters[i]);
        TEST_ASSERT_EQ(ring.enters, (uint64_t)enters[i]);
        TEST_ASSERT_EQ(fake.enter_args[0][0], 0u);   /* submits nothing */
        TEST_ASSERT_EQ(fake.enter_args[0][1], 0u);   /* and waits for nothing */
        TEST_ASSERT_EQ(fake.enter_args[0][2], LIO_IORING_ENTER_GETEVENTS);
        TEST_ASSERT_EQ(none_left, runs[i] > 1);
        TEST_ASSERT_EQ(lio_ring_deferred(&ring), runs[i] == 1);
        TEST_ASSERT_EQ(lio_ring_ready(&ring), runs[i] == 1 ? 16u : 50u);
    }

    fake_reset();
    fake.runs = 20;
    fake.enter_result = -LC_ERR_INTR;
    fake_ring(&ring);
    fake_defer(50);
    TEST_ASSERT(lio_ring_run_deferred(&ring, 16));
    TEST_ASSERT_EQ(fake.enters, 3);

    fake_reset();
    fake.runs = 20;
    fake.enter_result = -LC_ERR_BADF;
    fake_ring(&ring);
    fake_defer(50);
    TEST_ASSERT(!lio_ring_run_deferred(&ring, 16));
    TEST_ASSERT_EQ(fake.enters, 1);
}

/* ===== On Linux ===== */

static bool have_ring;   /* io_uring with the flags of Linux 6.1 */
#define NO_RING "io_uring with the flags of Linux 6.1 not available"

/* The ring's mappings in /proc/self/maps */
static int32_t ring_mappings(void) {
    static char maps[1 << 16];
    lc_sysret fd = lc_kernel_open_file("/proc/self/maps", O_RDONLY, 0);
    if (fd < 0) return -1;
    lc_sysret n = lc_kernel_read_all((int32_t)fd, maps, sizeof maps);
    lc_kernel_close_file((int32_t)fd);
    if (n <= 0 || n == (lc_sysret)sizeof maps) return -1;
    int32_t count = 0;
    for (int64_t i = 0; i + 10 <= n; i++)
        if (lc_string_equal(maps + i, 10, "[io_uring]", 10)) count++;
    return count;
}

/* A ring on Linux, enabled on this thread */
static void linux_ring(lio_ring *ring) {
    TEST_REQUIRE_EQ(lio_ring_setup(ring, &lio_ring_linux, SQ, CQ, lio_loop_ops), 0);
    TEST_REQUIRE_EQ(lio_ring_enable(ring), 0);
}

/* Waits for count completions, 2 s at most, into got */
static uint32_t linux_wait(lio_ring *ring, lio_uring_cqe *got, uint32_t count) {
    uint32_t have = 0;
    int64_t start = lc_time_now_monotonic();
    while (have < count && lc_time_now_monotonic() - start < 2000000000) {
        lc_sysret entered = lio_ring_submit_and_wait(ring);
        if (entered < 0 && entered != -LC_ERR_INTR) break;
        have += lio_ring_reap(ring, got + have, count - have);
    }
    return have;
}

static void test_ring_on_linux_reads_a_pipe_and_times_out(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    lio_ring ring;
    linux_ring(&ring);
    int32_t pipe[2];
    TEST_REQUIRE_EQ(lc_kernel_create_pipe(pipe, O_CLOEXEC), 0);
    char buf[16];
    lc_bytes_fill(buf, 0, sizeof buf);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, pipe[0], (uint64_t)(uintptr_t)buf, sizeof buf, 0, 41));
    TEST_REQUIRE_EQ(lc_kernel_write_bytes(pipe[1], "ring", 4), 4);
    lio_uring_cqe got[2];
    TEST_ASSERT_EQ(linux_wait(&ring, got, 1), 1u);
    TEST_ASSERT_EQ(got[0].user_data, 41u);
    TEST_ASSERT_EQ(got[0].res, 4);
    TEST_ASSERT(lc_string_equal(buf, 4, "ring", 4));

    lio_timespec ms = { 0, 1000000 };
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_TIMEOUT, -1, (uint64_t)(uintptr_t)&ms, 1, 0, 42));
    TEST_ASSERT_EQ(linux_wait(&ring, got, 1), 1u);
    TEST_ASSERT_EQ(got[0].user_data, 42u);
    TEST_ASSERT_EQ(got[0].res, -LC_ERR_TIME);
    TEST_ASSERT_EQ(ring.in_flight, 0u);
    lc_kernel_close_file(pipe[0]);
    lc_kernel_close_file(pipe[1]);
    lio_ring_close(&ring);
}

/* The kernel says, with IORING_SQ_TASKRUN, while it holds the work of a
 * read whose bytes have come, which only an enter runs: the read's
 * completion is in the queue once an enter has run it, and not before,
 * and then the flag is clear. */
static void test_ring_on_linux_says_when_it_holds_work(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    lio_ring ring;
    linux_ring(&ring);
    int32_t pipe[2];
    TEST_REQUIRE_EQ(lc_kernel_create_pipe(pipe, O_CLOEXEC), 0);
    char buf[16];
    lc_bytes_fill(buf, 0, sizeof buf);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, pipe[0], (uint64_t)(uintptr_t)buf, sizeof buf, 0, 43));
    TEST_REQUIRE_EQ(lio_ring_submit(&ring), (lc_sysret)1);
    TEST_ASSERT(!lio_ring_deferred(&ring));   /* nothing has come */
    TEST_REQUIRE_EQ(lc_kernel_write_bytes(pipe[1], "work", 4), 4);
    for (int i = 0; i < 1000 && !lio_ring_deferred(&ring); i++) lc_time_sleep_milliseconds(1);
    TEST_ASSERT(lio_ring_deferred(&ring));
    TEST_ASSERT_EQ(lio_ring_ready(&ring), 0u);
    TEST_ASSERT(lio_ring_run_deferred(&ring, 4));
    TEST_ASSERT(!lio_ring_deferred(&ring));
    lio_uring_cqe got[1];
    TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 1), 1u);
    TEST_ASSERT_EQ(got[0].user_data, 43u);
    TEST_ASSERT_EQ(got[0].res, 4);
    TEST_ASSERT(lc_string_equal(buf, 4, "work", 4));
    lc_kernel_close_file(pipe[0]);
    lc_kernel_close_file(pipe[1]);
    lio_ring_close(&ring);
}

/* The ring is no thread's until it is enabled, and then its enabler's:
 * the kernel refuses an enter of a disabled ring with EBADFD, and one
 * that waits, of a thread that is not the issuer, with EEXIST. */
static lio_ring threads_ring;
static _Atomic(int32_t) enabled_there, probed_there, release_there;

static int32_t enable_and_probe(void *arg) {
    (void)arg;
    atomic_store(&enabled_there, lio_ring_enable(&threads_ring) == 0 ? 1 : -1);
    atomic_store(&probed_there, (int32_t)lio_ring_probe(&threads_ring) == 0 ? 1 : -1);
    while (!atomic_load(&release_there)) lc_time_sleep_milliseconds(1);
    return 0;
}

static void test_ring_on_linux_takes_enters_of_its_issuer_only(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    TEST_REQUIRE_EQ(lio_ring_setup(&threads_ring, &lio_ring_linux, SQ, CQ, lio_loop_ops), 0);
    TEST_ASSERT_EQ(lio_ring_probe(&threads_ring), -LC_ERR_BADFD);   /* disabled */
    lc_thread other;
    TEST_REQUIRE_OK(lc_thread_create(&other, enable_and_probe, NULL));
    for (int i = 0; i < 2000 && atomic_load(&probed_there) == 0; i++) lc_time_sleep_milliseconds(1);
    TEST_ASSERT_EQ(atomic_load(&enabled_there), 1);
    TEST_ASSERT_EQ(atomic_load(&probed_there), 1);
    TEST_ASSERT_NEQ(threads_ring.issuer, lc_kernel_get_thread_id());
    TEST_ASSERT_EQ(lio_ring_probe(&threads_ring), -LC_ERR_EXIST);   /* not this thread's */
    atomic_store(&release_there, 1);
    lc_thread_join(&other);
    TEST_ASSERT_EQ(lio_ring_probe(&threads_ring), -LC_ERR_EXIST);   /* nor once the issuer has gone */
    lio_ring_close(&threads_ring);
}

/* Its fd is close-on-exec, and a child of fork has none of its mappings */
static int32_t child_without_the_mappings(void) {
    return ring_mappings() == 0 ? 0 : 10;
}

static void test_ring_on_linux_reaches_no_child(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    int32_t before = ring_mappings();
    TEST_REQUIRE(before >= 0);
    lio_ring ring;
    linux_ring(&ring);
    TEST_ASSERT_EQ(lc_kernel_fcntl(ring.fd, F_GETFD, 0), (lc_sysret)FD_CLOEXEC);
    TEST_ASSERT_EQ(ring_mappings(), before + 2);
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) lc_kernel_exit(child_without_the_mappings());
    TEST_REQUIRE(pid > 0);
    int32_t status = -1;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, 0);
    TEST_ASSERT_EQ((status >> 8) & 0xff, 0);
    lio_ring_close(&ring);
    TEST_ASSERT_EQ(ring_mappings(), before);
}

/* ===== On Linux: the restrictions =====
 *
 * The ring is restricted to the loop's opcodes, lio_loop_ops. Every other
 * opcode the kernel knows completes with -EACCES, and each it does not
 * know with -EINVAL; each of the loop's is taken, and fails as it runs,
 * on no fd or no time, or cancelling nothing, never with -EACCES. Each SQE
 * flag is refused, -EACCES, on an opcode of the loop's that takes it. Once
 * the ring is enabled, every io_uring_register call the kernel knows is
 * refused, -EACCES, but the enable, the one the restrictions allow, which
 * the kernel refuses an enabled ring with -EBADFD; and the restrictions
 * cannot be widened, before the enable or after it. A ring the kernel does
 * not hold to its restrictions, as one set up without them, is closed as
 * it is enabled, and a loop on it does not run. A ring made again, for a
 * run on another thread or in a child of fork, refuses an opcode not on
 * the list too. None of it needs a kernel newer than 6.1: the count of
 * opcodes is the running kernel's own, which IORING_REGISTER_PROBE gives. */

#define OP_NOP      0        /* IORING_OP_NOP, which the loop does not submit */
#define NOT_THERE   0xC0FFEEULL   /* a tag no request has, for a cancel to find nothing */

/* Opcodes past those of Linux 6.12, IORING_OP_LAST of its UAPI header: a
 * later kernel may refuse one with -EINVAL before it looks at the ring's
 * restrictions, as one that needs a 128-byte SQE, which the ring's are
 * not. Each is refused either way, and the test says which. */
#define OPS_OF_6_12 58

/* The opcodes the kernel knows, one more than the last, as
 * IORING_REGISTER_PROBE reports it on a ring of the test's own, which has
 * no restrictions; 0 if it cannot be asked */
static uint32_t kernel_ops(void) {
    lio_uring_params params;
    lc_bytes_fill(&params, 0, sizeof params);
    lc_sysret fd = lio_ring_linux.setup(1, &params);
    if (fd < 0) return 0;
    lio_uring_probe probe;
    lc_bytes_fill(&probe, 0, sizeof probe);
    lc_sysret got = lio_ring_linux.register_ring((int32_t)fd, LIO_IORING_REGISTER_PROBE, &probe, 0);
    lc_kernel_close_file((int32_t)fd);
    return got < 0 ? 0 : (uint32_t)probe.last_op + 1;
}

static bool on_the_list(uint32_t op) {
    return op < 64 && (lio_loop_ops & LIO_RING_OP(op)) != 0;
}

static void say_op(const char *what, uint32_t op, int32_t res) {
    say("  ");
    say(what);
    say(": opcode ");
    lc_print_unsigned(TEST_FD, op);
    say(" completed with ");
    lc_print_signed(TEST_FD, res);
    say("\n");
}

static void test_ring_on_linux_refuses_every_opcode_not_on_its_list(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    uint32_t known = kernel_ops();
    TEST_REQUIRE(known > LIO_IORING_OP_RECV);   /* each of the loop's is known, since 5.6 */
    lio_ring ring;
    linux_ring(&ring);

    /* Every opcode a byte holds, each tagged with its number: those of the
     * loop's as each fails at once where it runs, an accept, a receive, a
     * send and a read on no fd, a timeout with no time to read, and a
     * cancel of a request that is not there; every other with nothing */
    for (uint32_t op = 0; op < 256; op++) {
        uint32_t len = op == LIO_IORING_OP_TIMEOUT ? 1 : 0;
        uint64_t addr = op == LIO_IORING_OP_ASYNC_CANCEL ? NOT_THERE : 0;
        TEST_REQUIRE(lio_ring_stage(&ring, (uint8_t)op, -1, addr, len, 0, op));
    }
    lio_uring_cqe got[256];
    TEST_REQUIRE_EQ(linux_wait(&ring, got, 256), 256u);

    int32_t wrong = 0, refused = 0, taken = 0, before_restrictions = 0;
    bool seen[256] = { false };
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t op = (uint32_t)got[i].user_data;
        int32_t res = got[i].res;
        if (op >= 256 || seen[op]) {
            wrong++;
            continue;
        }
        seen[op] = true;
        if (on_the_list(op)) {
            if (res >= 0 || res == -LC_ERR_ACCES) {
                wrong++;
                say_op("refused, though the loop submits it", op, res);
            } else {
                taken++;
            }
        } else if (op >= known) {
            if (res != -LC_ERR_INVAL) {
                wrong++;
                say_op("not refused as unknown", op, res);
            }
        } else if (res == -LC_ERR_ACCES) {
            refused++;
        } else if (op >= OPS_OF_6_12 && res == -LC_ERR_INVAL) {
            before_restrictions++;
            say_op("refused before the restrictions", op, res);
        } else {
            wrong++;
            say_op("not refused", op, res);
        }
    }
    say("  the kernel knows ");
    lc_print_unsigned(TEST_FD, known);
    say(" opcodes: ");
    lc_print_signed(TEST_FD, taken);
    say(" the loop's, taken, ");
    lc_print_signed(TEST_FD, refused);
    say(" refused with -EACCES\n");
    TEST_ASSERT_EQ(wrong, 0);
    TEST_ASSERT_EQ(taken, __builtin_popcountll(lio_loop_ops));
    TEST_ASSERT_EQ(refused + before_restrictions + taken, (int32_t)known);
    TEST_ASSERT_EQ(ring.in_flight, 0u);
    lio_ring_close(&ring);
}

static void test_ring_on_linux_refuses_every_sqe_flag(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    lio_ring ring;
    linux_ring(&ring);
    /* IO_DRAIN before CQE_SKIP_SUCCESS, after which the kernel refuses a
     * drain with -EOPNOTSUPP before it looks at the restrictions */
    const uint8_t flags[] = {
        LIO_IOSQE_FIXED_FILE, LIO_IOSQE_IO_DRAIN, LIO_IOSQE_IO_LINK, LIO_IOSQE_IO_HARDLINK,
        LIO_IOSQE_ASYNC, LIO_IOSQE_BUFFER_SELECT, LIO_IOSQE_CQE_SKIP_SUCCESS,
    };
    int32_t wrong = 0;
    for (uint32_t i = 0; i < sizeof flags / sizeof flags[0]; i++) {
        /* A cancel of a request that is not there, which gives -ENOENT
         * where it runs; for BUFFER_SELECT, which a cancel does not take,
         * a receive on no fd. Each alone in its enter, as a link would
         * join the next SQE to it. */
        bool receive = flags[i] == LIO_IOSQE_BUFFER_SELECT;
        uint8_t op = receive ? LIO_IORING_OP_RECV : LIO_IORING_OP_ASYNC_CANCEL;
        TEST_REQUIRE(lio_ring_stage(&ring, op, -1, receive ? 0 : NOT_THERE, 0, 0, 100 + i));
        ring.sqes[(ring.staged - 1) & ring.sq_mask].flags = flags[i];
        lio_uring_cqe got[1];
        uint32_t n = linux_wait(&ring, got, 1);
        if (n != 1 || got[0].user_data != 100 + i || got[0].res != -LC_ERR_ACCES) {
            wrong++;
            say("  not refused: the SQE flag ");
            lc_print_unsigned(TEST_FD, flags[i]);
            say(", which completed with ");
            lc_print_signed(TEST_FD, n == 1 ? got[0].res : 0);
            say("\n");
        }
    }
    TEST_ASSERT_EQ(wrong, 0);

    /* Without a flag, each is taken, and fails as it runs */
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_ASYNC_CANCEL, -1, NOT_THERE, 0, 0, 200));
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_RECV, -1, 0, 0, 0, 201));
    lio_uring_cqe got[2];
    TEST_REQUIRE_EQ(linux_wait(&ring, got, 2), 2u);
    for (uint32_t i = 0; i < 2; i++) {
        TEST_ASSERT_EQ(got[i].res, got[i].user_data == 200 ? -LC_ERR_NOENT : -LC_ERR_BADF);
    }
    lio_ring_close(&ring);
}

/* A NOP on ring, which the loop's restrictions refuse: what it completes
 * with, or 1 when it cannot be staged or does not complete within 2 s */
static int32_t nop_on(lio_ring *ring) {
    if (!lio_ring_stage(ring, OP_NOP, -1, 0, 0, 0, 77)) return 1;
    lio_uring_cqe got[1];
    if (linux_wait(ring, got, 1) != 1 || got[0].user_data != 77) return 1;
    return got[0].res;
}

/* io_uring_register's opcodes of Linux 6.1, IORING_REGISTER_LAST of its
 * UAPI header */
#define REGISTER_OPS_OF_6_1 26

static void say_register(uint32_t op, lc_sysret got, const char *what) {
    say("  io_uring_register ");
    lc_print_unsigned(TEST_FD, op);
    say(" gave ");
    lc_print_signed(TEST_FD, got);
    say(": ");
    say(what);
    say("\n");
}

static void test_ring_on_linux_takes_no_register_call_once_enabled(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    lio_ring ring;
    TEST_REQUIRE_EQ(lio_ring_setup(&ring, &lio_ring_linux, SQ, CQ, lio_loop_ops), 0);

    /* Restrictions that would allow a NOP, every SQE flag, and a register
     * call, IORING_REGISTER_PERSONALITY: the kernel takes a ring's
     * restrictions once, so these are refused, before the enable with
     * -EBUSY, and after it with -EACCES */
    lio_uring_restriction wider[3];
    lc_bytes_fill(wider, 0, sizeof wider);
    wider[0].opcode = LIO_IORING_RESTRICTION_SQE_OP;
    wider[0].value = OP_NOP;
    wider[1].opcode = LIO_IORING_RESTRICTION_SQE_FLAGS_ALLOWED;
    wider[1].value = 0x7f;
    wider[2].opcode = LIO_IORING_RESTRICTION_REGISTER_OP;
    wider[2].value = 9;
    TEST_ASSERT_EQ(lio_ring_linux.register_ring(ring.fd, LIO_IORING_REGISTER_RESTRICTIONS, wider, 3),
                   -LC_ERR_BUSY);

    /* Enabled by the enable alone, not by lio_ring_enable, whose check
     * closes a ring the kernel does not hold to its restrictions: so that,
     * on any kernel, every call below is made, and its answer told. */
    TEST_REQUIRE_EQ(lio_ring_linux.register_ring(ring.fd, LIO_IORING_REGISTER_ENABLE_RINGS, NULL, 0), 0);

    /* Every io_uring_register call, from the issuer, with nothing. The
     * kernel refuses one it does not know with -EINVAL before it looks at
     * the restrictions, so it knows those up to the last answered
     * otherwise: each of them must be refused with -EACCES, but the
     * enable, with -EBADFD, and they are all of 6.1's, 26, at least. */
    lc_sysret got[64];
    uint32_t known = 0;
    for (uint32_t op = 0; op < 64; op++) {
        got[op] = lio_ring_linux.register_ring(ring.fd, op, NULL, 0);
        if (got[op] != -LC_ERR_INVAL) known = op + 1;
    }
    int32_t refused = 0, taken = 0, wrong = 0;
    for (uint32_t op = 0; op < known; op++) {
        if (op == LIO_IORING_REGISTER_ENABLE_RINGS) {
            if (got[op] == -LC_ERR_BADFD) continue;
            wrong++;
            say_register(op, got[op], "the enable, which the restrictions allow, and the kernel is due to "
                                      "refuse an enabled ring with -EBADFD (-77)");
        } else if (got[op] == -LC_ERR_ACCES) {
            refused++;
        } else {
            taken++;
            say_register(op, got[op], got[op] >= 0 ? "taken, where the restrictions are due to refuse it "
                                                     "with -EACCES (-13)"
                                                   : "refused, but not by the restrictions, which give "
                                                     "-EACCES (-13): taken, and refused for its arg");
        }
    }
    say("  the kernel knows ");
    lc_print_unsigned(TEST_FD, known);
    say(" register calls: ");
    lc_print_signed(TEST_FD, refused);
    say(" refused with -EACCES, and the enable answered ");
    lc_print_signed(TEST_FD, got[LIO_IORING_REGISTER_ENABLE_RINGS]);
    say("\n");
    if (taken > 0)
        say("  so this kernel does not hold an enabled ring's register calls to its restrictions, even with "
            "an IORING_RESTRICTION_REGISTER_OP entry, and lio_ring_enable, whose probe it does not refuse "
            "with -EACCES, gives LC_ERR_OPNOTSUPP: no loop runs on it\n");
    TEST_ASSERT_EQ(wrong + taken, 0);
    TEST_ASSERT(known >= REGISTER_OPS_OF_6_1);
    TEST_ASSERT_EQ(refused + 1, (int32_t)known);

    /* Not widened, by restrictions after the enable, nor for SQEs */
    lc_sysret again = lio_ring_linux.register_ring(ring.fd, LIO_IORING_REGISTER_RESTRICTIONS, wider, 3);
    if (again != -LC_ERR_ACCES)
        say_register(LIO_IORING_REGISTER_RESTRICTIONS, again, "restrictions after the enable, due -EACCES (-13)");
    TEST_ASSERT_EQ(again, -LC_ERR_ACCES);
    TEST_ASSERT_EQ(nop_on(&ring), -LC_ERR_ACCES);
    lio_ring_close(&ring);

    /* And the ring's own enable, with its check, keeps a ring so held */
    TEST_REQUIRE_EQ(lio_ring_setup(&ring, &lio_ring_linux, SQ, CQ, lio_loop_ops), 0);
    TEST_ASSERT_EQ(lio_ring_enable(&ring), 0);
    TEST_ASSERT(ring.fd >= 0);
    lio_ring_close(&ring);
}

/* The kernel's calls, but that restrictions are not registered, only said
 * to be: a ring set up on them is not restricted, and its kernel takes
 * every register call once it is enabled */
static lc_sysret register_but_not_restrict(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    if (opcode == LIO_IORING_REGISTER_RESTRICTIONS) return 0;
    return lio_ring_linux.register_ring(fd, opcode, arg, nr_args);
}

static lio_ring_kernel unrestricted_kernel;

/* Such a ring is closed as it is enabled, the enable giving
 * LC_ERR_OPNOTSUPP, with nothing left mapped or open; and a loop made on
 * such a kernel does not run: its run returns at once, with
 * LC_ERR_OPNOTSUPP, and leaves it no ring. */
static void test_ring_on_linux_a_ring_without_its_restrictions_is_closed_as_enabled(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    unrestricted_kernel = lio_ring_linux;
    unrestricted_kernel.register_ring = register_but_not_restrict;
    int32_t mappings = ring_mappings(), fds = open_fds();
    TEST_REQUIRE(mappings >= 0);

    lio_ring ring;
    TEST_REQUIRE_EQ(lio_ring_setup(&ring, &unrestricted_kernel, SQ, CQ, lio_loop_ops), 0);
    TEST_ASSERT_EQ(ring_mappings(), mappings + 2);
    TEST_ASSERT_EQ(lio_ring_enable(&ring), LC_ERR_OPNOTSUPP);
    TEST_ASSERT_EQ(ring.fd, -1);
    TEST_ASSERT(!ring.enabled);
    TEST_ASSERT_EQ(ring_mappings(), mappings);
    TEST_ASSERT_EQ(open_fds(), fds);

    lc_result_ptr made = lio_loop_create_on(&unrestricted_kernel);
    TEST_REQUIRE_PTR_OK(made);
    lio_loop *loop = made.value;
    lio_loop_run(loop);
    TEST_ASSERT_EQ(lio_loop_error(loop), LC_ERR_OPNOTSUPP);
    TEST_ASSERT_EQ(lio_loop_ring(loop)->fd, -1);
    TEST_ASSERT_EQ(ring_mappings(), mappings);
    lio_loop_destroy(loop);
    TEST_ASSERT_EQ(open_fds(), fds);
}

/* A run on another thread, and one in a child of fork, each with a ring
 * made again: a NOP on it, from the thread that ran the loop, its issuer */
static lio_loop *again_loop;
static _Atomic(int32_t) again_nop;

/* The ring of again_loop, to stage a NOP on: lio_loop_ring gives the
 * loop's ring read only, as the loop's own, and this test, on the thread
 * that ran the loop, its issuer, stages on it once the run is over. The
 * cast takes the const away, which -Wcast-qual reports: here, on purpose. */
static lio_ring *again_ring(void) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-qual"
    return (lio_ring *)lio_loop_ring(again_loop);
#pragma GCC diagnostic pop
}

static int32_t run_and_try_a_nop(void *arg) {
    (void)arg;
    lio_loop_run(again_loop);
    atomic_store(&again_nop, nop_on(again_ring()));
    return 0;
}

static void test_ring_on_linux_a_ring_made_again_is_restricted_too(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    lc_result_ptr made = lio_loop_create_ex();
    TEST_REQUIRE_PTR_OK(made);
    again_loop = made.value;
    int32_t first_fd = lio_loop_ring(again_loop)->fd;
    for (int32_t run = 0; run < 2; run++) {
        atomic_store(&again_nop, 1);
        lc_thread thread;
        TEST_REQUIRE_OK(lc_thread_create(&thread, run_and_try_a_nop, NULL));
        lc_thread_join(&thread);
        TEST_ASSERT_EQ(atomic_load(&again_nop), -LC_ERR_ACCES);
    }
    TEST_ASSERT_EQ(lio_loop_ring(again_loop)->fd, first_fd);   /* closed, and its fd taken again */
    lc_sysret pid = lc_kernel_fork();
    if (pid == 0) {
        lio_loop_run(again_loop);
        lc_kernel_exit(nop_on(again_ring()) == -LC_ERR_ACCES ? 0 : 10);
    }
    TEST_REQUIRE(pid > 0);
    int32_t status = -1;
    (void)lc_kernel_wait_for_child((int32_t)pid, &status, 0);
    TEST_ASSERT_EQ(status & 0x7f, 0);
    TEST_ASSERT_EQ((status >> 8) & 0xff, 0);
    lio_loop_destroy(again_loop);
}

#ifdef LC_FAULTINJECT

/* A mapping that cannot be marked MADV_DONTFORK is not kept, nor is the
 * ring: the set-up gives madvise's errno, with nothing left open or
 * mapped, for the first mapping and for the second. */
static void test_ring_on_linux_keeps_no_mapping_a_child_would_get(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    int32_t mappings = ring_mappings(), fds = open_fds();
    TEST_REQUIRE(mappings >= 0);
    for (uint32_t nth = 1; nth <= 2; nth++) {
        lc_fault_rule refuse = { .nr = SYS_madvise, .nth = nth, .count = 1, .error = LC_ERR_AGAIN };
        lc_result rule = lc_fault_arm(&refuse);
        TEST_REQUIRE_OK(rule);
        lio_ring ring;
        int32_t got = lio_ring_setup(&ring, &lio_ring_linux, SQ, CQ, lio_loop_ops);
        uint64_t hits = lc_fault_hits(rule.value);
        lc_fault_disarm(rule.value);
        TEST_ASSERT_EQ(hits, 1u);
        TEST_ASSERT_EQ(got, LC_ERR_AGAIN);
        TEST_ASSERT_EQ(ring.fd, -1);
        TEST_ASSERT_EQ(ring_mappings(), mappings);
        TEST_ASSERT_EQ(open_fds(), fds);
    }
}

#endif /* LC_FAULTINJECT */

/* ===== lio_run's wait, bounded by its nearest deadline (A.7) =====
 *
 * lio_ring_wait on the test's kernel, with a wait that takes a timeout
 * (IORING_ENTER_EXT_ARG, the seam's enter_timed), and on one without. */

static struct {
    int32_t      calls;
    uint32_t     to_submit, min_complete, flags;
    lio_timespec timeout;
    lc_sysret    result;   /* what it gives, or -1 for its to_submit */
} timed;

static lc_sysret timed_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                             const lio_timespec *timeout) {
    (void)fd;
    timed.calls++;
    timed.to_submit = to_submit;
    timed.min_complete = min_complete;
    timed.flags = flags;
    timed.timeout = *timeout;
    if (fake.consume) {
        uint32_t *head = fake_field(fake.report.sq_off.head);
        __atomic_store_n(head, *head + to_submit, __ATOMIC_RELEASE);
    }
    return timed.result != -1 ? timed.result : (lc_sysret)to_submit;
}

static const lio_ring_kernel timed_kernel = {
    .setup         = fake_setup,
    .enter         = fake_enter,
    .register_ring = fake_register,
    .map           = fake_map,
    .unmap         = fake_unmap,
    .close         = fake_close,
    .enter_timed   = timed_enter,
};

static void test_ring_waits_until_its_timeout_in_one_enter(void) {
    fake_reset();
    fake.consume = true;
    timed = (typeof(timed)){ .result = -LC_ERR_TIME };
    fake.report.features |= LIO_IORING_FEAT_EXT_ARG;
    lio_ring ring;
    TEST_REQUIRE_EQ(lio_ring_setup(&ring, &timed_kernel, SQ, CQ, lio_loop_ops), 0);
    TEST_ASSERT(ring.features & LIO_IORING_FEAT_EXT_ARG);   /* as the kernel reported them */

    /* What is staged, and a wait for one completion until the timeout,
     * which ends it with -ETIME: 0 */
    for (uint32_t i = 0; i < 2; i++) TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, i));
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 1500000000), 0);
    TEST_ASSERT_EQ(timed.calls, 1);
    TEST_ASSERT_EQ(timed.to_submit, 2u);
    TEST_ASSERT_EQ(timed.min_complete, 1u);
    TEST_ASSERT_EQ(timed.flags, LIO_IORING_ENTER_GETEVENTS);
    TEST_ASSERT_EQ(timed.timeout.tv_sec, 1);
    TEST_ASSERT_EQ(timed.timeout.tv_nsec, 500000000);
    TEST_ASSERT_EQ(fake.enters, 0);
    TEST_ASSERT_EQ(ring.enters, 1u);

    /* A timeout past a day waits a day; one of 0 waits for nothing */
    TEST_ASSERT_EQ(lio_ring_wait(&ring, INT64_MAX), 0);
    TEST_ASSERT_EQ(timed.timeout.tv_sec, 86400);
    TEST_ASSERT_EQ(timed.timeout.tv_nsec, 0);
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 0), 0);
    TEST_ASSERT_EQ(timed.timeout.tv_sec, 0);
    TEST_ASSERT_EQ(timed.timeout.tv_nsec, 0);
    TEST_ASSERT_EQ(timed.min_complete, 1u);

    /* None: the plain wait, for ever */
    TEST_ASSERT_EQ(lio_ring_wait(&ring, -1), 0);
    TEST_ASSERT_EQ(timed.calls, 3);
    TEST_ASSERT_EQ(fake.enters, 1);
    TEST_ASSERT_EQ(fake.enter_args[0][1], 1u);

    /* A completion waiting and nothing staged: no enter. With something
     * staged: it is submitted, with a wait for nothing */
    fake_post(1, 9);
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 1000000), 0);
    TEST_ASSERT_EQ(timed.calls, 3);
    TEST_ASSERT_EQ(fake.enters, 1);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 3));
    TEST_ASSERT_EQ(lio_ring_wait(&ring, -1), 0);
    TEST_ASSERT_EQ(timed.calls, 4);
    TEST_ASSERT_EQ(timed.to_submit, 1u);
    TEST_ASSERT_EQ(timed.timeout.tv_sec, 0);
    TEST_ASSERT_EQ(timed.timeout.tv_nsec, 0);
    lio_uring_cqe got[1];
    TEST_ASSERT_EQ(lio_ring_reap(&ring, got, 1), 1u);

    /* A signal: its error. A submission refused: one more enter, which
     * submits nothing and waits for nothing, and 0 */
    timed.result = -LC_ERR_INTR;
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 1000000), -LC_ERR_INTR);
    fake.consume = false;
    timed.result = -LC_ERR_BUSY;
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 4));
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 1000000), 0);
    TEST_ASSERT_EQ(fake.enters, 2);
    TEST_ASSERT_EQ(fake.enter_args[1][0], 0u);
    TEST_ASSERT_EQ(fake.enter_args[1][1], 0u);
    timed.result = -LC_ERR_BADF;
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 1000000), -LC_ERR_BADF);
    lio_ring_close(&ring);

    /* A kernel's table without the wait: an enter that waits for nothing */
    fake_reset();
    fake.consume = true;
    fake_ring(&ring);
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, 5, 0, 8, 0, 1));
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 1000000), 0);
    TEST_ASSERT_EQ(fake.enters, 1);
    TEST_ASSERT_EQ(fake.enter_args[0][0], 1u);
    TEST_ASSERT_EQ(fake.enter_args[0][1], 0u);
}

/* On Linux: the wait ends at its timeout, -ETIME, with nothing in flight,
 * and at a completion before it */
static void test_ring_on_linux_a_wait_ends_at_its_timeout(void) {
    if (!have_ring) TEST_SKIP(NO_RING);
    lio_ring ring;
    linux_ring(&ring);
    TEST_ASSERT(ring.features & LIO_IORING_FEAT_EXT_ARG);
    int64_t began = lc_time_now_monotonic();
    TEST_ASSERT_EQ(lio_ring_wait(&ring, 20000000), 0);
    int64_t took = lc_time_now_monotonic() - began;
    TEST_ASSERT(took >= 20000000);
    TEST_ASSERT(took < 2000000000);

    int32_t pipe[2];
    TEST_REQUIRE_EQ(lc_kernel_create_pipe(pipe, O_CLOEXEC), 0);
    char buf[16];
    TEST_REQUIRE(lio_ring_stage(&ring, LIO_IORING_OP_READ, pipe[0], (uint64_t)(uintptr_t)buf, sizeof buf, 0, 44));
    TEST_REQUIRE_EQ(lc_kernel_write_bytes(pipe[1], "wait", 4), 4);
    began = lc_time_now_monotonic();
    lio_uring_cqe got[1];
    uint32_t have = 0;
    for (int i = 0; i < 100 && have == 0; i++) {
        lc_sysret entered = lio_ring_wait(&ring, 5000000000LL);
        TEST_ASSERT(entered == 0 || entered == -LC_ERR_INTR);
        have = lio_ring_reap(&ring, got, 1);
    }
    TEST_ASSERT_EQ(have, 1u);
    TEST_ASSERT(lc_time_now_monotonic() - began < 4000000000LL);
    TEST_ASSERT_EQ(got[0].user_data, 44u);
    TEST_ASSERT_EQ(got[0].res, 4);
    lc_kernel_close_file(pipe[0]);
    lc_kernel_close_file(pipe[1]);
    lio_ring_close(&ring);
}

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);

    lio_ring probe;
    have_ring = lio_ring_setup(&probe, &lio_ring_linux, SQ, CQ, lio_loop_ops) == 0;
    if (have_ring) lio_ring_close(&probe);

    TEST_RUN(test_ring_is_set_up_as_reported);
    TEST_RUN(test_ring_refuses_each_report_that_does_not_fit);
    TEST_RUN(test_ring_set_up_errors);
    TEST_RUN(test_ring_a_loop_on_a_report_that_does_not_fit);
    TEST_RUN(test_ring_without_its_restrictions_there_is_no_ring);
    TEST_RUN(test_ring_a_ring_made_again_is_restricted_too);
    TEST_RUN(test_ring_once_enabled_takes_no_register_call_under_either_rule);
    TEST_RUN(test_ring_on_a_kernel_that_takes_register_calls_there_is_no_ring);
    TEST_RUN(test_ring_no_loop_runs_on_a_kernel_that_takes_register_calls);
    TEST_RUN(test_ring_completions_up_to_the_queues_entries);
    TEST_RUN(test_ring_a_cq_tail_past_the_entries_stops_the_program);
    TEST_RUN(test_ring_a_cq_tail_behind_the_head_stops_the_program);
    TEST_RUN(test_ring_an_sq_head_up_to_the_tail);
    TEST_RUN(test_ring_an_sq_head_past_the_tail_stops_the_program);
    TEST_RUN(test_ring_an_sq_head_that_moves_back_stops_the_program);
    TEST_RUN(test_ring_indexes_wrap);
    TEST_RUN(test_ring_stages_what_its_queues_have_room_for);
    TEST_RUN(test_ring_counts_no_completion_it_did_not_ask_for);
    TEST_RUN(test_ring_enters_once_to_submit_and_wait);
    TEST_RUN(test_ring_submits_without_waiting);
    TEST_RUN(test_ring_runs_the_work_an_enter_left);
    TEST_RUN(test_ring_on_linux_reads_a_pipe_and_times_out);
    TEST_RUN(test_ring_on_linux_says_when_it_holds_work);
    TEST_RUN(test_ring_on_linux_takes_enters_of_its_issuer_only);
    TEST_RUN(test_ring_on_linux_reaches_no_child);
    TEST_RUN(test_ring_on_linux_refuses_every_opcode_not_on_its_list);
    TEST_RUN(test_ring_on_linux_refuses_every_sqe_flag);
    TEST_RUN(test_ring_on_linux_takes_no_register_call_once_enabled);
    TEST_RUN(test_ring_on_linux_a_ring_without_its_restrictions_is_closed_as_enabled);
    TEST_RUN(test_ring_on_linux_a_ring_made_again_is_restricted_too);
#ifdef LC_FAULTINJECT
    TEST_RUN(test_ring_on_linux_keeps_no_mapping_a_child_would_get);
#endif
    TEST_RUN(test_ring_waits_until_its_timeout_in_one_enter);
    TEST_RUN(test_ring_on_linux_a_wait_ends_at_its_timeout);
    return test_main();
}
