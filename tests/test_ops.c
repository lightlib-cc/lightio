/*
 * test_ops.c — tests for lightio's table of operations, src/ops.c, through
 * its private header, src/ops.h.
 *
 * The table is pure, so these drive it alone, with no kernel and no
 * clock, as V.1's model will:
 *
 *   - user_data: a kind, a 24-bit index and a 38-bit generation, as
 *     design.md's section 5 lays them out, written by the table alone;
 *     kind 0 never issued.
 *   - Free records are a list of indexes, taken first in, first out; a
 *     record's generation advances each time it is freed, and wraps at
 *     2^38; a full table gives none.
 *   - Each case of a completion that matches nothing is refused, by
 *     lio_ops_check, and stops the program, by lio_ops_complete
 *     (invariants 3.3, 8.1 and 8.3): no kind, an index past the table, a
 *     generation not the record's, a record not in flight, no completion
 *     of its kind due, a flag its shape may not have, a count larger than
 *     its record asked, and a negative result past the kernel's errnos.
 *   - A cancel's completion is one more due on its target's record, which
 *     is freed only once both have come, in either order; a record is
 *     freed at its last completion only, and a free before stops the
 *     program; a late completion of a freed record's generation, a cancel's
 *     or its own, is refused.
 *   - Multishot and zero-copy: as many completions as F_MORE says, and a
 *     result then its notification.
 *   - The model (invariant 3.2, A.4's Done when): owners that each make a
 *     run of operations, some of them cancelled at any point, on a table
 *     small enough that indexes are reused, with a kernel that completes
 *     what is in flight in any order. Every order of small cases is tried,
 *     and random orders of larger ones from seeds; after each completion,
 *     every completion delivered before it is offered again and must be
 *     refused. No completion is delivered twice, lost, or given to the
 *     wrong owner, and a record is freed only at its last.
 */

#include "test.h"
#include "../src/ops.h"
#include "../src/ring.h"
#include <lightio/lightio.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/time.h>

#define ECANCELED 125
#define ENOENT    2
#define EALREADY  114

static void say(const char *text) {
    lc_print_string(TEST_FD, text, lc_string_length(text));
}

/* The table, static: it is larger than a test's stack should hold; its
 * records, which a loop holds in its own allocation (A.10) */
static lio_ops table;
static lio_op table_records[LIO_OPS_CAPACITY];

static lio_op_ask ask_once(lio_op_kind kind, uint32_t owner, uint32_t asked) {
    return (lio_op_ask){ .kind = kind, .owner = owner, .opcode = 27, .shape = LIO_OP_ONCE, .asked = asked,
                         .deadline = INT64_MAX };
}

/* A record of a task's, in flight, asking `asked`: its index */
static uint32_t in_flight(uint32_t owner, uint32_t asked) {
    lio_op_ask ask = ask_once(LIO_OP_TASK, owner, asked);
    uint32_t index = lio_ops_alloc(&table, &ask);
    if (index != LIO_OPS_NIL) lio_ops_submitted(&table, index);
    return index;
}

static lio_uring_cqe cqe_of(uint64_t user_data, int32_t res, uint32_t flags) {
    return (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = flags };
}

/* ===== user_data ===== */

static void test_ops_user_data_is_kind_index_and_generation(void) {
    lio_ops_init(&table, table_records, 8);
    uint32_t index = in_flight(5, 16);
    TEST_REQUIRE_EQ(index, 0u);
    uint64_t user_data = lio_ops_user_data(&table, index);
    TEST_ASSERT_EQ(user_data, (uint64_t)LIO_OP_TASK << 62);
    TEST_ASSERT_EQ(lio_ops_cancel_user_data(&table, index), (uint64_t)LIO_OP_CANCEL << 62);

    /* The fields' widths, and each field read back */
    TEST_ASSERT_EQ(LIO_OPS_INDEX_BITS, 24);
    TEST_ASSERT_EQ(LIO_OPS_GENERATION_BITS, 38);
    uint64_t packed = (uint64_t)LIO_OP_LOOP << 62 | (uint64_t)0x2ABCDEF012ULL << 24 | 0xABCDEFu;
    TEST_ASSERT_EQ(lio_ops_kind_of(packed), LIO_OP_LOOP);
    TEST_ASSERT_EQ(lio_ops_generation_of(packed), 0x2ABCDEF012ULL);
    TEST_ASSERT_EQ(lio_ops_index_of(packed), 0xABCDEFu);

    /* A record of the loop's, and a later generation of index 0 */
    lio_op_ask own = ask_once(LIO_OP_LOOP, 2, 8);
    uint32_t second = lio_ops_alloc(&table, &own);
    TEST_ASSERT_EQ(lio_ops_user_data(&table, second), (uint64_t)LIO_OP_LOOP << 62 | 1u);
    lio_uring_cqe done = cqe_of(user_data, 3, 0);
    lio_op_event e = lio_ops_complete(&table, &done);
    TEST_ASSERT(e.last);
    lio_ops_free(&table, index);
    TEST_ASSERT_EQ(table.records[index].generation, 1u);
    for (uint32_t i = 2; i < 8; i++) TEST_REQUIRE_EQ(in_flight(9, 1), i);
    TEST_REQUIRE_EQ(in_flight(9, 1), 0u);   /* index 0 again, last freed, last taken */
    TEST_ASSERT_EQ(lio_ops_user_data(&table, 0), (uint64_t)LIO_OP_TASK << 62 | 1ULL << 24);
}

/* ===== The free list ===== */

static void test_ops_free_records_are_a_list_first_in_first_out(void) {
    lio_ops_init(&table, table_records, 4);
    for (uint32_t i = 0; i < 4; i++) TEST_ASSERT_EQ(in_flight(i, 1), i);
    TEST_ASSERT_EQ(in_flight(9, 1), LIO_OPS_NIL);   /* full */
    TEST_ASSERT(lio_ops_busy(&table));
    const uint32_t order[4] = { 2, 0, 3, 1 };
    for (uint32_t k = 0; k < 4; k++) {
        lio_uring_cqe done = cqe_of(lio_ops_user_data(&table, order[k]), 0, 0);
        TEST_ASSERT(lio_ops_complete(&table, &done).last);
        lio_ops_free(&table, order[k]);
    }
    TEST_ASSERT(!lio_ops_busy(&table));
    for (uint32_t k = 0; k < 4; k++) TEST_ASSERT_EQ(in_flight(k, 1), order[k]);

    /* A record whose SQE never reached the ring is freed from STAGED */
    lio_ops_init(&table, table_records, 2);
    lio_op_ask ask = ask_once(LIO_OP_TASK, 1, 1);
    uint32_t staged = lio_ops_alloc(&table, &ask);
    TEST_ASSERT_EQ(table.records[staged].state, LIO_OP_STAGED);
    lio_ops_free(&table, staged);
    TEST_ASSERT_EQ(table.records[staged].generation, 1u);
    TEST_ASSERT(!lio_ops_busy(&table));
}

static void test_ops_a_generation_wraps_at_38_bits(void) {
    lio_ops_init(&table, table_records, 1);
    table.records[0].generation = LIO_OPS_GENERATION_MASK;
    uint32_t index = in_flight(1, 1);
    uint64_t user_data = lio_ops_user_data(&table, index);
    TEST_ASSERT_EQ(lio_ops_generation_of(user_data), LIO_OPS_GENERATION_MASK);
    TEST_ASSERT_EQ(lio_ops_kind_of(user_data), LIO_OP_TASK);   /* the generation does not reach the kind */
    lio_uring_cqe done = cqe_of(user_data, 1, 0);
    TEST_ASSERT(lio_ops_complete(&table, &done).last);
    lio_ops_free(&table, index);
    TEST_ASSERT_EQ(table.records[0].generation, 0u);
    TEST_ASSERT_EQ(lio_ops_check(&table, &done), LIO_OPS_STALE);
}

/* ===== Completions that match nothing ===== */

static void expect(lio_uring_cqe cqe, lio_ops_refusal refusal, const char *what) {
    lio_ops_refusal got = lio_ops_check(&table, &cqe);
    if (got != refusal) {
        say("  ");
        say(what);
        say(": refusal ");
        lc_print_signed(TEST_FD, got);
        say(", expected ");
        lc_print_signed(TEST_FD, refusal);
        lc_print_newline(TEST_FD);
    }
    TEST_ASSERT_EQ(got, refusal);
}

static void test_ops_each_completion_that_matches_nothing_is_refused(void) {
    lio_ops_init(&table, table_records, 8);
    uint32_t task = in_flight(3, 100);
    uint64_t ud = lio_ops_user_data(&table, task);
    uint64_t cancel = lio_ops_cancel_user_data(&table, task);
    uint64_t gen = (uint64_t)1 << LIO_OPS_INDEX_BITS;

    /* 3.3's four, and the kind */
    expect(cqe_of(0, 0, 0), LIO_OPS_NO_KIND, "zero");
    expect(cqe_of(ud & ~(3ULL << 62), 1, 0), LIO_OPS_NO_KIND, "kind 0");
    expect(cqe_of(ud | 8, 1, 0), LIO_OPS_BEYOND, "index 8 of 8");
    expect(cqe_of(ud | LIO_OPS_INDEX_MASK, 1, 0), LIO_OPS_BEYOND, "the last index");
    expect(cqe_of(ud + gen, 1, 0), LIO_OPS_STALE, "the next generation");
    expect(cqe_of(ud | LIO_OPS_GENERATION_MASK << LIO_OPS_INDEX_BITS, 1, 0), LIO_OPS_STALE, "the last generation");
    expect(cqe_of((uint64_t)LIO_OP_TASK << 62 | 5, 0, 0), LIO_OPS_NOT_IN_FLIGHT, "a free record");
    lio_op_ask ask = ask_once(LIO_OP_TASK, 4, 1);
    uint32_t staged = lio_ops_alloc(&table, &ask);
    expect(cqe_of(lio_ops_user_data(&table, staged), 0, 0), LIO_OPS_NOT_IN_FLIGHT, "a staged record");
    expect(cqe_of(cancel, 0, 0), LIO_OPS_NOT_DUE, "a cancel never made");
    expect(cqe_of((ud & ~(3ULL << 62)) | (uint64_t)LIO_OP_LOOP << 62, 1, 0), LIO_OPS_WRONG_KIND, "the loop's kind");

    /* 8.1: the count, and the errno */
    expect(cqe_of(ud, 100, 0), LIO_OPS_OK, "the length asked");
    expect(cqe_of(ud, 101, 0), LIO_OPS_TOO_LONG, "the length asked + 1");
    expect(cqe_of(ud, INT32_MAX, 0), LIO_OPS_TOO_LONG, "INT32_MAX");
    expect(cqe_of(ud, -4095, 0), LIO_OPS_OK, "-4095");
    expect(cqe_of(ud, -4096, 0), LIO_OPS_NOT_ERRNO, "-4096");
    expect(cqe_of(ud, INT32_MIN, 0), LIO_OPS_NOT_ERRNO, "INT32_MIN");

    /* 8.3: the flags of a single-shot operation */
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_SOCK_NONEMPTY), LIO_OPS_OK, "F_SOCK_NONEMPTY");
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_MORE), LIO_OPS_FLAGS, "F_MORE");
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_NOTIF), LIO_OPS_FLAGS, "F_NOTIF");
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_BUFFER), LIO_OPS_FLAGS, "F_BUFFER");
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_BUFFER | 7u << 16), LIO_OPS_FLAGS, "F_BUFFER and an id");
    expect(cqe_of(ud, 1, 1u << 4), LIO_OPS_FLAGS, "an unknown bit");
    expect(cqe_of(ud, 1, 1u << 16), LIO_OPS_FLAGS, "an id without F_BUFFER");

    /* A cancel's completion: 0 or an errno, no flag but F_SOCK_NONEMPTY */
    lio_ops_cancelled(&table, task);
    expect(cqe_of(cancel, 0, 0), LIO_OPS_OK, "the cancel's 0");
    expect(cqe_of(cancel, -ENOENT, 0), LIO_OPS_OK, "the cancel's -ENOENT");
    expect(cqe_of(cancel, -EALREADY, 0), LIO_OPS_OK, "the cancel's -EALREADY");
    expect(cqe_of(cancel, 1, 0), LIO_OPS_TOO_LONG, "the cancel's 1");
    expect(cqe_of(cancel, -4096, 0), LIO_OPS_NOT_ERRNO, "the cancel's -4096");
    expect(cqe_of(cancel, 0, LIO_IORING_CQE_F_MORE), LIO_OPS_FLAGS, "the cancel's F_MORE");
    expect(cqe_of(cancel + gen, 0, 0), LIO_OPS_STALE, "a cancel of the next generation");

    /* Its operation's completion while the cancel is due, then a second */
    lio_uring_cqe first = cqe_of(ud, -ECANCELED, 0);
    lio_op_event e = lio_ops_complete(&table, &first);
    TEST_ASSERT(!e.last);
    expect(first, LIO_OPS_NOT_DUE, "a second completion of a single shot");
    TEST_ASSERT_EQ(lio_ops_due(&table, task), 1u);
}

/* Each refusal stops the program, through lio_ops_complete: one death test
 * for each of 3.3's four, and for 8.1's two */
static void complete_and_die(lio_uring_cqe cqe) {
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    (void)lio_ops_complete(&table, &cqe);
}

static uint64_t a_task_in_flight(void) {
    lio_ops_init(&table, table_records, 4);
    return lio_ops_user_data(&table, in_flight(1, 10));
}

static void test_ops_a_completion_past_the_table_stops_the_program(void) {
    complete_and_die(cqe_of(a_task_in_flight() | 4, 0, 0));
}

static void test_ops_a_completion_of_another_generation_stops_the_program(void) {
    complete_and_die(cqe_of(a_task_in_flight() + (1ULL << LIO_OPS_INDEX_BITS), 0, 0));
}

static void test_ops_a_completion_of_a_record_not_in_flight_stops_the_program(void) {
    complete_and_die(cqe_of((a_task_in_flight() & ~LIO_OPS_INDEX_MASK) | 1, 0, 0));
}

static void test_ops_a_completion_with_none_due_stops_the_program(void) {
    uint64_t ud = a_task_in_flight();
    complete_and_die(cqe_of((ud & ~(3ULL << 62)) | (uint64_t)LIO_OP_CANCEL << 62, 0, 0));
}

static void test_ops_a_count_past_the_length_asked_stops_the_program(void) {
    complete_and_die(cqe_of(a_task_in_flight(), 11, 0));
}

static void test_ops_a_result_past_the_errnos_stops_the_program(void) {
    complete_and_die(cqe_of(a_task_in_flight(), -4096, 0));
}

static void test_ops_a_flag_the_operation_may_not_have_stops_the_program(void) {
    complete_and_die(cqe_of(a_task_in_flight(), 0, LIO_IORING_CQE_F_MORE));
}

/* ===== A cancel, and the last completion ===== */

static void test_ops_a_cancel_is_one_more_completion_due_on_its_target(void) {
    for (int order = 0; order < 2; order++) {
        lio_ops_init(&table, table_records, 2);
        uint32_t index = in_flight(7, 8);
        uint64_t ud = lio_ops_user_data(&table, index);
        TEST_ASSERT_EQ(lio_ops_due(&table, index), 1u);
        uint64_t cancel = lio_ops_cancel_user_data(&table, index);
        lio_ops_cancelled(&table, index);
        TEST_ASSERT_EQ(lio_ops_due(&table, index), 2u);
        TEST_ASSERT_EQ(table.records[index].state, LIO_OP_CANCELLING);

        lio_uring_cqe own = cqe_of(ud, 5, 0), of_cancel = cqe_of(cancel, -ENOENT, 0);
        lio_op_event first = lio_ops_complete(&table, order == 0 ? &own : &of_cancel);
        TEST_ASSERT(!first.last);
        TEST_ASSERT_EQ(first.cancel, order == 1);
        TEST_ASSERT_EQ(lio_ops_due(&table, index), 1u);
        /* Not yet freed: the next operation takes the other record */
        TEST_ASSERT_EQ(in_flight(8, 1), 1u);
        lio_op_event last = lio_ops_complete(&table, order == 0 ? &of_cancel : &own);
        TEST_ASSERT(last.last);
        TEST_ASSERT_EQ(last.owner, 7u);
        TEST_ASSERT_EQ(table.records[index].state, LIO_OP_DONE);
        TEST_ASSERT_EQ(table.records[index].result, 5);   /* the operation's, not the cancel's */
        lio_ops_free(&table, index);

        /* Late, each of the two is refused */
        expect(own, LIO_OPS_STALE, "the operation's own, late");
        expect(of_cancel, LIO_OPS_STALE, "the cancel's, late");
        TEST_ASSERT_EQ(in_flight(9, 1), index);   /* the index again, of the next generation */
        expect(own, LIO_OPS_STALE, "the operation's own, on the next operation of its index");
        expect(of_cancel, LIO_OPS_STALE, "the cancel's, on the next operation of its index");
    }
}

static void test_ops_a_record_in_flight_is_not_freed(void) {
    lio_ops_init(&table, table_records, 2);
    uint32_t index = in_flight(1, 1);
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    lio_ops_free(&table, index);
}

static void test_ops_a_record_whose_cancel_is_due_is_not_freed(void) {
    lio_ops_init(&table, table_records, 2);
    uint32_t index = in_flight(1, 1);
    (void)lio_ops_cancel_user_data(&table, index);
    lio_ops_cancelled(&table, index);
    lio_uring_cqe own = cqe_of(lio_ops_user_data(&table, index), 1, 0);
    TEST_REQUIRE(!lio_ops_complete(&table, &own).last);
    TEST_EXPECT_SIGNAL(LC_SIGABRT);
    lio_ops_free(&table, index);
}

static void test_ops_a_record_is_abandoned_not_freed(void) {
    lio_ops_init(&table, table_records, 4);
    uint32_t a = in_flight(1, 1), b = in_flight(2, 1);
    (void)lio_ops_cancel_user_data(&table, b);
    lio_ops_cancelled(&table, b);
    TEST_ASSERT_EQ(lio_ops_abandon(&table), 2u);
    TEST_ASSERT_EQ(table.abandoned, 2u);
    TEST_ASSERT(!lio_ops_busy(&table));
    TEST_ASSERT_EQ(table.records[a].state, LIO_OP_ABANDONED);
    expect(cqe_of(lio_ops_user_data(&table, a), 1, 0), LIO_OPS_NOT_IN_FLIGHT, "an abandoned record's");
    /* Never handed out again */
    TEST_ASSERT_EQ(in_flight(3, 1), 2u);
    TEST_ASSERT_EQ(in_flight(3, 1), 3u);
    TEST_ASSERT_EQ(in_flight(3, 1), LIO_OPS_NIL);
}

/* ===== Multishot and zero-copy ===== */

static void test_ops_multishot_completes_as_f_more_says(void) {
    lio_ops_init(&table, table_records, 2);
    lio_op_ask ask = ask_once(LIO_OP_TASK, 1, 64);
    ask.shape = LIO_OP_MULTISHOT;
    uint32_t index = lio_ops_alloc(&table, &ask);
    lio_ops_submitted(&table, index);
    uint64_t ud = lio_ops_user_data(&table, index);
    for (int i = 0; i < 3; i++) {
        lio_uring_cqe more = cqe_of(ud, 10 + i, LIO_IORING_CQE_F_MORE);
        lio_op_event e = lio_ops_complete(&table, &more);
        TEST_ASSERT(!e.last);
        TEST_ASSERT_EQ(e.result, 10 + i);
        TEST_ASSERT_EQ(lio_ops_due(&table, index), 1u);
    }
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_NOTIF), LIO_OPS_FLAGS, "a multishot's F_NOTIF");
    lio_uring_cqe end = cqe_of(ud, -ECANCELED, 0);
    TEST_ASSERT(lio_ops_complete(&table, &end).last);
    expect(cqe_of(ud, 1, LIO_IORING_CQE_F_MORE), LIO_OPS_NOT_IN_FLIGHT, "a multishot's after its last");
}

static void test_ops_zero_copy_is_a_result_then_its_notification(void) {
    for (int notified = 0; notified < 2; notified++) {
        lio_ops_init(&table, table_records, 2);
        lio_op_ask ask = ask_once(LIO_OP_TASK, 1, 64);
        ask.shape = LIO_OP_ZEROCOPY;
        uint32_t index = lio_ops_alloc(&table, &ask);
        lio_ops_submitted(&table, index);
        uint64_t ud = lio_ops_user_data(&table, index);
        TEST_ASSERT_EQ(lio_ops_due(&table, index), 2u);
        expect(cqe_of(ud, 0, LIO_IORING_CQE_F_NOTIF), LIO_OPS_FLAGS, "a notification first");
        lio_uring_cqe result = cqe_of(ud, 64, notified ? LIO_IORING_CQE_F_MORE : 0);
        lio_op_event e = lio_ops_complete(&table, &result);
        TEST_ASSERT_EQ(e.last, !notified);
        if (!notified) continue;
        expect(cqe_of(ud, 64, LIO_IORING_CQE_F_MORE), LIO_OPS_FLAGS, "a second result");
        expect(cqe_of(ud, 0, LIO_IORING_CQE_F_NOTIF | LIO_IORING_CQE_F_MORE), LIO_OPS_FLAGS,
               "a notification with F_MORE");
        lio_uring_cqe notif = cqe_of(ud, 0, LIO_IORING_CQE_F_NOTIF);
        TEST_ASSERT(lio_ops_complete(&table, &notif).last);
        TEST_ASSERT_EQ(table.records[index].result, 64);   /* the result's, not the notification's */
    }
}

/* ===== The model =====
 *
 * Owners, each with a script of operations made one after another: the
 * next is allocated as the last one's record is freed, at its last
 * completion, or as soon as a record is free when the table is full. An
 * operation is single-shot, multishot (three completions, two with
 * F_MORE) or zero-copy (a result with F_MORE and a notification); some are
 * cancelled, at any point while their record is in flight. The kernel
 * holds each completion due, an operation's in order and a cancel's
 * apart, and delivers them in the order the run chooses: every order, for
 * the small cases, by enumerating each choice in turn and running the
 * case again from the start for each; or random ones, from a seed.
 *
 * At each delivery the model checks: the table takes the completion; its
 * event names the owner and the operation that made it, and whether it is
 * the cancel's; the completions due on the record are those the model
 * holds; the record is DONE exactly when the model holds none more of its
 * completions; every completion delivered before, but a multishot's that
 * says more follow, is refused if offered again. At the end, every
 * operation of every owner has made each of its completions, once, and
 * the table holds no record.
 */

#define MODEL_OWNERS   8
#define MODEL_OPS      24       /* of an owner */
#define MODEL_PENDING  64       /* events the kernel may hold at once */
#define MODEL_LOG      512      /* completions delivered in a run */
#define MODEL_DEPTH    512      /* choices in a run */

typedef enum { M_ONCE, M_MULTI, M_ZC } m_shape;

typedef struct {
    m_shape shape;
    bool    cancelled;
} m_op;

typedef struct {
    uint32_t owners, capacity;
    uint32_t ops[MODEL_OWNERS];
    m_op     op[MODEL_OWNERS][MODEL_OPS];
} m_case;

/* An event the kernel holds: a completion of an operation, the k-th of
 * its own, or its cancel's; or the cancel itself, to be made. */
typedef enum { E_OWN, E_CANCEL_CQE, E_MAKE_CANCEL } m_event_kind;

typedef struct {
    m_event_kind kind;
    uint32_t     owner, seq, k;
} m_event;

typedef struct {
    uint32_t next_op;       /* of its script */
    uint32_t record;        /* LIO_OPS_NIL while none */
    uint32_t own_left;      /* its operation's completions the kernel still holds or will make */
    uint32_t cancel_left;   /* 1 while the cancel's completion is due */
    uint32_t delivered[MODEL_OPS];
    bool     waiting;       /* for a free record */
} m_owner;

static struct {
    const m_case *c;
    m_owner  owner[MODEL_OWNERS];
    m_event  pending[MODEL_PENDING];
    uint32_t pending_count;
    lio_uring_cqe log[MODEL_LOG];
    bool     replayable[MODEL_LOG];
    uint32_t log_count;
    const char *failed;
    /* The choices: those to make, and the width of each made */
    uint32_t choice[MODEL_DEPTH], width[MODEL_DEPTH], depth;
    bool     random;
    uint64_t rng;
    uint64_t deliveries;
} m;

static void m_fail(const char *why) {
    if (m.failed == NULL) m.failed = why;
}

static uint64_t m_next_random(void) {
    /* splitmix64 */
    uint64_t z = (m.rng += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static void m_hold(m_event_kind kind, uint32_t owner, uint32_t seq, uint32_t k) {
    if (m.pending_count == MODEL_PENDING) {
        m_fail("the model holds too many events");
        return;
    }
    m.pending[m.pending_count++] = (m_event){ kind, owner, seq, k };
}

/* How many completions of its own an operation makes */
static uint32_t m_completions(m_shape shape) {
    return shape == M_MULTI ? 3 : shape == M_ZC ? 2 : 1;
}

/* How many of its own the table can know to be due, with `left` still to
 * come: a multishot's are one until the last, as only F_MORE says more
 * follow */
static uint32_t m_due(m_shape shape, uint32_t left) {
    return shape == M_MULTI ? (left > 0 ? 1 : 0) : left;
}

/* The owner's next operation, if it has one and a record is free */
static void m_start(uint32_t o) {
    m_owner *w = &m.owner[o];
    w->waiting = false;
    if (w->next_op == m.c->ops[o]) return;
    const m_op *op = &m.c->op[o][w->next_op];
    lio_op_ask ask = ask_once(LIO_OP_TASK, o, 1000);
    ask.shape = op->shape == M_MULTI ? LIO_OP_MULTISHOT : op->shape == M_ZC ? LIO_OP_ZEROCOPY : LIO_OP_ONCE;
    uint32_t index = lio_ops_alloc(&table, &ask);
    if (index == LIO_OPS_NIL) {
        if (table.live != table.capacity) m_fail("no record given, with one free");
        w->waiting = true;
        return;
    }
    if (table.records[index].state != LIO_OP_STAGED) m_fail("a record given that was not free");
    lio_ops_submitted(&table, index);
    w->record = index;
    w->own_left = m_completions(op->shape);
    w->cancel_left = 0;
    m_hold(E_OWN, o, w->next_op, 0);
    if (op->cancelled) m_hold(E_MAKE_CANCEL, o, w->next_op, 0);
}

/* The completion of event `e`, as the kernel makes it */
static lio_uring_cqe m_cqe(const m_event *e) {
    const m_owner *w = &m.owner[e->owner];
    if (e->kind == E_CANCEL_CQE) {
        static const int32_t answers[3] = { 0, -ENOENT, -EALREADY };
        uint64_t target = lio_ops_user_data(&table, w->record);
        return cqe_of((target & ~(3ULL << 62)) | (uint64_t)LIO_OP_CANCEL << 62, answers[e->seq % 3], 0);
    }
    uint64_t ud = lio_ops_user_data(&table, w->record);
    m_shape shape = m.c->op[e->owner][e->seq].shape;
    uint32_t last = m_completions(shape) - 1;
    uint32_t flags = 0;
    if (shape == M_MULTI && e->k < last) flags = LIO_IORING_CQE_F_MORE;
    if (shape == M_ZC) flags = e->k == 0 ? LIO_IORING_CQE_F_MORE : LIO_IORING_CQE_F_NOTIF;
    int32_t res = (int32_t)(e->owner * 100 + e->seq * 3 + e->k) % 1000;
    if (e->seq % 4 == 3 && e->k == last && shape != M_ZC) res = -ECANCELED;
    return cqe_of(ud, res, flags);
}

/* Offer every completion delivered before again: each must be refused,
 * but a multishot's that said more would follow, which the kernel may make
 * again with the same values while the record is in flight. */
static void m_replay(void) {
    for (uint32_t i = 0; i < m.log_count; i++) {
        if (!m.replayable[i]) continue;
        if (lio_ops_check(&table, &m.log[i]) == LIO_OPS_OK) m_fail("a completion delivered before is taken again");
    }
}

/* Deliver the pending event at position i */
static void m_deliver(uint32_t i) {
    m_event e = m.pending[i];
    m.pending[i] = m.pending[--m.pending_count];
    m_owner *w = &m.owner[e.owner];
    if (e.seq != w->next_op || w->record == LIO_OPS_NIL) {
        m_fail("the model holds an event of an operation no longer in flight");
        return;
    }
    const lio_op *rec = &table.records[w->record];

    if (e.kind == E_MAKE_CANCEL) {
        /* A cancel is made only while the record is in flight with no
         * cancel; a record DONE dropped it. */
        if (rec->state != LIO_OP_IN_FLIGHT) {
            m_fail("a cancel to make of a record not in flight");
            return;
        }
        (void)lio_ops_cancel_user_data(&table, w->record);
        lio_ops_cancelled(&table, w->record);
        w->cancel_left = 1;
        m_hold(E_CANCEL_CQE, e.owner, e.seq, 0);
        if (lio_ops_due(&table, w->record) != m_due(m.c->op[e.owner][e.seq].shape, w->own_left) + 1)
            m_fail("a cancel is not one more due on its target");
        return;
    }

    lio_uring_cqe cqe = m_cqe(&e);
    if (lio_ops_check(&table, &cqe) != LIO_OPS_OK) {
        m_fail("a completion due is refused");
        return;
    }
    lio_op_event got = lio_ops_complete(&table, &cqe);
    m.deliveries++;
    if (got.owner != e.owner || got.kind != LIO_OP_TASK || got.index != w->record)
        m_fail("a completion is given to the wrong owner");
    if (got.cancel != (e.kind == E_CANCEL_CQE)) m_fail("a cancel's completion is taken for its operation's, or the reverse");
    if (got.result != cqe.res) m_fail("a completion's result is not the kernel's");
    if (e.kind == E_CANCEL_CQE) {
        w->cancel_left = 0;
    } else {
        w->own_left--;
        if (w->own_left > 0) m_hold(E_OWN, e.owner, e.seq, e.k + 1);
    }
    w->delivered[e.seq]++;
    if (m.log_count < MODEL_LOG) {
        bool more = m.c->op[e.owner][e.seq].shape == M_MULTI && (cqe.flags & LIO_IORING_CQE_F_MORE);
        m.replayable[m.log_count] = !more;
        m.log[m.log_count++] = cqe;
    }
    uint32_t left = w->own_left + w->cancel_left;
    if (lio_ops_due(&table, got.index) != m_due(m.c->op[e.owner][e.seq].shape, w->own_left) + w->cancel_left)
        m_fail("the completions due are not those the kernel holds");
    if (got.last != (left == 0)) m_fail("a record is DONE with a completion due, or not DONE with none");
    if (!got.last) {
        /* A cancel not yet made is dropped once the operation's own are in */
        return;
    }
    for (uint32_t j = 0; j < m.pending_count; j++)
        if (m.pending[j].owner == e.owner) {
            if (m.pending[j].kind != E_MAKE_CANCEL) m_fail("a record is DONE with a completion of its held");
            m.pending[j--] = m.pending[--m.pending_count];
        }
    if (table.records[got.index].state != LIO_OP_DONE) m_fail("a record at its last completion is not DONE");
    lio_ops_free(&table, got.index);
    w->record = LIO_OPS_NIL;
    w->next_op++;
    m_start(e.owner);
    /* A record was freed: an owner waiting for one may start */
    for (uint32_t o = 0; o < m.c->owners; o++)
        if (m.owner[o].waiting) m_start(o);
}

/* One run of the case, with the choices in m.choice (0 past them), or
 * random ones. Records the width of each choice made. */
static void m_run(const m_case *c) {
    m.c = c;
    m.pending_count = 0;
    m.log_count = 0;
    lio_ops_init(&table, table_records, c->capacity);
    for (uint32_t o = 0; o < c->owners; o++) {
        m.owner[o] = (m_owner){ .record = LIO_OPS_NIL };
        m_start(o);
    }
    uint32_t step = 0;
    while (m.pending_count > 0 && m.failed == NULL) {
        if (step == MODEL_DEPTH) {
            m_fail("a run longer than the model's choices");
            return;
        }
        uint32_t width = m.pending_count;
        uint32_t pick = m.random ? (uint32_t)(m_next_random() % width) : m.choice[step];
        if (pick >= width) pick = 0;
        m.choice[step] = pick;
        m.width[step] = width;
        step++;
        m_deliver(pick);
        m_replay();
    }
    m.depth = step;
    if (m.failed) return;
    for (uint32_t o = 0; o < c->owners; o++) {
        if (m.owner[o].next_op != c->ops[o]) m_fail("an operation was lost: its owner never got its last completion");
        for (uint32_t s = 0; s < c->ops[o]; s++)
            if (m.owner[o].delivered[s] != m_completions(c->op[o][s].shape) + (m.c->op[o][s].cancelled ? 1u : 0u) &&
                !(m.c->op[o][s].cancelled && m.owner[o].delivered[s] == m_completions(c->op[o][s].shape)))
                m_fail("an operation made a completion more or less than it was due");
    }
    if (lio_ops_busy(&table)) m_fail("the table holds a record at the end");
    uint32_t free_count = 0;
    for (uint32_t i = table.free_head; i != LIO_OPS_NIL && free_count <= c->capacity; i = table.records[i].next)
        free_count++;
    if (free_count != c->capacity) m_fail("the free list does not hold every record at the end");
}

/* Every order of the case: each run takes the next choices, odometer-wise,
 * from the deepest. How many orders. */
static uint64_t m_every_order(const m_case *c) {
    m.random = false;
    for (uint32_t i = 0; i < MODEL_DEPTH; i++) m.choice[i] = 0;
    uint64_t orders = 0;
    for (;;) {
        m_run(c);
        orders++;
        if (m.failed) return orders;
        int32_t k = (int32_t)m.depth - 1;
        while (k >= 0 && m.choice[k] + 1 >= m.width[k]) k--;
        if (k < 0) return orders;
        m.choice[k]++;
        for (uint32_t i = (uint32_t)k + 1; i < MODEL_DEPTH; i++) m.choice[i] = 0;
    }
}

static void m_report(const char *what, uint64_t orders) {
    say("  ");
    say(what);
    say(": ");
    lc_print_unsigned(TEST_FD, orders);
    say(" orders");
    if (m.failed) {
        say(", FAILED: ");
        say(m.failed);
        say(", at choices");
        for (uint32_t i = 0; i < m.depth; i++) {
            say(" ");
            lc_print_unsigned(TEST_FD, m.choice[i]);
        }
    }
    lc_print_newline(TEST_FD);
}

/* Each small case, in every order: two owners of two single shots, every
 * choice of which are cancelled, on tables of 1, 2 and 3 records; three
 * owners of one single shot each, cancelled or not; and each two of a
 * multishot, a zero-copy and a single shot, each cancelled, on tables of
 * 1 and 2 records. */
static void test_ops_model_every_order_of_small_cases(void) {
    uint64_t total = 0, cases = 0;
    m_case c;
    for (uint32_t capacity = 1; capacity <= 3 && !m.failed; capacity++) {
        for (uint32_t bits = 0; bits < 16 && !m.failed; bits++) {
            lc_bytes_fill(&c, 0, sizeof c);
            c.owners = 2;
            c.capacity = capacity;
            for (uint32_t o = 0; o < 2; o++) {
                c.ops[o] = 2;
                for (uint32_t s = 0; s < 2; s++) c.op[o][s] = (m_op){ M_ONCE, (bits >> (o * 2 + s) & 1) != 0 };
            }
            total += m_every_order(&c);
            cases++;
        }
    }
    m_report("two owners of two single shots", total);
    TEST_REQUIRE(m.failed == NULL);

    total = 0;
    for (uint32_t bits = 0; bits < 8 && !m.failed; bits++) {
        lc_bytes_fill(&c, 0, sizeof c);
        c.owners = 3;
        c.capacity = 3;
        for (uint32_t o = 0; o < 3; o++) {
            c.ops[o] = 1;
            c.op[o][0] = (m_op){ M_ONCE, (bits >> o & 1) != 0 };
        }
        total += m_every_order(&c);
        cases++;
    }
    m_report("three owners of a single shot", total);
    TEST_REQUIRE(m.failed == NULL);

    total = 0;
    static const m_shape pairs[3][2] = { { M_MULTI, M_ZC }, { M_MULTI, M_ONCE }, { M_ZC, M_ONCE } };
    for (uint32_t pair = 0; pair < 3 && !m.failed; pair++) {
        for (uint32_t capacity = 1; capacity <= 2 && !m.failed; capacity++) {
            lc_bytes_fill(&c, 0, sizeof c);
            c.owners = 2;
            c.capacity = capacity;
            c.ops[0] = c.ops[1] = 1;
            c.op[0][0] = (m_op){ pairs[pair][0], true };
            c.op[1][0] = (m_op){ pairs[pair][1], true };
            total += m_every_order(&c);
            cases++;
        }
    }
    m_report("each two of a multishot, a zero-copy and a single shot, cancelled", total);
    TEST_ASSERT(m.failed == NULL);
    TEST_ASSERT(cases == 62);
}

/* Random orders of larger cases, from seeds 1 to 400: up to 8 owners of up
 * to 24 operations each, of every shape, a third of them cancelled, on
 * tables of 1 to 8 records. */
static void test_ops_model_random_orders_from_seeds(void) {
    static m_case c;
    uint64_t deliveries = 0;
    uint64_t seed = 1;
    for (; seed <= 400 && !m.failed; seed++) {
        m.rng = seed;
        m.random = true;
        lc_bytes_fill(&c, 0, sizeof c);
        c.owners = 1 + (uint32_t)(m_next_random() % MODEL_OWNERS);
        c.capacity = 1 + (uint32_t)(m_next_random() % 8);
        for (uint32_t o = 0; o < c.owners; o++) {
            c.ops[o] = 1 + (uint32_t)(m_next_random() % MODEL_OPS);
            for (uint32_t s = 0; s < c.ops[o]; s++) {
                uint64_t r = m_next_random();
                c.op[o][s] = (m_op){ r % 5 == 0 ? M_MULTI : r % 5 == 1 ? M_ZC : M_ONCE, (r >> 8) % 3 == 0 };
            }
        }
        m.deliveries = 0;
        m_run(&c);
        deliveries += m.deliveries;
    }
    say("  seeds 1 to ");
    lc_print_unsigned(TEST_FD, seed - 1);
    say(": ");
    lc_print_unsigned(TEST_FD, deliveries);
    say(" completions delivered");
    if (m.failed) {
        say(", FAILED at seed ");
        lc_print_unsigned(TEST_FD, seed - 1);
        say(": ");
        say(m.failed);
    }
    lc_print_newline(TEST_FD);
    TEST_ASSERT(m.failed == NULL);
}


/* ===== Through the loop =====
 *
 * The loop's own use of the table, on a kernel of the test's, through the
 * ring's seam, so it needs no io_uring. The kernel holds what the loop
 * submits and completes it as Linux would, but posts the completions it
 * has ready in an order a seed chooses, a few at a time: a cancel's before
 * or after its target's, and a receive's bytes ready before a cancel of
 * it comes, which then finds it done (-ENOENT). Connections come, each
 * sends its messages one at a time, as the last was echoed, and closes;
 * some send nothing, and the idle limit cuts their read; the kernel
 * stops the run at random, and the test runs it again, so that the run's
 * end cancels and parks reads and the next run makes them again.
 *
 * Each SQE the loop submits is checked as the kernel takes it (invariant
 * 3.1): its user_data names a record of the loop's table in flight, of
 * its generation, kind and opcode, or, for a cancel, a record whose
 * cancel is due, which the cancel names by the record's user_data; and no
 * other operation the kernel holds has that user_data. Each echo must be
 * its connection's messages, and each read of a connection that sent
 * nothing more must end at its close, or, for one that sent nothing, at
 * the idle limit.
 */

#define L_SQ       512
#define L_CQ       4096
#define L_RING_FD  999      /* the ring's fd: none of the process's */
#define L_CONN_FD  700      /* the first connection's fd: none of the process's */
#define L_CONNS    12
#define L_MSGS     4
#define L_MSG_MAX  16
#define L_IDLE_MS  300
#define L_PENDING  256
#define L_READY    1024
#define L_TASKRUN  (1U << 2)

static _Alignas(4096) uint8_t l_queues[LIO_RING_HEADER_MAX + L_CQ * sizeof(lio_uring_cqe) + LIO_RING_ALIGN_MAX +
                                       L_SQ * sizeof(uint32_t)];
static _Alignas(4096) lio_uring_sqe l_sqes[L_SQ];

typedef enum { L_FREE, L_ACCEPT, L_RECV, L_READ, L_TIMEOUT } l_op;

typedef struct {
    l_op     op;
    uint64_t user_data;
    int32_t  conn;
    uint64_t addr;
    uint32_t len;
    int64_t  expires;
} l_pending;

static struct {
    lio_uring_params report;
    bool             enabled;
    lio_loop        *loop;
    uint64_t         rng;
    l_pending        pending[L_PENDING];
    lio_uring_cqe    ready[L_READY];
    uint32_t         ready_count;
    int32_t          accepted;
    uint32_t         msgs[L_CONNS];                   /* 0: it sends nothing */
    uint8_t          msg_len[L_CONNS][L_MSGS];
    uint32_t         delivered[L_CONNS];              /* messages sent */
    uint8_t          inbox[L_CONNS][L_MSG_MAX];
    uint32_t         inbox_len[L_CONNS];
    uint32_t         expected[L_CONNS];               /* bytes sent, which the echo must give back */
    uint32_t         echoed[L_CONNS];
    bool             closed[L_CONNS];
    int32_t          ended_with[L_CONNS];
    bool             ended[L_CONNS];
    int32_t          ended_count;
    uint32_t         stops_left;
    bool             stopped_last;
    uint64_t         sqes, posted, cancels, races;
    const char      *failed;
} lf;

static void l_fail(const char *why) {
    if (lf.failed == NULL) lf.failed = why;
}

static uint64_t l_random(void) {
    uint64_t z = (lf.rng += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static uint32_t *l_field(uint32_t offset) {
    return (uint32_t *)(l_queues + offset);
}

/* The byte b of message k of connection c, as it sends it */
static uint8_t l_byte(int32_t c, uint32_t k, uint32_t b) {
    return (uint8_t)((uint32_t)c * 31 + k * 7 + b);   /* c, a connection's index, is not negative */
}

static void l_ready(uint64_t user_data, int32_t res) {
    if (lf.ready_count == L_READY) {
        l_fail("the test's kernel holds too many completions");
        return;
    }
    lf.ready[lf.ready_count++] = cqe_of(user_data, res, 0);
}

static bool l_is_ready(uint64_t user_data) {
    for (uint32_t i = 0; i < lf.ready_count; i++)
        if (lf.ready[i].user_data == user_data) return true;
    return false;
}

static l_pending *l_find(uint64_t user_data) {
    for (int32_t i = 0; i < L_PENDING; i++)
        if (lf.pending[i].op != L_FREE && lf.pending[i].user_data == user_data) return &lf.pending[i];
    return NULL;
}

static l_pending *l_hold(l_op op, uint64_t user_data) {
    for (int32_t i = 0; i < L_PENDING; i++)
        if (lf.pending[i].op == L_FREE) {
            lf.pending[i] = (l_pending){ .op = op, .user_data = user_data };
            return &lf.pending[i];
        }
    l_fail("the test's kernel holds too many requests");
    return &lf.pending[0];
}

/* A receive completes with what its connection's inbox holds, or 0 once
 * the connection has closed */
static bool l_try_receive(l_pending *p) {
    int32_t c = p->conn;
    if (lf.inbox_len[c] == 0 && !lf.closed[c]) return false;
    uint32_t n = lf.inbox_len[c] < p->len ? lf.inbox_len[c] : p->len;
    lc_bytes_copy((void *)(uintptr_t)p->addr, lf.inbox[c], n);
    lc_bytes_move(lf.inbox[c], lf.inbox[c] + n, lf.inbox_len[c] - n);
    lf.inbox_len[c] -= n;
    l_ready(p->user_data, (int32_t)n);
    p->op = L_FREE;
    return true;
}

/* Invariant 3.1: the SQE's user_data names a record of the loop's own, in
 * flight, and no other operation the kernel holds has it */
static void l_check_sqe(const lio_uring_sqe *sqe) {
    const lio_ops *t = lio_loop_table((const struct lio_loop *)lf.loop);
    uint64_t ud = sqe->user_data;
    lio_op_kind kind = lio_ops_kind_of(ud);
    uint32_t index = lio_ops_index_of(ud);
    if (kind == LIO_OP_NONE || index >= t->capacity) {
        l_fail("an SQE's user_data names no record");
        return;
    }
    const lio_op *rec = &t->records[index];
    if (rec->generation != lio_ops_generation_of(ud)) l_fail("an SQE's user_data is not of its record's generation");
    if (kind == LIO_OP_CANCEL) {
        uint64_t target = (ud & ~(3ULL << 62)) | (uint64_t)rec->kind << 62;
        if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL || rec->state != LIO_OP_CANCELLING || rec->cancels != 1 ||
            sqe->addr != target)
            l_fail("a cancel's SQE names no record whose cancel is due, or another than its target");
        if (!l_find(target) && !l_is_ready(target)) l_fail("a cancel names an operation the kernel does not hold");
        lf.cancels++;
    } else {
        if (rec->state != LIO_OP_IN_FLIGHT || rec->kind != (uint8_t)kind || rec->opcode != sqe->opcode)
            l_fail("an SQE's user_data names a record not in flight, or of another kind or opcode");
    }
    if (l_find(ud) || l_is_ready(ud)) l_fail("two operations in flight have one user_data");
    lf.sqes++;
}

static void l_submit(const lio_uring_sqe *sqe) {
    l_check_sqe(sqe);
    switch (sqe->opcode) {
    case LIO_IORING_OP_ACCEPT:
        (void)l_hold(L_ACCEPT, sqe->user_data);
        break;
    case LIO_IORING_OP_RECV: {
        l_pending *p = l_hold(L_RECV, sqe->user_data);
        p->conn = sqe->fd - L_CONN_FD;
        p->addr = sqe->addr;
        p->len = sqe->len;
        if (p->conn < 0 || p->conn >= lf.accepted) l_fail("a receive on no connection");
        else (void)l_try_receive(p);
        break;
    }
    case LIO_IORING_OP_SEND: {
        /* Some of it, as a send may take part */
        int32_t c = sqe->fd - L_CONN_FD;
        uint32_t n = sqe->len == 0 ? 0 : 1 + (uint32_t)(l_random() % sqe->len);
        if (c < 0 || c >= lf.accepted) {
            l_fail("a send on no connection");
            break;
        }
        const uint8_t *from = (const uint8_t *)(uintptr_t)sqe->addr;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t at = lf.echoed[c] + i, k = 0, b = at;
            while (k < lf.msgs[c] && b >= lf.msg_len[c][k]) b -= lf.msg_len[c][k++];
            if (at >= lf.expected[c] || from[i] != l_byte(c, k, b)) l_fail("an echo is not what its connection sent");
        }
        lf.echoed[c] += n;
        l_ready(sqe->user_data, (int32_t)n);
        break;
    }
    case LIO_IORING_OP_READ:
        (void)l_hold(L_READ, sqe->user_data);
        break;
    case LIO_IORING_OP_TIMEOUT: {
        const lio_timespec *ts = (const lio_timespec *)(uintptr_t)sqe->addr;
        l_pending *p = l_hold(L_TIMEOUT, sqe->user_data);
        p->expires = lc_time_now_monotonic() + ts->tv_sec * 1000000000LL + ts->tv_nsec;
        break;
    }
    case LIO_IORING_OP_ASYNC_CANCEL: {
        l_pending *p = l_find(sqe->addr);
        if (p) {
            l_ready(p->user_data, -ECANCELED);
            p->op = L_FREE;
            l_ready(sqe->user_data, 0);
        } else {
            if (l_is_ready(sqe->addr)) lf.races++;
            l_ready(sqe->user_data, -ENOENT);
        }
        break;
    }
    default:
        l_fail("the loop submitted an opcode the test's kernel does not know");
        break;
    }
}

/* What comes between enters: connections, messages, closes, timeouts and
 * stops */
static void l_progress(void) {
    if (lf.accepted < L_CONNS && l_random() % 2 == 0) {
        for (int32_t i = 0; i < L_PENDING; i++)
            if (lf.pending[i].op == L_ACCEPT) {
                l_ready(lf.pending[i].user_data, L_CONN_FD + lf.accepted++);
                lf.pending[i].op = L_FREE;
                break;
            }
    }
    for (int32_t c = 0; c < lf.accepted; c++) {
        if (lf.closed[c] || lf.echoed[c] != lf.expected[c] || l_random() % 2) continue;
        if (lf.delivered[c] == lf.msgs[c]) {
            if (lf.msgs[c] > 0) lf.closed[c] = true;   /* one that sends nothing never closes */
            continue;
        }
        uint32_t k = lf.delivered[c]++;
        for (uint32_t b = 0; b < lf.msg_len[c][k]; b++) lf.inbox[c][lf.inbox_len[c]++] = l_byte(c, k, b);
        lf.expected[c] += lf.msg_len[c][k];
    }
    int64_t now = lc_time_now_monotonic();
    for (int32_t i = 0; i < L_PENDING; i++) {
        l_pending *p = &lf.pending[i];
        if (p->op == L_RECV) (void)l_try_receive(p);
        else if (p->op == L_TIMEOUT && p->expires <= now) {
            l_ready(p->user_data, -LC_ERR_TIME);
            p->op = L_FREE;
        }
    }
    if (lf.ended_count == L_CONNS && !lf.stopped_last) {
        lf.stopped_last = true;
        lio_loop_stop(lf.loop);
    } else if (lf.stops_left > 0 && l_random() % 16 == 0) {
        lf.stops_left--;
        lio_loop_stop(lf.loop);
    }
}

/* Post a few of the completions ready, in an order of the seed's */
static void l_post_some(void) {
    if (lf.ready_count == 0) return;
    uint32_t count = l_random() % 4 == 0 ? lf.ready_count : 1 + (uint32_t)(l_random() % lf.ready_count);
    uint32_t *tail = l_field(lf.report.cq_off.tail);
    lio_uring_cqe *cqes = (lio_uring_cqe *)(l_queues + lf.report.cq_off.cqes);
    for (uint32_t i = 0; i < count; i++) {
        uint32_t head = __atomic_load_n(l_field(lf.report.cq_off.head), __ATOMIC_ACQUIRE);
        if (*tail - head >= L_CQ) {
            l_fail("the completion queue overflowed");
            return;
        }
        uint32_t j = (uint32_t)(l_random() % lf.ready_count);
        cqes[*tail & (L_CQ - 1)] = lf.ready[j];
        lf.ready[j] = lf.ready[--lf.ready_count];
        __atomic_store_n(tail, *tail + 1, __ATOMIC_RELEASE);
        lf.posted++;
    }
}

static bool l_completions_waiting(void) {
    return __atomic_load_n(l_field(lf.report.cq_off.tail), __ATOMIC_ACQUIRE) !=
           __atomic_load_n(l_field(lf.report.cq_off.head), __ATOMIC_ACQUIRE);
}

static lc_sysret l_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)fd;
    uint32_t *head = l_field(lf.report.sq_off.head);
    uint32_t at = *head;
    for (uint32_t i = 0; i < to_submit; i++) l_submit(&l_sqes[(at + i) & (L_SQ - 1)]);
    __atomic_store_n(head, at + to_submit, __ATOMIC_RELEASE);
    if (!(flags & LIO_IORING_ENTER_GETEVENTS)) return (lc_sysret)to_submit;
    for (int32_t waited = 0;; waited++) {
        l_progress();
        l_post_some();
        if (min_complete == 0 || l_completions_waiting()) break;
        if (waited == 3) return -LC_ERR_INTR;
        lc_time_sleep_milliseconds(1);
    }
    return (lc_sysret)to_submit;
}

static lc_sysret l_setup(uint32_t entries, lio_uring_params *params) {
    (void)entries;
    uint32_t flags = params->flags;
    lc_bytes_fill(&lf.report, 0, sizeof lf.report);
    lf.report.sq_entries = L_SQ;
    lf.report.cq_entries = L_CQ;
    lf.report.features = 0xffff;
    lf.report.sq_off = (typeof(lf.report.sq_off)){ .head = 0, .tail = 4, .ring_mask = 16, .ring_entries = 24,
                                                    .flags = 36, .dropped = 32, .array = 64 + L_CQ * 16 };
    lf.report.cq_off = (typeof(lf.report.cq_off)){ .head = 8, .tail = 12, .ring_mask = 20, .ring_entries = 28,
                                                    .overflow = 44, .cqes = 64, .flags = 40 };
    *params = lf.report;
    params->flags = flags;
    lf.enabled = false;
    return L_RING_FD;
}

static lc_sysret l_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)fd;
    (void)arg;
    (void)nr_args;
    if (lf.enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) lf.enabled = true;
    return 0;
}

static lc_result_ptr l_map(int32_t fd, size_t length, uint64_t offset) {
    (void)fd;
    if (offset == LIO_IORING_OFF_SQES) return lc_ok_ptr(l_sqes);
    if (length > sizeof l_queues) return lc_err_ptr(LC_ERR_NOMEM);
    lc_bytes_fill(l_queues, 0, sizeof l_queues);
    *l_field(lf.report.sq_off.ring_mask) = L_SQ - 1;
    *l_field(lf.report.sq_off.ring_entries) = L_SQ;
    *l_field(lf.report.cq_off.ring_mask) = L_CQ - 1;
    *l_field(lf.report.cq_off.ring_entries) = L_CQ;
    return lc_ok_ptr(l_queues);
}

static void l_unmap(void *address, size_t length) {
    (void)address;
    (void)length;
}

static void l_close(int32_t fd) {
    (void)fd;
}

static const lio_ring_kernel l_kernel = {
    .setup = l_setup, .enter = l_enter, .register_ring = l_register,
    .map = l_map, .unmap = l_unmap, .close = l_close,
};

/* Each connection echoes what it reads until its read ends, sleeping a
 * millisecond after each echo on a third of them */
static void l_echo(lio_stream *stream) {
    int32_t c = lio_stream_fd(stream) - L_CONN_FD;
    uint8_t buf[L_MSG_MAX];
    int32_t end;
    for (;;) {
        end = lio_read(stream, buf, sizeof buf);
        if (end <= 0) break;
        int32_t put = lio_write(stream, buf, (uint32_t)end);
        if (put != end) {
            end = put < 0 ? put : -1000;
            break;
        }
        if (c % 3 == 0 && lio_sleep(stream, 1) != 0) {
            end = -2000;
            break;
        }
    }
    if (c >= 0 && c < L_CONNS) {
        lf.ended_with[c] = end;
        lf.ended[c] = true;
    }
    lf.ended_count++;
}

/* One run of the scenario of `seed`: whether it held */
static bool l_scenario(uint64_t seed) {
    lc_bytes_fill(&lf, 0, sizeof lf);
    lf.rng = seed;
    lf.stops_left = 2 + (uint32_t)(l_random() % 8);
    for (int32_t c = 0; c < L_CONNS; c++) {
        lf.msgs[c] = c % 4 == 1 ? 0 : 1 + (uint32_t)(l_random() % L_MSGS);
        for (uint32_t k = 0; k < lf.msgs[c]; k++) lf.msg_len[c][k] = (uint8_t)(1 + l_random() % L_MSG_MAX);
    }
    lc_result_ptr made = lio_loop_create_on(&l_kernel);
    if (lc_ptr_is_err(made)) {
        l_fail("no loop on the test's kernel");
        return false;
    }
    lf.loop = made.value;
    if (lc_is_err(lio_loop_set_idle_limit(lf.loop, L_IDLE_MS)) || lc_is_err(lio_tcp_serve(lf.loop, 0, l_echo))) {
        l_fail("the loop would not serve");
        lio_loop_destroy(lf.loop);
        return false;
    }
    int32_t runs = 0;
    while (!lf.stopped_last && lf.failed == NULL && runs < 64) {
        lio_loop_run(lf.loop);
        runs++;
        if (lio_loop_error(lf.loop) != 0) l_fail("a run ended with an error");
    }
    const lio_ops *t = lio_loop_table((const struct lio_loop *)lf.loop);
    if (lio_ops_busy(t) || t->abandoned != 0) l_fail("the table holds a record once the runs have drained");
    for (int32_t c = 0; c < L_CONNS && lf.failed == NULL; c++) {
        if (!lf.ended[c]) l_fail("a connection's handler never ended");
        else if (lf.msgs[c] == 0 && lf.ended_with[c] != -LC_ERR_TIMEDOUT) l_fail("a silent connection's read was not cut");
        else if (lf.msgs[c] > 0 && lf.ended_with[c] != 0) l_fail("a read ended otherwise than at its connection's close");
        else if (lf.echoed[c] != lf.expected[c] || lf.delivered[c] != lf.msgs[c]) l_fail("an echo is short");
    }
    lio_loop_destroy(lf.loop);
    say("  seed ");
    lc_print_unsigned(TEST_FD, seed);
    say(": runs ");
    lc_print_unsigned(TEST_FD, (uint64_t)runs);
    say(", SQEs ");
    lc_print_unsigned(TEST_FD, lf.sqes);
    say(", completions ");
    lc_print_unsigned(TEST_FD, lf.posted);
    say(", cancels ");
    lc_print_unsigned(TEST_FD, lf.cancels);
    say(", of which found their operation done ");
    lc_print_unsigned(TEST_FD, lf.races);
    if (lf.failed) {
        say(", FAILED: ");
        say(lf.failed);
    }
    lc_print_newline(TEST_FD);
    return lf.failed == NULL;
}

static void test_ops_through_the_loop_in_orders_from_seeds(void) {
    uint64_t races = 0;
    for (uint64_t seed = 1; seed <= 8; seed++) {
        TEST_ASSERT(l_scenario(seed));
        races += lf.races;
    }
    TEST_ASSERT(races > 0);   /* some cancel found its operation done, but not yet reaped */
}

/* ===== main ===== */

int main(int argc, char **argv, char **envp) {
    (void)envp;
    test_init(argc, argv);
    TEST_RUN(test_ops_user_data_is_kind_index_and_generation);
    TEST_RUN(test_ops_free_records_are_a_list_first_in_first_out);
    TEST_RUN(test_ops_a_generation_wraps_at_38_bits);
    TEST_RUN(test_ops_each_completion_that_matches_nothing_is_refused);
    TEST_RUN(test_ops_a_completion_past_the_table_stops_the_program);
    TEST_RUN(test_ops_a_completion_of_another_generation_stops_the_program);
    TEST_RUN(test_ops_a_completion_of_a_record_not_in_flight_stops_the_program);
    TEST_RUN(test_ops_a_completion_with_none_due_stops_the_program);
    TEST_RUN(test_ops_a_count_past_the_length_asked_stops_the_program);
    TEST_RUN(test_ops_a_result_past_the_errnos_stops_the_program);
    TEST_RUN(test_ops_a_flag_the_operation_may_not_have_stops_the_program);
    TEST_RUN(test_ops_a_cancel_is_one_more_completion_due_on_its_target);
    TEST_RUN(test_ops_a_record_in_flight_is_not_freed);
    TEST_RUN(test_ops_a_record_whose_cancel_is_due_is_not_freed);
    TEST_RUN(test_ops_a_record_is_abandoned_not_freed);
    TEST_RUN(test_ops_multishot_completes_as_f_more_says);
    TEST_RUN(test_ops_zero_copy_is_a_result_then_its_notification);
    TEST_RUN(test_ops_model_every_order_of_small_cases);
    TEST_RUN(test_ops_model_random_orders_from_seeds);
    TEST_RUN_TIMEOUT(test_ops_through_the_loop_in_orders_from_seeds, 30000);
    return test_main();
}
