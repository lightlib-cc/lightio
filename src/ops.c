/*
 * ops.c — the table of operations: src/ops.h says what it holds, and what
 * each call does.
 */

#include "ops.h"
#include <lightc/assert.h>

/* What lc_panic says of a misuse of the table by the loop, each a defect
 * of the loop's */
#define LIO_OPS_BAD_ASK     "lightio: an operation was asked of the table with a kind or a shape it does not know"
#define LIO_OPS_BAD_INDEX   "lightio: the loop named a record past the table of operations"
#define LIO_OPS_BAD_STATE   "lightio: the loop moved a record of the table of operations from a state it may not " \
                            "leave so: a record is freed only at its last completion"

/* The flags a completion may have, by what it is: any operation's may say
 * that more bytes wait on its socket, and none may have a flag it does not
 * know (src/lightio_kernel.h) */
#define LIO_OPS_FLAGS_ANY   LIO_IORING_CQE_F_SOCK_NONEMPTY
#define LIO_OPS_FLAGS_KNOWN (LIO_IORING_CQE_F_BUFFER | LIO_IORING_CQE_F_MORE | \
                             LIO_IORING_CQE_F_SOCK_NONEMPTY | LIO_IORING_CQE_F_NOTIF)

const char *lio_ops_refusal_text(lio_ops_refusal refusal) {
    switch (refusal) {
    case LIO_OPS_OK:
        return "lightio: the completion matches its record";
    case LIO_OPS_NO_KIND:
        return "lightio: a completion's user_data names no operation of the loop's: it has no kind";
    case LIO_OPS_BEYOND:
        return "lightio: a completion's user_data names a record past the table of operations";
    case LIO_OPS_STALE:
        return "lightio: a completion's user_data is of another generation than its record's: an earlier "
               "operation's, or none";
    case LIO_OPS_NOT_IN_FLIGHT:
        return "lightio: a completion names a record that is not in flight";
    case LIO_OPS_NOT_DUE:
        return "lightio: a completion names a record that has no completion of its kind due";
    case LIO_OPS_WRONG_KIND:
        return "lightio: a completion's user_data is of another kind than its record's";
    case LIO_OPS_FLAGS:
        return "lightio: a completion has a flag its operation may not have";
    case LIO_OPS_TOO_LONG:
        return "lightio: a completion's count is larger than the length its operation asked";
    case LIO_OPS_NOT_ERRNO:
        return "lightio: a completion's result is negative, and no errno of the kernel's";
    }
    return "lightio: a completion matches nothing";
}

/* ===== user_data ===== */

/* The one writer of a user_data: kind, generation and index, as ops.h
 * lays them out */
static uint64_t lio_ops_pack(lio_op_kind kind, uint64_t generation, uint32_t index) {
    return (uint64_t)kind << LIO_OPS_KIND_SHIFT | (generation & LIO_OPS_GENERATION_MASK) << LIO_OPS_INDEX_BITS |
           ((uint64_t)index & LIO_OPS_INDEX_MASK);
}

lio_op_kind lio_ops_kind_of(uint64_t user_data) {
    return (lio_op_kind)(user_data >> LIO_OPS_KIND_SHIFT);
}

uint32_t lio_ops_index_of(uint64_t user_data) {
    return (uint32_t)(user_data & LIO_OPS_INDEX_MASK);
}

uint64_t lio_ops_generation_of(uint64_t user_data) {
    return user_data >> LIO_OPS_INDEX_BITS & LIO_OPS_GENERATION_MASK;
}

/* ===== The records ===== */

/* The record at index, or a panic for one past the table: an index from
 * the loop, never from the kernel, which lio_ops_check refuses first. */
static lio_op *lio_ops_at(lio_ops *ops, uint32_t index) {
    if (index >= ops->capacity) lc_panic(LIO_OPS_BAD_INDEX);
    return &ops->records[index];
}

const lio_op *lio_ops_record(const lio_ops *ops, uint32_t index) {
    if (index >= ops->capacity) lc_panic(LIO_OPS_BAD_INDEX);
    return &ops->records[index];
}

/* Put the record at index last on the free list */
static void lio_ops_push_free(lio_ops *ops, uint32_t index) {
    ops->records[index].next = LIO_OPS_NIL;
    if (ops->free_tail == LIO_OPS_NIL) ops->free_head = index;
    else ops->records[ops->free_tail].next = index;
    ops->free_tail = index;
}

void lio_ops_init(lio_ops *ops, lio_op *records, uint32_t capacity) {
    if (records == NULL || capacity == 0 || capacity > LIO_OPS_MAX) lc_panic(LIO_OPS_BAD_INDEX);
    ops->records = records;
    ops->capacity = capacity;
    ops->free_head = ops->free_tail = LIO_OPS_NIL;
    ops->live = 0;
    ops->abandoned = 0;
    for (uint32_t i = 0; i < capacity; i++) {
        ops->records[i] = (lio_op){ .state = LIO_OP_FREE, .deadline = INT64_MAX };
        lio_ops_push_free(ops, i);
    }
}

uint32_t lio_ops_alloc(lio_ops *ops, const lio_op_ask *ask) {
    if (ask->kind != LIO_OP_TASK && ask->kind != LIO_OP_LOOP) lc_panic(LIO_OPS_BAD_ASK);
    if (ask->shape != LIO_OP_ONCE && ask->shape != LIO_OP_MULTISHOT && ask->shape != LIO_OP_ZEROCOPY)
        lc_panic(LIO_OPS_BAD_ASK);
    uint32_t index = ops->free_head;
    if (index == LIO_OPS_NIL) return LIO_OPS_NIL;
    lio_op *op = &ops->records[index];
    if (op->state != LIO_OP_FREE) lc_panic(LIO_OPS_BAD_STATE);
    ops->free_head = op->next;
    if (ops->free_head == LIO_OPS_NIL) ops->free_tail = LIO_OPS_NIL;
    op->next     = LIO_OPS_NIL;
    op->state    = LIO_OP_STAGED;
    op->kind     = (uint8_t)ask->kind;
    op->owner    = ask->owner;
    op->opcode   = ask->opcode;
    op->shape    = (uint8_t)ask->shape;
    op->asked    = ask->asked;
    op->deadline = ask->deadline;
    op->result   = 0;
    op->due      = ask->shape == LIO_OP_ZEROCOPY ? 2 : 1;
    op->cancels  = 0;
    ops->live++;
    return index;
}

uint64_t lio_ops_user_data(const lio_ops *ops, uint32_t index) {
    const lio_op *op = lio_ops_record(ops, index);
    return lio_ops_pack((lio_op_kind)op->kind, op->generation, index);
}

void lio_ops_submitted(lio_ops *ops, uint32_t index) {
    lio_op *op = lio_ops_at(ops, index);
    if (op->state != LIO_OP_STAGED) lc_panic(LIO_OPS_BAD_STATE);
    op->state = LIO_OP_IN_FLIGHT;
}

uint64_t lio_ops_cancel_user_data(const lio_ops *ops, uint32_t index) {
    const lio_op *op = lio_ops_record(ops, index);
    if (op->state != LIO_OP_IN_FLIGHT) lc_panic(LIO_OPS_BAD_STATE);
    return lio_ops_pack(LIO_OP_CANCEL, op->generation, index);
}

void lio_ops_cancelled(lio_ops *ops, uint32_t index) {
    lio_op *op = lio_ops_at(ops, index);
    if (op->state != LIO_OP_IN_FLIGHT) lc_panic(LIO_OPS_BAD_STATE);
    op->state = LIO_OP_CANCELLING;
    op->cancels = 1;
}

void lio_ops_set_deadline(lio_ops *ops, uint32_t index, int64_t deadline) {
    lio_ops_at(ops, index)->deadline = deadline;
}

uint32_t lio_ops_due(const lio_ops *ops, uint32_t index) {
    const lio_op *op = lio_ops_record(ops, index);
    return (uint32_t)op->due + op->cancels;
}

bool lio_ops_busy(const lio_ops *ops) {
    return ops->live > 0;
}

/* ===== Completions ===== */

/* Whether flags fit an operation's own completion, of a record of `shape`
 * with `due` of its completions due: F_MORE only for multishot, and for
 * zero-copy's result; F_NOTIF only for zero-copy's notification, which
 * comes second, without F_MORE; F_BUFFER for none, as no operation selects
 * a buffer yet (P.5 adds those that do, and the check of the id). */
static bool lio_ops_flags_fit(uint8_t shape, uint8_t due, uint32_t flags) {
    if (flags & ~LIO_OPS_FLAGS_KNOWN) return false;
    if (flags & LIO_IORING_CQE_F_BUFFER) return false;
    bool more = (flags & LIO_IORING_CQE_F_MORE) != 0;
    bool notif = (flags & LIO_IORING_CQE_F_NOTIF) != 0;
    switch (shape) {
    case LIO_OP_ONCE:
        return !more && !notif;
    case LIO_OP_MULTISHOT:
        return !notif;
    case LIO_OP_ZEROCOPY:
        return due == 2 ? !notif : notif && !more;
    }
    return false;
}

lio_ops_refusal lio_ops_check(const lio_ops *ops, const lio_uring_cqe *cqe) {
    lio_op_kind kind = lio_ops_kind_of(cqe->user_data);
    if (kind == LIO_OP_NONE) return LIO_OPS_NO_KIND;
    uint32_t index = lio_ops_index_of(cqe->user_data);
    if (index >= ops->capacity) return LIO_OPS_BEYOND;
    const lio_op *op = &ops->records[index];
    if (op->generation != lio_ops_generation_of(cqe->user_data)) return LIO_OPS_STALE;
    if (op->state != LIO_OP_IN_FLIGHT && op->state != LIO_OP_CANCELLING) return LIO_OPS_NOT_IN_FLIGHT;

    if (kind == LIO_OP_CANCEL) {
        if (op->cancels == 0) return LIO_OPS_NOT_DUE;
        /* A cancel's completion: no flag, and 0 or an errno, as -ENOENT
         * for an operation that had completed or -EALREADY for one the
         * kernel was running */
        if (cqe->flags & ~(uint32_t)LIO_OPS_FLAGS_ANY) return LIO_OPS_FLAGS;
        if (cqe->res > 0) return LIO_OPS_TOO_LONG;
        if (cqe->res < -LIO_OPS_ERRNO_MAX) return LIO_OPS_NOT_ERRNO;
        return LIO_OPS_OK;
    }

    if ((uint8_t)kind != op->kind) return LIO_OPS_WRONG_KIND;
    if (op->due == 0) return LIO_OPS_NOT_DUE;
    if (!lio_ops_flags_fit(op->shape, op->due, cqe->flags)) return LIO_OPS_FLAGS;
    /* A zero-copy notification's result says how the bytes went, and is
     * neither a count nor an errno: P.7, which sends without a copy,
     * checks it. */
    if (cqe->flags & LIO_IORING_CQE_F_NOTIF) return LIO_OPS_OK;
    if (cqe->res < 0) return cqe->res < -LIO_OPS_ERRNO_MAX ? LIO_OPS_NOT_ERRNO : LIO_OPS_OK;
    if ((uint32_t)cqe->res > op->asked) return LIO_OPS_TOO_LONG;
    return LIO_OPS_OK;
}

lio_op_event lio_ops_complete(lio_ops *ops, const lio_uring_cqe *cqe) {
    lio_ops_refusal refusal = lio_ops_check(ops, cqe);
    if (refusal != LIO_OPS_OK) lc_panic(lio_ops_refusal_text(refusal));
    uint32_t index = lio_ops_index_of(cqe->user_data);
    lio_op *op = &ops->records[index];
    bool cancel = lio_ops_kind_of(cqe->user_data) == LIO_OP_CANCEL;

    if (cancel) {
        op->cancels = 0;
        if (op->state == LIO_OP_CANCELLING) op->state = LIO_OP_IN_FLIGHT;
    } else {
        bool notif = (cqe->flags & LIO_IORING_CQE_F_NOTIF) != 0;
        bool more = (cqe->flags & LIO_IORING_CQE_F_MORE) != 0;
        if (!notif) op->result = cqe->res;
        if (op->shape == LIO_OP_MULTISHOT) op->due = more ? 1 : 0;
        else if (op->shape == LIO_OP_ZEROCOPY && op->due == 2) op->due = more ? 1 : 0;
        else op->due--;
        /* A cancel still due keeps the record CANCELLING */
    }

    bool last = op->due == 0 && op->cancels == 0;
    if (last) op->state = LIO_OP_DONE;
    return (lio_op_event){
        .index  = index,
        .kind   = (lio_op_kind)op->kind,
        .owner  = op->owner,
        .cancel = cancel,
        .result = cqe->res,
        .flags  = cqe->flags,
        .last   = last,
    };
}

void lio_ops_free(lio_ops *ops, uint32_t index) {
    lio_op *op = lio_ops_at(ops, index);
    if (op->state != LIO_OP_DONE && op->state != LIO_OP_STAGED) lc_panic(LIO_OPS_BAD_STATE);
    op->generation = (op->generation + 1) & LIO_OPS_GENERATION_MASK;
    op->state = LIO_OP_FREE;
    op->due = 0;
    op->cancels = 0;
    op->deadline = INT64_MAX;
    ops->live--;
    lio_ops_push_free(ops, index);
}

uint32_t lio_ops_abandon(lio_ops *ops) {
    uint32_t count = 0;
    for (uint32_t i = 0; i < ops->capacity; i++) {
        lio_op *op = &ops->records[i];
        if (op->state != LIO_OP_IN_FLIGHT && op->state != LIO_OP_CANCELLING) continue;
        op->state = LIO_OP_ABANDONED;
        ops->live--;
        ops->abandoned++;
        count++;
    }
    return count;
}
