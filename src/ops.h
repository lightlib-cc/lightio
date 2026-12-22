/*
 * ops.h — the table of operations, private to the library and its tests.
 *
 * One record for each operation the loop has in flight on its ring: its
 * owner, its kind, the opcode, the length it asked for, its deadline, its
 * generation and the completions still due. The table is held in the
 * loop's own allocation, out of band, and never on a task's stack; nothing
 * the kernel is given points into it (rule 3).
 *
 * user_data. Every SQE the loop stages carries a user_data that this table
 * writes, and no other code does (lio_ops_user_data): 64 bits, the kind in
 * bits 62 and 63, the generation in bits 24 to 61, and the index of the
 * record in bits 0 to 23. The kinds:
 *
 *   LIO_OP_TASK    an operation of a task's (a slot's, in 0.1.x)
 *   LIO_OP_LOOP    an operation of the loop's own
 *   LIO_OP_CANCEL  an IORING_OP_ASYNC_CANCEL, which names its target by
 *                  the target's user_data, and whose own user_data names
 *                  the target's record and generation
 *
 * Kind 0 is never issued, so a zeroed completion matches nothing. A
 * generation is 38 bits, compared for equality only, and advanced each
 * time its record is freed: a completion of an earlier operation of the
 * same index matches nothing.
 *
 * The life of a record (design.md, section 2):
 *
 *   FREE --alloc--> STAGED --its SQE taken by the ring--> IN_FLIGHT
 *   IN_FLIGHT --cancel staged--> CANCELLING --cancel's completion--> IN_FLIGHT
 *   IN_FLIGHT or CANCELLING --last completion--> DONE --free--> FREE (generation + 1)
 *   STAGED --free--> FREE   (its SQE never reached the ring)
 *   IN_FLIGHT or CANCELLING --abandon--> ABANDONED, never freed
 *
 * A cancel's own completion is one more completion due on its target's
 * record, so the record is freed only once both have come, and a cancel
 * can find nothing but its own target, under its own generation. One
 * cancel of a record is in flight at a time.
 *
 * How many completions an operation makes is stated by the module that
 * makes it, as its shape:
 *
 *   LIO_OP_ONCE       one completion, which may have neither F_MORE nor
 *                     F_NOTIF
 *   LIO_OP_MULTISHOT  as many as the kernel says: each with F_MORE says
 *                     another follows, and the first without it is the
 *                     last; F_NOTIF never
 *   LIO_OP_ZEROCOPY   the result, then, when the result has F_MORE, its
 *                     notification, which has F_NOTIF and not F_MORE
 *
 * The checks. A completion is taken only when it names a record in
 * flight, by kind, index and generation, that has a completion of that
 * kind due; with flags its shape may have; and with a result that is a
 * count no larger than the length its record asked, or an errno of the
 * kernel's range, -4095 to -1. Anything else means the loop's state, or
 * the kernel, can be trusted no more: lio_ops_complete stops the program
 * with lc_panic, naming the case. lio_ops_check gives the case without
 * stopping, for the tests and for V.1.
 *
 * The table is pure: it makes no system call and reads no clock, so that
 * a model, as V.1's, can drive it alone. Only the thread that runs the
 * loop reads or writes it.
 */

#ifndef LIGHTIO_SRC_OPS_H
#define LIGHTIO_SRC_OPS_H

#include <lightc/types.h>
#include "lightio_kernel.h"

/* The widths of user_data's fields (design.md, section 5) */
#define LIO_OPS_INDEX_BITS      24
#define LIO_OPS_GENERATION_BITS 38
#define LIO_OPS_KIND_SHIFT      62
#define LIO_OPS_INDEX_MASK      ((1ULL << LIO_OPS_INDEX_BITS) - 1)
#define LIO_OPS_GENERATION_MASK ((1ULL << LIO_OPS_GENERATION_BITS) - 1)
_Static_assert(LIO_OPS_INDEX_BITS + LIO_OPS_GENERATION_BITS == LIO_OPS_KIND_SHIFT, "user_data's fields fill 64 bits");

/* The records of the 0.1.x loop's table (src/lightio.c): its 1,024
 * slots, an operation each, and its own operations, with room to spare.
 * A run of lio_run sizes its table from its options instead (A.10,
 * src/task.c). */
#define LIO_OPS_CAPACITY 1032

/* A.10: the most records any table may hold, as an index must fit its
 * bits of user_data. A run's own bound is lower (src/task.c). */
#define LIO_OPS_MAX (1u << LIO_OPS_INDEX_BITS)
_Static_assert(LIO_OPS_CAPACITY <= LIO_OPS_MAX, "an index must fit its bits of user_data");

/* The largest errno the kernel gives, as -4095 to -1 in a result */
#define LIO_OPS_ERRNO_MAX 4095

/* What a user_data's top two bits say */
typedef enum {
    LIO_OP_NONE   = 0,   /* never issued */
    LIO_OP_TASK   = 1,
    LIO_OP_LOOP   = 2,
    LIO_OP_CANCEL = 3,
} lio_op_kind;

/* How many completions an operation makes, as above */
typedef enum {
    LIO_OP_ONCE      = 0,
    LIO_OP_MULTISHOT = 1,
    LIO_OP_ZEROCOPY  = 2,
} lio_op_shape;

/* Where a record stands, as above */
typedef enum {
    LIO_OP_FREE       = 0,
    LIO_OP_STAGED     = 1,
    LIO_OP_IN_FLIGHT  = 2,
    LIO_OP_CANCELLING = 3,
    LIO_OP_DONE       = 4,
    LIO_OP_ABANDONED  = 5,
} lio_op_state;

/* One record. due counts the operation's own completions still due: 1
 * for LIO_OP_ONCE and LIO_OP_MULTISHOT until the last, 2 then 1 for
 * LIO_OP_ZEROCOPY; cancels the cancel's, 0 or 1. result is the last of
 * the operation's own completions' results, notifications aside. next
 * links the free list, while the record is FREE. */
typedef struct {
    uint64_t generation;
    int64_t  deadline;
    int32_t  result;
    uint32_t owner;
    uint32_t asked;
    uint32_t next;
    uint8_t  state;
    uint8_t  kind;
    uint8_t  shape;
    uint8_t  opcode;
    uint8_t  due;
    uint8_t  cancels;
} lio_op;

/* The table: capacity records, of which those FREE are on a list in the
 * order they were freed, the first taken first, linked through next from
 * free_head to free_tail (LIO_OPS_NIL when empty). live counts the records
 * STAGED, IN_FLIGHT, CANCELLING or DONE, and abandoned those ABANDONED.
 *
 * A.10: the records are an array of the loop's own allocation, which the
 * loop gives lio_ops_init, sized as the loop needs: the 0.1.x loop's
 * LIO_OPS_CAPACITY, in its struct; a run's, from its max_tasks, at the end
 * of its own (src/task.c). Each loop holds a _Static_assert on where its
 * records live (design.md, invariant 2.2): never on a task's stack, nor
 * anywhere but the loop's own allocation. */
#define LIO_OPS_NIL UINT32_MAX
typedef struct {
    uint32_t capacity;
    uint32_t free_head, free_tail;
    uint32_t live;
    uint32_t abandoned;
    lio_op  *records;
} lio_ops;

/* What a module asks for as it allocates a record: its kind, LIO_OP_TASK
 * or LIO_OP_LOOP; its owner, a task's (a slot's) index or the loop's own
 * operation it is; the opcode; its shape; the largest count its result
 * may give, as the length it asks for (for an accept, whose result is an
 * fd, INT32_MAX; for a timeout, 0); and its deadline on the monotonic
 * clock, in ns, or INT64_MAX for none. */
typedef struct {
    lio_op_kind  kind;
    uint32_t     owner;
    uint8_t      opcode;
    lio_op_shape shape;
    uint32_t     asked;
    int64_t      deadline;
} lio_op_ask;

/* A completion the table took: the record's index, kind and owner; whether
 * it is the cancel's; its result and flags; and whether it was the last
 * the record had due, which leaves the record DONE, its operation's
 * result in it, for the owner to take and then free. */
typedef struct {
    uint32_t    index;
    lio_op_kind kind;
    uint32_t    owner;
    bool        cancel;
    int32_t     result;
    uint32_t    flags;
    bool        last;
} lio_op_event;

/* Why a completion matches nothing, as lio_ops_check says */
typedef enum {
    LIO_OPS_OK = 0,
    LIO_OPS_NO_KIND,        /* kind 0 */
    LIO_OPS_BEYOND,         /* an index past the table */
    LIO_OPS_STALE,          /* a generation not the record's */
    LIO_OPS_NOT_IN_FLIGHT,  /* a record not in flight */
    LIO_OPS_NOT_DUE,        /* no completion of that kind due: a cancel's with no cancel in flight, or the
                             * operation's once it has made its last */
    LIO_OPS_WRONG_KIND,     /* an operation's completion of the other kind than its record's */
    LIO_OPS_FLAGS,          /* a flag its shape may not have */
    LIO_OPS_TOO_LONG,       /* a count larger than its record asked */
    LIO_OPS_NOT_ERRNO,      /* a negative result below -4095 */
} lio_ops_refusal;

/* The text lc_panic says for a refusal */
const char *lio_ops_refusal_text(lio_ops_refusal refusal);

/* Make the table empty, of the capacity records at `records`, 1 to
 * LIO_OPS_MAX, each of generation 0, all on the free list in the order of
 * their indexes. A capacity out of that range, or no records, stops the
 * program. */
void lio_ops_init(lio_ops *ops, lio_op *records, uint32_t capacity);

/* Take the first free record for the operation `ask` describes: STAGED,
 * with one completion due for LIO_OP_ONCE and LIO_OP_MULTISHOT, two for
 * LIO_OP_ZEROCOPY. Its index, or LIO_OPS_NIL when none is free. A kind
 * but LIO_OP_TASK or LIO_OP_LOOP, or a shape not listed, stops the program. */
uint32_t lio_ops_alloc(lio_ops *ops, const lio_op_ask *ask);

/* The user_data of the record at index, as its SQE carries it: the one
 * place it is written. */
uint64_t lio_ops_user_data(const lio_ops *ops, uint32_t index);

/* The record's SQE is on the ring: STAGED to IN_FLIGHT. */
void lio_ops_submitted(lio_ops *ops, uint32_t index);

/* The user_data of a cancel of the record at index, which must be
 * IN_FLIGHT; its SQE names the target by lio_ops_user_data. */
uint64_t lio_ops_cancel_user_data(const lio_ops *ops, uint32_t index);

/* The cancel's SQE is on the ring: IN_FLIGHT to CANCELLING, its
 * completion one more due. */
void lio_ops_cancelled(lio_ops *ops, uint32_t index);

/* Whether the completion `cqe` matches a record, as the comment at the
 * top says, and why not. */
lio_ops_refusal lio_ops_check(const lio_ops *ops, const lio_uring_cqe *cqe);

/* Take a completion: checked as lio_ops_check checks it, with lc_panic on
 * a refusal, and counted on its record. */
lio_op_event lio_ops_complete(lio_ops *ops, const lio_uring_cqe *cqe);

/* Free the record at index, which must be DONE, or STAGED (its SQE never
 * reached the ring): its generation advances, and it goes last on the
 * free list. Anything else stops the program. */
void lio_ops_free(lio_ops *ops, uint32_t index);

/* Mark every record IN_FLIGHT or CANCELLING ABANDONED, as when its last
 * completion can never be confirmed: it is never freed. How many were. */
uint32_t lio_ops_abandon(lio_ops *ops);

/* The record at index, to read; or a panic for one past the table. */
const lio_op *lio_ops_record(const lio_ops *ops, uint32_t index);

/* Its deadline, as the loop gives it once known. */
void lio_ops_set_deadline(lio_ops *ops, uint32_t index, int64_t deadline);

/* The completions the record at index has due, its own and a cancel's */
uint32_t lio_ops_due(const lio_ops *ops, uint32_t index);

/* Whether any record is STAGED, IN_FLIGHT, CANCELLING or DONE */
bool lio_ops_busy(const lio_ops *ops);

/* lightio.c's, for its tests: the table of operations of a loop, to read
 * from the loop's own thread, as from inside its ring's enter */
struct lio_loop;
const lio_ops *lio_loop_table(const struct lio_loop *loop);

/* The parts of a user_data */
lio_op_kind lio_ops_kind_of(uint64_t user_data);
uint32_t lio_ops_index_of(uint64_t user_data);
uint64_t lio_ops_generation_of(uint64_t user_data);

#endif /* LIGHTIO_SRC_OPS_H */
