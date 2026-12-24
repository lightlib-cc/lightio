/*
 * handle.h — the table of handles of lio_run (A.8), private to the library
 * and its tests.
 *
 * A socket or a file of a run is a lio_handle (<lightio/lightio.h>): 64
 * bits, a 24-bit index into the run's table of handles, in bits 0 to 23,
 * and a 40-bit generation, in bits 24 to 63 (design.md, section 5). A call
 * that takes a handle acts only when its index is one the table has issued,
 * its generation is the index's own, and the index is open; anything else,
 * a stale, closed, released, zeroed or forged handle, or one of another
 * loop, gives LC_ERR_BADF and touches nothing (invariant 4.2).
 *
 * Generations. Each index's generation starts at a value of its own, drawn
 * from one random value of the loop's (the ring's random source, getrandom
 * on Linux, the seed's in V.1's simulated kernel), so that a handle of
 * another loop, or of an earlier run, is refused but with odds of 2^-40
 * (4.3); the run fails with getrandom's errno where it is refused. It
 * advances as the index is closed or released, never to 0, so that the
 * all-zero handle is never issued (4.4).
 *
 * The life of an index:
 *
 *   FREE --adopt--> OPEN --release, or close with nothing in flight--> FREE
 *   OPEN --close with operations in flight--> CLOSING
 *   CLOSING --the last completion of the last of them reaped--> FREE
 *
 * Its generation advances as it leaves OPEN, so that every later use of the
 * handle is LC_ERR_BADF at once; the index is taken again only once FREE,
 * once its fd is closed or released (4.4). A close does not wait: it
 * cancels each operation in flight on the handle, and the loop closes the
 * fd, through the ring's seam (lio_ring_close_file), once the last
 * completion naming it has been reaped, so that an fd number never reaches
 * a new file while an operation still names it (2.5). A close ends each
 * wait as a deadline does, through the run's one list of cancels (task.c's
 * lio_run_close_op): a wait whose operation the cancel cut gives
 * LC_ERR_BADF; one that completed on its own gives the kernel's result,
 * and one a deadline or a cancel of its scope had ended first keeps that
 * reason (design.md, invariant 5.3).
 *
 * Operations on a handle. A module (N.3, F.2, O.1; in this release the
 * tests) gives lio_task_wait_op the handle (task.h's lio_task_op,
 * on_handle), and the run stages the operation on the handle's fd, as the
 * calling task's one operation, and attaches its record to the handle:
 * each handle keeps a list of the records in flight on it, linked through
 * arrays of the table's, by the record's index, so that a close finds each
 * to cancel, a release refuses while there is one (LC_ERR_BUSY), and the
 * run tells the table as each record's last completion is reaped
 * (lio_handles_reaped). Nothing scans: a close walks the handle's own
 * records, and a pass looks at nothing of the table's but the records it
 * reaps.
 *
 * Each fd is held once: a map from fd to index, sized to the table,
 * refuses an fd the loop holds already, open or closing, and the ring's
 * own (LC_ERR_EXIST), so that two handles never name one fd, of which the
 * close of one would leave the other naming whatever file next takes the
 * number. Only the thread that runs the loop reads or writes the table.
 */

#ifndef LIGHTIO_SRC_HANDLE_H
#define LIGHTIO_SRC_HANDLE_H

#include <lightio/lightio.h>
#include "ring.h"

/* The widths of a handle's fields (design.md, section 5) */
#define LIO_HANDLE_INDEX_BITS      24
#define LIO_HANDLE_GENERATION_BITS 40
#define LIO_HANDLE_INDEX_MASK      ((1ULL << LIO_HANDLE_INDEX_BITS) - 1)
#define LIO_HANDLE_GENERATION_MASK ((1ULL << LIO_HANDLE_GENERATION_BITS) - 1)
_Static_assert(LIO_HANDLE_INDEX_BITS + LIO_HANDLE_GENERATION_BITS == 64, "a handle's fields fill 64 bits");
_Static_assert(LIO_MAX_HANDLES_LIMIT <= LIO_HANDLE_INDEX_MASK, "every index fits its bits, and one is left over");

/* Where an index stands */
typedef enum {
    LIO_HANDLE_FREE    = 0,
    LIO_HANDLE_OPEN    = 1,
    LIO_HANDLE_CLOSING = 2,
} lio_handle_state;

/* One index of the table. generation is its current one, never 0, once
 * the index has been taken; ops counts the records in flight on it, first
 * the first of them (linked through the table's next_on), and next the
 * free list while FREE. */
typedef struct {
    uint64_t generation;
    int32_t  fd;
    uint32_t ops;
    uint32_t first;
    uint32_t next;
    uint8_t  state;
} lio_handle_slot;

/* What the table has done, for the tests and V.1 */
typedef struct {
    uint64_t adopted;     /* handles issued */
    uint64_t released;    /* fds given back */
    uint64_t closed;      /* lio_close's that took a handle */
    uint64_t fds_closed;  /* fds the loop closed: at a close, at the last reap after one, or as the run ended */
    uint64_t deferred;    /* closes that waited for operations in flight */
    uint64_t cancels;     /* waits a close ended, each with a cancel for the pass to stage */
    uint64_t met_cap;     /* adopts given LC_ERR_MFILE */
    uint64_t leaked;      /* fds left open as the run ended, an operation still naming them (rule 2) */
} lio_handle_counts;

#define LIO_HANDLE_NIL UINT32_MAX

/* The table, in the run's loop. capacity is max_handles; the indexes below
 * `used` have been taken at least once, and those FREE among them are on
 * the free list, oldest first. map is the fd's map, map_mask + 1 places,
 * each an index + 1, or 0 for none. on, next_on and prev_on are by the
 * index of a record of the run's table of operations, records of them: the
 * handle the record is in flight on, or LIO_HANDLE_NIL, and its neighbours
 * on that handle's list. */
typedef struct lio_handles {
    lio_handle_slot *slots;
    uint32_t        *map;
    uint32_t        *on;
    uint32_t        *next_on;
    uint32_t        *prev_on;
    const lio_ring  *ring;
    uint64_t         seed;
    uint32_t         capacity, used, free_head, free_tail;
    uint32_t         records;
    uint32_t         map_mask;
    uint32_t         open, closing;
    lio_handle_counts counts;
    /* A.9: the loop's own eventfd, the wake of its stopper, which lio_adopt
     * refuses as it does the ring's fd; -1 for none */
    int32_t          own_fd;
} lio_handles;

/* The run's one draw of its ring's random source (getrandom on Linux, the
 * seed's in V.1's simulated kernel): 8 bytes, asked again after a short
 * count. 0; or the errno of the source, as getrandom's, with which the
 * run fails (4.3). The run's cookie (task.c) and the table's generations
 * are both made from it, each mixed its own way: one draw, so that a
 * simulated kernel's seeds give the runs they gave before A.8. */
int32_t lio_handles_random(const lio_ring *ring, uint64_t *random);

/* Make the table of a run: capacity handles, max_handles of its options,
 * for a table of operations of `records` records, its fds closed through
 * `ring`, its generations from `random`, the run's draw. 0; or
 * LC_ERR_NOMEM, or LC_ERR_INVAL, with nothing kept. */
int32_t lio_handles_init(lio_handles *table, const lio_ring *ring, uint32_t capacity, uint32_t records,
                         uint64_t random);

/* As the run ends: close the fd of each handle still open or closing that
 * no operation names, and leave open, counted, any that one does, as
 * rule 2 asks of what the kernel may still use; then free the table. */
void lio_handles_end(lio_handles *table);

/* Whether `handle` is open in the table: its index then in *index. */
bool lio_handles_find(const lio_handles *table, lio_handle handle, uint32_t *index);

/* The record `record`, the calling task's one operation, just staged on
 * the fd of the open handle at index: on its list from now on. */
void lio_handles_attach(lio_handles *table, uint32_t index, uint32_t record);

/* The record's last completion is reaped: off its handle's list, if it
 * is on one, and, when the handle is closing and it was its last, the
 * handle's fd closed and its index freed. The run calls it for each record
 * whose last completion it reaps. */
void lio_handles_reaped(lio_handles *table, uint32_t record);

/* The running loop's counts of its handles: from inside a task */
lio_handle_counts lio_handles_counts_now(void);

#endif /* LIGHTIO_SRC_HANDLE_H */
