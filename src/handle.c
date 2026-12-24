/*
 * handle.c — the table of handles of lio_run, and lio_adopt, lio_release
 * and lio_close: src/handle.h says what the table holds, and the life of
 * an index; <lightio/lightio.h> what each public call does.
 */

#include "handle.h"
#include <lightc/assert.h>
#include <lightc/heap.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include "ops.h"
#include "task.h"

#define LIO_HANDLE_OUTSIDE(name) name ": not called from a task of a running loop: handles are used from " \
                                      "inside the tasks of lio_run, on its thread, while it runs"

/* ========================================================================
 * Generations and handles
 * ======================================================================== */

static uint64_t lio_handle_mix(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

/* The generation an index starts at, the first time it is taken: from the
 * loop's random value and the index, so that a handle of another loop, or
 * of an earlier run, matches with odds of 2^-40; never 0 */
static uint64_t lio_generation_first(const lio_handles *t, uint32_t index) {
    uint64_t g = lio_handle_mix(t->seed ^ lio_handle_mix((uint64_t)index + 1)) & LIO_HANDLE_GENERATION_MASK;
    return g != 0 ? g : 1;
}

/* The next generation of an index, as it leaves OPEN: never 0, so that no
 * handle of a zero generation, the all-zero one among them, is issued */
static uint64_t lio_generation_next(uint64_t g) {
    g = (g + 1) & LIO_HANDLE_GENERATION_MASK;
    return g != 0 ? g : 1;
}

static lio_handle lio_handle_bits(const lio_handles *t, uint32_t index) {
    return (lio_handle){ t->slots[index].generation << LIO_HANDLE_INDEX_BITS | (uint64_t)index };
}

bool lio_handles_find(const lio_handles *t, lio_handle handle, uint32_t *index) {
    uint64_t at = handle.bits & LIO_HANDLE_INDEX_MASK;
    uint64_t generation = handle.bits >> LIO_HANDLE_INDEX_BITS;
    if (at >= t->used) return false;
    const lio_handle_slot *s = &t->slots[at];
    if (s->state != LIO_HANDLE_OPEN || s->generation != generation) return false;
    *index = (uint32_t)at;
    return true;
}

/* ========================================================================
 * The map of fds: open addressing, linear probes, removal by backward
 * shift; at most half full, as it has twice the table's places
 * ======================================================================== */

static uint32_t lio_map_home(const lio_handles *t, int32_t fd) {
    return (uint32_t)lio_handle_mix((uint64_t)(uint32_t)fd ^ t->seed) & t->map_mask;
}

/* The index that holds fd, or LIO_HANDLE_NIL */
static uint32_t lio_map_find(const lio_handles *t, int32_t fd) {
    for (uint32_t at = lio_map_home(t, fd);; at = (at + 1) & t->map_mask) {
        uint32_t entry = t->map[at];
        if (entry == 0) return LIO_HANDLE_NIL;
        if (t->slots[entry - 1].fd == fd) return entry - 1;
    }
}

static void lio_map_add(lio_handles *t, int32_t fd, uint32_t index) {
    uint32_t at = lio_map_home(t, fd);
    while (t->map[at] != 0) at = (at + 1) & t->map_mask;
    t->map[at] = index + 1;
}

static void lio_map_remove(lio_handles *t, int32_t fd) {
    uint32_t hole = lio_map_home(t, fd);
    for (;; hole = (hole + 1) & t->map_mask) {
        if (t->map[hole] == 0) lc_panic("lightio: a handle's fd is not in the table's map of fds");
        if (t->slots[t->map[hole] - 1].fd == fd) break;
    }
    /* Each entry after the hole, up to the next empty place, that may stand
     * in the hole, as its home is not between the hole and it, moves in */
    for (uint32_t next = (hole + 1) & t->map_mask; t->map[next] != 0; next = (next + 1) & t->map_mask) {
        uint32_t home = lio_map_home(t, t->slots[t->map[next] - 1].fd);
        if (((next - home) & t->map_mask) >= ((next - hole) & t->map_mask)) {
            t->map[hole] = t->map[next];
            hole = next;
        }
    }
    t->map[hole] = 0;
}

/* ========================================================================
 * Indexes
 * ======================================================================== */

/* An index for a new handle: the oldest freed, else one never taken; or
 * LIO_HANDLE_NIL at the table's capacity */
static uint32_t lio_index_take(lio_handles *t) {
    uint32_t index = t->free_head;
    if (index != LIO_HANDLE_NIL) {
        t->free_head = t->slots[index].next;
        if (t->free_head == LIO_HANDLE_NIL) t->free_tail = LIO_HANDLE_NIL;
        return index;
    }
    if (t->used >= t->capacity) return LIO_HANDLE_NIL;
    index = t->used++;
    t->slots[index] = (lio_handle_slot){ .generation = lio_generation_first(t, index), .fd = -1,
                                         .first = LIO_HANDLE_NIL, .next = LIO_HANDLE_NIL };
    return index;
}

/* The index, whose fd is closed or given back, and out of the map, is
 * FREE, and last on the free list: only now may it be taken again (4.4) */
static void lio_index_free(lio_handles *t, uint32_t index) {
    lio_handle_slot *s = &t->slots[index];
    s->state = LIO_HANDLE_FREE;
    s->fd = -1;
    s->next = LIO_HANDLE_NIL;
    if (t->free_tail == LIO_HANDLE_NIL) t->free_head = index;
    else t->slots[t->free_tail].next = index;
    t->free_tail = index;
}

/* Close the fd of the index, through the ring's seam, which no operation
 * names any more, and free the index */
static void lio_index_close(lio_handles *t, uint32_t index) {
    lio_handle_slot *s = &t->slots[index];
    if (s->ops != 0) lc_panic("lightio: a handle's fd would be closed while an operation still names it");
    int32_t fd = s->fd;
    lio_map_remove(t, fd);
    lio_index_free(t, index);
    lio_ring_close_file(t->ring, fd);
    t->counts.fds_closed++;
}

/* ========================================================================
 * The table's life
 * ======================================================================== */

/* The loop's random value, from its ring's random source: 0, or the errno
 * it gives, as getrandom's; a count larger than asked stops the program,
 * as the kernel's answer could be trusted no more */
int32_t lio_handles_random(const lio_ring *ring, uint64_t *random) {
    uint8_t bytes[sizeof *random];
    size_t have = 0;
    for (uint32_t tries = 0; have < sizeof bytes; tries++) {
        if (tries == 16) return LC_ERR_AGAIN;
        lc_sysret got = lio_ring_random(ring, bytes + have, sizeof bytes - have);
        if (got == -LC_ERR_INTR) continue;
        if (got < 0) return (int32_t)-got;
        if ((uint64_t)got > sizeof bytes - have) lc_panic("lightio: getrandom gave more bytes than were asked");
        have += (size_t)got;
    }
    lc_bytes_copy(random, bytes, sizeof bytes);
    return 0;
}

static void lio_handles_free_arrays(lio_handles *t) {
    void *arrays[] = { t->slots, t->map, t->on, t->next_on, t->prev_on };
    for (size_t i = 0; i < sizeof arrays / sizeof arrays[0]; i++)
        if (arrays[i] != NULL) lc_heap_free(arrays[i]);
    t->slots = NULL;
    t->map = t->on = t->next_on = t->prev_on = NULL;
}

static void *lio_allocate(size_t count, size_t size) {
    size_t bytes;
    if (__builtin_mul_overflow(count, size, &bytes)) return NULL;
    lc_result_ptr made = lc_heap_allocate(bytes);
    return lc_ptr_is_ok(made) ? made.value : NULL;
}

int32_t lio_handles_init(lio_handles *t, const lio_ring *ring, uint32_t capacity, uint32_t records,
                         uint64_t random) {
    lc_bytes_fill(t, 0, sizeof *t);
    if (capacity == 0 || capacity > LIO_MAX_HANDLES_LIMIT || records == 0) return LC_ERR_INVAL;
    t->ring = ring;
    t->own_fd = -1;   /* A.9: set by the run once it has its eventfd */
    t->capacity = capacity;
    t->records = records;
    t->free_head = t->free_tail = LIO_HANDLE_NIL;
    /* Mixed with a constant of its own, as the run's cookie mixes the same
     * draw with others: neither is the other */
    t->seed = lio_handle_mix(random ^ 0x68616E646C657321ULL);

    uint32_t places = 16;
    while (places < 2 * capacity) places *= 2;
    t->map_mask = places - 1;
    t->slots = lio_allocate(capacity, sizeof(lio_handle_slot));
    t->map = lio_allocate(places, sizeof(uint32_t));
    t->on = lio_allocate(records, sizeof(uint32_t));
    t->next_on = lio_allocate(records, sizeof(uint32_t));
    t->prev_on = lio_allocate(records, sizeof(uint32_t));
    if (!t->slots || !t->map || !t->on || !t->next_on || !t->prev_on) {
        lio_handles_free_arrays(t);
        return LC_ERR_NOMEM;
    }
    lc_bytes_fill(t->map, 0, (size_t)places * sizeof(uint32_t));
    for (uint32_t r = 0; r < records; r++) t->on[r] = t->next_on[r] = t->prev_on[r] = LIO_HANDLE_NIL;
    return 0;
}

void lio_handles_end(lio_handles *t) {
    for (uint32_t i = 0; i < t->used; i++) {
        lio_handle_slot *s = &t->slots[i];
        if (s->state == LIO_HANDLE_FREE) continue;
        if (s->ops != 0) {
            t->counts.leaked++;   /* the kernel may still use it: never closed (rule 2) */
            continue;
        }
        if (s->state == LIO_HANDLE_OPEN) t->open--;
        else t->closing--;
        lio_index_close(t, i);
    }
    lio_handles_free_arrays(t);
}

/* ========================================================================
 * Operations on handles
 * ======================================================================== */

static void lio_record_check(const lio_handles *t, uint32_t record) {
    if (record >= t->records) lc_panic("lightio: a record past the table of operations, for the table of handles");
}

void lio_handles_attach(lio_handles *t, uint32_t index, uint32_t record) {
    lio_record_check(t, record);
    lio_handle_slot *s = &t->slots[index];
    if (s->state != LIO_HANDLE_OPEN || t->on[record] != LIO_HANDLE_NIL)
        lc_panic("lightio: an operation attached to a handle that is not open, or attached twice");
    t->on[record] = index;
    t->prev_on[record] = LIO_HANDLE_NIL;
    t->next_on[record] = s->first;
    if (s->first != LIO_HANDLE_NIL) t->prev_on[s->first] = record;
    s->first = record;
    s->ops++;
}

void lio_handles_reaped(lio_handles *t, uint32_t record) {
    lio_record_check(t, record);
    uint32_t index = t->on[record];
    if (index == LIO_HANDLE_NIL) return;
    lio_handle_slot *s = &t->slots[index];
    if (t->prev_on[record] != LIO_HANDLE_NIL) t->next_on[t->prev_on[record]] = t->next_on[record];
    else s->first = t->next_on[record];
    if (t->next_on[record] != LIO_HANDLE_NIL) t->prev_on[t->next_on[record]] = t->prev_on[record];
    t->on[record] = t->next_on[record] = t->prev_on[record] = LIO_HANDLE_NIL;
    s->ops--;
    /* The last operation on a closing handle: its fd is closed now, once
     * its last completion has been reaped, and not before (2.5) */
    if (s->state == LIO_HANDLE_CLOSING && s->ops == 0) {
        t->closing--;
        lio_index_close(t, index);
    }
}

lio_handle_counts lio_handles_counts_now(void) {
    return lio_run_handles(LIO_HANDLE_OUTSIDE("lio_handles_counts_now"))->counts;
}

/* ========================================================================
 * Public API
 * ======================================================================== */

lio_handle_result lio_adopt(int32_t fd) {
    lio_handles *t = lio_run_handles(LIO_HANDLE_OUTSIDE("lio_adopt"));
    if (fd < 0) return (lio_handle_result){ .error = LC_ERR_BADF };
    /* An fd the process has open: its flags are read, and kept as they are */
    lc_sysret flags = lc_kernel_fcntl(fd, F_GETFD, 0);
    if (flags < 0) return (lio_handle_result){ .error = (int32_t)-flags };
    /* One handle an fd: not one the loop holds already, nor its ring's,
     * nor, A.9, its eventfd, which a stop may write until the run closes it */
    if (fd == t->ring->fd || fd == t->own_fd || lio_map_find(t, fd) != LIO_HANDLE_NIL)
        return (lio_handle_result){ .error = LC_ERR_EXIST };
    uint32_t index = lio_index_take(t);
    if (index == LIO_HANDLE_NIL) {
        t->counts.met_cap++;
        return (lio_handle_result){ .error = LC_ERR_MFILE };
    }
    lio_handle_slot *s = &t->slots[index];
    s->fd = fd;
    s->state = LIO_HANDLE_OPEN;
    s->ops = 0;
    s->first = LIO_HANDLE_NIL;
    lio_map_add(t, fd, index);
    t->open++;
    t->counts.adopted++;
    return (lio_handle_result){ .value = lio_handle_bits(t, index) };
}

lc_result lio_release(lio_handle handle) {
    lio_handles *t = lio_run_handles(LIO_HANDLE_OUTSIDE("lio_release"));
    uint32_t index;
    if (!lio_handles_find(t, handle, &index)) return lc_err(LC_ERR_BADF);
    lio_handle_slot *s = &t->slots[index];
    if (s->ops != 0) return lc_err(LC_ERR_BUSY);
    int32_t fd = s->fd;
    s->generation = lio_generation_next(s->generation);
    lio_map_remove(t, fd);
    lio_index_free(t, index);
    t->open--;
    t->counts.released++;
    return lc_ok(fd);
}

lc_result lio_close(lio_handle handle) {
    lio_handles *t = lio_run_handles(LIO_HANDLE_OUTSIDE("lio_close"));
    uint32_t index;
    if (!lio_handles_find(t, handle, &index)) return lc_err(LC_ERR_BADF);
    lio_handle_slot *s = &t->slots[index];
    /* Every later use of the handle is LC_ERR_BADF from now */
    s->generation = lio_generation_next(s->generation);
    t->open--;
    t->counts.closed++;
    if (s->ops == 0) {
        lio_index_close(t, index);
        return lc_ok(0);
    }
    /* Operations name its fd: the wait of each is ended, its cancel staged
     * by the pass, and the fd is closed once the last completion of the
     * last of them has been reaped */
    s->state = LIO_HANDLE_CLOSING;
    t->closing++;
    t->counts.deferred++;
    for (uint32_t r = s->first; r != LIO_HANDLE_NIL; r = t->next_on[r])
        if (lio_run_close_op(r)) t->counts.cancels++;
    return lc_ok(0);
}
