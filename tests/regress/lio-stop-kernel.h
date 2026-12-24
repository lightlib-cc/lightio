/*
 * lio-stop-kernel.h — a kernel of the tests' own under the ring's seam, for
 * lio_run with a stopper (A.9), where io_uring is not there: the regress
 * programs lio-1 and lio-5 run their cases of lio_run on it as on Linux,
 * and tests/test_stop.c its own.
 *
 * It sets up a ring of the sizes it is asked for, in anonymous memory,
 * with Linux 6.12's layout of the queues; takes the restrictions and the
 * enable, refusing every register call once enabled, as Linux does a
 * restricted ring; and takes reads of real fds and their cancels. A read
 * completes as Linux's of a pollable fd does: as soon as its fd is
 * readable, by a read(2) of the fd into the read's buffer, the count or
 * -errno its completion; -EBADF for an fd not open. An enter that waits
 * waits in ppoll(2) on the fds of the reads it holds, until one is
 * readable, until its timeout (IORING_ENTER_EXT_ARG), giving -ETIME, or
 * until a signal's handler interrupts it, giving -EINTR, as Linux's wait
 * does. So the run's eventfd, which lio_stop writes from another thread
 * or a signal handler, wakes a run that waits on it, with real threads
 * and real signals, as on Linux. A cancel finds the read it names, cuts
 * it, -ECANCELED, and completes itself, 0; or -ENOENT.
 *
 * Each ring is a slot of sk_rings, by its fd, SK_FD_BASE and up, none of
 * the process's fds, so that runs on several threads at once each have
 * their own. sk_enter_hook, when set, is called at each enter of any ring,
 * with the enter's min_complete, before it takes what is offered, as a
 * signal handler that interrupts the run's thread in its enter would run; sk_read_error, when not 0, is the
 * result the next read takes at once, instead of its fd's. A completion
 * that would not fit in the completion queue panics: the ring was sized
 * for less than the run has in flight (A.10). The clock, the
 * random bytes and the eventfd's calls are Linux's own (the table names
 * none of them).
 */

#ifndef LIGHTIO_TESTS_REGRESS_LIO_STOP_KERNEL_H
#define LIGHTIO_TESTS_REGRESS_LIO_STOP_KERNEL_H

#include "../../src/ring.h"
#include "../../src/task.h"
#include <lightc/assert.h>
#include <lightc/memory.h>
#include <lightc/event.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/time.h>
#include <stdatomic.h>

#define SK_RINGS   8
#define SK_FD_BASE 900          /* the rings' fds: none of the process's */
#define SK_HELD    64

typedef struct {
    uint64_t user_data;
    int32_t  fd;
    uint64_t addr;
    uint32_t len;
} sk_read;

typedef struct {
    _Atomic(int32_t) used;
    uint8_t       *queues;
    lio_uring_sqe *sqes;
    uint32_t       sq, cq;
    bool           enabled;
    sk_read        held[SK_HELD];
    uint32_t       held_count;
    uint64_t       enters, waits, reads, cancels;
} sk_ring;

static sk_ring sk_rings[SK_RINGS];
static void (*sk_enter_hook)(uint32_t min_complete);
static _Atomic(int32_t) sk_read_error;

static sk_ring *sk_ring_of(int32_t fd) {
    uint32_t i = (uint32_t)(fd - SK_FD_BASE);
    if (fd < SK_FD_BASE || i >= SK_RINGS || !atomic_load(&sk_rings[i].used))
        lc_panic("lio-stop-kernel: a call on a ring it never set up");
    return &sk_rings[i];
}

static uint32_t *sk_word(sk_ring *r, uint32_t offset) {
    return (uint32_t *)(r->queues + offset);
}

static lc_sysret sk_setup(uint32_t entries, lio_uring_params *params) {
    for (uint32_t i = 0; i < SK_RINGS; i++) {
        int32_t free = 0;
        if (!atomic_compare_exchange_strong(&sk_rings[i].used, &free, 1)) continue;
        sk_ring *r = &sk_rings[i];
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
        r->sq = entries;
        r->cq = cq;
        r->enabled = false;
        r->held_count = 0;
        r->queues = NULL;
        r->sqes = NULL;
        return SK_FD_BASE + (int32_t)i;
    }
    return -LC_ERR_MFILE;
}

static lc_result_ptr sk_map(int32_t fd, size_t length, uint64_t offset) {
    sk_ring *r = sk_ring_of(fd);
    void *at = lc_kernel_map_memory(NULL, length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (at == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    if (offset == LIO_IORING_OFF_SQES) {
        r->sqes = at;
    } else {
        r->queues = at;
        *sk_word(r, 16) = r->sq - 1;
        *sk_word(r, 20) = r->cq - 1;
        *sk_word(r, 24) = r->sq;
        *sk_word(r, 28) = r->cq;
    }
    return lc_ok_ptr(at);
}

static void sk_unmap(void *address, size_t length) {
    (void)lc_kernel_unmap_memory(address, length);
}

static void sk_close(int32_t fd) {
    sk_ring *r = sk_ring_of(fd);
    atomic_store(&r->used, 0);
}

static lc_sysret sk_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)arg;
    (void)nr_args;
    sk_ring *r = sk_ring_of(fd);
    if (r->enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) r->enabled = true;
    return 0;
}

static void sk_post(sk_ring *r, uint64_t user_data, int32_t res) {
    uint32_t tail = *sk_word(r, 12);
    if (tail - __atomic_load_n(sk_word(r, 8), __ATOMIC_ACQUIRE) >= r->cq)
        lc_panic("lio-stop-kernel: a completion past the end of the completion queue: the ring is too small for "
                 "what the run has in flight");
    lio_uring_cqe *cqes = (lio_uring_cqe *)(r->queues + 64);
    cqes[tail & (r->cq - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(sk_word(r, 12), tail + 1, __ATOMIC_RELEASE);
}

static bool sk_waiting(sk_ring *r) {
    return __atomic_load_n(sk_word(r, 12), __ATOMIC_ACQUIRE) != __atomic_load_n(sk_word(r, 8), __ATOMIC_ACQUIRE);
}

static void sk_take(sk_ring *r, const lio_uring_sqe *sqe) {
    if (sqe->opcode == LIO_IORING_OP_READ) {
        int32_t forced = atomic_exchange(&sk_read_error, 0);
        if (forced != 0) {
            sk_post(r, sqe->user_data, forced);
            return;
        }
        if (r->held_count == SK_HELD) {
            sk_post(r, sqe->user_data, -LC_ERR_AGAIN);
            return;
        }
        r->held[r->held_count++] = (sk_read){ .user_data = sqe->user_data, .fd = sqe->fd, .addr = sqe->addr,
                                              .len = sqe->len };
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL) {
        sk_post(r, sqe->user_data, -LC_ERR_INVAL);
        return;
    }
    r->cancels++;
    for (uint32_t i = 0; i < r->held_count; i++) {
        if (r->held[i].user_data != sqe->addr) continue;
        sk_post(r, r->held[i].user_data, -LC_ERR_CANCELED);
        sk_post(r, sqe->user_data, 0);
        r->held[i] = r->held[--r->held_count];
        return;
    }
    sk_post(r, sqe->user_data, -LC_ERR_NOENT);
}

/* Complete each held read whose fd is readable, or not open, waiting in
 * ppoll until `deadline` for one: how many it completed, 0 at the deadline,
 * or -EINTR for a signal */
static lc_sysret sk_complete(sk_ring *r, int64_t deadline) {
    lc_pollfd fds[SK_HELD];
    uint32_t n = r->held_count;
    if (n == 0) return deadline == LC_DEADLINE_NEVER ? -LC_ERR_INTR : 0;
    for (uint32_t i = 0; i < n; i++) fds[i] = (lc_pollfd){ .fd = r->held[i].fd, .events = LC_POLLIN };
    lc_result polled = lc_poll(fds, n, deadline);
    if (polled.error == LC_ERR_INTR) return -LC_ERR_INTR;
    if (polled.error != 0 || polled.value == 0) return 0;
    lc_sysret done = 0;
    for (uint32_t i = n; i-- > 0;) {
        if (fds[i].revents == 0) continue;
        sk_read read = r->held[i];
        lc_sysret got = (fds[i].revents & LC_POLLNVAL) ? -LC_ERR_BADF
                                                        : lc_kernel_read_bytes(read.fd, (void *)(uintptr_t)read.addr,
                                                                               read.len);
        r->held[i] = r->held[--r->held_count];
        r->reads++;
        sk_post(r, read.user_data, (int32_t)got);
        done++;
    }
    return done;
}

static lc_sysret sk_enter_with(int32_t fd, uint32_t to_submit, uint32_t min_complete, const lio_timespec *timeout) {
    if (sk_enter_hook != NULL) sk_enter_hook(min_complete);
    sk_ring *r = sk_ring_of(fd);
    r->enters++;
    uint32_t head = *sk_word(r, 0);
    uint32_t tail = __atomic_load_n(sk_word(r, 4), __ATOMIC_ACQUIRE);
    uint32_t taken = to_submit < tail - head ? to_submit : tail - head;
    uint32_t *array = (uint32_t *)(r->queues + 64 + r->cq * sizeof(lio_uring_cqe));
    for (uint32_t i = 0; i < taken; i++) sk_take(r, &r->sqes[array[(head + i) & (r->sq - 1)] & (r->sq - 1)]);
    __atomic_store_n(sk_word(r, 0), head + taken, __ATOMIC_RELEASE);
    (void)sk_complete(r, 0);
    if (min_complete == 0 || sk_waiting(r)) return (lc_sysret)taken;
    r->waits++;
    int64_t deadline = LC_DEADLINE_NEVER;
    if (timeout != NULL) deadline = lc_time_now_monotonic() + timeout->tv_sec * 1000000000LL + timeout->tv_nsec;
    lc_sysret got = sk_complete(r, deadline);
    if (got < 0) return got;
    if (got == 0 && !sk_waiting(r)) return taken > 0 ? (lc_sysret)taken : -LC_ERR_TIME;
    return (lc_sysret)taken;
}

static lc_sysret sk_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)flags;
    return sk_enter_with(fd, to_submit, min_complete, NULL);
}

static lc_sysret sk_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                const lio_timespec *timeout) {
    (void)flags;
    return sk_enter_with(fd, to_submit, min_complete, timeout);
}

static const lio_ring_kernel sk_kernel = {
    .setup = sk_setup, .enter = sk_enter, .register_ring = sk_register, .map = sk_map,
    .unmap = sk_unmap, .close = sk_close, .enter_timed = sk_enter_timed,
};

#endif /* LIGHTIO_TESTS_REGRESS_LIO_STOP_KERNEL_H */
