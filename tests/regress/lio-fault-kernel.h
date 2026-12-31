/*
 * lio-fault-kernel.h — a kernel of the tests' own, under the ring's seam
 * (src/ring.h), that fails as it is told: tests/test_fault.c's, and the
 * regress programs' whose defects it shows (tests/regress/manifest).
 * Include it after test.h and the ring's header.
 */

#ifndef LIO_FAULT_KERNEL_H
#define LIO_FAULT_KERNEL_H

#include "../../src/ring.h"
#include <lightc/assert.h>
#include <lightc/event.h>
#include <lightc/memory.h>
#include <lightc/print.h>
#include <lightc/string.h>
#include <lightc/syscall.h>
#include <lightc/time.h>

/* ========================================================================
 * A kernel of the tests' own, under the ring's seam
 *
 * It sets up one ring at a time, of the sizes it is asked for, in
 * anonymous memory, with Linux 6.12's layout of the queues; takes the
 * restrictions and the enable, and refuses every register call once
 * enabled, as Linux does a restricted ring; and takes reads of real fds,
 * which complete as Linux's of a pollable fd do, once the fd is readable,
 * by a read(2) into the read's buffer, and their cancels. An enter that
 * waits polls the fds of the reads it holds until one is readable or its
 * timeout passes (-ETIME). The clock, the random bytes, the eventfd and
 * the close of an fd are Linux's own: its table names none of them.
 *
 * What it can be told to do, each counted from the last fk_reset:
 *   - setup_error: io_uring_setup fails with it;
 *   - register_at, register_error: the register_at-th register call fails;
 *   - map_at, map_error: the map_at-th mapping fails;
 *   - enter_at, enter_count, enter_error: enters enter_at to
 *     enter_at + enter_count - 1 fail, every one from enter_at on with
 *     enter_count 0, before they take anything, as a fault rule fails one;
 *   - refusals, refuse_error: that many enters that offer SQEs (all with
 *     UINT32_MAX) fail with refuse_error, EAGAIN by default, taking none,
 *     as Linux when it cannot allocate a request; an enter that offers none
 *     is let through;
 *   - forced_fd, forced_res: the next read of forced_fd completes at once
 *     with forced_res, whatever the fd holds;
 *   - cancel_mode: how a cancel that finds its read answers (FK_CUT: the
 *     read -ECANCELED, or cut_res, then the cancel 0; FK_ALREADY: the
 *     cancel -EALREADY, then the read cut_res, as a worker interrupted;
 *     FK_REFUSED: the cancel cancel_res, and the read stays held).
 * And spin_cap: an enter past it means the run spins, and the process
 * exits with SPIN_EXIT, which the tests take as that.
 * ======================================================================== */

#define FK_FD      950      /* the ring's fd: none of the process's */
#define FK_HELD    1024
#define SPIN_EXIT  77

enum { FK_CUT, FK_ALREADY, FK_REFUSED };

typedef struct {
    uint64_t user_data;
    int32_t  fd;
    uint64_t addr;
    uint32_t len;
} fk_read;

static struct {
    bool           open, enabled;
    uint8_t       *queues;
    lio_uring_sqe *sqes;
    uint32_t       sq, cq;
    fk_read        held[FK_HELD];
    uint32_t       held_count;
    uint64_t       setups, registers, maps, enters, refused, enter_failed, reads, cancels, waits;
    /* what it is told */
    int32_t        setup_error;
    uint32_t       register_at;
    int32_t        register_error;
    uint32_t       map_at;
    int32_t        map_error;
    uint32_t       enter_at, enter_count;
    int32_t        enter_error;
    uint32_t       refusals;
    int32_t        refuse_error;
    int32_t        forced_fd, forced_res;
    uint32_t       cancel_mode;
    int32_t        cut_res, cancel_res;
    uint64_t       spin_cap;
} fk;

static void fk_reset(void) {
    lc_bytes_fill(&fk, 0, sizeof fk);
    fk.forced_fd = -1;
    fk.refuse_error = LC_ERR_AGAIN;
    fk.cut_res = -LC_ERR_CANCELED;
    fk.spin_cap = 1000000;
}

static uint32_t *fk_word(uint32_t offset) {
    return (uint32_t *)(fk.queues + offset);
}

static lc_sysret fk_setup(uint32_t entries, lio_uring_params *params) {
    fk.setups++;
    if (fk.setup_error != 0) return -fk.setup_error;
    if (fk.open) lc_panic("the fault kernel: a second ring while one is open");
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
    fk.sq = entries;
    fk.cq = cq;
    fk.enabled = false;
    fk.held_count = 0;
    fk.queues = NULL;
    fk.sqes = NULL;
    fk.open = true;
    return FK_FD;
}

static void fk_check_fd(int32_t fd) {
    if (fd != FK_FD || !fk.open) lc_panic("the fault kernel: a call on a ring it does not have open");
}

static lc_result_ptr fk_map(int32_t fd, size_t length, uint64_t offset) {
    fk_check_fd(fd);
    if (++fk.maps == fk.map_at) return lc_err_ptr(fk.map_error);
    void *at = lc_kernel_map_memory(NULL, length, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (at == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    if (offset == LIO_IORING_OFF_SQES) {
        fk.sqes = at;
    } else {
        fk.queues = at;
        *fk_word(16) = fk.sq - 1;
        *fk_word(20) = fk.cq - 1;
        *fk_word(24) = fk.sq;
        *fk_word(28) = fk.cq;
    }
    return lc_ok_ptr(at);
}

static void fk_unmap(void *address, size_t length) {
    (void)lc_kernel_unmap_memory(address, length);
}

static void fk_close(int32_t fd) {
    fk_check_fd(fd);
    fk.open = false;
}

static lc_sysret fk_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    (void)arg;
    (void)nr_args;
    fk_check_fd(fd);
    if (++fk.registers == fk.register_at) return -fk.register_error;
    if (fk.enabled) return opcode == LIO_IORING_REGISTER_ENABLE_RINGS ? -LC_ERR_BADFD : -LC_ERR_ACCES;
    if (opcode == LIO_IORING_REGISTER_ENABLE_RINGS) fk.enabled = true;
    return 0;
}

static void fk_post(uint64_t user_data, int32_t res) {
    uint32_t tail = *fk_word(12);
    if (tail - __atomic_load_n(fk_word(8), __ATOMIC_ACQUIRE) >= fk.cq)
        lc_panic("the fault kernel: a completion past the end of the completion queue");
    lio_uring_cqe *cqes = (lio_uring_cqe *)(fk.queues + 64);
    cqes[tail & (fk.cq - 1)] = (lio_uring_cqe){ .user_data = user_data, .res = res, .flags = 0 };
    __atomic_store_n(fk_word(12), tail + 1, __ATOMIC_RELEASE);
}

static bool fk_ready(void) {
    return __atomic_load_n(fk_word(12), __ATOMIC_ACQUIRE) != __atomic_load_n(fk_word(8), __ATOMIC_ACQUIRE);
}

static void fk_take(const lio_uring_sqe *sqe) {
    if (sqe->opcode == LIO_IORING_OP_READ) {
        if (sqe->fd == fk.forced_fd && fk.forced_fd >= 0) {
            fk.forced_fd = -1;
            fk.reads++;
            fk_post(sqe->user_data, fk.forced_res);
            return;
        }
        if (fk.held_count == FK_HELD) lc_panic("the fault kernel: more reads than it holds");
        fk.held[fk.held_count++] = (fk_read){ .user_data = sqe->user_data, .fd = sqe->fd, .addr = sqe->addr,
                                              .len = sqe->len };
        return;
    }
    if (sqe->opcode != LIO_IORING_OP_ASYNC_CANCEL) {
        fk_post(sqe->user_data, -LC_ERR_ACCES);   /* as the ring's restrictions refuse it */
        return;
    }
    fk.cancels++;
    for (uint32_t i = 0; i < fk.held_count; i++) {
        if (fk.held[i].user_data != sqe->addr) continue;
        switch (fk.cancel_mode) {
        case FK_CUT:
            fk_post(fk.held[i].user_data, fk.cut_res);
            fk_post(sqe->user_data, 0);
            break;
        case FK_ALREADY:
            fk_post(sqe->user_data, -LC_ERR_ALREADY);
            fk_post(fk.held[i].user_data, fk.cut_res);
            break;
        default:
            fk_post(sqe->user_data, fk.cancel_res);
            return;   /* the read stays held */
        }
        fk.held[i] = fk.held[--fk.held_count];
        return;
    }
    fk_post(sqe->user_data, -LC_ERR_NOENT);
}

/* Complete each held read whose fd is readable, or not open, waiting in
 * poll until `deadline` for one; how many it completed */
static uint32_t fk_complete(int64_t deadline) {
    static lc_pollfd fds[FK_HELD];
    uint32_t n = fk.held_count;
    if (n == 0) return 0;
    for (uint32_t i = 0; i < n; i++) fds[i] = (lc_pollfd){ .fd = fk.held[i].fd, .events = LC_POLLIN };
    lc_result polled = lc_poll(fds, n, deadline);
    if (polled.error != 0 || polled.value == 0) return 0;
    uint32_t done = 0;
    for (uint32_t i = n; i-- > 0;) {
        if (fds[i].revents == 0) continue;
        fk_read read = fk.held[i];
        lc_sysret got = (fds[i].revents & LC_POLLNVAL)
                            ? -LC_ERR_BADF
                            : lc_kernel_read_bytes(read.fd, (void *)(uintptr_t)read.addr, read.len);
        fk.held[i] = fk.held[--fk.held_count];
        fk.reads++;
        fk_post(read.user_data, (int32_t)got);
        done++;
    }
    return done;
}

static lc_sysret fk_enter_with(int32_t fd, uint32_t to_submit, uint32_t min_complete, const lio_timespec *timeout) {
    fk_check_fd(fd);
    if (++fk.enters > fk.spin_cap) {
        static const char spins[] = "\n  the fault kernel: the run spins, past its cap of enters\n";
        lc_print_string(TEST_FD, spins, sizeof spins - 1);
        lc_kernel_exit(SPIN_EXIT);
    }
    if (fk.enter_at != 0 && fk.enters >= fk.enter_at &&
        (fk.enter_count == 0 || fk.enters < (uint64_t)fk.enter_at + fk.enter_count)) {
        fk.enter_failed++;
        return -fk.enter_error;
    }
    uint32_t head = *fk_word(0);
    uint32_t tail = __atomic_load_n(fk_word(4), __ATOMIC_ACQUIRE);
    uint32_t taken = to_submit < tail - head ? to_submit : tail - head;
    if (taken > 0 && fk.refusals > 0) {
        if (fk.refusals != UINT32_MAX) fk.refusals--;
        fk.refused++;
        return -fk.refuse_error;
    }
    uint32_t *array = (uint32_t *)(fk.queues + 64 + fk.cq * sizeof(lio_uring_cqe));
    for (uint32_t i = 0; i < taken; i++) fk_take(&fk.sqes[array[(head + i) & (fk.sq - 1)] & (fk.sq - 1)]);
    __atomic_store_n(fk_word(0), head + taken, __ATOMIC_RELEASE);
    (void)fk_complete(0);
    if (min_complete == 0 || fk_ready()) return (lc_sysret)taken;
    fk.waits++;
    int64_t deadline = LC_DEADLINE_NEVER;
    if (timeout != NULL) deadline = lc_time_now_monotonic() + timeout->tv_sec * 1000000000LL + timeout->tv_nsec;
    else if (fk.held_count == 0) return -LC_ERR_INTR;   /* nothing could end it: a signal does */
    if (fk.held_count == 0) {
        lc_timespec nap = { .seconds = timeout->tv_sec, .nanoseconds = timeout->tv_nsec };
        (void)lc_kernel_sleep(&nap);
    } else {
        (void)fk_complete(deadline);
    }
    if (!fk_ready()) return taken > 0 ? (lc_sysret)taken : -LC_ERR_TIME;
    return (lc_sysret)taken;
}

static lc_sysret fk_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    (void)flags;
    return fk_enter_with(fd, to_submit, min_complete, NULL);
}

static lc_sysret fk_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                const lio_timespec *timeout) {
    (void)flags;
    return fk_enter_with(fd, to_submit, min_complete, timeout);
}

static const lio_ring_kernel fk_kernel = {
    .setup = fk_setup, .enter = fk_enter, .register_ring = fk_register, .map = fk_map,
    .unmap = fk_unmap, .close = fk_close, .enter_timed = fk_enter_timed,
};

#endif /* LIO_FAULT_KERNEL_H */
