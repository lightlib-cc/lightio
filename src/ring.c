/*
 * ring.c — lightio's io_uring ring: its set-up and restrictions, its
 * checks of what the kernel reports and writes, and its one enter a pass.
 * src/ring.h says what each call does, and why the ring is set up as it
 * is.
 */

#include "ring.h"
#include <lightc/assert.h>
#include <lightc/socket.h>   /* LC_SHUT_BOTH */
#include <lightc/string.h>

/* What lc_panic says of an index the kernel wrote out of bounds */
#define LIO_RING_CQ_TAIL "lightio: the kernel's completion queue tail says that more completions wait " \
                         "than the queue has entries"
#define LIO_RING_SQ_HEAD "lightio: the kernel's submission queue head moved back, or past the tail the " \
                         "ring published"

/* The fields the kernel and the ring share, each written by one of them
 * and read by the other: the writer's release orders what it wrote before
 * the index, as an SQE before the tail that publishes it, and the reader's
 * acquire orders its reads of them after the index. */
static uint32_t lio_load_acquire(const uint32_t *at) {
    return __atomic_load_n(at, __ATOMIC_ACQUIRE);
}

static void lio_store_release(uint32_t *at, uint32_t value) {
    __atomic_store_n(at, value, __ATOMIC_RELEASE);
}

/* ========================================================================
 * The kernel's calls
 * ======================================================================== */

static lc_sysret lio_linux_setup(uint32_t entries, lio_uring_params *params) {
    return lc_kernel_io_ring_setup(entries, params);
}

static lc_sysret lio_linux_enter(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags) {
    return lc_kernel_io_ring_enter(fd, to_submit, min_complete, flags);
}

/* lightc has no wrapper of io_uring_register, number 427 on both arches */
static lc_sysret lio_linux_register(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args) {
    return lc_syscall4(SYS_io_uring_register, fd, opcode, (int64_t)(uintptr_t)arg, nr_args);
}

/* The mapping, faulted in as it is made, as lightc's ring's are. It is
 * made by the raw system call, whose errno lc_kernel_map_memory does not
 * give. Each is MADV_DONTFORK: copied into a child of fork, the mappings
 * would be the parent's ring, shared, and the child's reaps would take the
 * parent's completions. The child still inherits the ring's fd, which is
 * close-on-exec. A mapping that cannot be so marked is not kept, so that a
 * ring never reaches a child. */
static lc_result_ptr lio_linux_map(int32_t fd, size_t length, uint64_t offset) {
    lc_sysret got = lc_syscall6(SYS_mmap, 0, (int64_t)length, PROT_READ | PROT_WRITE,
                                MAP_SHARED | LIO_MAP_POPULATE, fd, (int64_t)offset);
    if (got < 0) return lc_err_ptr((int32_t)-got);
    void *address = (void *)(uintptr_t)got;
    lc_sysret advised = lc_kernel_advise_memory(address, length, MADV_DONTFORK);
    if (advised < 0) {
        (void)lc_kernel_unmap_memory(address, length);
        return lc_err_ptr((int32_t)-advised);
    }
    return lc_ok_ptr(address);
}

static void lio_linux_unmap(void *address, size_t length) {
    (void)lc_kernel_unmap_memory(address, length);
}

static void lio_linux_close(int32_t fd) {
    (void)lc_kernel_close_file(fd);
}

static lc_sysret lio_linux_clock(lc_timespec *now) {
    return lc_kernel_get_clock(LC_CLOCK_MONOTONIC, now);
}

static lc_sysret lio_linux_random(void *buffer, size_t length) {
    return lc_kernel_get_random(buffer, length, 0);
}

static lc_sysret lio_linux_shutdown(int32_t fd, int32_t how) {
    return lc_syscall2(SYS_shutdown, fd, how);
}

static lc_sysret lio_linux_close_file(int32_t fd) {
    return lc_kernel_close_file(fd);
}

/* A.9: the run's eventfd, close-on-exec, and blocking (ring.h says why) */
static lc_sysret lio_linux_event_fd(void) {
    return lc_kernel_create_event_fd(0, EFD_CLOEXEC);
}

/* One write(2) of the count 1, from a buffer on the caller's stack: no
 * lock, no allocation, nothing of lightc's touched, and lightc keeps no
 * errno, so that a signal handler may make it, as lio_stop does. It cannot
 * block: an eventfd's write waits only when it would take the counter past
 * UINT64_MAX - 1, and a run's eventfd takes one write of a stop's at most
 * (src/task.c), each read of the run's emptying it. */
static lc_sysret lio_linux_event_write(int32_t fd) {
    uint64_t one = 1;
    return lc_syscall3(SYS_write, fd, (int64_t)(uintptr_t)&one, (int64_t)sizeof one);
}

static void lio_linux_nap(int64_t ns) {
    lc_timespec duration = { .seconds = ns / 1000000000LL, .nanoseconds = ns % 1000000000LL };
    (void)lc_kernel_sleep(&duration);
}

/* lightc's lc_kernel_io_ring_enter passes its last two arguments as 0, so
 * the enter with IORING_ENTER_EXT_ARG is made by the raw system call: no
 * signal mask, and the timeout, which the kernel copies as the enter
 * begins. */
static lc_sysret lio_linux_enter_timed(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                                       const lio_timespec *timeout) {
    lio_uring_getevents_arg arg = { .sigmask = 0, .sigmask_sz = 0, .pad = 0,
                                    .ts = (uint64_t)(uintptr_t)timeout };
    return lc_syscall6(SYS_io_uring_enter, fd, to_submit, min_complete, flags | LIO_IORING_ENTER_EXT_ARG,
                       (int64_t)(uintptr_t)&arg, (int64_t)sizeof arg);
}

const lio_ring_kernel lio_ring_linux = {
    .setup         = lio_linux_setup,
    .enter         = lio_linux_enter,
    .register_ring = lio_linux_register,
    .map           = lio_linux_map,
    .unmap         = lio_linux_unmap,
    .close         = lio_linux_close,
    .clock         = lio_linux_clock,
    .random        = lio_linux_random,
    .shutdown      = lio_linux_shutdown,
    .close_file    = lio_linux_close_file,
    .enter_timed   = lio_linux_enter_timed,
    .event_fd      = lio_linux_event_fd,
    .event_write   = lio_linux_event_write,
    .nap           = lio_linux_nap,
};

/* The calls beside the ring: the kernel's table's, or Linux's own where it
 * names none (ring.h) */

lc_sysret lio_ring_clock(const lio_ring *ring, lc_timespec *now) {
    return (ring->kernel->clock ? ring->kernel->clock : lio_linux_clock)(now);
}

int64_t lio_ring_now(const lio_ring *ring) {
    lc_timespec now;
    if (lio_ring_clock(ring, &now) < 0) return 0;
    return now.seconds * 1000000000LL + now.nanoseconds;
}

lc_sysret lio_ring_random(const lio_ring *ring, void *buffer, size_t length) {
    return (ring->kernel->random ? ring->kernel->random : lio_linux_random)(buffer, length);
}

void lio_ring_shutdown(const lio_ring *ring, int32_t fd) {
    (void)(ring->kernel->shutdown ? ring->kernel->shutdown : lio_linux_shutdown)(fd, LC_SHUT_BOTH);
}

void lio_ring_close_file(const lio_ring *ring, int32_t fd) {
    (void)(ring->kernel->close_file ? ring->kernel->close_file : lio_linux_close_file)(fd);
}

lc_sysret lio_ring_event_fd(const lio_ring *ring) {
    return (ring->kernel->event_fd ? ring->kernel->event_fd : lio_linux_event_fd)();
}

lc_sysret lio_ring_event_write(const lio_ring_kernel *kernel, int32_t fd) {
    return (kernel != NULL && kernel->event_write ? kernel->event_write : lio_linux_event_write)(fd);
}

void lio_ring_nap(const lio_ring *ring, int64_t ns) {
    (ring->kernel->nap ? ring->kernel->nap : lio_linux_nap)(ns);
}

/* ========================================================================
 * Set-up, and the checks of what the kernel reports
 * ======================================================================== */

/* The flags the ring is set up with: ring.h says why each */
#define LIO_RING_FLAGS (LIO_IORING_SETUP_SINGLE_ISSUER | LIO_IORING_SETUP_DEFER_TASKRUN | \
                        LIO_IORING_SETUP_TASKRUN_FLAG | LIO_IORING_SETUP_SUBMIT_ALL |        \
                        LIO_IORING_SETUP_CQSIZE | LIO_IORING_SETUP_R_DISABLED)

/* The features it needs: one mapping for both queues, which is the only
 * one it maps, and no completion dropped */
#define LIO_RING_FEATURES (LIO_IORING_FEAT_SINGLE_MMAP | LIO_IORING_FEAT_NODROP)

/* Whether the field of `size` bytes at offset `at`, aligned to `align`,
 * lies wholly inside a mapping of `total` bytes. */
static bool lio_inside(uint64_t at, uint64_t size, uint64_t align, uint64_t total) {
    return at % align == 0 && at <= total && size <= total - at;
}

/* Whether the field of a_size bytes at a and that of b_size at b share no
 * byte. */
static bool lio_apart(uint64_t a, uint64_t a_size, uint64_t b, uint64_t b_size) {
    return a + a_size <= b || b + b_size <= a;
}

/* Whether the layout params reports fits the ring: the features it needs,
 * the sizes it asked for, and each field it uses inside the mapping of
 * the queues, aligned, apart from every other, and the mapping no larger
 * than its entries and the kernel's header need. Its size in *size. Each
 * offset is 32 bits, and each sum here is made in 64, so none wraps. */
static bool lio_layout_fits(const lio_uring_params *params, uint32_t sq_entries, uint32_t cq_entries,
                            size_t *size) {
    if ((params->features & LIO_RING_FEATURES) != LIO_RING_FEATURES) return false;
    if (params->sq_entries != sq_entries || params->cq_entries != cq_entries) return false;

    uint64_t array = params->sq_off.array, array_size = (uint64_t)sq_entries * sizeof(uint32_t);
    uint64_t cqes = params->cq_off.cqes, cqes_size = (uint64_t)cq_entries * sizeof(lio_uring_cqe);
    uint64_t total = array + array_size > cqes + cqes_size ? array + array_size : cqes + cqes_size;
    if (total > LIO_RING_HEADER_MAX + cqes_size + LIO_RING_ALIGN_MAX + array_size) return false;

    if (!lio_inside(array, array_size, sizeof(uint32_t), total)) return false;
    if (!lio_inside(cqes, cqes_size, _Alignof(lio_uring_cqe), total)) return false;
    if (!lio_apart(array, array_size, cqes, cqes_size)) return false;

    const uint64_t scalars[] = {
        params->sq_off.head, params->sq_off.tail, params->sq_off.ring_mask, params->sq_off.ring_entries,
        params->cq_off.head, params->cq_off.tail, params->cq_off.ring_mask, params->cq_off.ring_entries,
        params->sq_off.flags,
    };
    const size_t count = sizeof scalars / sizeof scalars[0];
    for (size_t i = 0; i < count; i++) {
        if (!lio_inside(scalars[i], sizeof(uint32_t), sizeof(uint32_t), total)) return false;
        if (!lio_apart(scalars[i], sizeof(uint32_t), array, array_size)) return false;
        if (!lio_apart(scalars[i], sizeof(uint32_t), cqes, cqes_size)) return false;
        for (size_t j = 0; j < i; j++)
            if (scalars[i] == scalars[j]) return false;
    }
    *size = (size_t)total;
    return true;
}

/* The field at `offset` of the queues' mapping at `queues`, as the
 * pointer of its own type that the caller takes it in: lio_layout_fits
 * checked, before anything was mapped, that each offset the ring uses lies
 * inside the mapping and is a multiple of its field's alignment, and the
 * mapping begins on a page, so the field is aligned for its type. A void
 * pointer, so that no cast says less than this: each field is a uint32_t
 * but the completions, which are lio_uring_cqe. */
static void *lio_queues_at(void *queues, uint32_t offset) {
    return (uint8_t *)queues + offset;
}

/* The same, of a field the ring only reads */
static const void *lio_queues_const_at(const void *queues, uint32_t offset) {
    return (const uint8_t *)queues + offset;
}

/* Whether the values the kernel wrote in the queues' mapping, as it set
 * the ring up, are a new ring's of the sizes asked for: each queue's mask
 * and entries, and nothing submitted or waiting. */
static bool lio_values_fit(const lio_ring *ring, const void *queues, const lio_uring_params *params) {
    const uint32_t *sq_mask = lio_queues_const_at(queues, params->sq_off.ring_mask);
    const uint32_t *sq_entries = lio_queues_const_at(queues, params->sq_off.ring_entries);
    const uint32_t *cq_mask = lio_queues_const_at(queues, params->cq_off.ring_mask);
    const uint32_t *cq_entries = lio_queues_const_at(queues, params->cq_off.ring_entries);
    return lio_load_acquire(sq_mask) == ring->sq_mask && lio_load_acquire(sq_entries) == ring->sq_entries &&
           lio_load_acquire(cq_mask) == ring->cq_mask && lio_load_acquire(cq_entries) == ring->cq_entries &&
           lio_load_acquire(ring->sq_head) == lio_load_acquire(ring->sq_tail) &&
           lio_load_acquire(ring->cq_tail) == lio_load_acquire(ring->cq_head);
}

/* A ring that is not set up, on kernel */
static void lio_ring_reset(lio_ring *ring, const lio_ring_kernel *kernel) {
    lc_bytes_fill(ring, 0, sizeof *ring);
    ring->kernel = kernel;
    ring->fd = -1;
}

/* Restrict the ring of fd, not yet enabled, to the opcodes of `ops`: one
 * restriction for each; one that allows no SQE flag, which the kernel
 * would allow none of without it too, written out so that the call says
 * all that the ring may do; and one that allows one io_uring_register
 * call, IORING_REGISTER_ENABLE_RINGS. Up to Linux 6.12, the kernel takes
 * no register call but those allowed once a ring with any restriction is
 * enabled; Linux 7.0 was seen to do so only for a ring that allows at
 * least one, and to take every call on a ring that allows none. The
 * enable is the one call that can do nothing once the ring is enabled: the
 * kernel refuses it then with -EBADFD, so that under either rule no call
 * can change the enabled ring. lio_ring_enable checks that the kernel
 * holds to it. 0, or the errno. */
static int32_t lio_ring_restrict(const lio_ring_kernel *kernel, int32_t fd, uint64_t ops) {
    lio_uring_restriction allowed[66];
    uint32_t count = 0;
    lc_bytes_fill(allowed, 0, sizeof allowed);
    for (uint32_t op = 0; op < 64; op++) {
        if (!(ops & LIO_RING_OP(op))) continue;
        allowed[count].opcode = LIO_IORING_RESTRICTION_SQE_OP;
        allowed[count].value = (uint8_t)op;
        count++;
    }
    allowed[count].opcode = LIO_IORING_RESTRICTION_SQE_FLAGS_ALLOWED;
    allowed[count].value = 0;
    count++;
    allowed[count].opcode = LIO_IORING_RESTRICTION_REGISTER_OP;
    allowed[count].value = LIO_IORING_REGISTER_ENABLE_RINGS;
    count++;
    lc_sysret got = kernel->register_ring(fd, LIO_IORING_REGISTER_RESTRICTIONS, allowed, count);
    /* EINVAL is restrictions, or an opcode, the kernel does not know */
    if (got == -LC_ERR_INVAL) return LC_ERR_OPNOTSUPP;
    return got < 0 ? (int32_t)-got : 0;
}

int32_t lio_ring_setup(lio_ring *ring, const lio_ring_kernel *kernel, uint32_t sq_entries,
                       uint32_t cq_entries, uint64_t ops) {
    lio_ring_reset(ring, kernel);
    lio_uring_params params;
    lc_bytes_fill(&params, 0, sizeof params);
    params.flags = LIO_RING_FLAGS;
    params.cq_entries = cq_entries;
    lc_sysret fd = kernel->setup(sq_entries, &params);
    /* EINVAL is a flag the kernel does not know: one of 6.1's, before it */
    if (fd == -LC_ERR_INVAL) return LC_ERR_OPNOTSUPP;
    if (fd < 0) return (int32_t)-fd;

    size_t queues_size = 0;
    if (!lio_layout_fits(&params, sq_entries, cq_entries, &queues_size)) {
        kernel->close((int32_t)fd);
        return LC_ERR_OPNOTSUPP;
    }
    /* The restrictions before anything is mapped: no ring without them */
    int32_t restricted = lio_ring_restrict(kernel, (int32_t)fd, ops);
    if (restricted != 0) {
        kernel->close((int32_t)fd);
        return restricted;
    }
    size_t sqe_map_size = (size_t)sq_entries * sizeof(lio_uring_sqe);
    lc_result_ptr queues = kernel->map((int32_t)fd, queues_size, LIO_IORING_OFF_SQ_RING);
    if (lc_ptr_is_err(queues)) {
        kernel->close((int32_t)fd);
        return queues.error;
    }
    lc_result_ptr sqes = kernel->map((int32_t)fd, sqe_map_size, LIO_IORING_OFF_SQES);
    if (lc_ptr_is_err(sqes)) {
        kernel->unmap(queues.value, queues_size);
        kernel->close((int32_t)fd);
        return sqes.error;
    }

    void *base = queues.value;
    ring->sq_head    = lio_queues_at(base, params.sq_off.head);
    ring->sq_tail    = lio_queues_at(base, params.sq_off.tail);
    ring->sq_flags   = lio_queues_at(base, params.sq_off.flags);
    ring->sq_array   = lio_queues_at(base, params.sq_off.array);
    ring->sqes       = sqes.value;
    ring->sq_entries = sq_entries;
    ring->sq_mask    = sq_entries - 1;
    ring->cq_head    = lio_queues_at(base, params.cq_off.head);
    ring->cq_tail    = lio_queues_at(base, params.cq_off.tail);
    ring->cqes       = lio_queues_at(base, params.cq_off.cqes);
    ring->cq_entries = cq_entries;
    ring->cq_mask    = cq_entries - 1;
    if (!lio_values_fit(ring, base, &params)) {
        kernel->unmap(sqes.value, sqe_map_size);
        kernel->unmap(queues.value, queues_size);
        kernel->close((int32_t)fd);
        lio_ring_reset(ring, kernel);
        return LC_ERR_OPNOTSUPP;
    }

    ring->fd           = (int32_t)fd;
    ring->features     = params.features;
    ring->pid          = lc_kernel_get_process_id();
    ring->queues       = queues.value;
    ring->queues_size  = queues_size;
    ring->sqe_map      = sqes.value;
    ring->sqe_map_size = sqe_map_size;
    ring->staged = ring->published = ring->head = lio_load_acquire(ring->sq_tail);
    ring->reaped = lio_load_acquire(ring->cq_head);

    /* Each entry of the submission queue names the SQE of its own index,
     * so an SQE is written where the tail is, as the kernel reads it. */
    for (uint32_t i = 0; i < sq_entries; i++) ring->sq_array[i] = i;
    return 0;
}

int32_t lio_ring_enable(lio_ring *ring) {
    lc_sysret got = ring->kernel->register_ring(ring->fd, LIO_IORING_REGISTER_ENABLE_RINGS, NULL, 0);
    if (got < 0) return (int32_t)-got;
    /* Whether the kernel holds the enabled ring to its restrictions: a
     * register call they do not allow, of this thread, which is now the
     * ring's issuer, so that SINGLE_ISSUER's EEXIST does not come first,
     * must be refused with EACCES. The call is a probe of the opcodes the
     * kernel knows, which reads nothing of the ring and changes nothing of
     * it, and writes only at its arg: with no arg, a kernel that ran it
     * would refuse it with EINVAL before reading or writing anything. Any
     * answer but EACCES, a refusal for another reason or the call taken,
     * says that some register call could change the ring: it is closed,
     * as one whose restrictions were refused is, and there is no ring. */
    lc_sysret check = ring->kernel->register_ring(ring->fd, LIO_IORING_REGISTER_PROBE, NULL, 0);
    if (check != -LC_ERR_ACCES) {
        lio_ring_close(ring);
        return LC_ERR_OPNOTSUPP;
    }
    ring->enabled = true;
    ring->issuer = lc_kernel_get_thread_id();
    return 0;
}

lc_sysret lio_ring_probe(lio_ring *ring) {
    ring->enters++;
    return ring->kernel->enter(ring->fd, 0, 0, LIO_IORING_ENTER_GETEVENTS);
}

void lio_ring_close(lio_ring *ring) {
    if (ring->fd < 0) return;
    if (ring->pid == lc_kernel_get_process_id()) {
        ring->kernel->unmap(ring->sqe_map, ring->sqe_map_size);
        ring->kernel->unmap(ring->queues, ring->queues_size);
    }
    ring->kernel->close(ring->fd);
    lio_ring_reset(ring, ring->kernel);
}

/* ========================================================================
 * The indexes the kernel writes
 * ======================================================================== */

/* The kernel's head of the submission queue: it moves only forward from
 * where the ring last saw it, by no more than the SQEs the ring published
 * since, which is unsigned arithmetic's distance, so that it holds as the
 * indexes wrap. */
static uint32_t lio_sq_head(lio_ring *ring) {
    uint32_t head = lio_load_acquire(ring->sq_head);
    if (head - ring->head > ring->published - ring->head) lc_panic(LIO_RING_SQ_HEAD);
    ring->head = head;
    return head;
}

uint32_t lio_ring_ready(lio_ring *ring) {
    uint32_t waiting = lio_load_acquire(ring->cq_tail) - ring->reaped;
    if (waiting > ring->cq_entries) lc_panic(LIO_RING_CQ_TAIL);
    return waiting;
}

/* ========================================================================
 * Staging, entering and reaping
 * ======================================================================== */

bool lio_ring_stage(lio_ring *ring, uint8_t opcode, int32_t fd, uint64_t addr, uint32_t len,
                    uint32_t op_flags, uint64_t user_data) {
    if (ring->in_flight >= ring->cq_entries) return false;
    if (ring->staged - lio_sq_head(ring) >= ring->sq_entries) return false;
    lio_uring_sqe *sqe = &ring->sqes[ring->staged & ring->sq_mask];
    *sqe = (lio_uring_sqe){
        .opcode    = opcode,
        .fd        = fd,
        .addr      = addr,
        .len       = len,
        .rw_flags  = op_flags,
        .user_data = user_data,
    };
    ring->staged++;
    ring->in_flight++;
    return true;
}

/* Store the tail, so that the kernel takes what is staged at the next
 * enter. Until an enter, it takes none: the ring has no SQPOLL thread. */
static void lio_publish(lio_ring *ring) {
    if (ring->published == ring->staged) return;
    lio_store_release(ring->sq_tail, ring->staged);
    ring->published = ring->staged;
}

lc_sysret lio_ring_submit(lio_ring *ring) {
    lio_publish(ring);
    uint32_t offered = ring->published - lio_sq_head(ring);
    if (offered == 0) return 0;
    ring->enters++;
    return ring->kernel->enter(ring->fd, offered, 0, LIO_IORING_ENTER_GETEVENTS);
}

lc_sysret lio_ring_submit_and_wait(lio_ring *ring) {
    lio_publish(ring);
    if (lio_ring_ready(ring) > 0) return 0;
    uint32_t offered = ring->published - lio_sq_head(ring);
    ring->enters++;
    lc_sysret got = ring->kernel->enter(ring->fd, offered, 1, LIO_IORING_ENTER_GETEVENTS);
    if (got == -LC_ERR_AGAIN || got == -LC_ERR_BUSY) {
        ring->enters++;
        (void)ring->kernel->enter(ring->fd, 0, 0, LIO_IORING_ENTER_GETEVENTS);
    }
    return got < 0 ? got : 0;
}

lc_sysret lio_ring_wait(lio_ring *ring, int64_t timeout_ns) {
    lio_publish(ring);
    uint32_t offered = ring->published - lio_sq_head(ring);
    if (lio_ring_ready(ring) > 0) {
        if (offered == 0) return 0;
        timeout_ns = 0;   /* submit, and wait for nothing: completions are there */
    }
    if (timeout_ns > LIO_RING_WAIT_MAX_NS) timeout_ns = LIO_RING_WAIT_MAX_NS;
    lio_timespec timeout = { .tv_sec = timeout_ns / 1000000000, .tv_nsec = timeout_ns % 1000000000 };
    ring->enters++;
    lc_sysret got;
    if (timeout_ns < 0)
        got = ring->kernel->enter(ring->fd, offered, 1, LIO_IORING_ENTER_GETEVENTS);
    else if (ring->kernel->enter_timed != NULL)
        got = ring->kernel->enter_timed(ring->fd, offered, 1, LIO_IORING_ENTER_GETEVENTS, &timeout);
    else
        got = ring->kernel->enter(ring->fd, offered, 0, LIO_IORING_ENTER_GETEVENTS);
    if (got == -LC_ERR_AGAIN || got == -LC_ERR_BUSY) {
        ring->enters++;
        (void)ring->kernel->enter(ring->fd, 0, 0, LIO_IORING_ENTER_GETEVENTS);
        /* Nothing posted: wait, as the refused enter did not, a while at
         * most, so that a kernel that refuses again and again is asked
         * again within a bound, not at once, which spins */
        if (timeout_ns != 0 && lio_ring_ready(ring) == 0 && ring->kernel->enter_timed != NULL) {
            int64_t wait = timeout_ns < 0 || timeout_ns > LIO_RING_REFUSED_WAIT_NS ? LIO_RING_REFUSED_WAIT_NS
                                                                                  : timeout_ns;
            lio_timespec refused = { .tv_sec = wait / 1000000000, .tv_nsec = wait % 1000000000 };
            ring->enters++;
            (void)ring->kernel->enter_timed(ring->fd, 0, 1, LIO_IORING_ENTER_GETEVENTS, &refused);
        }
    }
    if (got == -LC_ERR_TIME || got == -LC_ERR_AGAIN || got == -LC_ERR_BUSY) return 0;
    return got < 0 ? got : 0;
}

uint32_t lio_ring_reap(lio_ring *ring, lio_uring_cqe *out, uint32_t max) {
    uint32_t waiting = lio_ring_ready(ring);
    uint32_t count = waiting < max ? waiting : max;
    for (uint32_t i = 0; i < count; i++) out[i] = ring->cqes[(ring->reaped + i) & ring->cq_mask];
    ring->reaped += count;
    lio_store_release(ring->cq_head, ring->reaped);
    /* A completion that no SQE of the ring's made, as one another ring
     * sends it, is reaped as any is, and counts against nothing. */
    ring->in_flight = ring->in_flight > count ? ring->in_flight - count : 0;
    return count;
}

/* ========================================================================
 * The kernel's work that waits for an enter
 * ======================================================================== */

bool lio_ring_deferred(const lio_ring *ring) {
    return (lio_load_acquire(ring->sq_flags) & LIO_IORING_SQ_TASKRUN) != 0;
}

bool lio_ring_run_deferred(lio_ring *ring, uint32_t most) {
    for (uint32_t i = 0; i < most && lio_ring_deferred(ring); i++) {
        ring->enters++;
        lc_sysret got = ring->kernel->enter(ring->fd, 0, 0, LIO_IORING_ENTER_GETEVENTS);
        if (got < 0 && got != -LC_ERR_INTR) break;
    }
    return !lio_ring_deferred(ring);
}
