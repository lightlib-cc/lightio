/*
 * ring.h — lightio's io_uring ring, private to the library and its tests.
 *
 * The loop of src/lightio.c runs on a ring of its own, set up and driven
 * here on lightc's raw system calls, with the values and structs of
 * src/lightio_kernel.h. Nothing of it is public: lightio's headers do not
 * name it, and a program sees only the loop.
 *
 * The ring is set up with:
 *   - IORING_SETUP_SINGLE_ISSUER, so that one thread alone submits to it;
 *   - IORING_SETUP_DEFER_TASKRUN, so that the kernel's work for its
 *     requests, as a receive's once the bytes have come, and so their
 *     completions, is run only in an enter of that thread with
 *     IORING_ENTER_GETEVENTS, never in the middle of the loop's own code.
 *     Every enter of the ring's has the flag. Such an enter submits first,
 *     and then runs that work: a cancel it submits finds a request whose
 *     bytes came since the last enter still waiting, which the idle limit
 *     allows for (lio_idle_pass in src/lightio.c);
 *   - IORING_SETUP_TASKRUN_FLAG, so that the kernel says, with
 *     IORING_SQ_TASKRUN in the submission queue's flags, while it holds
 *     such work that an enter has not run yet (lio_ring_deferred). An
 *     enter need not run all of it: Linux 6.1 to 6.12 run, in one enter,
 *     all that was there as the enter began, and later kernels may run a
 *     part, and leave the rest for the next enter;
 *   - IORING_SETUP_SUBMIT_ALL, so that an enter submits every SQE it is
 *     offered, an SQE that fails giving its error in its completion;
 *   - IORING_SETUP_CQSIZE, so that the completion queue is as large as the
 *     loop needs it, and not twice the submission queue;
 *   - IORING_SETUP_R_DISABLED, so that it is no thread's until
 *     lio_ring_enable: the loop is made on one thread and run on another,
 *     and the thread that runs it enables the ring, and so is its issuer.
 * All six are in Linux 6.1. Neither SQPOLL nor IOPOLL is: the loop's own
 * thread submits, in its enters.
 *
 * Restrictions. Before it is enabled, the ring is restricted, with
 * IORING_REGISTER_RESTRICTIONS (Linux 5.10), to the opcodes its set-up is
 * given, the loop's own (lio_loop_ops in src/lightio.c): any other SQE
 * completes with -EACCES, as does an SQE with any flag (IOSQE_*). Once it
 * is enabled, the one io_uring_register call they allow is
 * IORING_REGISTER_ENABLE_RINGS, which the kernel refuses an enabled ring
 * with -EBADFD, and every other is refused with -EACCES, so that no call
 * can change it: the entry that allows the enable is what makes a kernel
 * refuse the rest where it restricts register calls only for a ring that
 * allows some, as Linux 7.0 was seen to. The kernel takes restrictions
 * once, on a ring not yet enabled, so they cannot be widened later. A
 * seccomp filter sees io_uring_enter, not the requests inside the ring:
 * the restrictions are what holds the ring to what the loop does. A ring
 * whose restrictions the kernel refuses is not kept, nor one on which the
 * kernel, once it is enabled, does not refuse a register call they do not
 * allow (lio_ring_enable): there is no ring without them.
 *
 * Bounds. What the kernel reports at set-up, the sizes of the queues, the
 * features, and where each field of the queues is in their mapping, is
 * checked to fall inside the mappings before any of it is used; a ring
 * that fails the check is closed, and its set-up gives LC_ERR_OPNOTSUPP.
 * The indexes the kernel writes as the ring runs are checked as they are
 * read: the completions waiting never outnumber the completion queue's
 * entries, and the submission queue's head moves only forward, and never
 * past the tail the ring has published. A violation stops the program with
 * lc_panic, as the ring's state could then be trusted no more.
 *
 * Room. The ring keeps count of what is in flight: each SQE staged, until
 * its completion is reaped. It stages none past the completion queue's
 * entries, so that every completion has room in the queue, and none waits
 * in the kernel's overflow list.
 *
 * Enters. lio_ring_submit_and_wait is a pass's one entry into the kernel:
 * it submits what is staged and waits for a completion, in one
 * io_uring_enter, and makes none when completions are waiting already.
 * lio_ring_submit makes room in a full submission queue.
 *
 * The seam. The ring calls the kernel through a lio_ring_kernel, a table
 * of the few calls it makes, which a test can replace with its own: one
 * that reports a bad layout at set-up, writes an index out of bounds, or
 * counts the enters. lio_ring_linux is the kernel's own.
 */

#ifndef LIGHTIO_SRC_RING_H
#define LIGHTIO_SRC_RING_H

#include <lightc/result.h>
#include <lightc/syscall.h>
#include <lightc/types.h>
#include <lightio/lightio.h>
#include "lightio_kernel.h"

/* The calls the ring makes of the kernel, each as the system call of its
 * name gives its result: a value, or -errno. */
typedef struct {
    /* io_uring_setup(entries, params) */
    lc_sysret (*setup)(uint32_t entries, lio_uring_params *params);
    /* io_uring_enter(fd, to_submit, min_complete, flags), with no signal
     * mask */
    lc_sysret (*enter)(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags);
    /* io_uring_register(fd, opcode, arg, nr_args) */
    lc_sysret (*register_ring)(int32_t fd, uint32_t opcode, void *arg, uint32_t nr_args);
    /* The mapping of length bytes of the ring fd at offset, shared,
     * readable and writable, and MADV_DONTFORK, so that a child of fork
     * gets none of it: its address, or the errno of mmap or of madvise,
     * with nothing mapped. */
    lc_result_ptr (*map)(int32_t fd, size_t length, uint64_t offset);
    /* munmap(address, length), and close(fd) */
    void (*unmap)(void *address, size_t length);
    void (*close)(int32_t fd);

    /* The calls the loop makes of the kernel beside its ring, through the
     * seam too, so that a simulated kernel (V.1, tests/sim/) gives the
     * time, and learns of each socket's end, and a run repeats exactly
     * from its seed: clock_gettime(CLOCK_MONOTONIC, now); getrandom(buffer,
     * length, 0), which the 0.1.x loop does not call yet; and
     * shutdown(fd, how) and close(fd) of a connection's socket, not of the
     * ring's. Each may be NULL, as in a table of a test's own that names
     * none of them: the kernel's own call is made then. Reached through
     * lio_ring_clock, lio_ring_now, lio_ring_random, lio_ring_shutdown and
     * lio_ring_close_file below. */
    lc_sysret (*clock)(lc_timespec *now);
    lc_sysret (*random)(void *buffer, size_t length);
    lc_sysret (*shutdown)(int32_t fd, int32_t how);
    lc_sysret (*close_file)(int32_t fd);

    /* lio_run's wait (A.7): io_uring_enter(fd, to_submit, min_complete,
     * flags | IORING_ENTER_EXT_ARG, arg, sizeof arg), arg a struct
     * io_uring_getevents_arg whose ts names *timeout, a time relative to
     * the enter: the wait for completions ends there, with -ETIME when it
     * submitted nothing, so that a deadline costs no request of its own. A
     * table of a test's own may name none: lio_ring_wait then calls enter
     * instead, with min_complete 0, so that such a kernel is never waited
     * on past a deadline. Reached through lio_ring_wait below. */
    lc_sysret (*enter_timed)(int32_t fd, uint32_t to_submit, uint32_t min_complete, uint32_t flags,
                             const lio_timespec *timeout);

    /* A.9: the eventfd of a run that has a stopper (src/task.c, "A.9:
     * stopping"), which the run reads through its ring and lio_stop writes,
     * from any thread or a signal handler: eventfd2(0, EFD_CLOEXEC), which
     * blocks, as io_uring completes a read of a non-blocking fd with
     * -EAGAIN at once rather than wait for it to be readable; write(fd, 1),
     * 8 bytes, in one system call, which lio_stop makes and which so must
     * be async-signal-safe, touching nothing but the fd; and a pause of the
     * run's thread for about ns, nanosleep(2) once, as the run waits for a
     * stop in the middle of its write before it closes the eventfd, which
     * a simulated kernel takes as time passing. The eventfd is closed by
     * close_file. Each may be NULL, as in a table of a test's own that
     * names none: the kernel's own call is made then. Reached through
     * lio_ring_event_fd, lio_ring_event_write and lio_ring_nap below. */
    lc_sysret (*event_fd)(void);
    lc_sysret (*event_write)(int32_t fd);
    void (*nap)(int64_t ns);
} lio_ring_kernel;

/* The kernel's own calls */
extern const lio_ring_kernel lio_ring_linux;

/* A ring. Only the thread that runs the loop reads or writes one, but for
 * lio_ring_setup and lio_ring_close, which the loop makes where it is made
 * and destroyed. */
typedef struct {
    const lio_ring_kernel *kernel;
    int32_t  fd;             /* -1 while none is set up */
    int32_t  pid;            /* the process that set it up, which alone has its mappings */
    bool     enabled;        /* by lio_ring_enable: it has an issuer */
    int32_t  issuer;         /* the thread that enabled it, as gettid gives it */

    /* The submission queue: the kernel's head, which it writes; the tail,
     * which the ring publishes; the kernel's flags, which it writes; the
     * array of SQE indexes, which maps each entry to the SQE of the same
     * index; and the SQEs. staged is the ring's own tail, up to which it
     * has written SQEs, published the one it last stored to the shared
     * tail, and head the kernel's head as the ring last read it. */
    const uint32_t *sq_head;
    uint32_t      *sq_tail;
    const uint32_t *sq_flags;
    uint32_t      *sq_array;
    lio_uring_sqe *sqes;
    uint32_t       sq_entries, sq_mask;
    uint32_t       staged, published, head;

    /* The completion queue: the kernel's tail, which it writes, and the
     * head, which the ring stores as it reaps; reaped is the ring's own
     * head. */
    uint32_t            *cq_head;
    const uint32_t      *cq_tail;
    const lio_uring_cqe *cqes;
    uint32_t             cq_entries, cq_mask;
    uint32_t             reaped;

    /* SQEs staged whose completion has not been reaped */
    uint32_t in_flight;

    /* The two mappings: the queues, and the SQEs */
    void  *queues;
    size_t queues_size;
    void  *sqe_map;
    size_t sqe_map_size;

    /* Every io_uring_enter the ring has made */
    uint64_t enters;

    /* The features io_uring_setup reported, IORING_FEAT_* (A.7: lio_run
     * needs IORING_FEAT_EXT_ARG for its wait) */
    uint32_t features;
} lio_ring;

/* The most the mapping of the queues may be beside its entries: the
 * kernel's header of the queues, a few cache lines, before the completion
 * queue's entries, and the alignment of the submission queue's array after
 * them to a cache line. A layout that needs more is refused. */
#define LIO_RING_HEADER_MAX  4096
#define LIO_RING_ALIGN_MAX   256

/* A set of opcodes, each below 64, as a ring's restrictions allow them:
 * opcode n's bit is LIO_RING_OP(n) */
#define LIO_RING_OP(opcode) (1ULL << (opcode))

/* Set up a ring of sq_entries SQEs and cq_entries completions, each a
 * power of two, the second no smaller than the first, on kernel, disabled,
 * and restricted to the opcodes of `ops`, with no SQE flag and, once
 * enabled, no io_uring_register call but the enable, which the kernel then
 * refuses. 0, or the errno: io_uring_setup's, such as LC_ERR_NOSYS,
 * LC_ERR_PERM or LC_ERR_MFILE; io_uring_register's for the restrictions,
 * such as LC_ERR_NOMEM; mmap's or madvise's; or
 * LC_ERR_OPNOTSUPP for a kernel that lacks a flag or a feature the ring
 * needs, as io_uring_setup refuses a flag it does not know, and
 * io_uring_register restrictions or an opcode it does not know, with
 * EINVAL, or whose report at set-up fails the checks above. With an
 * errno, nothing is left open or mapped. */
int32_t lio_ring_setup(lio_ring *ring, const lio_ring_kernel *kernel, uint32_t sq_entries,
                       uint32_t cq_entries, uint64_t ops);

/* Enable the ring, set up disabled, from the thread that is to be its
 * issuer: the only one whose enters it then takes. Then make one
 * io_uring_register call the restrictions do not allow, which changes
 * nothing even where it runs, an IORING_REGISTER_PROBE with no arg, and
 * require the kernel to refuse it with -EACCES. 0; or the errno of the
 * enable, with the ring left as it was; or LC_ERR_OPNOTSUPP when the
 * kernel answers the probe anything else, with the ring closed as
 * lio_ring_close closes it, as for a kernel that refuses the
 * restrictions. One system call more than the enable, once for each ring.
 * The issuer's thread id is kept in ring->issuer: a thread of another id
 * is not the issuer, while one of the same id may be a later thread that
 * took the id of an issuer that has exited, which only lio_ring_probe
 * tells. */
int32_t lio_ring_enable(lio_ring *ring);

/* An enter that submits nothing and waits for nothing, which the ring
 * takes only from its issuer: 0 there, -LC_ERR_EXIST from another thread,
 * as IORING_SETUP_DEFER_TASKRUN runs completions only on its issuer, or
 * another -errno, such as -LC_ERR_BADF for a ring whose fd was closed. */
lc_sysret lio_ring_probe(lio_ring *ring);

/* Unmap the ring, in the process that set it up, and close its fd. A
 * child of fork has none of its mappings, which are MADV_DONTFORK, and
 * closes its copy of the fd only. A ring not set up is left as it is. */
void lio_ring_close(lio_ring *ring);

/* Stage an SQE: opcode on fd, with addr and len, the opcode's own flags,
 * offset 0, and user_data, which its completion gives back. False, with
 * nothing staged, when the submission queue is full, or when as many
 * completions are due as the completion queue has entries. */
bool lio_ring_stage(lio_ring *ring, uint8_t opcode, int32_t fd, uint64_t addr, uint32_t len,
                    uint32_t op_flags, uint64_t user_data);

/* Submit what is staged, without waiting, to make room in the submission
 * queue: what io_uring_enter gives, the number submitted or -errno, or 0
 * with no enter when nothing is staged. */
lc_sysret lio_ring_submit(lio_ring *ring);

/* A pass's entry into the kernel: submit what is staged and wait for one
 * completion, in one io_uring_enter, or make none when completions are
 * waiting already, which what is staged then waits for. A signal ends the
 * wait. 0, or the -errno of the enter. When the kernel refuses to submit,
 * with EAGAIN or EBUSY, it has not waited either, and the completions due
 * are run only in an enter of the issuer that waits: one more enter, which
 * submits nothing and waits for nothing, runs them, so that the reaping
 * that frees what the kernel lacked can find them. */
lc_sysret lio_ring_submit_and_wait(lio_ring *ring);

/* lio_run's one entry into the kernel a pass (A.7): submit what is
 * staged and wait for one completion, in one io_uring_enter, for at most
 * timeout_ns, through IORING_ENTER_EXT_ARG, so that the run's nearest
 * deadline ends the wait and costs no request; for ever with a negative
 * timeout_ns; and, with 0, not at all, while it still submits, and runs
 * the kernel's work held for the ring's requests (DEFER_TASKRUN), which
 * posts their completions. It makes none when completions are waiting
 * already and nothing is staged, and waits for nothing when they are
 * waiting and something is staged. A timeout longer than
 * LIO_RING_WAIT_MAX_NS waits that long, so that the kernel's sum of its
 * clock and the timeout stays far within its range: the caller then
 * finds its deadline still to come, and waits again. 0
 * when it waited, the wait ran out (-ETIME), the kernel refused to submit
 * for now (EAGAIN, EBUSY: as lio_ring_submit_and_wait, one more enter
 * then runs the work held, so that completions that free what the kernel
 * lacked are posted; and, when none is posted and the wait was to be one,
 * a third waits, submitting nothing, for one completion, for at most
 * LIO_RING_REFUSED_WAIT_NS or timeout_ns, the shorter, so that a kernel
 * that refuses for a long time, as Linux while it cannot allocate a
 * request, is asked again within that bound, not at once), or it made no
 * enter; else the -errno of the enter,
 * as -EINTR for a signal, which the caller waits out. The kernel's table
 * must take IORING_ENTER_EXT_ARG (lio_ring_kernel). */
#define LIO_RING_WAIT_MAX_NS (86400LL * 1000000000LL)
/* The longest wait of lio_ring_wait after the kernel refused to submit:
 * 10 ms */
#define LIO_RING_REFUSED_WAIT_NS (10LL * 1000000LL)
lc_sysret lio_ring_wait(lio_ring *ring, int64_t timeout_ns);

/* The completions waiting in the completion queue. Stops the program with
 * lc_panic when the kernel's tail says that more are waiting than the
 * queue has entries. */
uint32_t lio_ring_ready(lio_ring *ring);

/* Copy up to max of the completions waiting into out, oldest first, and
 * give their entries back to the kernel: their count. */
uint32_t lio_ring_reap(lio_ring *ring, lio_uring_cqe *out, uint32_t max);

/* Whether the kernel holds work of the ring's that only an enter runs,
 * and that none has run yet: the work for its requests, as a receive's
 * once the peer's bytes have come, which completes it. The kernel sets
 * IORING_SQ_TASKRUN as such work comes, clears it as an enter runs the
 * work, and sets it again when the enter leaves some. While it is clear,
 * every completion that such work would post is in the completion queue
 * already. */
bool lio_ring_deferred(const lio_ring *ring);

/* Run the work that lio_ring_deferred says the kernel holds: enters that
 * submit nothing and wait for nothing, until the kernel says that none is
 * left, as one enter may run a part of it only, and `most` at most.
 * Whether none is left. An enter that fails with an error but EINTR ends
 * the runs. */
bool lio_ring_run_deferred(lio_ring *ring, uint32_t most);

/* The kernel's calls beside the ring, on the ring's kernel, or Linux's
 * own where its table has none (lio_ring_kernel): the monotonic clock, as
 * clock_gettime gives it, 0 or -errno; the same in ns, or 0 when it cannot
 * be read, as lc_time_now_monotonic gives it; random bytes, getrandom's
 * count or -errno; and shutdown(2), both ways, and close(2) of a
 * connection's socket, whose errors the loop has no use for. A ring not
 * set up still has its kernel, so each may be called before or after. */
lc_sysret lio_ring_clock(const lio_ring *ring, lc_timespec *now);
int64_t lio_ring_now(const lio_ring *ring);
lc_sysret lio_ring_random(const lio_ring *ring, void *buffer, size_t length);
void lio_ring_shutdown(const lio_ring *ring, int32_t fd);
void lio_ring_close_file(const lio_ring *ring, int32_t fd);

/* A.9: the eventfd of a run's stopper, through the ring's kernel or
 * Linux's own (lio_ring_kernel): a new one, its fd or -errno; one write of
 * 1 to it, through `kernel`, as lio_stop has no ring, but the kernel the
 * run published to it, 0 or -errno, async-signal-safe on Linux's own; and
 * a nap of about ns. */
lc_sysret lio_ring_event_fd(const lio_ring *ring);
lc_sysret lio_ring_event_write(const lio_ring_kernel *kernel, int32_t fd);
void lio_ring_nap(const lio_ring *ring, int64_t ns);

/* lightio.c's, for its tests: a loop as lio_loop_create_ex makes one, on
 * kernel, and the counts of its run's passes, of its ring's enters and of
 * the most enters a pass made, since it was made. Read them once the run
 * has returned. */
[[nodiscard]] lc_result_ptr lio_loop_create_on(const lio_ring_kernel *kernel);

/* The opcodes the loop submits, which its ring allows: src/lightio.c says
 * which call submits each */
extern const uint64_t lio_loop_ops;

/* The counts, and the opcodes the loop has staged on its rings since it
 * was made */
typedef struct {
    uint64_t passes;
    uint64_t enters;
    uint64_t most_enters_in_a_pass;
    uint64_t ops_staged;
} lio_loop_counts;

lio_loop_counts lio_loop_counts_of(const lio_loop *loop);

/* The loop's ring, for its tests */
const lio_ring *lio_loop_ring(const lio_loop *loop);

#endif /* LIGHTIO_SRC_RING_H */
