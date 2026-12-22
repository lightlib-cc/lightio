/*
 * lightio_kernel.h — lightio's own copies of the kernel values it uses that
 * lightc's public headers do not give: io_uring's structs, flags and
 * opcodes, which src/ring.c sets the ring up and restricts it with and
 * src/lightio.c writes its requests with, and a few that only the tests
 * use; the accept4 flag of its accepts, send's flag that
 * keeps a peer's reset from raising SIGPIPE, the mmap flag of the ring's
 * mappings, and the timespec its timeouts read. They belong to lightio,
 * not to lightc: src/ring.c and src/lightio.c include lightc's public
 * headers and this file. tests/abi_check.c checks each value, and each
 * struct's layout, against the UAPI headers.
 *
 * The names have lightio's prefix, so that they clash neither with the
 * UAPI's nor with lightc's own, src/kernel.h's.
 */

#ifndef LIGHTIO_SRC_LIGHTIO_KERNEL_H
#define LIGHTIO_SRC_LIGHTIO_KERNEL_H

#include <stdint.h>

/* --- io_uring: the requests --- */

/* The io_uring opcodes of <linux/io_uring.h> that lightio submits: a
 * timeout (Linux 5.4), an accept (5.5), a cancel of a request in flight,
 * found by its user_data (5.5), a read (5.6), of the loop's eventfd, and a
 * send and a receive on a socket (5.6). */
#define LIO_IORING_OP_TIMEOUT       11
#define LIO_IORING_OP_ACCEPT        13
#define LIO_IORING_OP_ASYNC_CANCEL  14
#define LIO_IORING_OP_READ          22
#define LIO_IORING_OP_SEND          26
#define LIO_IORING_OP_RECV          27

/* struct io_uring_sqe of <linux/io_uring.h>, 64 bytes: each field, named
 * as its union's first member where the UAPI has a union. rw_flags is the
 * opcode's own flags, as accept_flags, msg_flags or timeout_flags are. */
typedef struct {
    uint8_t  opcode;
    uint8_t  flags;          /* IOSQE_* */
    uint16_t ioprio;
    int32_t  fd;
    uint64_t off;
    uint64_t addr;
    uint32_t len;
    uint32_t rw_flags;
    uint64_t user_data;
    uint16_t buf_index;
    uint16_t personality;
    int32_t  splice_fd_in;
    uint64_t addr3;
    uint64_t pad2;
} lio_uring_sqe;

/* struct io_uring_cqe, 16 bytes, as a ring set up without
 * IORING_SETUP_CQE32 has it */
typedef struct {
    uint64_t user_data;
    int32_t  res;
    uint32_t flags;          /* IORING_CQE_F_* */
} lio_uring_cqe;

/* The flags of a completion, IORING_CQE_F_*, that src/ops.c checks
 * against what its operation may have (rule 8): a buffer id in the upper
 * 16 bits, only for an operation that selected a buffer; more completions
 * to follow, only for multishot and zero-copy; more bytes waiting on the
 * socket, which a receive or an accept may say; and a zero-copy send's
 * notification. Any other bit set is refused. */
#define LIO_IORING_CQE_F_BUFFER        (1U << 0)
#define LIO_IORING_CQE_F_MORE          (1U << 1)
#define LIO_IORING_CQE_F_SOCK_NONEMPTY (1U << 2)
#define LIO_IORING_CQE_F_NOTIF         (1U << 3)

/* --- io_uring: the set-up --- */

/* struct io_sqring_offsets and struct io_cqring_offsets: where each field
 * of the queues is in the ring's mapping, as io_uring_setup reports it.
 * The last field was resv2 before Linux 6.5, and is user_addr since. */
typedef struct {
    uint32_t head;
    uint32_t tail;
    uint32_t ring_mask;
    uint32_t ring_entries;
    uint32_t flags;
    uint32_t dropped;
    uint32_t array;
    uint32_t resv1;
    uint64_t user_addr;
} lio_sqring_offsets;

typedef struct {
    uint32_t head;
    uint32_t tail;
    uint32_t ring_mask;
    uint32_t ring_entries;
    uint32_t overflow;
    uint32_t cqes;
    uint32_t flags;
    uint32_t resv1;
    uint64_t user_addr;
} lio_cqring_offsets;

/* struct io_uring_params, from which io_uring_setup reads the flags and
 * the completion queue's size, and into which it writes the rest */
typedef struct {
    uint32_t sq_entries;
    uint32_t cq_entries;
    uint32_t flags;
    uint32_t sq_thread_cpu;
    uint32_t sq_thread_idle;
    uint32_t features;
    uint32_t wq_fd;
    uint32_t resv[3];
    lio_sqring_offsets sq_off;
    lio_cqring_offsets cq_off;
} lio_uring_params;

/* The flags of io_uring_setup the ring is set up with: the completion
 * queue's size given (Linux 5.5); the ring disabled until
 * IORING_REGISTER_ENABLE_RINGS (5.10); every SQE an enter offers
 * submitted, even after one that fails (5.18); the kernel's work for the
 * ring that waits for an enter told in the flags of the submission queue
 * (5.19); one task the only one that may submit (6.0); and completions run
 * only by that task, in an enter that waits for them (6.1). */
#define LIO_IORING_SETUP_CQSIZE         (1U << 3)
#define LIO_IORING_SETUP_R_DISABLED     (1U << 6)
#define LIO_IORING_SETUP_SUBMIT_ALL     (1U << 7)
#define LIO_IORING_SETUP_TASKRUN_FLAG   (1U << 9)
#define LIO_IORING_SETUP_SINGLE_ISSUER  (1U << 12)
#define LIO_IORING_SETUP_DEFER_TASKRUN  (1U << 13)

/* The flag of the submission queue's flags, at sq_off.flags, that the
 * kernel sets, on a ring set up with IORING_SETUP_TASKRUN_FLAG, while it
 * holds work of the ring's that only an enter runs */
#define LIO_IORING_SQ_TASKRUN           (1U << 2)

/* The features the ring needs of io_uring_setup: the submission and the
 * completion queues in one mapping (Linux 5.4), and no completion dropped
 * when the completion queue is full (5.5). */
#define LIO_IORING_FEAT_SINGLE_MMAP     (1U << 0)
#define LIO_IORING_FEAT_NODROP          (1U << 1)

/* The offsets that mmap of the ring's fd takes: the queues, and the SQEs */
#define LIO_IORING_OFF_SQ_RING          0ULL
#define LIO_IORING_OFF_SQES             0x10000000ULL

/* io_uring_enter's flag that waits for min_complete completions */
#define LIO_IORING_ENTER_GETEVENTS      (1U << 0)

/* io_uring_register's opcodes, an enum of <linux/io_uring.h>: the
 * restrictions of a ring set up disabled, which allow it what it may do
 * once enabled (Linux 5.10); the enable (5.10); and the probe of the
 * opcodes the kernel knows (5.6), which writes struct io_uring_probe at
 * its arg, and which the ring makes once enabled, with no arg, to see
 * that the kernel refuses it (src/ring.c). */
#define LIO_IORING_REGISTER_PROBE        8
#define LIO_IORING_REGISTER_RESTRICTIONS 11
#define LIO_IORING_REGISTER_ENABLE_RINGS 12

/* struct io_uring_restriction, 16 bytes, an array of which
 * IORING_REGISTER_RESTRICTIONS takes: what each allows, its opcode, an
 * io_uring_register opcode, an SQE opcode, or the SQE flags allowed, as
 * its value, its union's member register_op, sqe_op or sqe_flags. A ring
 * with restrictions allows no other SQE opcode and no flag but those.
 * Once it is enabled, it allows no io_uring_register call but those of
 * its IORING_RESTRICTION_REGISTER_OP entries: up to Linux 6.12 any
 * restriction makes it so, while Linux 7.0 was seen to make it so only
 * for a ring with at least one such entry. The ring has one, for
 * IORING_REGISTER_ENABLE_RINGS, which the kernel refuses an enabled ring
 * with -EBADFD, so that once enabled no call can change it. */
#define LIO_IORING_RESTRICTION_REGISTER_OP       0
#define LIO_IORING_RESTRICTION_SQE_OP            1
#define LIO_IORING_RESTRICTION_SQE_FLAGS_ALLOWED 2

typedef struct {
    uint16_t opcode;
    uint8_t  value;
    uint8_t  resv;
    uint32_t resv2[3];
} lio_uring_restriction;

/* --- io_uring: what only the tests use ---
 *
 * The SQE flags, IOSQE_*, none of which the ring sets or allows, which
 * the tests submit to see each refused; and struct io_uring_probe, which
 * IORING_REGISTER_PROBE writes, here without its array of ops, whose
 * last_op is the last opcode the kernel knows. */
#define LIO_IOSQE_FIXED_FILE        (1U << 0)
#define LIO_IOSQE_IO_DRAIN          (1U << 1)
#define LIO_IOSQE_IO_LINK           (1U << 2)
#define LIO_IOSQE_IO_HARDLINK       (1U << 3)
#define LIO_IOSQE_ASYNC             (1U << 4)
#define LIO_IOSQE_BUFFER_SELECT     (1U << 5)
#define LIO_IOSQE_CQE_SKIP_SUCCESS  (1U << 6)

typedef struct {
    uint8_t  last_op;
    uint8_t  ops_len;
    uint16_t resv;
    uint32_t resv2[3];
} lio_uring_probe;

/* --- Sockets, memory and time --- */

/* accept4's flag that makes the accepted socket close-on-exec, which an
 * IORING_OP_ACCEPT takes in its op flags. The kernel's include/linux/net.h,
 * which is not UAPI, defines SOCK_CLOEXEC as O_CLOEXEC. */
#define LIO_SOCK_CLOEXEC            02000000

/* send's flag that makes a send to a peer that has reset the connection
 * fail with EPIPE, rather than raise SIGPIPE, which an IORING_OP_SEND takes
 * in its op flags. The kernel's include/linux/socket.h, which is not UAPI,
 * defines it, as 0x4000 on both arches. */
#define LIO_MSG_NOSIGNAL            0x4000

/* mmap's flag that faults the pages of a mapping in as it is made, which
 * the ring's mappings take, as lightc's do */
#define LIO_MAP_POPULATE            0x8000

/* struct __kernel_timespec of <linux/time_types.h>, which an
 * IORING_OP_TIMEOUT reads at its addr: 64-bit seconds and nanoseconds on
 * both arches. */
typedef struct {
    int64_t tv_sec;
    int64_t tv_nsec;
} lio_timespec;

/* --- io_uring: the wait of lio_run, bounded by its nearest deadline ---
 *
 * io_uring_enter's flag that says its last two arguments are a struct
 * io_uring_getevents_arg and its size (Linux 5.11), and the feature that
 * io_uring_setup reports for it. The struct's ts names a struct
 * __kernel_timespec, relative to the enter, at which a wait for
 * completions ends with -ETIME; no signal mask is given. The field after
 * sigmask_sz was pad up to Linux 6.12, and is min_wait_usec since, which
 * lightio leaves 0, as 6.1 requires of pad. */
#define LIO_IORING_ENTER_EXT_ARG        (1U << 3)
#define LIO_IORING_FEAT_EXT_ARG         (1U << 8)

typedef struct {
    uint64_t sigmask;
    uint32_t sigmask_sz;
    uint32_t pad;
    uint64_t ts;
} lio_uring_getevents_arg;

#endif /* LIGHTIO_SRC_LIGHTIO_KERNEL_H */
