/*
 * abi_check.c — compile-time check of src/lightio_kernel.h against the
 * Linux UAPI headers.
 *
 * Compiling this file is the whole check: it has no main and is never
 * linked. Each _Static_assert compares a value or a layout of lightio's own
 * copies of the kernel's with the one the kernel headers give for the
 * target arch, so it is compiled once per arch, with that arch's kernel
 * headers installed, as ci/abi-check.sh does:
 *
 *   gcc -std=c2x -ffreestanding -Wall -Wextra -Wpedantic -Werror \
 *       -fsyntax-only tests/abi_check.c
 *   aarch64-linux-gnu-gcc (same flags)
 *
 * lightc's tests/abi_check.c checked these in lightc's tree, where lightio
 * was until it moved here; lightc's public headers are checked there.
 *
 * A value src/lightio_kernel.h adds is checked here too: ci/abi-check.sh
 * fails when a macro of that file is named nowhere in this one.
 */

#include <linux/fcntl.h>       /* O_CLOEXEC */
#include <linux/io_uring.h>    /* struct io_uring_*, IORING_* */
#include <linux/mman.h>        /* MAP_POPULATE */
#include <linux/time_types.h>  /* struct __kernel_timespec */

#include <stddef.h>

#include "../src/lightio_kernel.h"

/* --- Values --- */

#define SAME_VALUE(ours, theirs) \
    _Static_assert((ours) == (theirs), #ours " differs from " #theirs);

/* The io_uring opcodes lightio submits: an enum of <linux/io_uring.h>, so
 * each is compared as a value. */
SAME_VALUE(LIO_IORING_OP_TIMEOUT, IORING_OP_TIMEOUT)
SAME_VALUE(LIO_IORING_OP_ACCEPT, IORING_OP_ACCEPT)
SAME_VALUE(LIO_IORING_OP_ASYNC_CANCEL, IORING_OP_ASYNC_CANCEL)
SAME_VALUE(LIO_IORING_OP_READ, IORING_OP_READ)
SAME_VALUE(LIO_IORING_OP_SEND, IORING_OP_SEND)
SAME_VALUE(LIO_IORING_OP_RECV, IORING_OP_RECV)

/* io_uring_setup's flags and features, the flag of the submission queue's
 * flags the ring reads, the mmap offsets, io_uring_enter's flag and
 * io_uring_register's opcode (an enum), of the ring src/ring.c sets up */
SAME_VALUE(LIO_IORING_SETUP_CQSIZE, IORING_SETUP_CQSIZE)
SAME_VALUE(LIO_IORING_SETUP_R_DISABLED, IORING_SETUP_R_DISABLED)
SAME_VALUE(LIO_IORING_SETUP_SUBMIT_ALL, IORING_SETUP_SUBMIT_ALL)
SAME_VALUE(LIO_IORING_SETUP_TASKRUN_FLAG, IORING_SETUP_TASKRUN_FLAG)
SAME_VALUE(LIO_IORING_SQ_TASKRUN, IORING_SQ_TASKRUN)
SAME_VALUE(LIO_IORING_SETUP_SINGLE_ISSUER, IORING_SETUP_SINGLE_ISSUER)
SAME_VALUE(LIO_IORING_SETUP_DEFER_TASKRUN, IORING_SETUP_DEFER_TASKRUN)
SAME_VALUE(LIO_IORING_FEAT_SINGLE_MMAP, IORING_FEAT_SINGLE_MMAP)
SAME_VALUE(LIO_IORING_FEAT_NODROP, IORING_FEAT_NODROP)
SAME_VALUE(LIO_IORING_OFF_SQ_RING, IORING_OFF_SQ_RING)
SAME_VALUE(LIO_IORING_OFF_SQES, IORING_OFF_SQES)
SAME_VALUE(LIO_IORING_ENTER_GETEVENTS, IORING_ENTER_GETEVENTS)
SAME_VALUE(LIO_IORING_REGISTER_ENABLE_RINGS, IORING_REGISTER_ENABLE_RINGS)

/* The restrictions src/ring.c registers: io_uring_register's opcode, and
 * what each restriction allows (enums); and the probe's opcode (an enum),
 * the call it makes once the ring is enabled, which must be refused */
SAME_VALUE(LIO_IORING_REGISTER_RESTRICTIONS, IORING_REGISTER_RESTRICTIONS)
SAME_VALUE(LIO_IORING_RESTRICTION_REGISTER_OP, IORING_RESTRICTION_REGISTER_OP)
SAME_VALUE(LIO_IORING_RESTRICTION_SQE_OP, IORING_RESTRICTION_SQE_OP)
SAME_VALUE(LIO_IORING_RESTRICTION_SQE_FLAGS_ALLOWED, IORING_RESTRICTION_SQE_FLAGS_ALLOWED)
SAME_VALUE(LIO_IORING_REGISTER_PROBE, IORING_REGISTER_PROBE)

/* The flags of a completion that src/ops.c checks */
SAME_VALUE(LIO_IORING_CQE_F_BUFFER, IORING_CQE_F_BUFFER)
SAME_VALUE(LIO_IORING_CQE_F_MORE, IORING_CQE_F_MORE)
SAME_VALUE(LIO_IORING_CQE_F_SOCK_NONEMPTY, IORING_CQE_F_SOCK_NONEMPTY)
SAME_VALUE(LIO_IORING_CQE_F_NOTIF, IORING_CQE_F_NOTIF)

/* What only the tests use: each SQE flag */
SAME_VALUE(LIO_IOSQE_FIXED_FILE, IOSQE_FIXED_FILE)
SAME_VALUE(LIO_IOSQE_IO_DRAIN, IOSQE_IO_DRAIN)
SAME_VALUE(LIO_IOSQE_IO_LINK, IOSQE_IO_LINK)
SAME_VALUE(LIO_IOSQE_IO_HARDLINK, IOSQE_IO_HARDLINK)
SAME_VALUE(LIO_IOSQE_ASYNC, IOSQE_ASYNC)
SAME_VALUE(LIO_IOSQE_BUFFER_SELECT, IOSQE_BUFFER_SELECT)
SAME_VALUE(LIO_IOSQE_CQE_SKIP_SUCCESS, IOSQE_CQE_SKIP_SUCCESS)

/* accept4's SOCK_CLOEXEC, which the kernel's include/linux/net.h, not
 * UAPI, defines as O_CLOEXEC. */
SAME_VALUE(LIO_SOCK_CLOEXEC, O_CLOEXEC)

/* mmap's MAP_POPULATE */
SAME_VALUE(LIO_MAP_POPULATE, MAP_POPULATE)

/*
 * Not checked against a UAPI header, which does not have it:
 *
 *   LIO_MSG_NOSIGNAL   send's MSG_NOSIGNAL, in the kernel's
 *                      include/linux/socket.h, which is not UAPI. lightc's
 *                      src/kernel.h has it as the same 0x4000. The regress
 *                      program NET-uring-sigpipe checks that the kernel
 *                      takes it: a write to a peer that has reset the
 *                      connection fails with -EPIPE, and the program lives.
 */

/* --- Layouts --- */

/* A struct of ours, field by field, against the UAPI's: where each field
 * is, and its size. SAME_FIELD_AS is for a field the UAPI names
 * otherwise: a union's member, or a field it has renamed. */
#define SAME_FIELD_AS(ours, field, theirs, their_field)                       \
    _Static_assert(offsetof(ours, field) == offsetof(theirs, their_field),   \
                   #ours "." #field " is not where " #theirs " has "          \
                   #their_field);                                            \
    _Static_assert(sizeof(((ours *)0)->field) ==                             \
                   sizeof(((theirs *)0)->their_field),                       \
                   #ours "." #field " is not the size " #theirs " has for "   \
                   #their_field);
#define SAME_FIELD(ours, field, theirs) SAME_FIELD_AS(ours, field, theirs, field)
#define SAME_SIZE(ours, theirs) \
    _Static_assert(sizeof(ours) == sizeof(theirs), #ours " is not the size of " #theirs);

/* IORING_OP_TIMEOUT reads a struct __kernel_timespec at its addr. */
SAME_SIZE(lio_timespec, struct __kernel_timespec)
SAME_FIELD(lio_timespec, tv_sec, struct __kernel_timespec)
SAME_FIELD(lio_timespec, tv_nsec, struct __kernel_timespec)

/* The SQE, each of its fields: those the ring writes, and those it
 * zeroes. rw_flags is also each opcode's flags that lightio sets. */
SAME_SIZE(lio_uring_sqe, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, opcode, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, flags, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, ioprio, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, fd, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, off, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, addr, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, len, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, rw_flags, struct io_uring_sqe)
SAME_FIELD_AS(lio_uring_sqe, rw_flags, struct io_uring_sqe, accept_flags)
SAME_FIELD_AS(lio_uring_sqe, rw_flags, struct io_uring_sqe, msg_flags)
SAME_FIELD_AS(lio_uring_sqe, rw_flags, struct io_uring_sqe, timeout_flags)
SAME_FIELD_AS(lio_uring_sqe, rw_flags, struct io_uring_sqe, cancel_flags)
SAME_FIELD(lio_uring_sqe, user_data, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, buf_index, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, personality, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, splice_fd_in, struct io_uring_sqe)
SAME_FIELD(lio_uring_sqe, addr3, struct io_uring_sqe)
SAME_FIELD_AS(lio_uring_sqe, pad2, struct io_uring_sqe, __pad2)

/* The CQE, of a ring set up without IORING_SETUP_CQE32 */
SAME_SIZE(lio_uring_cqe, struct io_uring_cqe)
SAME_FIELD(lio_uring_cqe, user_data, struct io_uring_cqe)
SAME_FIELD(lio_uring_cqe, res, struct io_uring_cqe)
SAME_FIELD(lio_uring_cqe, flags, struct io_uring_cqe)

/* A restriction, whose value is its union's member: sqe_op, sqe_flags or
 * register_op */
SAME_SIZE(lio_uring_restriction, struct io_uring_restriction)
SAME_FIELD(lio_uring_restriction, opcode, struct io_uring_restriction)
SAME_FIELD_AS(lio_uring_restriction, value, struct io_uring_restriction, sqe_op)
SAME_FIELD_AS(lio_uring_restriction, value, struct io_uring_restriction, sqe_flags)
SAME_FIELD_AS(lio_uring_restriction, value, struct io_uring_restriction, register_op)
SAME_FIELD(lio_uring_restriction, resv, struct io_uring_restriction)
SAME_FIELD(lio_uring_restriction, resv2, struct io_uring_restriction)

/* The probe, which the tests make: its header, without the array of ops,
 * whose size the UAPI's flexible array does not add to */
SAME_SIZE(lio_uring_probe, struct io_uring_probe)
SAME_FIELD(lio_uring_probe, last_op, struct io_uring_probe)
SAME_FIELD(lio_uring_probe, ops_len, struct io_uring_probe)
SAME_FIELD(lio_uring_probe, resv, struct io_uring_probe)
SAME_FIELD(lio_uring_probe, resv2, struct io_uring_probe)

/* io_uring_setup's params, and the offsets it reports in them */
SAME_SIZE(lio_sqring_offsets, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, head, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, tail, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, ring_mask, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, ring_entries, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, flags, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, dropped, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, array, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, resv1, struct io_sqring_offsets)
SAME_FIELD(lio_sqring_offsets, user_addr, struct io_sqring_offsets)

SAME_SIZE(lio_cqring_offsets, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, head, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, tail, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, ring_mask, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, ring_entries, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, overflow, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, cqes, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, flags, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, resv1, struct io_cqring_offsets)
SAME_FIELD(lio_cqring_offsets, user_addr, struct io_cqring_offsets)

SAME_SIZE(lio_uring_params, struct io_uring_params)
SAME_FIELD(lio_uring_params, sq_entries, struct io_uring_params)
SAME_FIELD(lio_uring_params, cq_entries, struct io_uring_params)
SAME_FIELD(lio_uring_params, flags, struct io_uring_params)
SAME_FIELD(lio_uring_params, sq_thread_cpu, struct io_uring_params)
SAME_FIELD(lio_uring_params, sq_thread_idle, struct io_uring_params)
SAME_FIELD(lio_uring_params, features, struct io_uring_params)
SAME_FIELD(lio_uring_params, wq_fd, struct io_uring_params)
SAME_FIELD(lio_uring_params, resv, struct io_uring_params)
SAME_FIELD(lio_uring_params, sq_off, struct io_uring_params)
SAME_FIELD(lio_uring_params, cq_off, struct io_uring_params)

/* lio_run's wait (A.7): io_uring_enter's flag for its extended argument,
 * the feature that says the kernel takes it, and the argument, whose
 * field after sigmask_sz is pad in older UAPI headers and min_wait_usec
 * in newer ones: checked by where it is and its size, through the fields
 * around it, and the whole */
SAME_VALUE(LIO_IORING_ENTER_EXT_ARG, IORING_ENTER_EXT_ARG)
SAME_VALUE(LIO_IORING_FEAT_EXT_ARG, IORING_FEAT_EXT_ARG)
SAME_SIZE(lio_uring_getevents_arg, struct io_uring_getevents_arg)
SAME_FIELD(lio_uring_getevents_arg, sigmask, struct io_uring_getevents_arg)
SAME_FIELD(lio_uring_getevents_arg, sigmask_sz, struct io_uring_getevents_arg)
SAME_FIELD(lio_uring_getevents_arg, ts, struct io_uring_getevents_arg)
_Static_assert(offsetof(lio_uring_getevents_arg, pad) ==
                   offsetof(struct io_uring_getevents_arg, sigmask_sz) + sizeof(uint32_t) &&
               offsetof(lio_uring_getevents_arg, pad) + sizeof(uint32_t) ==
                   offsetof(struct io_uring_getevents_arg, ts),
               "lio_uring_getevents_arg.pad is not the 32 bits between sigmask_sz and ts");
