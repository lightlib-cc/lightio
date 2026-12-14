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
#include <linux/io_uring.h>    /* IORING_OP_* */
#include <linux/time_types.h>  /* struct __kernel_timespec */

#include <stddef.h>

#include "../src/lightio_kernel.h"

/* --- Values --- */

/* The io_uring opcodes lightio submits through lc_async_submit_raw: an
 * enum of <linux/io_uring.h>, so each is compared as a value. */
_Static_assert(LIO_IORING_OP_TIMEOUT == IORING_OP_TIMEOUT,
               "LIO_IORING_OP_TIMEOUT differs from IORING_OP_TIMEOUT");
_Static_assert(LIO_IORING_OP_ACCEPT == IORING_OP_ACCEPT,
               "LIO_IORING_OP_ACCEPT differs from IORING_OP_ACCEPT");
_Static_assert(LIO_IORING_OP_ASYNC_CANCEL == IORING_OP_ASYNC_CANCEL,
               "LIO_IORING_OP_ASYNC_CANCEL differs from IORING_OP_ASYNC_CANCEL");

/* accept4's SOCK_CLOEXEC, which the kernel's include/linux/net.h, not
 * UAPI, defines as O_CLOEXEC. */
_Static_assert(LIO_SOCK_CLOEXEC == O_CLOEXEC,
               "LIO_SOCK_CLOEXEC differs from O_CLOEXEC");

/* --- Layouts --- */

/* IORING_OP_TIMEOUT reads a struct __kernel_timespec at its addr. */
#define SAME_FIELD(ours, field, theirs)                                       \
    _Static_assert(offsetof(ours, field) == offsetof(theirs, field),         \
                   #ours "." #field " is not where " #theirs " has it");      \
    _Static_assert(sizeof(((ours *)0)->field) == sizeof(((theirs *)0)->field), \
                   #ours "." #field " is not the size " #theirs " has");
_Static_assert(sizeof(lio_timespec) == sizeof(struct __kernel_timespec),
               "lio_timespec is not the size of struct __kernel_timespec");
SAME_FIELD(lio_timespec, tv_sec, struct __kernel_timespec)
SAME_FIELD(lio_timespec, tv_nsec, struct __kernel_timespec)
