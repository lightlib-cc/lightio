#ifndef LIGHTIO_VERSION_H
#define LIGHTIO_VERSION_H

#include <stdint.h>

/*
 * The version of lightio, and the one place it is written: configure reads
 * it from here. <lightio/lightio.h> includes this header.
 *
 * As lightc's, a tree between two releases says the last one, until the
 * next one's release commit.
 */
#define LIO_VERSION_MAJOR 0
#define LIO_VERSION_MINOR 1
#define LIO_VERSION_PATCH 1

/* The version as one integer: major * 10000 + minor * 100 + patch. */
[[gnu::const]]
static inline int32_t lio_version(void) {
    return LIO_VERSION_MAJOR * 10000 + LIO_VERSION_MINOR * 100 + LIO_VERSION_PATCH;
}

/*
 * The ABI tag, lio_abi_MAJOR_MINOR, such as lio_abi_0_1: liblightio.a
 * defines it, and each object compiled with these headers refers to it. A
 * program built with the headers of one minor version and linked with the
 * library of another then fails to link, with "undefined reference to
 * `lio_abi_...'", instead of running with calls and structs of two
 * versions. Patch versions share a tag: they keep the ABI.
 *
 * The reference is a word in .lightc_abi, the section of lightc's own tag,
 * so that lightc's linker scripts, which KEEP that section through
 * --gc-sections, keep this one too; a section of lightio's own, which
 * nothing refers to, would be dropped, and its reference never checked.
 * The section is not loaded, so it costs the program no memory, and the
 * library defines the tag as an absolute symbol, which takes no space. A
 * shared object compiled with -fPIC has no reference, as it has none to
 * lightc's tag. A PIE program has one.
 *
 * lightc 0.2.x's liblightc.a still holds a copy of the lio_ functions of
 * its own, which defines no such tag: a program compiled with these
 * headers and linked with that copy alone fails to link too.
 */
#define LIO_ABI_NAME_(major, minor) lio_abi_##major##_##minor
#define LIO_ABI_NAME(major, minor)  LIO_ABI_NAME_(major, minor)
#define LIO_ABI_STRING_(name)       #name
#define LIO_ABI_STRING(name)        LIO_ABI_STRING_(name)
#define LIO_ABI_TAG                 LIO_ABI_NAME(LIO_VERSION_MAJOR, LIO_VERSION_MINOR)

#if !defined(__PIC__) || defined(__PIE__)
__asm__(".pushsection .lightc_abi,\"\",%progbits\n\t"
        ".quad " LIO_ABI_STRING(LIO_ABI_TAG) "\n\t"
        ".popsection");
#endif

/*
 * Feature macros. LIO_HAS_<NAME> is defined when these headers have what
 * the comment above it names: LIO_HAS_IDLE_LIMIT when they have
 * lio_loop_set_idle_limit, lio_loop_idle_limit and their macros. So a
 * program tests for what it uses rather than for a version:
 *
 *     #ifdef LIO_HAS_IDLE_LIMIT
 *     if (lio_loop_set_idle_limit(loop, 10000).error) return 1;
 *     #endif
 *
 * The value of each is the number of the release that brought it: its
 * version as lio_version() gives it, times 100, plus its release
 * candidate, or 99 for the release itself. 0.1.0 is 10099, and a 0.2.0-rc1
 * would be 20001. A tree between two releases has the macros of the next,
 * with its number. Once its release is out, a macro keeps its value and
 * what it covers. A later minor version that removes what it covers
 * removes the macro too, so #ifdef LIO_HAS_IDLE_LIMIT always means that
 * lightio has all the macro covers. #if LIO_HAS_IDLE_LIMIT works too, but
 * -Wundef warns of it where the macro is not defined, as in a lightio
 * older than its release.
 *
 * LIO_HAS_LOOP_ERROR and LIO_HAS_LOOP_CREATE_EX take the place of lightc's
 * LC_HAS_LIO_LOOP_ERROR and LC_HAS_LIO_LOOP_CREATE_EX, which lightc 0.2.x
 * defines for its own copy of lightio, and which go with that copy. The
 * other macros of 0.1.0 name what that copy does not have.
 */

/* 0.1.0 */
/* lio_loop_error */
#define LIO_HAS_LOOP_ERROR       10099
/* lio_loop_create_ex */
#define LIO_HAS_LOOP_CREATE_EX   10099
/* lio_loop_set_idle_limit, lio_loop_idle_limit, LIO_IDLE_LIMIT_DEFAULT_MS,
 * LIO_IDLE_LIMIT_MAX_MS and LIO_NO_IDLE_LIMIT: each read, and each send of
 * a write, that waits for its peer longer than the limit gives
 * -LC_ERR_TIMEDOUT */
#define LIO_HAS_IDLE_LIMIT       10099
/* lio_sleep returns an int32_t: 0 once it has slept, or a negative error */
#define LIO_HAS_SLEEP_RESULT     10099
/* lio_write returns the count of the bytes sent before a send that failed,
 * rather than its error, and refuses a count above INT32_MAX with -EINVAL */
#define LIO_HAS_WRITE_PARTIAL    10099

/* 0.2.0 */
/* lio_run, lio_options and lio_options_default, lio_spawn,
 * lio_spawn_sized, lio_scope and its open, cancel and close, lio_yield;
 * lio_deadline, LIO_NO_DEADLINE, lio_now, lio_after_ms and lio_after_ns;
 * the stack classes LIO_STACK_* and the LIO_MAX_* defaults and limits */
#define LIO_HAS_TASKS            20099

/* lio_sleep_until, and the waits of lio_run bounded by their deadlines in
 * the kernel's wait */
#define LIO_HAS_SLEEP_UNTIL      20099

/* A.6: lio_grace; every wait of a cancelled task ended by the cancel once
 * reaped, LC_ERR_CANCELED; the end of a run, which cancels every task and
 * gives up those not ended within its bound, and an io_uring that fails
 * ending the run with its errno, lio_run's .value counting the tasks given
 * up */
#define LIO_HAS_GRACE            20099

/* lio_handle, lio_handle_result, lio_adopt, lio_release and lio_close of
 * a handle; lio_options' max_handles, LIO_MAX_HANDLES_DEFAULT and
 * LIO_MAX_HANDLES_LIMIT; and lio_stream_close, which 0.1.x named
 * lio_close */
#define LIO_HAS_HANDLES          20099

/* lio_options' every cap and bound: max_connections, max_per_peer,
 * buffers, buffer_size, kernel_workers, idle_ms, grace_ms, stop_ms and
 * modules beside those above, with their LIO_*_DEFAULT and LIO_*_LIMIT;
 * lio_caps and lio_caps_met, which count how often each cap was met; and
 * a run's table of operations and ring sized from its max_tasks */
#define LIO_HAS_LIMITS           20099

/* A.9: lio_stopper, LIO_STOPPER_INIT, LIO_STOPPER_MARK and lio_stop, and
 * lio_options' stopper: a run stopped from any thread or signal handler,
 * a stop made before the run kept for it */
#define LIO_HAS_STOPPER          20099

#endif /* LIGHTIO_VERSION_H */
