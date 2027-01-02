/*
 * shim.c — what the hosted lane links in place of the parts of lightc that
 * need lightc's own start: its thread control block, under the TLS keys
 * and lc_call_once; its threads; its panic, which raises SIGABRT through
 * lightc's signal code; and its coroutine stacks, which are here announced
 * to ASan. lightc's tests/fuzz/shim.c gives the heap, as malloc, and the
 * system calls, as syscall(2); src/event.c, src/socket.c, src/string.c
 * and src/time.c are lightc's own, compiled for the lane.
 *
 * Stacks. A coroutine's stack is mapped as lightc maps it, a guard page
 * below `usable` bytes, and its context is set as lightc's
 * lc_coroutine_context_init sets one (src/coroutine.c, which this copies:
 * the entry and the FP control state at the top of the stack), but the
 * entry is the shim's, which tells ASan it has arrived before it calls the
 * loop's. lc_coroutine_switch is the shim's too: it tells ASan which
 * stack it goes to (__sanitizer_start_switch_fiber), switches with
 * lightc's own arch/<arch>/coroutine.S, assembled under another name,
 * and once back tells ASan it has arrived
 * (__sanitizer_finish_switch_fiber). So ASan knows, at every switch, the
 * bounds of the stack that runs, and its reports on a coroutine's frames
 * are right.
 *
 * The stacks of lio_run's tasks (src/task.c) are mapped by the run itself,
 * above a guard of LIO_STACK_GUARD bytes, or a page if larger, and only
 * set up and unmapped here: a stack this shim did not map has that guard,
 * one it mapped a page's, so that ASan is told of the usable stack alone.
 *
 * A stack the loop unmaps is not unmapped: it is poisoned whole, for
 * ASan, and kept, so that a later write into it by the simulated kernel,
 * as into a receive's buffer that the stack held, is a report, and not a
 * write into whatever the address was mapped for next. The simulated
 * kernel is told first (sim_memory_released), and says which request
 * still names memory in it. The SHIM_KEPT newest are kept; an older one
 * is unmapped then.
 */

#define _GNU_SOURCE
/* The C library's headers first, then lightc's, as in sim.c */
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include <lightc/assert.h>
#include <lightc/coroutine.h>
#include <lightc/memory.h>   /* lc_runtime_page_size, which this gives */
#include <lightc/print.h>    /* lc_print_string and lc_print_unsigned, which this gives */
#include <lightc/thread.h>
#include <lightio/lightio.h>
#include "sim.h"

#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#define SHIM_ASAN 1
#endif
#endif
#if defined(__SANITIZE_ADDRESS__)
#define SHIM_ASAN 1
#endif
#ifdef SHIM_ASAN
#include <sanitizer/asan_interface.h>
#include <sanitizer/common_interface_defs.h>
#endif

/* ===== lc_panic ===== */

void lc_panic_at(const char *file, int line, const char *message) {
    fprintf(stderr, "lc_panic: %s:%d: %s\n", file, line, message);
    fflush(stderr);
    abort();
}

/* ===== TLS keys and once: one thread runs the lane's loops ===== */

static _Thread_local void *shim_tls[LC_TLS_MAX_KEYS];
static uint32_t shim_keys;

bool lc_tls_key_create(lc_tls_key *key) {
    if (shim_keys >= LC_TLS_MAX_KEYS) return false;
    *key = shim_keys++;
    return true;
}

void lc_tls_set(lc_tls_key key, void *value) {
    if (key < LC_TLS_MAX_KEYS) shim_tls[key] = value;
}

void *lc_tls_get(lc_tls_key key) {
    return key < LC_TLS_MAX_KEYS ? shim_tls[key] : NULL;
}

void lc_call_once(lc_once *once, lc_once_func func) {
    if (atomic_load(&once->state) == 2) return;
    atomic_store(&once->state, 1);
    func();
    atomic_store(&once->state, 2);
}

/* ===== Threads: none in the lane (lio_loop_run_threaded is not run) ===== */

lc_result lc_thread_create(lc_thread *thread, lc_thread_func func, void *arg) {
    (void)func;
    (void)arg;
    memset(thread, 0, sizeof *thread);
    return lc_err(LC_ERR_NOSYS);
}

void lc_thread_join(lc_thread *thread) {
    (void)thread;
}

/* ===== Coroutine stacks, announced to ASan ===== */

#define SHIM_FIBERS 4096
#define SHIM_KEPT   2048

typedef struct {
    const lc_coroutine_context *context;
    void  *bottom;           /* the usable stack, above the guard */
    size_t size;
    void (*entry)(void);
} shim_fiber;

static shim_fiber shim_fibers[SHIM_FIBERS];
static uint32_t   shim_fiber_count;
static shim_fiber *shim_entering;
[[maybe_unused]] static const void *shim_main_bottom;   /* with ASan only */
[[maybe_unused]] static size_t      shim_main_size;

static struct { void *base; size_t total; } shim_kept[SHIM_KEPT];
static uint32_t shim_kept_next;

/* lightc's switch, arch/<arch>/coroutine.S, assembled with this name */
void lio_sim_raw_switch(lc_coroutine_context *save, lc_coroutine_context *restore);

static size_t shim_page(void) {
    return (size_t)sysconf(_SC_PAGESIZE);
}

/* The stacks this shim mapped, whose guard is a page; the others are the
 * run's, whose guard is LIO_STACK_GUARD, or a page if larger */
static void    *shim_mapped[SHIM_FIBERS];
static uint32_t shim_mapped_count;

static size_t shim_guard(const void *base) {
    for (uint32_t i = 0; i < shim_mapped_count; i++)
        if (shim_mapped[i] == base) return shim_page();
    return shim_page() > LIO_STACK_GUARD ? shim_page() : LIO_STACK_GUARD;
}

/* lightc's runtime page size and the two prints the run's own reports use
 * (src/task.c: the debug build's stack depths, and its panics' text), which
 * lightc's start and print.c give the library and nothing of lightc's here
 * does. */
size_t lc_runtime_page_size(void) {
    return shim_page();
}

void lc_print_string(int32_t fd, const char *str, size_t length) {
    while (length > 0) {
        ssize_t n = write(fd, str, length);
        if (n <= 0) return;
        str += n;
        length -= (size_t)n;
    }
}

void lc_print_unsigned(int32_t fd, uint64_t value) {
    char digits[20];
    size_t n = 0;
    do {
        digits[sizeof digits - 1 - n] = (char)('0' + value % 10);
        value /= 10;
        n++;
    } while (value != 0);
    lc_print_string(fd, digits + sizeof digits - n, n);
}

lc_result_ptr lc_coroutine_stack_map(size_t usable, size_t *total) {
    if (usable == 0) return lc_err_ptr(LC_ERR_INVAL);
    size_t guard = shim_page();
    size_t size = usable + guard;
    void *base = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (base == MAP_FAILED) return lc_err_ptr(LC_ERR_NOMEM);
    if (mprotect(base, guard, PROT_NONE) != 0) {
        (void)munmap(base, size);
        return lc_err_ptr(LC_ERR_NOMEM);
    }
#ifdef SHIM_ASAN
    __asan_unpoison_memory_region((uint8_t *)base + guard, usable);
#endif
    if (shim_mapped_count >= SHIM_FIBERS) abort();
    shim_mapped[shim_mapped_count++] = base;
    *total = size;
    return lc_ok_ptr(base);
}

void lc_coroutine_stack_unmap(void *base, size_t total) {
    if (base == NULL) return;
    size_t guard = shim_guard(base);
    for (uint32_t i = 0; i < shim_mapped_count; i++)
        if (shim_mapped[i] == base) shim_mapped[i] = shim_mapped[--shim_mapped_count];
    sim_memory_released(base, total);
    for (uint32_t i = 0; i < shim_fiber_count; i++) {
        if ((uint8_t *)shim_fibers[i].bottom > (uint8_t *)base &&
            (uint8_t *)shim_fibers[i].bottom < (uint8_t *)base + total) {
            shim_fibers[i] = shim_fibers[--shim_fiber_count];
            i--;
        }
    }
#ifdef SHIM_ASAN
    __asan_poison_memory_region((uint8_t *)base + guard, total - guard);
#endif
    uint32_t slot = shim_kept_next++ % SHIM_KEPT;
    if (shim_kept[slot].base) {
#ifdef SHIM_ASAN
        __asan_unpoison_memory_region(shim_kept[slot].base, shim_kept[slot].total);
#endif
        (void)munmap(shim_kept[slot].base, shim_kept[slot].total);
    }
    shim_kept[slot].base = base;
    shim_kept[slot].total = total;
}

static shim_fiber *shim_fiber_of(const lc_coroutine_context *context) {
    for (uint32_t i = 0; i < shim_fiber_count; i++)
        if (shim_fibers[i].context == context) return &shim_fibers[i];
    return NULL;
}

/* Once a switch has arrived: the stack it came from, which is the
 * thread's own unless it is a fiber's, as the first switch, from the loop
 * into a coroutine, makes it known */
static void shim_arrived(void *fake_stack) {
#ifdef SHIM_ASAN
    const void *from_bottom = NULL;
    size_t from_size = 0;
    __sanitizer_finish_switch_fiber(fake_stack, &from_bottom, &from_size);
    for (uint32_t i = 0; i < shim_fiber_count; i++)
        if (shim_fibers[i].bottom == from_bottom) return;
    if (from_bottom != NULL) {
        shim_main_bottom = from_bottom;
        shim_main_size = from_size;
    }
#else
    (void)fake_stack;
#endif
}

static void shim_entry(void) {
    void (*entry)(void) = shim_entering->entry;
    shim_arrived(NULL);
    entry();
    fprintf(stderr, "shim: a coroutine's entry returned\n");
    abort();
}

void lc_coroutine_context_init(lc_coroutine_context *context, void *base, size_t total, void (*entry)(void)) {
    shim_fiber *f = shim_fiber_of(context);
    if (!f) {
        if (shim_fiber_count >= SHIM_FIBERS) abort();
        f = &shim_fibers[shim_fiber_count++];
    }
    size_t guard = shim_guard(base);
    *f = (shim_fiber){ .context = context, .bottom = (uint8_t *)base + guard, .size = total - guard,
                       .entry = entry };

    /* As lightc's src/coroutine.c: the FP control state, and the entry */
    memset(context, 0, sizeof *context);
    uint64_t *stack_top = (uint64_t *)((uintptr_t)((uint8_t *)base + total) & ~(uintptr_t)15);
#if defined(__x86_64__)
    uint32_t mxcsr;
    uint16_t x87_control;
    __asm__ volatile("stmxcsr %0" : "=m"(mxcsr));
    __asm__ volatile("fnstcw %0" : "=m"(x87_control));
    stack_top -= 3;
    stack_top[0] = (uint64_t)mxcsr | (uint64_t)x87_control << 32;
    stack_top[1] = (uint64_t)(uintptr_t)shim_entry;
    context->rsp = (uint64_t)(uintptr_t)stack_top;
#elif defined(__aarch64__)
    uint64_t fpcr;
    __asm__ volatile("mrs %0, fpcr" : "=r"(fpcr));
    stack_top -= 2;
    stack_top[0] = fpcr;
    context->sp  = (uint64_t)(uintptr_t)stack_top;
    context->x30 = (uint64_t)(uintptr_t)shim_entry;
#endif
}

void lc_coroutine_switch(lc_coroutine_context *save, lc_coroutine_context *restore) {
    shim_fiber *to = shim_fiber_of(restore);
    shim_entering = to;
#ifdef SHIM_ASAN
    void *fake_stack = NULL;
    __sanitizer_start_switch_fiber(&fake_stack, to ? to->bottom : shim_main_bottom,
                                   to ? to->size : shim_main_size);
    lio_sim_raw_switch(save, restore);
    shim_arrived(fake_stack);
#else
    lio_sim_raw_switch(save, restore);
#endif
}
