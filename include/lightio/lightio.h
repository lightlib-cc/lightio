#ifndef LIGHTIO_H
#define LIGHTIO_H

#include <lightc/types.h>
#include <lightio/version.h>

/*
 * lightio — ultrafast async I/O framework.
 *
 * Coroutines + io_uring. User code looks synchronous but runs fully async.
 * Each connection gets its own coroutine. Read/write suspend the coroutine.
 * The event loop drives io_uring and resumes coroutines on completion.
 *
 *   void handle(lio_stream *s) {
 *       char buf[4096];
 *       int32_t n = lio_read(s, buf, sizeof(buf));
 *       lio_write(s, response, len);
 *   }
 *
 *   lio_loop *loop = lio_loop_create();
 *   lio_tcp_serve(loop, 8080, handle);
 *   lio_loop_run(loop);
 *
 * The kernel: Linux 6.1 or newer, the oldest long-term kernel still
 * maintained. Where there is no io_uring, or it is not allowed, or it
 * lacks what the loop's ring is set up with, as before 6.1, no loop is
 * made, and lio_loop_create_ex says why.
 *
 * The limits, which are fixed:
 *   - A loop serves at most 1,024 connections at once, each with a
 *     coroutine of its own; lio_loop_run_threaded gives each worker a loop
 *     of its own, with as many. A loop with all 1,024 accepts no more until
 *     one ends: a connection that comes meanwhile waits in the listener's
 *     backlog, unaccepted, as lio_tcp_serve says.
 *   - Each handler runs on a stack of its own of 64 KiB, with a guard page
 *     below it: a handler whose frames need more dies of SIGSEGV where it
 *     overflows, instead of writing into the memory below its stack.
 *   - lio_tcp_serve listens on every IPv4 address of the host, 0.0.0.0, so
 *     on every interface and not on the loopback alone, and only over IPv4.
 * And one a program sets, the idle limit, 30 s unless it says otherwise:
 * each lio_read, and each send of lio_write, that waits longer for the
 * peer gives -LC_ERR_TIMEDOUT, so that a peer that sends and receives
 * nothing cannot hold a connection, and its slot, for ever. See
 * lio_loop_set_idle_limit.
 *
 * Misuse stops the program. A call that only a mistake of the program can
 * make, and that would corrupt memory if it went on, ends the process with
 * lc_panic, which prints the call's name and why, as each call below says,
 * and does so in every build.
 *
 * <lightio/version.h>, included above, gives lightio's version, the ABI
 * tag that keeps a program from linking with a library of another minor
 * version, and the feature macros, LIO_HAS_<NAME>, that a program tests
 * for a call. */

/* Forward declarations */
typedef struct lio_loop lio_loop;
typedef struct lio_stream lio_stream;

/* Connection handler — called in its own coroutine */
typedef void (*lio_handler)(lio_stream *stream);

/* --- Event Loop --- */

/* Create an event loop with its own io_uring ring, and an eventfd by which
 * lio_loop_stop wakes it. Both fds are close-on-exec. Returns NULL when one
 * cannot be made, as where io_uring is not available.
 *
 * The ring can do only what the loop does. Before it is enabled, it is
 * restricted (IORING_REGISTER_RESTRICTIONS) to the operations the loop
 * submits: an accept, a receive, a send, a read of the loop's eventfd, a
 * timeout and a cancel. The kernel refuses any other, and any request
 * with an SQE flag, so that a defect that wrote a request of another kind
 * into the ring could not open a file or connect a socket through it,
 * which a seccomp filter, which sees only io_uring_enter, would not see.
 * Once the ring is enabled, as the loop's run takes it, no
 * io_uring_register call can change it: the restrictions allow only the
 * enable, which the kernel refuses an enabled ring. They cannot be
 * widened, and a ring the loop makes again, for a run on another thread or
 * in a child of fork, has them too. Where the kernel will not take them,
 * no ring is made, and no loop. A run checks, as it enables the ring, that
 * the kernel refuses a register call they do not allow, with one that
 * could change nothing; where it does not, the ring is closed, and the run
 * returns at once with LC_ERR_OPNOTSUPP.
 *
 * lightio takes one of the LC_TLS_MAX_KEYS keys of <lightc/thread.h>, for
 * each thread's current loop, which the first create of the process makes:
 * when every key is taken by then, no loop can be made, and every create
 * returns NULL. */
lio_loop *lio_loop_create(void);

/* Create an event loop as lio_loop_create does, and say why one cannot be
 * made, where lio_loop_create returns NULL. .error is LC_ERR_NOMEM, or the
 * errno of io_uring_setup, or of io_uring_register as it restricts the
 * ring: LC_ERR_NOSYS or LC_ERR_PERM where io_uring is not available or not
 * allowed, and LC_ERR_MFILE at the fd limit. It is LC_ERR_OPNOTSUPP where
 * io_uring lacks a set-up flag of Linux 6.1's that the ring needs, or the
 * restrictions, or reports queues that do not fit the memory it maps for
 * them, and the errno of mmap or madvise where the ring's queues cannot be
 * mapped, or kept from a child of fork, as LC_ERR_NOMEM. The eventfd can
 * meet the fd limit too, with LC_ERR_MFILE or LC_ERR_NFILE. It is
 * LC_ERR_AGAIN when lightio's TLS key could not be made, as every key was
 * taken. */
[[nodiscard]] lc_result_ptr lio_loop_create_ex(void);

/* Destroy the loop and free what it holds.
 *
 * Nothing it holds outlives it in the kernel. A run leaves nothing in
 * flight on the loop's ring as it returns, as lio_loop_run says, so the
 * destroy closes each connection's socket, unmaps each coroutine's stack
 * and closes the ring, then closes the listener, so that its port binds
 * again at once, and the eventfd. A handler suspended in lio_read,
 * lio_write or lio_sleep is not resumed: it never returns from the call,
 * and what it allocated stays allocated.
 *
 * What a run could not end, as when io_uring failed, the destroy cancels,
 * with IORING_OP_ASYNC_CANCEL, and reaps until none is in flight, before
 * it closes and unmaps anything; a cancel that finds a request running
 * gets shutdown(2) on its socket, and a connection accepted meanwhile is
 * closed unserved. The wait is bounded, by 1 s: a request still in flight
 * then, or when io_uring fails, as it does for a destroy on another thread
 * than the run's, gets shutdown(2) on its socket, and the stack it may
 * write into stays mapped, unused, as does the loop's memory if its
 * eventfd's read is among them. In a child of fork, whose copy of the loop
 * shares the parent's ring, the requests are the parent's: there it closes
 * its copies of the fds and unmaps its copies of the stacks, and cancels
 * none.
 *
 * Call it once the loop's run, of lio_loop_run or lio_loop_run_threaded,
 * has returned, or before any. While a run goes, a destroy is refused with
 * lc_panic: from inside the run, as from a handler, it would unmap the
 * stack the handler runs on, and from another thread it would free the
 * loop under the run. So is one in a child of fork that was forked from
 * inside the run, which runs on the copy of such a stack; one forked by
 * another thread may destroy its copy. A NULL loop is ignored. */
void lio_loop_destroy(lio_loop *loop);

/* Run the loop until lio_loop_stop, or until io_uring fails with an error it
 * cannot wait out, such as EBADF; lio_loop_error then gives the errno. It
 * returns at once for a stop made before it, and soon after one made while
 * it runs, idle or not, from any thread or signal handler.
 *
 * It also returns once an error of its listener's has stopped its
 * accepting and its connections have finished, as lio_tcp_serve says. A
 * stop ends a run whose accept is backing off as soon as any other: the
 * run cancels the backoff's timeout, and returns with none in flight,
 * unless io_uring has failed.
 *
 * As it returns, the run leaves nothing in flight on the loop's ring: it
 * cancels the accept, and each connection's lio_read, lio_write or
 * lio_sleep, and reaps them, within 1 s. A handler suspended in one sees
 * nothing of it: the next run makes its request again, and a sleep then
 * waits what was left of its time, while a request that completed before
 * its cancel keeps what it did, and its handler resumes with it at the
 * next run, as does a connection accepted meanwhile. A request still in
 * flight at the bound, or when io_uring fails, is left to lio_loop_destroy.
 *
 * The loop's ring takes the io_uring_enter calls of one thread only, the
 * one whose run first used it. A later run on another thread, or in a
 * child of fork, makes the loop a ring of its own before its first pass,
 * and returns at once, with the errno lio_loop_error gives, when it
 * cannot: an errno of the ring's set-up, as lio_loop_create_ex lists them,
 * or LC_ERR_EXIST when the last run left requests in flight on the old
 * one. Any run, the first too, returns at once with LC_ERR_OPNOTSUPP when
 * the kernel does not hold the ring it enables to its restrictions, as
 * lio_loop_create says.
 *
 * A loop runs once at a time. A run of a loop whose run, of this or of
 * lio_loop_run_threaded, is going, from one of its handlers or from
 * another thread, is refused with lc_panic: it would save its own context
 * over the first run's, which would go on in a dead frame. A handler may
 * run a loop of its own, another one. */
void lio_loop_run(lio_loop *loop);

/* Ask the loop to stop, from any thread or from a signal handler. The loop's
 * run, of lio_loop_run or lio_loop_run_threaded, returns soon after: the
 * stop writes the loop's eventfd, which ends its wait. Made while no run is
 * going, the stop is kept for the next, which returns at once; a run clears
 * it as it returns, so it stops one run only. It sets an atomic flag and
 * makes one write(2), taking no lock and allocating nothing, so a signal
 * handler may call it whatever the thread it interrupts was doing, even
 * running this loop. */
void lio_loop_stop(lio_loop *loop);

/* Return the errno that made the last lio_loop_run or lio_loop_run_threaded
 * return, or 0 when it returned because the loop was stopped or had no work.
 * EINTR, EAGAIN and EBUSY never stop it. For lio_loop_run_threaded it is the
 * errno of the first worker joined that stopped on one; that worker stops
 * alone, and the call still returns only after lio_loop_stop. The one
 * exception: lio_loop_run_threaded also returns, its workers stopped, when
 * the read of the eventfd it waits in fails, as when the program closed that
 * fd, and this is then that read's errno.
 *
 * When an error stopped the loop's accepting, as lio_tcp_serve says, it is
 * that errno, however the run then returned, unless io_uring failed too;
 * and so it is for each later run of the loop, until lio_tcp_serve gives it
 * a new listener. */
int32_t lio_loop_error(const lio_loop *loop);

/* Run the loop's listener on thread_count worker threads until lio_loop_stop,
 * and return how many started. Each worker gets a loop, an io_uring ring and
 * a coroutine pool of its own, and the kernel distributes connections across
 * workers. Call lio_tcp_serve() first, then this instead of lio_loop_run().
 * thread_count 0 means 4, and more than 16 means 16.
 *
 * It creates each worker's loop in the calling thread, with the loop's idle
 * limit, then starts the worker's thread; a worker whose loop or thread
 * cannot be made is left out.
 * Once stopped, it returns the number of workers that started in .value.
 * When none starts it returns at once, with the errno of the first that
 * failed, such as LC_ERR_MFILE for a loop or LC_ERR_AGAIN for a thread, and
 * with LC_ERR_BADF when the loop has no listener, as when lio_tcp_serve was
 * not called or failed. lio_loop_error then gives that errno too.
 *
 * The calling thread waits for the stop in read(2) of the loop's eventfd,
 * which lio_loop_stop writes, then stops each worker's loop the same way,
 * and joins the workers: it returns soon after the stop, with no connection
 * to its own listener, so on port 0 too, and in a network namespace whose
 * loopback is down. A stop made before the call is kept: the workers start,
 * stop at once and are joined, and the call returns their number.
 *
 * Each worker, as its run returns, tears its loop down as lio_loop_destroy
 * does, but for the listener, which is the caller's: its connections are
 * closed, their handlers not resumed, its coroutines' stacks unmapped, and
 * nothing is left in flight on its ring, no accept on the listener either.
 * So the process holds the fds and memory once the call returns that it
 * held before, and the listener's port binds again at once after
 * lio_loop_destroy. When a worker finds the listener's fd closed or another
 * file's, as EBADF or ENOTSOCK say, the loop drops it, as lio_tcp_serve
 * says, and a later call fails at once with that errno.
 *
 * It is a run of the loop, as lio_loop_run is: called on a loop whose run
 * is going, it is refused with lc_panic, and so is lio_loop_run on the
 * loop while it waits. */
[[nodiscard]] lc_result lio_loop_run_threaded(lio_loop *loop, uint32_t thread_count);

/* --- Idle limit --- */

/* The idle limit a loop starts with: 30 s. */
#define LIO_IDLE_LIMIT_DEFAULT_MS 30000

/* The longest idle limit, one day, in ms. A longer one is more likely a
 * mistake of units, as of nanoseconds given as milliseconds, than a wait a
 * server means; a program that means to wait for a peer for ever says so
 * with LIO_NO_IDLE_LIMIT. */
#define LIO_IDLE_LIMIT_MAX_MS 86400000

/* The idle limit that is none: a read or send then waits for its peer for
 * as long as the peer likes, which a program has to ask for by name. */
#define LIO_NO_IDLE_LIMIT INT64_MAX

/* Set the loop's idle limit, in milliseconds: from 1 to
 * LIO_IDLE_LIMIT_MAX_MS, or LIO_NO_IDLE_LIMIT, which turns it off. Any
 * other value, 0 among them, gets LC_ERR_INVAL, and the limit stays as it
 * was. A loop starts with LIO_IDLE_LIMIT_DEFAULT_MS.
 *
 * A wait of a handler for its peer, a lio_read or one of the sends of a
 * lio_write, that lasts longer than the limit is cancelled, and the call
 * gives -LC_ERR_TIMEDOUT, as lio_read and lio_write say. Each such wait
 * has a limit of its own, from when it began: a peer that sends or reads
 * nothing for that long loses the wait, whatever it did before, and a
 * handler that gives up on such a peer, by returning, gives its slot back
 * to the loop. Each pass of the loop finds the waits past their limit, in
 * a list ordered by when they end, so that it looks at those and one more,
 * and not at every connection; the loop's wait for the kernel ends at the
 * first of them, so that an idle loop wakes for nothing else. A wait is
 * never cut before the limit has passed, and is cut soon after it, within
 * two passes of the loop, and 100 ms more should the kernel be in the
 * middle of the request then: its socket is then shut down. The second
 * pass is for what the peer sent before the loop found the wait past its
 * limit, as while a handler kept the loop's thread busy: the kernel ends
 * the wait with it once the loop has been to the kernel, and the wait is
 * not cut. lio_sleep has a bound of its own, its time, and the idle limit
 * does not cut it.
 *
 * It may be called from any thread, at any time. A wait takes the limit
 * the loop has as the pass of the loop in which it began ends, which is
 * before the loop waits for the kernel again, and keeps it: a change
 * applies to the waits that begin after it, and those under way keep
 * theirs, or none. lio_loop_run_threaded gives each worker's loop the
 * limit the loop has as the call begins. */
[[nodiscard]] lc_result lio_loop_set_idle_limit(lio_loop *loop, int64_t milliseconds);

/* Return the loop's idle limit, in milliseconds, or LIO_NO_IDLE_LIMIT. */
int64_t lio_loop_idle_limit(const lio_loop *loop);

/* --- TCP Server --- */

/* Listen on port and call handler for each connection (one coroutine each).
 *
 * The listener is a TCP socket over IPv4 bound to 0.0.0.0, every address
 * of the host: any host that can reach one of its interfaces can connect.
 * Port 0 takes one the kernel picks. Its backlog is 128 connections.
 *
 * The loop keeps one accept in flight on the listener while it has a slot
 * free for a connection. With all 1,024 taken it has none in flight: a
 * connection that comes then waits in the listener's backlog, neither
 * accepted nor closed, and the loop accepts it once a handler has
 * returned and its slot is free. A connection that finds the backlog full
 * too waits as the kernel makes it, as its SYN is not answered and its
 * client sends it again. An accept that fails is dealt with by its errno:
 *   - ECONNABORTED and EINTR end that try: the loop accepts again at once.
 *   - EMFILE, ENFILE, ENOBUFS and ENOMEM last until an fd or memory is
 *     freed: the loop waits before it tries again, with an IORING_OP_TIMEOUT
 *     of 10 ms after the first such failure, twice as long after each next
 *     one up to 100 ms, and 10 ms again once an accept succeeds. Any other
 *     errno backs off the same. It serves its connections meanwhile, and a
 *     connection that comes waits in the listener's backlog, so at the fd
 *     limit the loop serves the next one within 100 ms of an fd's freeing,
 *     without spinning.
 *   - EINVAL, EBADF and ENOTSOCK are the listener's own, as when it was
 *     shut down, closed or replaced by a file that is no socket: the loop
 *     stops accepting, serves its connections until they finish, and then
 *     its run returns, with that errno for lio_loop_error. A worker of
 *     lio_loop_run_threaded so ends alone, as on an io_uring error. The
 *     loop stops accepting so too should a backoff's timeout fail, with
 *     the timeout's errno, rather than try again at once.
 *
 * EBADF and ENOTSOCK say that the listener's fd number is not the
 * listener's any more: the program closed it, or made it another file. The
 * loop then drops the number, and closes it neither in lio_loop_destroy
 * nor in a later lio_tcp_serve, as it may be the program's file by then.
 *
 * A loop has one listener. While it has one that accepts, a second call
 * fails with LC_ERR_BUSY and makes no socket. Once an error has stopped
 * the accepting, a call gives the loop a new listener, and closes the old
 * one if the loop still holds it. The listener has SO_REUSEADDR, so that
 * the port binds again at once after the loop, past the loop's own closed
 * connections in TIME_WAIT; the call fails with the errno of setsockopt,
 * as of socket, bind and listen, when it cannot be set. */
[[nodiscard]] lc_result lio_tcp_serve(lio_loop *loop, uint16_t port, lio_handler handler);

/* --- Async I/O (call from within a handler coroutine) ---
 *
 * Each call below takes the stream the loop gave the handler, and only
 * from that handler, while it runs. A call with another handler's stream,
 * from outside every handler (as from another thread, from a signal
 * handler, or after the run), or with a stream whose handler has returned,
 * is refused with lc_panic, which names the call. A stream kept after its
 * handler returned is its slot's, which a later connection takes, and in
 * the handler of that connection it is that handler's own stream. */

/* Read up to count bytes. Returns bytes read, 0 on EOF, negative on error.
 * A read that waits for the peer longer than the loop's idle limit gives
 * -LC_ERR_TIMEDOUT, and has read nothing: what the peer sends after it is
 * there for the next read, unless the loop had to shut the socket down, as
 * lio_loop_set_idle_limit says. */
int32_t lio_read(lio_stream *stream, void *buf, uint32_t count);

/* Write count bytes, of at most INT32_MAX: a larger count gets -EINVAL, and
 * nothing is sent. It sends until every byte has gone to the socket, and
 * returns count. A send that fails before any byte has gone gives its
 * error, negative. One that fails after some have gone, or a send that
 * cannot be queued then, ends the write with the count of those bytes,
 * fewer than count, and not with the error: the bytes after them were not
 * sent, and a next write on the stream gets the error, if it lasts. A byte
 * that has gone to the socket is the kernel's to send, which a reset of
 * the connection can still stop before the peer gets it. A peer that has
 * closed gives -EPIPE or -ECONNRESET, not a SIGPIPE: it is a send with
 * MSG_NOSIGNAL. Each send waits for the peer to make room, as it reads,
 * within the loop's idle limit: one that waits longer fails with
 * -LC_ERR_TIMEDOUT, so that the write gives that, or the count sent before
 * it, as for any error. */
int32_t lio_write(lio_stream *stream, const void *buf, uint32_t count);

/* Close the stream. 0.1.x's lio_close, renamed in 0.2.0, as lio_close now
 * takes a handle (below). */
void lio_stream_close(lio_stream *stream);

/* Get the file descriptor (e.g., for logging). */
int32_t lio_stream_fd(const lio_stream *stream);

/* --- Timer --- */

/* Sleep for the given number of milliseconds, 0 or more, and return 0 once
 * they have passed. Suspends the coroutine. A negative time gets -EINVAL,
 * at once. A timeout that cannot be queued, as when the ring's submission
 * queue stays full, gets the submission's error, negative, at once, and a
 * timeout the kernel refuses gets the kernel's. None of them has slept: a
 * loop that sleeps until something changes stops on the error, rather
 * than spin. The time is the sleep's bound: the loop's idle limit, which
 * is for waits for the peer, does not cut it. */
int32_t lio_sleep(lio_stream *stream, int64_t milliseconds);

/* ========================================================================
 * Tasks and scopes: the core of 0.2.0
 *
 * lio_run makes a loop on the calling thread, runs a function as its first
 * task, and returns once that task has ended. Each task is a coroutine of
 * the loop's, with a stack of its own, and lives in a scope: a task opens
 * a scope, spawns tasks into it, and closes it, and the close returns only
 * once every task of the scope has ended, so no task outlives its scope,
 * and a task may use what the task that opened its scope owns.
 *
 *   static void child(void *arg) { struct job *job = arg; ... }
 *
 *   static void program(void *arg) {
 *       lio_scope scope;
 *       lio_scope_open(&scope);
 *       for (size_t i = 0; i < JOBS; i++)
 *           if (lio_spawn(&scope, child, &jobs[i]).error) break;  // LC_ERR_AGAIN at a cap
 *       (void)lio_scope_close(&scope, lio_after_ms(5000));
 *   }
 *
 *   lio_options options = lio_options_default();
 *   return lio_run(&options, program, NULL).error ? 1 : 0;
 *
 * The tasks of a loop run one at a time, on the loop's thread, each until
 * it waits: in lio_yield, lio_scope_close or lio_sleep_until in this
 * release, each with a deadline but lio_yield. A pass of the
 * loop runs each task that was ready as the pass began once, so a task
 * that never waits holds the others back by one turn of the loop, not for
 * ever; a pass's cost does not depend on how many tasks wait.
 *
 * Misuse stops the program, as with the loop above: a call that only a
 * mistake of the program can make ends the process with lc_panic, in every
 * build, as each call says. Tasks are not pre-empted: a task that never
 * calls lio_yield, nor any call that waits, holds its loop's thread.
 *
 * The 0.1.x loop above (lio_loop_*, lio_tcp_serve and the calls on a
 * stream) goes on as it was, alongside; its handlers are not tasks, and
 * the calls of this part panic in them, as outside any task.
 * ======================================================================== */

/* A deadline: an absolute time on CLOCK_MONOTONIC, in nanoseconds, in a
 * struct so that no plain integer passes for one. */
typedef struct {
    int64_t ns;
} lio_deadline;

/* The deadline that never comes, which a caller writes to wait for as
 * long as it takes. */
#define LIO_NO_DEADLINE ((lio_deadline){ INT64_MAX })

/* The monotonic clock now, as a deadline: one that has just passed.
 * Outside a run, 0 if the clock cannot be read, as under a seccomp filter
 * that refuses clock_gettime: a deadline long passed. Inside one, the
 * clock was readable as the run began (lio_run), and one that cannot be
 * read any more stops the program, as no deadline could be kept. */
lio_deadline lio_now(void);

/* lio_now() and `milliseconds` more, saturating: a time past the clock's
 * range gives LIO_NO_DEADLINE, and one before 0 gives 0, a deadline long
 * passed. A negative count gives a deadline in the past. */
lio_deadline lio_after_ms(int64_t milliseconds);

/* As lio_after_ms, in nanoseconds. */
lio_deadline lio_after_ns(int64_t nanoseconds);

/* The classes of a task's stack: the usable bytes of each, each above a
 * guard of LIO_STACK_GUARD bytes that no access may touch, so that an
 * overflow faults with SIGSEGV where it starts, instead of writing below
 * the stack. A stack of a class is mapped as its task is spawned, and
 * unmapped as it ends. */
#define LIO_STACK_16K    (16u * 1024)
#define LIO_STACK_64K    (64u * 1024)
#define LIO_STACK_256K   (256u * 1024)
#define LIO_STACK_1M     (1024u * 1024)
#define LIO_STACK_GUARD  (64u * 1024)

/* The defaults of lio_options, and the ranges of its fields (A.10; those
 * of max_handles are with the handles, below, and those of idle_ms are the
 * idle limit's, above) */
#define LIO_MAX_TASKS_DEFAULT        2048u
#define LIO_MAX_TASKS_LIMIT          32767u
#define LIO_MAX_STACK_BYTES_DEFAULT  (128ull * 1024 * 1024)
#define LIO_MAX_STACK_BYTES_LIMIT    ((uint64_t)LIO_MAX_TASKS_LIMIT * LIO_STACK_1M)
#define LIO_DEFAULT_STACK_DEFAULT    LIO_STACK_64K
#define LIO_MAX_CONNECTIONS_DEFAULT  1024u
#define LIO_MAX_CONNECTIONS_LIMIT    LIO_MAX_HANDLES_LIMIT
#define LIO_MAX_PER_PEER_DEFAULT     64u
#define LIO_MAX_PER_PEER_LIMIT       LIO_MAX_HANDLES_LIMIT
#define LIO_BUFFERS_DEFAULT          1024u
#define LIO_BUFFERS_LIMIT            32768u
#define LIO_BUFFER_SIZE_DEFAULT      (16u * 1024)
#define LIO_BUFFER_SIZE_LIMIT        (1024u * 1024)
#define LIO_KERNEL_WORKERS_DEFAULT   4u
#define LIO_KERNEL_WORKERS_LIMIT     1024u
#define LIO_GRACE_MS_DEFAULT         250
#define LIO_GRACE_MS_LIMIT           LIO_IDLE_LIMIT_MAX_MS
#define LIO_STOP_MS_DEFAULT          1000
#define LIO_STOP_MS_LIMIT            LIO_IDLE_LIMIT_MAX_MS

/* ------------------------------------------------------------------------
 * Stopping a run from outside it (A.9)
 *
 * A run is stopped from outside, from any thread or from a signal handler,
 * through a stopper: an object of the program's, static, set up with
 * LIO_STOPPER_INIT, and named in the run's lio_options (stopper, below):
 *
 *   static lio_stopper stopper = LIO_STOPPER_INIT;
 *   static void on_term(int signo) { (void)signo; lio_stop(&stopper); }
 *   ...
 *   lio_options options = lio_options_default();
 *   options.stopper = &stopper;
 *   lc_result ran = lio_run(&options, program, NULL);
 *
 * A stop begins the end of the run that holds the stopper: every task is
 * cancelled, as lio_scope_cancel cancels one, and the run waits for them
 * to end, up to its stop_ms, then gives up those left, as "Cancellation
 * and the end of a run" (below) says; lio_run then returns, .error 0 and
 * .value the tasks given up. A stop is sticky: one made while no run holds
 * the stopper, before the run or between two runs, is kept for the next
 * run that takes it, which begins its end before its first task has run:
 * main runs, cancelled, so each wait it makes fails at once with
 * LC_ERR_CANCELED, and the run returns once it has ended. Each run clears
 * the stop as it returns, so a stop stops one run; one made while a run
 * returns is that run's. Stopping again does nothing more.
 *
 * The run wakes for a stop through an eventfd of its own, which it makes
 * as it begins, and only for a run with a stopper, and reads through its
 * ring: a signal handler cannot submit to a ring. The eventfd is the
 * loop's: lio_adopt refuses it (LC_ERR_EXIST), max_handles does not count
 * it, and the run closes it as it returns. The stopper holds the eventfd's
 * number while its run has it; the run takes it out of the stopper, then
 * waits for a stop that is in the middle of its write to the eventfd, and
 * only then closes it, so that no stop ever writes into a number that has
 * become another file. A stop that stays in its write for a second, as in
 * a thread stopped by a debugger, makes the run leave the eventfd open, for
 * the life of the process, rather than close it under the write.
 *
 * A stopper is of one run at a time: a run whose stopper another run
 * holds stops the program (lc_panic), and so does a stopper that was not
 * set up with LIO_STOPPER_INIT, or that is a copy of one a run holds. A
 * stopper's memory must outlive every lio_stop and every run that names
 * it: a static object does. One that a run holds must not be written by
 * the program, nor copied in its place.
 * ------------------------------------------------------------------------ */

/* A stopper: 32 bytes that only lightio reads and writes, atomically. */
struct lio_stopper {
    uint64_t opaque[4];
};
typedef struct lio_stopper lio_stopper;

/* The value a stopper starts with: `static lio_stopper s = LIO_STOPPER_INIT;`.
 * Its first word is a mark that lio_stop and lio_run check. */
#define LIO_STOPPER_MARK 0x73746f7070657221ULL   /* "stopper!" */
#define LIO_STOPPER_INIT { { LIO_STOPPER_MARK, 0, 0, 0 } }

/* Stop the run that holds `stopper`, or, while none does, the next run to
 * take it, as above. It may be called from any thread, from a signal
 * handler, whatever the thread it interrupts was doing, even running that
 * run, and from a task of the run itself, at any time: before the run,
 * during it, as it returns, or after it, when the stop waits for the next
 * run. It is async-signal-safe and does not wait: it changes one atomic
 * word, with no lock (a compare-and-swap that only another stop of the
 * same stopper can make it try again), allocates nothing, and makes at
 * most one system call, a write(2) of 8 bytes to the run's eventfd, the
 * first stop of a run only, a stop made already making none; lightc keeps
 * no errno, so none is changed. It returns nothing: it cannot fail but by
 * misuse, which stops the program (lc_panic): a NULL stopper, one not set
 * up with LIO_STOPPER_INIT, or a copy of one a run holds. */
void lio_stop(lio_stopper *stopper);

/* What a run may take: every cap of design.md's rule 6, and the bounds of
 * its waits. Each field has a default (lio_options_default) and a range;
 * a field of 0, or one out of its range, makes lio_run fail with
 * LC_ERR_INVAL before it makes anything. A cap of 0 is never "no limit":
 * only the idle limit can be turned off, by name. Each cap has an upper
 * bound too, past which it could never be met, or the memory it sizes
 * would be more than any loop needs, so that no sum or product of caps
 * the run makes can wrap. lio_caps_met (below) counts how often each was
 * met.
 *   - max_tasks: the tasks alive at once, the first one included, 1 to
 *     LIO_MAX_TASKS_LIMIT, 32,767; 2,048 by default. At the cap, lio_spawn
 *     gives LC_ERR_AGAIN. It is the cap on operations in flight too, as a
 *     task waits on one operation at a time: the run's table of operations
 *     has a record for each task's, and one for the loop's own, and its
 *     ring's completion queue has room for each of those and a cancel of
 *     each, so that it cannot overflow (design.md, 6.4). The limit is
 *     Linux's: its largest completion queue, 65,536 entries, holds that for
 *     32,768 records. The run allocates, as it begins, under 300 bytes a
 *     task for its tables (the task's record, its place among the timers,
 *     its operation's record), and maps 32 to 64 bytes a task for the
 *     completion queue.
 *   - max_stack_bytes: the usable bytes of the stacks of the tasks alive
 *     at once, together, by their classes, 1 to LIO_MAX_STACK_BYTES_LIMIT,
 *     the most tasks with the largest class each; 128 MiB by default. The
 *     guards are not counted. At the cap, lio_spawn gives LC_ERR_AGAIN.
 *   - default_stack: the class of lio_spawn's stacks, and of the first
 *     task's: one of LIO_STACK_16K, _64K, _256K and _1M; 64 KiB by
 *     default.
 *   - max_handles: the handles open at once, those a close still holds
 *     included, 1 to LIO_MAX_HANDLES_LIMIT; 4,096 by default. At the cap,
 *     lio_adopt gives LC_ERR_MFILE. Its table is allocated as the run
 *     begins: 32 bytes a handle, and 8 to 16 more for its map of fds.
 *   - max_connections: the connections of the run at once, 1 to
 *     LIO_MAX_CONNECTIONS_LIMIT, 1,024 by default; max_per_peer: those of
 *     one peer, 1 to LIO_MAX_PER_PEER_LIMIT, 64 by default. Each limit is
 *     max_handles': a connection is a handle, which max_handles holds too,
 *     so that a max_connections above it is met at max_handles, and a
 *     max_per_peer above max_connections at max_connections. The network
 *     (lightio 0.3.0) keeps them: at the first, a listener waits; at the
 *     second, that peer is refused.
 *   - buffers and buffer_size: the buffers the run lends to receives, 1 to
 *     LIO_BUFFERS_LIMIT, 32,768, the most a ring of provided buffers holds;
 *     and the bytes of each, 1 to LIO_BUFFER_SIZE_LIMIT, 1 MiB; 1,024 of
 *     16 KiB by default. At the first, a receive waits, within its
 *     deadline. Kept from lightio 0.5.0, which lends them.
 *   - kernel_workers: the threads the kernel may run for the ring's
 *     requests that block, 1 to LIO_KERNEL_WORKERS_LIMIT, 1,024; 4 by
 *     default. At the cap, the kernel queues them. Kept from lightio 0.4.0,
 *     whose files are such requests.
 *   - idle_ms: the idle limit of the run's waits for a peer, as the 0.1.x
 *     loop's (lio_loop_set_idle_limit): 1 to LIO_IDLE_LIMIT_MAX_MS, or
 *     LIO_NO_IDLE_LIMIT, which turns it off; 30 s by default. Such a wait
 *     past it gives LC_ERR_TIMEDOUT. Kept from lightio 0.3.0, whose
 *     streams wait for peers.
 *   - grace_ms: how long a cancelled task's waits may still run once it
 *     asks for its grace, 1 to LIO_GRACE_MS_LIMIT; 250 ms by default.
 *   - stop_ms: how long the end of a run waits for its tasks to end once
 *     it has cancelled them, before it gives them up, 1 to
 *     LIO_STOP_MS_LIMIT; 1 s by default. Both are kept by the cancellation
 *     of tasks and the end of a run (A.6).
 *   - modules: the I/O modules the run's ring serves, whose opcodes alone
 *     it allows beside the core's (design.md, 7.4): none in this release,
 *     so 0, the default, the core alone; a bit lightio does not know gives
 *     LC_ERR_INVAL.
 *   - stopper (A.9): the stopper through which lio_stop stops the run
 *     ("Stopping a run from outside it", above), or NULL, the default:
 *     the run cannot be stopped from outside, and ends as its first task
 *     returns. With one, the run makes an eventfd, and keeps a read of it
 *     in flight, the one operation of the loop's own beside the cancels,
 *     for which max_tasks' sizes leave room (one record, and its cancel's
 *     completion).
 * A program starts from lio_options_default() and changes what it needs,
 * so that a field a later release adds gets its default. */
typedef struct {
    uint32_t max_tasks;
    uint32_t default_stack;
    uint64_t max_stack_bytes;
    uint32_t max_handles;
    uint32_t max_connections;
    uint32_t max_per_peer;
    uint32_t buffers;
    uint32_t buffer_size;
    uint32_t kernel_workers;
    int64_t  idle_ms;
    int64_t  grace_ms;
    int64_t  stop_ms;
    uint32_t modules;
    lio_stopper *stopper;   /* A.9 */
} lio_options;

/* The defaults above. */
lio_options lio_options_default(void);

/* A task's function, which it runs with the argument it was spawned with;
 * the task ends as it returns. */
typedef void (*lio_task_fn)(void *arg);

/* Make a loop on the calling thread, with `options`, or the defaults for
 * NULL, run main(arg) as its first task, with a stack of the default
 * class, and return once that task has ended; every other task has ended
 * by then, as a task ends only once each scope it opened has closed. Or
 * return once the run's end has given up the tasks still alive, as when
 * io_uring fails ("Cancellation and the end of a run", below).
 * Everything the loop made, its ring, its tables and its stacks, is gone
 * as it returns, but what a task given up holds.
 *
 * The loop runs on an io_uring ring of its own, set up and restricted as
 * the 0.1.x loop's (lio_loop_create), to the opcodes the core may submit,
 * a cancel and a read, and enabled by this thread.
 *
 * .error is 0 once main has ended; LC_ERR_INVAL for an option of 0 or out
 * of its range, or a NULL main; LC_ERR_NOMEM where the loop's tables or
 * its ring's queues, which its options size (lio_options), cannot be
 * allocated, before main runs and with nothing of the loop left; an
 * errno of the ring's set-up, restrictions or check, as
 * lio_loop_create_ex lists them (LC_ERR_NOSYS or LC_ERR_PERM where
 * io_uring is not there or not allowed, LC_ERR_OPNOTSUPP where it lacks
 * what the ring needs, as a wait bounded by a deadline,
 * IORING_FEAT_EXT_ARG of Linux 5.11); the errno of clock_gettime where
 * the monotonic clock cannot be read, as no deadline could be kept;
 * LC_ERR_AGAIN, or mmap's errno, where main's stack cannot be had, or
 * where lightio's TLS key could not be made; or the errno of an
 * io_uring_enter that failed with an error no wait can pass, as EBADF,
 * which ended the run. .value is the count of the tasks
 * given up as the run ended, 0 when every task ended. When it is not 0,
 * memory the program gave those tasks may still be written by the kernel,
 * and the program should exit rather than reuse it.
 *
 * A.9: with a stopper in its options, the run also makes its eventfd, and
 * fails with eventfd2's errno, as LC_ERR_MFILE, where it cannot, before
 * main runs, leaving the stopper as it was; it takes the stopper before
 * main runs, and a stopper another run holds stops the program
 * (lc_panic), as does one not set up with LIO_STOPPER_INIT. A stop, kept
 * from before the run or made during it, ends the run as above, .error 0.
 * A read of the eventfd that fails, as when the program closed its fd,
 * ends the run too, as nothing could wake it for a stop any more, and
 * .error is that read's errno. As it returns, the run cancels that read
 * and waits, up to stop_ms, for the kernel to give it up. Where the
 * kernel does not, as on a ring that failed, the eventfd and the loop's
 * memory, into which the kernel may still write the read's count, stay,
 * open and mapped, for the life of the process; and an io_uring_enter
 * that fails then with an error no wait can pass gives .error its errno,
 * though main has ended. A run with a stopper whose tasks all wait
 * for ever (lio_sleep_until with LIO_NO_DEADLINE) waits for the stop,
 * which can still end their waits, where one without stops the program.
 *
 * Several threads may each run a loop of their own at once. A call from
 * inside a task, of this loop or another, is refused with lc_panic: it
 * would hold every other task of the calling task's loop until it
 * returned. A handler of the 0.1.x loop may run one, as it may run a loop
 * of its own. */
[[nodiscard]] lc_result lio_run(const lio_options *options, lio_task_fn main, void *arg);

/* A scope: the tasks spawned into it, which its close waits for. It is
 * opened, used and closed by the task whose frame holds it, as a local
 * variable, and must not be copied or moved. */
typedef struct {
    uint64_t opaque[4];
} lio_scope;

/* Open `scope` in the calling task. Scopes a task opens close in the
 * reverse order, each by lio_scope_close, before the task ends. A scope
 * opened by a task that is cancelled starts cancelled: a spawn into it
 * gives LC_ERR_CANCELED.
 *
 * Panics (lc_panic, naming the call): outside a task of the running loop,
 * as from another thread, from a signal handler that interrupts the
 * loop's own code, or after the run; with a scope that is open already. */
void lio_scope_open(lio_scope *scope);

/* Spawn a task that runs fn(arg), in `scope`, with a stack of the run's
 * default class. It runs from the next pass of the loop, after the caller
 * waits; the caller goes on at once. Any task of the loop may spawn into
 * an open scope it can reach. .value is 0.
 *
 * .error: 0; LC_ERR_AGAIN at the run's max_tasks, or where the stack would
 * take the stacks past max_stack_bytes: nothing is made, and a later spawn
 * succeeds once tasks have ended; LC_ERR_CANCELED into a scope being closed
 * or cancelled; LC_ERR_INVAL for a NULL fn; mmap's or mprotect's errno
 * where the stack cannot be mapped.
 *
 * Panics: outside a task of the running loop, as lio_scope_open; with a
 * scope that is not open, never opened or closed already, or that is
 * another loop's, as its own check word shows. */
[[nodiscard]] lc_result lio_spawn(lio_scope *scope, lio_task_fn fn, void *arg);

/* As lio_spawn, with a stack of the smallest class that holds `stack`
 * usable bytes: 16 KiB, 64 KiB, 256 KiB or 1 MiB. A `stack` of 0 or more
 * than 1 MiB gives LC_ERR_INVAL, and nothing is made. */
[[nodiscard]] lc_result lio_spawn_sized(lio_scope *scope, lio_task_fn fn, void *arg, size_t stack);

/* Cancel the tasks of `scope` now, and those of each scope they opened,
 * and so on down: each is marked cancelled, and the wait it is in ends
 * with LC_ERR_CANCELED, once what it waited for in the kernel has been
 * cancelled and reaped; its later waits, and its lio_yield, give
 * LC_ERR_CANCELED at once, but within its grace (lio_grace, below). A
 * cancelled task is not stopped: it resumes, releases what it holds, and
 * ends as its function returns, which it should do soon. A spawn into
 * the scope, or into a scope a cancelled task opens, gives LC_ERR_CANCELED
 * from then on. Cancelling a scope again does nothing more.
 *
 * Panics: as lio_spawn's. */
void lio_scope_cancel(lio_scope *scope);

/* Close `scope`, the scope the calling task opened last of those it still
 * has open: wait for its tasks to end until `by`, then cancel those still
 * alive, as lio_scope_cancel does, and wait for them to end, for as long as
 * they take. It returns only once no task of the scope is left, and the
 * scope is closed: it may then go out of scope, or be opened again. No
 * spawn into it succeeds once its close has begun.
 *
 * .value is how many of its tasks were cancelled, by this close, by
 * lio_scope_cancel, or as their scope's opener was cancelled. .error is 0,
 * or LC_ERR_CANCELED when any was, or when the calling task itself is
 * cancelled (it still waited for them all).
 *
 * Panics: outside a task of the running loop; with a scope that is not
 * open, as lio_spawn's; with a scope another task opened; with a scope
 * that is not the last its opener opened of those still open. */
[[nodiscard]] lc_result lio_scope_close(lio_scope *scope, lio_deadline by);

/* Let every other task that is ready run, once each, and go on: the
 * calling task runs again in the next pass of the loop. 0, or
 * LC_ERR_CANCELED, once the calling task is cancelled, outside its grace;
 * it lets the others run either way, so that a task that loops on it
 * holds no one back, and the run's end can give it up.
 *
 * Panics: outside a task of the running loop. */
[[nodiscard]] lc_result lio_yield(void);

/* ========================================================================
 * Deadlines and timers (0.2.0)
 *
 * Every wait of a task takes an absolute deadline on the monotonic clock.
 * The loop keeps the deadlines of the tasks that wait in one heap, and
 * gives the kernel only the nearest, as the timeout of the wait it makes
 * when no task is ready: a deadline costs no operation of its own. A
 * deadline never fires before its time, and those that pass fire in their
 * order, the nearest first; one that passes ends the wait it bounds: a
 * sleep's, at once; an operation's by cancelling it, the wait then giving
 * one result, the operation's own when it completed first.
 * ======================================================================== */

/* Wait until `by`: a wait with nothing but a deadline, which submits
 * nothing to the kernel. The other ready tasks run meanwhile, and the
 * loop waits in the kernel when none is. .error is 0 once the monotonic
 * clock is at or past `by`, at once, without letting another task run, for
 * a deadline that has passed already; LC_ERR_CANCELED when the calling task
 * is cancelled before, at once when it was already, but within its grace,
 * which bounds the sleep. LIO_NO_DEADLINE waits
 * until the task is cancelled; a loop whose tasks all wait so, with
 * nothing else to wait for, stops the program, as nothing could ever wake
 * one, but for a run with a stopper, which waits for its stop (A.9).
 * .value is 0.
 *
 * Panics: outside a task of the running loop, as lio_yield. */
[[nodiscard]] lc_result lio_sleep_until(lio_deadline by);

/* ========================================================================
 * Cancellation and the end of a run (0.2.0)
 *
 * A cancel, of a task's scope (lio_scope_cancel, or lio_scope_close at its
 * deadline) or of every task as the run ends, ends the wait each task it
 * reaches is in: lio_sleep_until at once; a wait on the kernel, as on a
 * handle, once its operation has been cancelled and both its completion
 * and the cancel's have been reaped, so that the kernel holds nothing of
 * the task's any more, with LC_ERR_CANCELED and nothing moved, or with
 * what the operation gave when it completed first, as the count of the
 * bytes it moved; lio_scope_close goes on waiting, as the cancel reached
 * the scope's tasks too. The task then resumes, releases what it holds,
 * its locks, its memory and its handles, and returns. From then on each
 * of its waits fails at once with LC_ERR_CANCELED, as lio_yield gives it,
 * but within the grace it may ask for, below.
 *
 * The end of a run is the same cancel, of every task. A run ends so when
 * io_uring_enter fails with an error that no wait can pass, as EBADF, and
 * when it is stopped, by lio_stop (A.9, above). It
 * waits for its tasks to end, for a second at most, then gives up those
 * left: a task given up is never resumed; its stack stays mapped, and
 * whatever the kernel may still be doing with memory of its, as a
 * receive into a buffer, or with the fd of a handle, is left as it is,
 * nothing of it freed or closed, for the life of the process (rule 2),
 * but for a shutdown(2) of such a handle's socket, which ends a receive
 * or a send there and shows its peer the end. A ring that failed can
 * wait for nothing and reap nothing any more: each sleep ends at once with
 * LC_ERR_CANCELED, one in a grace too, and the tasks that wait on the
 * kernel are given up at once, once those that can still run have ended.
 * lio_run returns how many tasks it gave up, in .value.
 * ======================================================================== */

/* Ask, once, for the calling task's grace: when it is cancelled, its waits
 * run again for lio_options' grace_ms from now (250 ms by default), each
 * until the earlier of its own deadline and the grace's end, which ends it
 * with LC_ERR_CANCELED, as a cancel would, so that it can send a last
 * message, or take a last reply, before it ends. .error: 0 once granted, and for a task that is not
 * cancelled, for which it does nothing; LC_ERR_CANCELED when asked again,
 * or once the run's io_uring has failed, where no wait can run. .value is 0.
 *
 * Panics: outside a task of the running loop, as lio_yield. */
[[nodiscard]] lc_result lio_grace(void);

/* ========================================================================
 * Handles: the sockets and files of a run
 *
 * A socket or a file of a run is a lio_handle, not an fd: an index into
 * the run's table of handles and a generation, which changes as the handle
 * is closed or released. A call given a handle that is not open, as one
 * closed or released already, one of another run or loop, a zeroed one, or
 * any other 64 bits the run did not give, gives LC_ERR_BADF and does
 * nothing else: a stale handle is an error, never another file. Each
 * index's generation starts at random in each run, from getrandom (40 bits
 * of it), so that a handle of another run matches one of this run with
 * odds of 2^-40 at most; lio_run so needs getrandom, and fails with its
 * errno where it is refused. The all-zero handle is never given.
 *
 * The run owns the fd of each handle it gives: lio_close closes it, and so
 * does the run's end, for each handle still open; lio_release gives it
 * back. A handle is of one run, and does not cross into another; a program
 * that moves an fd between loops releases it from one and adopts it into
 * the other.
 *
 * Closing a handle never lets the fd's number reach a new file while an
 * operation of the kernel's still names it: lio_close cancels what is in
 * flight on the handle, and the loop closes the fd only once the last of
 * those operations' completions has been reaped. In this release no public
 * call waits on a handle yet: the network's and the files' calls (lightio
 * 0.3.0 and 0.4.0) and lio_ready (0.6.0) take one, each with LC_ERR_BADF
 * as above.
 *
 * Each call below is made from a task of the running loop, as lio_spawn
 * is, and panics (lc_panic, naming the call) elsewhere: from another
 * thread, from a signal handler that interrupts the loop's own code, or
 * after the run.
 * ======================================================================== */

/* A handle: 64 bits that only lightio reads. Compare two by their bits. */
typedef struct {
    uint64_t bits;
} lio_handle;

/* A handle, or the error that kept one from being given: .error 0 and
 * .value the handle, or .error an errno and .value the all-zero handle. */
typedef struct {
    lio_handle value;
    int32_t    error;
} lio_handle_result;

/* The default of lio_options' max_handles, and its largest */
#define LIO_MAX_HANDLES_DEFAULT  4096u
#define LIO_MAX_HANDLES_LIMIT    ((1u << 24) - 1)

/* Adopt `fd`, an fd of the program's that is open, as a handle of the
 * running loop, which owns it from then on: the loop closes it at
 * lio_close, or as the run ends, unless lio_release gives it back first.
 * The fd's flags, as O_NONBLOCK and FD_CLOEXEC, are kept as they are.
 *
 * .error: 0, with the handle in .value; LC_ERR_BADF for an fd that is
 * negative or not open; LC_ERR_EXIST for an fd the loop holds already,
 * under a handle open or one whose close waits for what is in flight, or
 * the loop's own ring, or its own eventfd (A.9): two handles never name
 * one fd; LC_ERR_MFILE at the
 * run's max_handles, which a close or a release makes room under, once
 * what was in flight on the handle has completed. Nothing is changed on
 * an error. A loop cannot tell an fd of another loop's on the same
 * thread or another: a program adopts an fd into one loop at a time. */
[[nodiscard]] lio_handle_result lio_adopt(int32_t fd);

/* Give the fd of `handle` back to the program, which owns it again: .value
 * is the fd, and the handle is closed for every call after, as by
 * lio_close, but the fd stays open. .error: 0; LC_ERR_BADF for a handle
 * that is not open; LC_ERR_BUSY while an operation is in flight on the
 * handle, as another task waits on it, and nothing is changed: a release
 * does not wait, and lio_close is the call that ends what is in flight. */
[[nodiscard]] lc_result lio_release(lio_handle handle);

/* Close `handle`. From now on every call with it gives LC_ERR_BADF. What
 * is in flight on it, as another task's wait, is cancelled with
 * IORING_OP_ASYNC_CANCEL, as a deadline cancels it, and each wait the
 * cancel cuts then ends with LC_ERR_BADF, with nothing moved, once the
 * kernel has completed its operation; one whose operation completed on its
 * own first gives what the kernel gave, and one whose deadline or scope's
 * cancel came first gives LC_ERR_TIMEDOUT or LC_ERR_CANCELED: one result
 * each. The loop closes the fd once the last of those completions has been
 * reaped, never before, so that no operation can reach another file that
 * takes the fd's number. lio_close does not wait for that: it returns at
 * once, and the fd may be closed after it has returned; close(2)'s own
 * error is not reported. The handle's place in the table is taken again
 * only once its fd is closed. .error: 0, or LC_ERR_BADF for a handle that
 * is not open, as one closed already. */
[[nodiscard]] lc_result lio_close(lio_handle handle);

/* ========================================================================
 * Limits (A.10)
 *
 * Every cap of a run is a field of lio_options (above), and each has a
 * counter of how often it was met, which a program reads with
 * lio_caps_met to export, as to a metrics endpoint of its own.
 * ======================================================================== */

/* How often each cap of the running loop was met, since its run began:
 *   - tasks: spawns refused with LC_ERR_AGAIN at max_tasks;
 *   - stack_bytes: spawns refused with LC_ERR_AGAIN at max_stack_bytes,
 *     with fewer than max_tasks alive;
 *   - operations: the times a task's operation took the operations of
 *     tasks in flight to max_tasks, each task waiting on the kernel at
 *     once. Nothing is refused there: no task can ask for a second (a
 *     panic), and a task more is refused at max_tasks (tasks);
 *   - handles: adopts refused with LC_ERR_MFILE at max_handles;
 *   - connections, per_peer: accepts held back at max_connections, and
 *     connections refused at max_per_peer (lightio 0.3.0);
 *   - buffers: receives that waited for a buffer (lightio 0.5.0);
 *   - idle: waits for a peer that the idle limit ended (lightio 0.3.0);
 *   - grace: waits that the end of a cancelled task's grace ended.
 * A count of a call this release lacks stays 0. Each only grows during a
 * run, and a run starts from 0. kernel_workers has no count, as the kernel
 * queues requests past its cap without telling the ring; nor has stop_ms,
 * which a run meets once at most, as it ends, and lio_run's .value then
 * says how many tasks it gave up. */
typedef struct {
    uint64_t tasks;
    uint64_t stack_bytes;
    uint64_t operations;
    uint64_t handles;
    uint64_t connections;
    uint64_t per_peer;
    uint64_t buffers;
    uint64_t idle;
    uint64_t grace;
} lio_caps;

/* The counts of the running loop's caps, as above: a copy, which costs no
 * system call, so a task may read them as often as it likes.
 *
 * Panics: outside a task of the running loop, as lio_spawn. */
lio_caps lio_caps_met(void);

#endif /* LIGHTIO_H */
