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

/* Close the stream. */
void lio_close(lio_stream *stream);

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

#endif /* LIGHTIO_H */
