# Changelog

## 0.1.1

Each loop runs on an io_uring ring of lightio's own, where 0.1.0 ran it on lightc's `lc_async`. The ring enters the kernel once a pass, checks what the kernel reports of it before using any of it, and is restricted to the six operations the loop submits: the kernel refuses a request of any other kind, and, once the loop runs, any call that would change the ring. Its ABI is 0.1.0's, as no declaration, struct or macro of the headers changes, and its tag stays `lio_abi_0_1`. It needs Linux 6.1 or newer, and builds against lightc v0.2.2, as 0.1.0 does.

### Upgrading from 0.1.0: allow io_uring_register, and read lio_loop_error after a run

- A seccomp filter must allow `io_uring_register`: the loop calls it as `lio_loop_create_ex` restricts its ring, and as each run enables the ring. Where the filter refuses it, `lio_loop_create_ex` fails, and `lio_loop_create` returns NULL.

- A run can return at once, before its first pass, with the reason in `lio_loop_error`: `LC_ERR_OPNOTSUPP` where the kernel does not hold the enabled ring to its restrictions; and, for a run on another thread than the first run's, or in a child of fork, which makes the loop a ring of its own, an errno of that ring's set-up, or `LC_ERR_EXIST` where the last run left requests in flight on the old ring. A program tells these from a stop by `lio_loop_error`, which is 0 after a stop.

### Added

- The loop's ring is restricted with `IORING_REGISTER_RESTRICTIONS` before it is enabled: to the six opcodes the loop submits (accept, receive, send, read, timeout and cancel), to no SQE flag, and to one `io_uring_register` call, the enable, which the kernel refuses a ring already enabled. So once the ring is enabled no register call can change it, on kernels that hold register calls only for a ring whose restrictions allow one (Linux 7.0) as on those that hold them for any restricted ring. The kernel refuses anything else with `-EACCES`, and the restrictions cannot be widened. As a run enables its ring, it checks that the kernel refuses `IORING_REGISTER_PROBE` with no argument, a call that could change nothing, with `-EACCES`. Every ring the loop makes is restricted and checked, those made again for a run on another thread or in a child of fork included, and the loop stops the program with `lc_panic` before it would stage another opcode.

### Fixed

- A pass of the loop enters the kernel once, to submit and wait together, and not at all when completions are already waiting: an echo of one connection makes two enters a round trip where it made four (LIO-two-enters).

### Behaviour changes

- The loop runs on a ring of lightio's own, set up with `IORING_SETUP_SINGLE_ISSUER`, `DEFER_TASKRUN`, `TASKRUN_FLAG`, `SUBMIT_ALL`, `CQSIZE` and `R_DISABLED`, not on lightc's `lc_async`. `lio_loop_create_ex` gives `LC_ERR_OPNOTSUPP` on a kernel without them, and can give mmap's or madvise's errno for the ring's queues. What the kernel reports as it sets up the ring (sizes, features, and where each field of the queues lies) is checked to fit the ring's mappings before any of it is used; a ring that fails is closed, and no loop is made. The queue indexes the kernel writes are checked as they are read, and one out of bounds stops the program with `lc_panic`.
- The ring's queues hold 512 submissions and 4,096 completions; its mappings are `MADV_DONTFORK`, so a child of fork has none of them, and its fd is close-on-exec.
- Where the kernel will not take the ring's restrictions there is no loop: `lio_loop_create_ex` fails with `LC_ERR_OPNOTSUPP` for the kernel's EINVAL, and otherwise with `io_uring_register`'s errno, and `lio_loop_create` returns NULL; a run on another thread or in a child of fork returns that error before its first pass.
- Where the kernel, once a ring is enabled, does not refuse a register call its restrictions do not allow, there is no loop either: the run, the first included, closes the ring and returns at once with `LC_ERR_OPNOTSUPP` in `lio_loop_error`. `lio_loop_create_ex` still succeeds there, as only a run enables the ring. Enabling a ring costs one more `io_uring_register` call.
- A run leaves nothing in flight as it returns: it cancels the accept and each waiting `lio_read`, `lio_write` and `lio_sleep`, and reaps them within 1 s. The next run makes each request again, and a sleep waits what was left of its time; a request that completed first keeps its result, and its handler resumes at the next run.
- The ring takes enters from one thread only, the first run's. A later run on another thread, or in a child of fork, sets up a ring of its own, and returns at once with that set-up's errno, or with `LC_ERR_EXIST` if the last run could not drain the old ring.
- `lio_loop_destroy` after a run makes no enter on the ring. What an io_uring failure left in flight it cancels where it can; on another thread than the run's it cannot, so it shuts those sockets down and keeps their stacks.
- A wait past the idle limit is cut within two passes of the loop, not one, and only once the kernel holds none of the ring's deferred work, on kernels that run only part of it in one enter (Linux 6.13 and later): bytes the peer sent before the loop acted on the deadline, as while a handler kept the loop's thread busy, end the wait instead of being cut (LIO-deferred-work).

### Build and CI

- `src/ring.c`, with its private header `src/ring.h`, in `liblightio.a`; `tests/test_ring.c`, the ring's suite, in `ninja test`: each bound of the set-up's report on both sides against a kernel of the test's own; the restrictions under Linux 7.0's rule for register calls, under the older one, and under a kernel that holds neither; and on Linux a pipe read, a timeout, enters from the issuer only, a child of fork, every opcode and SQE flag the restrictions refuse, a survey of every register call the kernel knows on an enabled ring, and in faultinject an madvise that fails.
- Gating regress programs LIO-two-enters; LIO-deferred-work, over a kernel of the test's own that runs all, 20 or 1 of its deferred items an enter; and LIO-register-calls, over a kernel of its own that refuses every register call but the enable on an enabled ring, by Linux 7.0's rule, or holds none, where the loop must not run. The suite's `test_lightio_enters_the_kernel_once_a_pass` counts enters through the ring's seam.
- `tests/abi_check.c` checks every value, struct and field that `src/lightio_kernel.h` gives the ring against each arch's UAPI headers.
- xm-destroy-inflight-unmap's fault-rule test fails enters from the stop on, as a run's end now drains its ring.
- CI prints each runner's kernel release and arch before it configures.

## 0.1.0

lightio's first release: the event loop and TCP server that lightc 0.2.x carries as a module, in a library of its own, built on lightc v0.2.2's public headers alone, with the defects found in it closed. Its version is 0.1.0, and its ABI tag `lio_abi_0_1`. It needs Linux 6.1 or newer. lightc 0.3.0 removes lightc's copy, so a program moves here before it moves to that release.

### Upgrading from lightc's copy: link liblightio.a first, test lightio's own macros, check lio_sleep, and allow for the idle limit and for misuse that now stops the program

- Link `liblightio.a` before `liblightc.a`, and put lightio's `include/` before lightc's. A program compiled with lightio's headers fails to link against lightc's copy alone, on the ABI tag, and with `liblightc.a` first, on the functions both define.

- Test `LIO_HAS_LOOP_ERROR` and `LIO_HAS_LOOP_CREATE_EX` in place of lightc's `LC_HAS_LIO_LOOP_ERROR` and `LC_HAS_LIO_LOOP_CREATE_EX`, which go with lightc's copy.

- `lio_sleep` returns an `int32_t`: 0 once it has slept, or a negative error, after which it has not slept. A loop that sleeps until something changes stops on the error.

- A connection's read, and each send of a write, waits at most the loop's idle limit, 30 s unless set, and then returns `-LC_ERR_TIMEDOUT`. A program whose peers stay silent for longer raises the limit with `lio_loop_set_idle_limit`, or turns it off with `LIO_NO_IDLE_LIMIT`.

- `lio_write` returns the count of the bytes sent before a send that failed, fewer than asked, rather than the error, which the next write gets; it refuses a count above `INT32_MAX` with `-EINVAL`.

- A stream used outside its own handler, a second run of a running loop, and `lio_loop_destroy` while the loop's run goes now end the process with `lc_panic`, which names the call, in every build. `lio_loop_run_threaded` counts as a run of the loop.

### Added

- `<lightio/version.h>`, which `<lightio/lightio.h>` includes: the version, `LIO_VERSION_*` and `lio_version()`; the ABI tag `lio_abi_MAJOR_MINOR`, which `liblightio.a` defines and each object compiled with the headers refers to, so that headers and a library of different minor versions fail to link, naming the tag; and feature macros, each the number of the release that brought it, 10099 for 0.1.0: `LIO_HAS_LOOP_ERROR`, `LIO_HAS_LOOP_CREATE_EX`, `LIO_HAS_IDLE_LIMIT`, `LIO_HAS_SLEEP_RESULT` and `LIO_HAS_WRITE_PARTIAL`.
- `lio_loop_set_idle_limit` and `lio_loop_idle_limit`, with `LIO_IDLE_LIMIT_DEFAULT_MS` (30 s), `LIO_IDLE_LIMIT_MAX_MS` (one day) and `LIO_NO_IDLE_LIMIT`. The limit is set per loop, from any thread; 0 and other values out of range get `LC_ERR_INVAL`; `lio_loop_run_threaded` gives each worker the loop's limit.
- `lio_sleep` returns an `int32_t`: 0 once it has slept, `-EINVAL` for a negative time, the submission's error for a timeout that cannot be queued, and the kernel's for a timeout it refuses.
- The header states the kernel, Linux 6.1 or newer, and the fixed limits: 1,024 connections a loop, 64 KiB of stack for each handler with a guard page below it, and a listener on 0.0.0.0, IPv4 only.
- `ninja bench` and `bench/bench_echo.c`: an echo server on lightio and its client, on CPUs of their own, giving round trips per second with the median and 99th percentile of their latency at 1, 64 and 1,000 connections, and connections per second of connect, one round trip and close.
- `SECURITY.md`: how to report a defect privately, what is in scope, and which releases get fixes.

### Fixed

- A peer that sends and receives nothing no longer holds its connection's slot for ever: with 1,024 such peers, a loop answers the next client within the idle limit, without spending CPU while it waits (LIO-idle-slots).
- A loop with every slot taken no longer accepts new connections and closes them unserved: it keeps no accept in flight until a slot frees, so connections wait in the listener's backlog and are served then (LIO-accept-at-full).
- Requests and cancels carry the slot's index and a generation in their tag, so a cancel that arrives after its request completed cannot touch the slot's next request, and a completion that matches nothing of the loop's stops the program with `lc_panic`.
- A stream used outside its handler (another handler's stream, from another thread, from a signal handler, after the run, or after its handler returned) stops the program with `lc_panic` naming the call, instead of corrupting the loop (LIO-foreign-task, LIO-current-slot).
- A second run of a running loop, from a handler or another thread, or with `lio_loop_run_threaded`, stops the program with `lc_panic` (LIO-reentrant-run).
- `lio_loop_destroy` while the loop's run goes, from a handler, another thread or a child forked from inside the run, stops the program with `lc_panic` (LIO-destroy-in-handler).
- `lio_write` returns the count of bytes already sent when a later send fails, instead of the error (LIO-write-partial), and refuses a count above `INT32_MAX`, so its return is never negative for a write that succeeded.
- `lio_sleep` reports a negative time and a timeout that could not be queued, instead of returning as if it had slept (LIO-sleep-silent).

### Behaviour changes

- The misuses above end the process with `lc_panic` in every build.
- An idle limit of 30 s is on by default, and `lio_read` and `lio_write` can return `-LC_ERR_TIMEDOUT`; a write that times out after sending some bytes returns their count.
- `lio_loop_run_threaded` counts as a run of the loop, and `lio_loop_destroy` is refused while a run goes.
- A loop whose monotonic clock cannot be read stops its run, with that errno in `lio_loop_error`.
- A program compiled with lightio's headers must link `liblightio.a` before `liblightc.a`.
- The kernel floor is Linux 6.1, not 5.5.

### Build and CI

- lightio builds against the submodule `lightc/` at lightc v0.2.2, with lightc's modes: debug, release, tiny, ubsan and faultinject, and `--pie` or `--no-pie`.
- Regress programs for each fixed defect, gating: LIO-current-slot, LIO-destroy-in-handler, LIO-foreign-task, LIO-reentrant-run, LIO-sleep-silent, LIO-write-partial, LIO-idle-slots and LIO-accept-at-full, with the death-test helper `tests/regress/lio-misuse.h`.
- `ninja test` first runs `tests/abi_tag.sh`, which links a program with a header and with a library of another minor version, each of which must fail naming the tag, and with this tree's, which must link.
- `ci/abi-check.sh` checks `<lightio/version.h>`'s version and feature macros, and each compiler's reference to the tag under `-fPIE`, `-fno-PIE` and `-fPIC`.
- `ninja` builds the benchmark in every mode, so CI compiles it with `-Werror` on both arches; no CI job runs it.
- CI's actions are pinned by commit, its token can only read, and checkout keeps no copy of it.
