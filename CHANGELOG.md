# Changelog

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
