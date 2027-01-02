# lightio

TCP servers for programs built on lightc, on io_uring and coroutines: each connection runs its handler in a coroutine of its own, whose reads, writes and sleeps look blocking but suspend it until the ring completes them, while one loop per thread drives the ring.

```c
#include <lightio/lightio.h>

static void handle(lio_stream *s) {
    char buf[4096];
    int32_t n = lio_read(s, buf, sizeof(buf));
    if (n > 0) lio_write(s, buf, (uint32_t)n);
}

int main(void) {
    lc_result_ptr made = lio_loop_create_ex();
    if (made.error) return 1;
    lio_loop *loop = made.value;
    if (lio_tcp_serve(loop, 8080, handle).error) return 1;
    lio_loop_run(loop);              /* until lio_loop_stop */
    lio_loop_destroy(loop);
    return 0;
}
```

| Function                                                           | What it does                                                                              |
| ------------------------------------------------------------------ | ----------------------------------------------------------------------------------------- |
| `lio_loop_create`, `lio_loop_create_ex`                            | A loop with its own ring and the eventfd that wakes it; `_ex` says why one cannot be made |
| `lio_tcp_serve`                                                    | Listen on a port and run the handler, in a coroutine of its own, for each connection      |
| `lio_loop_run`, `lio_loop_run_threaded`                            | Run the loop on this thread, or on that many workers, each with a loop of its own         |
| `lio_loop_stop`, `lio_loop_error`                                  | Stop a run, from any thread or a signal handler; why a run ended early                    |
| `lio_loop_set_idle_limit`, `lio_loop_idle_limit`                   | How long a read or a send waits for its peer, 30 s unless set, or `LIO_NO_IDLE_LIMIT`     |
| `lio_read`, `lio_write`, `lio_sleep`, `lio_stream_close`, `lio_stream_fd` | A connection's I/O, from its handler                                               |
| `lio_loop_destroy`                                                 | Cancel what is in flight, close every connection and free the loop                        |

`<lightio/lightio.h>` gives each function's contract: what it returns, its errors, and what a handler may do. The prefix is `lio_`, as it was in lightc.

`<lightio/version.h>`, which `<lightio/lightio.h>` includes, gives the version, `LIO_VERSION_*` and `lio_version()`, and a feature macro for each call a program may test for, such as `LIO_HAS_IDLE_LIMIT`, in place of lightc's `LC_HAS_LIO_*`. Each object compiled with it refers to the ABI tag `lio_abi_MAJOR_MINOR`, which `liblightio.a` defines, so a program built with the headers of one minor version does not link with the library of another.

## Building

lightio builds on lightc's public headers alone, and needs the coroutine context those give from lightc 0.2.2 (`LC_HAS_COROUTINE_CONTEXT`). `configure` finds lightc as `LIGHTC=/path`, then the submodule `lightc/`, then a sibling checkout `../lightc/`. The submodule pins lightc v0.2.2. `configure` configures and builds only the submodule, in lightio's mode; another tree must already have its `build/liblightc.a`.

```sh
git submodule update --init
./configure debug          # or release (the default), tiny, ubsan, faultinject; --pie or --no-pie; ./configure clean removes build/
ninja                      # build/liblightio.a, the suites, the regress programs, the examples and the benchmark
ninja test                 # the ABI tag's links, the suites, the regress programs of fixed defects and lightio_test
ninja bench                # the benchmark: an echo server on lightio, and its client
sh ci/headers.sh gcc clang # each public header alone, as C23 and as C17
sh ci/abi-check.sh gcc aarch64-linux-gnu-gcc   # src/lightio_kernel.h against each arch's UAPI headers, and <lightio/version.h>
```

The programs link as lightc 0.2.2 links its own: static PIEs, but in tiny, which links static executables. `faultinject` builds lightc with its system call fault injection, which four tests of the regress programs and one of the ring's suite need.

Every object of lightio's own is compiled with the warnings `configure` prints, `-Wconversion`, `-Wsign-conversion`, `-Wshadow` and others, the library's sources with `-Wcast-align` and `-Wswitch-enum` too, and with `-fno-strict-aliasing` and `-ftrivial-auto-var-init=zero` (`=pattern` in the hosted lane), beside lightc's stack protector and stack clash probes; CI passes `CFLAGS=-Werror`. `configure` stops, naming the flag, on a compiler that does not take one: GCC 12 or clang 16, or newer, is needed. lightc's objects are built with lightc's own flags.

lightio needs io_uring, on Linux 6.1 or newer, the oldest long-term kernel still maintained. Each loop's ring is restricted, before it runs, to the operations the loop submits, with no request flag, and once it runs no io_uring_register call can change it, which each run checks the kernel holds to before its first pass: `lio_loop_create` in `<lightio/lightio.h>` lists them. Where the kernel has no io_uring, or forbids it, as under qemu-user or a seccomp filter that refuses `io_uring_setup`, `lio_loop_create_ex` says so, and the loop's suite and most regress programs skip every test, which lightc's runner counts as a failure; the ring's suite still runs its tests of the ring on a kernel of its own.

A program links `liblightio.a` before `liblightc.a`, with lightc's flags, and puts lightio's `include/` before lightc's: lightc 0.2.x still has its own copy of `<lightio/lightio.h>`, and of `lightio.o` in `liblightc.a`, which 0.3.0 removes. Linked first, `liblightio.a` gives every `lio_` function, and the linker takes nothing of lightc's copy. A program compiled with lightio's headers that links it after `liblightc.a`, or not at all, fails to link: on the functions both copies define, or on the ABI tag, which only `liblightio.a` defines.

`ninja bench` runs `bench/bench_echo`, an echo server on lightio and the client that loads it, on CPUs of their own, 1 for the server and 2 and 3 for the client where it may run on those: round trips per second, and the median and 99th percentile of their latency, at 1, 64 and 1,000 connections, and connections per second, each a line. Its comment says what each number measures. While it runs, its server listens on every interface, as `lio_tcp_serve` does.

The programs here use helpers of the lightc tree that `configure` finds: the suites and the regress programs its `tests/test.h`, `tests/uring_fault.h` and its runner, `tests/run.sh`; `lightio_test` its `examples/checks.h`. `tests/regress/manifest` says how a fixed defect gets its regress program.

## License

MIT, as lightc's: see `LICENSE`.
