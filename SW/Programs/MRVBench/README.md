# MRVBench

The main performance suite for MRV32: small self-checking C programs, each stressing one kind of behaviour.

| Program | Kernel | Stresses |
|---|---|---|
| `vadd` | element-wise vector addition | loads and stores in a simple loop |
| `memcpy` | word-by-word copy | alternating loads and stores |
| `dotprod` | dot product | multiplication |
| `matmul` | matrix multiplication | multiplication, nested loops |
| `conv2d` | 3x3 convolution over an image | multiplication, neighbouring accesses |
| `quicksort` | recursive sort of random numbers | branches that are hard to predict |
| `listwalk` | linked list in random memory order | loads that depend on the previous load |
| `memsweep` | the same number of loads from growing arrays | cache capacity (flat without a cache) |
| `crc32` | 1: build the table, 2: checksum | 1: shifts and logic, 2: table lookups |
| `strings` | 1: length, 2: compare, 3: search | byte loads, short loops |
| `fib` | recursive Fibonacci | calls, returns, stack accesses |

There is no hardware multiplier, so multiplications are calls to the software routine in libgcc.

## Running

From the repo root:

```bash
make test SUITE=benchmarks                              # small sizes, with tables of metrics
make test SUITE=benchmarks CORES="v1.0 v1.2 v1.3"       # compare core versions, with speed-ups
make test SUITE=benchmarks_large                        # large sizes, several minutes
make run PROG=quicksort                                 # one program, same settings as the suite
```

The suites compile with `-O2`. Numbers are only comparable with the same compiler version, flags and size.

## Rules for adding a program

`SW/Lib/mrv32_bench.h` has the helpers.

- Time only the kernel, between `bench_start(id)` and `bench_stop()`. These are stores to `MRV_BENCH_MARK` that the testbench recognises, so they need no CSRs and work on every core version. Several regions are allowed; the totals add them up.
- Put the kernel in a `BENCH_KERNEL` function, so the compiler cannot remove it or merge it with other code.
- Check the result after `bench_stop()` and return 0 only if it is right. Make sure the check fails if the kernel does nothing.
- Support two sizes with `BENCH_SIZE(small, large)`. Small ones should stay under about 200,000 instructions, including setup and checks.
- Use `bench_rand()` for data, so that every run is identical.

Files matching `*.c` in this folder join the suites automatically.

## Results

Cycles in the timed regions, small sizes, memory latency 2, GCC 13.2. The last column compares v1.4 with v1.3.

| Program | v1.0 | v1.1 | v1.2 | v1.3 | v1.4 | Speed-up |
|---|---|---|---|---|---|---|
| `conv2d` | 164,473 | 64,526 | 64,526 | 39,585 | 34,481 | 1.15x |
| `crc32` | 171,426 | 50,474 | 50,474 | 29,732 | 24,632 | 1.21x |
| `dotprod` | 20,389 | 8,823 | 8,823 | 4,608 | 3,644 | 1.26x |
| `fib` | 57,665 | 22,093 | 22,093 | 12,325 | 10,691 | 1.15x |
| `listwalk` | 19,804 | 10,357 | 10,357 | 5,207 | 4,177 | 1.25x |
| `matmul` | 205,137 | 89,159 | 89,159 | 45,884 | 37,340 | 1.23x |
| `memcpy` | 11,337 | 4,884 | 4,884 | 2,321 | 1,817 | 1.28x |
| `memsweep` | 103,227 | 32,328 | 32,328 | 18,495 | 15,447 | 1.20x |
| `quicksort` | 88,606 | 29,553 | 29,553 | 19,707 | 17,383 | 1.13x |
| `strings` | 102,782 | 43,139 | 43,139 | 24,548 | 18,896 | 1.30x |
| `vadd` | 18,265 | 6,422 | 6,422 | 3,603 | 3,099 | 1.16x |
| **Average (geomean)** | | | | | | **1.21x** |

v1.1 and v1.2 take the same time because v1.2 only added CSRs and traps. Compared with v1.0, v1.3 is 4.65x faster on average.
v1.4 is 5.62x faster than v1.0. v1.31 and v1.31b take the same number of cycles as v1.3, and v1.4b the same as v1.4.
