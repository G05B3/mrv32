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
make test SUITE=benchmarks                              # small sizes
make test SUITE=benchmarks CORES="v1.0 v1.2 v1.3"       # compare core versions
make test SUITE=benchmarks ARGS=--profile               # where the cycles go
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

@RESULTS@
