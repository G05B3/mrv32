# Tests

`mrvtest.py` runs a program on a reference simulator and on the RTL. Both write a commit log (one
line per retired instruction: PC, register write, store), and the runner reports the first line that
differs. There are two references:

- `iss` (default): the MRV32 ISS, for RV32I programs. If a program uses CSR or trap instructions, or
  the M extension, the test aborts with an error that says to use Spike.
- `spike`: the RISC-V reference simulator, for programs that use CSRs, traps or M. `make spike` builds
  a pinned version into `third_party/`; it needs `sudo apt install device-tree-compiler`.

```bash
make test                        # everything, on the working copy
make test SUITE=benchmarks CORES="v1.0 work"
make run PROG=dotprod            # one program, by name or path
make wave PROG=hazard1           # ... and open GTKWave
python3 Tests/mrvtest.py --help  # more options (-k filter, -n limit, --vcd, ...)
```

It exits with 1 if anything fails.

### Just running a program

`make sim` runs a program on the RTL and shows what it prints, live. Nothing is compared, there is no
instruction limit (Ctrl-C stops it), and CSRs work without Spike:

```bash
make sim PROG=my_program.c                  # any path, or the name of a program
make sim PROG=quicksort CORES="v1.0 work"   # on several cores, one after the other
make sim PROG=my_program.c ARGS=--wave      # ... and open GTKWave
```

Programs print with `mrv_printf` (`#include "mrv32_printf.h"`), which writes to the UART address. The last line
shows the exit code (what `main` returns), instructions and cycles. Simulation is slow, roughly 10,000 cycles per
second. `make run` also shows the output, next to the comparison with the reference.

### Core names

`v1.6` or `work` is RV32I, and `_zicsr` and `_m` add extensions (`v1.6_zicsr_m`). v1.31 to v1.5 use the older names: a
final `b` is without Zicsr, a final `i` without M. `+i2k` and `+d2k` put an instruction and a data cache in front of the
memory (v1.6 on, with `--slow-memory` or `--random-memory`): any power of two from 32 bytes per way on, with 1, 2 or 4
ways, 2 if not given (`+d512`, `+i1k1w`, `+d4k4w`). `_ff` makes the register file of flip-flops instead of latches (v1.8 on), `_fm` uses the fast multiplier
and `_nowfi` leaves out the sleep (both v1.9 on).

```bash
make test SUITE=benchmarks CORES="work work+i2k work+i2k+d2k" ARGS=--slow-memory
```

C programs are compiled with the M extension for cores that have it (v1.5, v1.6_m), and then compared with
Spike instead of the ISS. `--ref iss` or `--no-m` compiles them without it. So cores with and without M run different
code in a comparison, which is the point: it shows what M brings.

### Pipeline diagrams

`make pipeline PROG=vadd` runs a program and shows how its instructions move through the pipeline (v1.6 and later):

```
00000350  lw x15,0(x11)                    F..DXM12W
00000354  lw x14,0(x12)                     F..DXM12W
00000360  add x15,x15,x14                      F..D.XM12W     waits one cycle for x14
```

It starts at the timed part of a benchmark, or at the beginning. `AT=100:40` shows 40 instructions from number 100 on, counting
fetched ones. In `build/sim/<program>-<core>/` it also saves:

- `pipeline.html`: the whole run, to scroll, zoom and jump through in a browser. The strip on top shows where the run is slow
- `pipeline.svg`: the part shown in the terminal, as a picture
- `pipeline.kanata`: the whole run for the [Konata](https://github.com/shioyadan/Konata) viewer

With caches (`CORES=work+i2k+d2k ARGS=--slow-memory`), an instruction that waits because of its own cache miss has `!` instead of
`.` in the text and a red line in the page and the picture. The page counts the misses and has a button to go to the next one.
The instructions after it wait too, but are not marked. The converter (`Tests/pipeline.py`) checks every cycle against the core and stops if they disagree.

Options for performance work and for other memories (pass them with `ARGS="..."` when using make):

- `--profile` shows the instruction mix and where the cycles go for every program (see Benchmarks).
- `--mem-latency N` changes the memory read latency (default 2). Results must stay correct for any N.
- `--slow-memory [N]` replaces the ideal memory with one that behaves like a separate chip (`HW/RTL/mem_slow.sv`): instructions
  and data share it, and it serves one request at a time, each taking N cycles (default 10). Simulations take about ten times longer.
- `--random-memory [N]` answers each request after a random time of 2 to N cycles (default 8, `HW/RTL/mem_random.sv`). Not for
  measurements: it finds bugs that fixed timing hides. `make memtest` runs the directed and random tests on all of these memories.

`make cachetest` tests the cache without a core (`HW/Sim/cache_tb.sv`, about a minute): random requests to eight shapes
of cache on both slow memories. It checks every answer and, at the end, the whole memory. Programs hit rare timings too
seldom to find all bugs in the cache; this found every planted one that gives wrong results. `SEED=2` gives other requests.

A suite picks its reference (`reference:`), and `--ref spike` / `REF=spike` overrides it:

```bash
make run PROG=my_trap_test.s REF=spike
make test SUITE=benchmarks REF=spike
```

## Suites

A suite is a YAML file in `suites/`:

```yaml
description: Shown by `make suites`
include: [benchmarks]        # other suites to pull in
cores: [v1.0, work]          # default cores; -c overrides (default: work)
defaults:                    # apply to every test in this file
  max_instrs: 20000
  expect: tohost 0           # how the program must end
  reference: iss             # or spike, or none for self-checking tests (needs expect)
  needs: [zicsr]             # only for cores with these features (zicsr, m, wfi, irq); `lacks:` is the opposite
  skip: [v1.0]               # cores that cannot run it (or `only:` to list the ones that can)
tests:
  - source: SW/Programs/MRVBench/*.c   # path or glob, from the repo root
    exclude: [vadd]
  - source: SW/Programs/MRVBench/vadd.c
    name: vadd_O2            # needed when one program appears twice
    cflags: -O2
    with: third_party/x/*.c  # more source files for the same program
    iterations: 1            # passed as -DITERATIONS=1; adds a table with iterations per second and MHz
    suffix: _x               # added to every name, when a glob is used twice
    fast_memory: true        # counts exact cycles, so leave it out with --slow-memory and --random-memory
  - name: small_test         # inline assembly
    asm: |
      li x1, 5
      1: j 1b
  - random: {seeds: [1, 40], length: 300}   # csr: true adds CSR instructions and traps, m: true multiplications and divisions,
                                          # wfi: true sleep, irq: true interrupts
  - source: SW/Programs/SimpleBench/test3.s
    xfail: why it fails      # or per core: {v1.1: why it fails}
```

`expect` is one of `tohost <code>`, `loop` (the same PC retired twice in a row), `illegal`, or
`limit` (reached `max_instrs`). Without it, any ending except `limit` is accepted, as long as both
sides agree. `illegal` only applies to `iss` tests: with the other references the core takes its trap.
Cores without Zicsr (like `v1.6` or `v1.5b`) have no traps, so there it also works with `reference: none`.
A test marked `xfail` that starts passing is reported as `XPASS` and counts as a failure.

## Interrupts

Two devices of the simulation interrupt the core: a write of N to `0x10000044` (timer) or `0x10000048` (external) raises
the line N cycles later, until the next write. 0 only lowers it. From the first such write on, `wfi` really waits.

Interrupts come at other moments in every version and with every memory, so no reference can follow them. Instead, a test
with `interrupts: true` has a handler that leaves no trace in what the program sees. The testbench marks each interrupt in the
log with `IRQ <cause>`, the runner removes everything from there to the `mret`, and the rest must match Spike. Spike runs the
same program without interrupts: it does not get the instruction `csrw mie, x31`, which must be the one that enables them.
Without a reference (`reference: none`), the test only checks its ending, and that there was an interrupt.

## Benchmarks

MRVBench (`SW/Programs/MRVBench/`) is the main performance suite. See its README for the programs and
the rules for adding one.

```bash
make test SUITE=benchmarks CORES="v1.2 v1.3"            # small sizes, also part of `all`
make test SUITE=benchmarks_large                        # large sizes, several minutes
make run PROG=quicksort                                 # one benchmark
make test SUITE=coremark                                # CoreMark, several minutes, see SW/Programs/CoreMark/
make test SUITE=power                                   # its parts on their own, used by `make power` (HW/Synth/README.md)
make test SUITE=wfi CORES=work ARGS=--random-memory     # sleeping, until the simulation timer (0x10000040) wakes the core
make test SUITE=irq CORES=work_zicsr                    # interrupts, see below
```

Programs mark their kernel with `bench_start(id)` and `bench_stop()`. For those programs, all metrics
cover only the marked regions; `result.json` also has the whole program (`total`) and each region.

Every run prints instructions, cycles and CPI. For programs with marked regions it adds these tables:

- **Speed-up** over the first core given, with the average (geometric mean) in the last row. Only with
  several cores.
- **Cycles in each region**, for programs that have several.
- **Instruction mix**: loads, stores, branches, jumps, and how many of the branches are taken. It depends
  on the program, not on the core.
- **Where the cycles go**: working (one cycle per instruction), load and store stalls, waiting for a late result,
  divisions, waiting for instructions. Also the average cycles lost per load and per taken branch or jump. v1.1 and later.

`ARGS=--profile` shows the last two for every program, not only those with marked regions.

## Results

Everything goes to `build/` (ignored by git, removed by `make clean`):

- `build/runs/<test>/<core>-<hash>/`: ELF, hex, both logs, console output, `result.json`, optional `wave.vcd`
- `build/reports/<time>-<targets>.json`: all results of one invocation
- `build/reports/<time>-<targets>.csv`: the same metrics as a table, one row per program and core, plus one per region

The hash covers what can change the simulation: program image, RTL, testbench, reference, Icarus
version, memory latency and instruction limit. Same hash, same experiment. Git commit, date and compiler version are stored in
`result.json` but not hashed. Tests are always rerun; a rerun with the same hash overwrites its folder.

## riscv-tests

`make riscv-tests` downloads a pinned revision of the official tests to `third_party/` (also ignored).
`env/riscv_test.h` replaces their usual environment, which needs features the core lacks. Excluded:
`fence_i`, `ma_data` (misaligned accesses trap), `breakpoint` (debug triggers), `pmpaddr` (memory protection).

## Spike notes

Spike has its own devices in the first pages of memory, so its programs are linked at `0x10000`, and
the RTL gets a jump there from the reset address. Addresses below `0x10000` are not RAM in Spike. Avoid comparing values that legitimately differ:
`mcycle`, `marchid`, `mip`, `mie`, and `minstret` before the program has written it.
