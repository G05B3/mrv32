# Tests

`mrvtest.py` runs a program on the ISS and on the RTL. Both write a commit log (one line per
retired instruction: PC, register write, store), and the runner reports the first line that differs.

```bash
make test                        # everything, on the working copy
make test SUITE=benchmarks CORES="v1.0 work"
make run PROG=dotprod            # one program, by name or path
make wave PROG=hazard1           # ... and open GTKWave
python3 Tests/mrvtest.py --help  # more options (-k filter, -n limit, --vcd, ...)
```

It exits with 1 if anything fails.

## Suites

A suite is a YAML file in `suites/`:

```yaml
description: Shown by `make suites`
include: [benchmarks]        # other suites to pull in
cores: [v1.0, work]          # default cores; -c overrides (default: work)
defaults:                    # apply to every test in this file
  max_instrs: 20000
  expect: tohost 0           # how the program must end
tests:
  - source: SW/Programs/MRVBench/*.c   # path or glob, from the repo root
    exclude: [vadd]
  - source: SW/Programs/MRVBench/vadd.c
    name: vadd_O2            # needed when one program appears twice
    cflags: -O2
  - name: small_test         # inline assembly
    asm: |
      li x1, 5
      1: j 1b
  - random: {seeds: [1, 40], length: 300}
  - source: SW/Programs/SimpleBench/test3.s
    xfail: why it fails      # or per core: {v1.1: why it fails}
```

`expect` is one of `tohost <code>`, `loop` (the same PC retired twice in a row), `illegal`, or
`limit` (reached `max_instrs`). Without it, any ending except `limit` is accepted, as long as both
sides agree. A test marked `xfail` that starts passing is reported as `XPASS` and counts as a failure.

## Results

Everything goes to `build/` (ignored by git, removed by `make clean`):

- `build/runs/<test>/<core>-<hash>/`: ELF, hex, both logs, console output, `result.json`, optional `wave.vcd`
- `build/reports/<time>-<targets>.json`: all results of one invocation

The hash covers what can change the simulation: program image, RTL, testbench, ISS, Icarus version
and instruction limit. Same hash, same experiment. Git commit, date and compiler version are stored in
`result.json` but not hashed. Tests are always rerun; a rerun with the same hash overwrites its folder.

## riscv-tests

`make riscv-tests` downloads a pinned revision of the official tests to `third_party/` (also ignored).
`env/riscv_test.h` replaces their usual environment, which needs CSRs. `fence`, `fence_i` and
`ma_data` are excluded because the core does not support them.
