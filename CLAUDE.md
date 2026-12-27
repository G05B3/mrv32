# MRV32

A from-scratch RV32I processor, built as a learning project (computer architecture, RTL, verification). Architectural clarity matters more than performance. It has two halves:

- **ISS** (`SW/ISS/sim.cpp`): single-file C++17 instruction set simulator, the reference for RV32I. By design it does not model CSRs or traps (it warns and stops); those are verified against Spike.
- **RTL** (`HW/RTL/`): SystemVerilog core, checked against the ISS and Spike.

The Roadmap and Long-Term Goals in `README.md` are loose ideas, not decisions. Don't treat them as requirements or design towards them unless asked.

## Layout

- `HW/RTL/*.sv`: the **working copy** of the core; edit here.
- `HW/RTL/core_v1.0/`, `core_v1.1/`, `core_v1.2/`, `core_v1.3/`, `core_v1.31/`, `core_v1.4/`, `core_v1.5/`, `core_v1.6/`, `core_v1.61/`, `core_v1.7/`, `core_v1.8/`, `core_v1.9/`, `core_v1.91/`, `core_v1.92/`: frozen snapshots for comparison; don't edit. New RTL features become a new `core_v<version>` snapshot with a section in `HW/RTL/README.md`.
- `HW/RTL/mem_dual_port.sv`, `peripherals.sv`: simulation memory (2-cycle reads) and UART/TOHOST model, shared by all core versions.
- `HW/RTL/mem_slow.sv`: same ports as `mem_dual_port.sv`, but one shared memory that serves one request at a time (`--slow-memory [N]`, 10 cycles each by default). Measure memory work on both.
- `HW/RTL/mem_random.sv`: random delays (`--random-memory`), to find bugs that fixed timing hides.
- `HW/RTL/mrv32_cache.sv` (data in `mrv32_cache_ram.sv`): optional cache between a memory port and the memory, instantiated by the testbench, not by the core. Selected in the core name: `work+i2k+d2k`, `+d1k4w` for 4 ways (default 2). Needs `--slow-memory` or `--random-memory`.
- `HW/RTL/mrv32_v1.6.svg`: hand-drawn block diagram; update it when blocks or connections change.
- `HW/RTL/instant_mem.sv`: zero-latency alternative that defines the same module name; never compile both. Does not work with v1.3 and later.
- `Tests/`: test runner (`mrvtest.py`), YAML suites, random program generator. Format described in `Tests/README.md`.
- `HW/Sim/mrv_tb.sv`: the testbench the runner uses. The rest of `HW/Sim/` is older testbenches and prebuilt hex programs.
- `SW/Programs/MRVBench/`: the main performance suite: self-checking C kernels, rules in its README. `SW/Programs/SimpleBench/`: small assembly/C tests. `SW/Programs/CoreMark/`: port of CoreMark (downloaded, never modified), results, and the comparison with Ibex and PicoRV32.
- `SW/Lib/`: header-only bare-metal I/O (`mrv_printf`, `mrv_exit`). `SW/Link/`: `crt0.s`, linker script, memory map.
- `HW/Synth/`: synthesis, timing and netlist checks for SKY130 (OpenROAD-flow-scripts in a podman container). `HW/Phys/`: place and route results; same scripts.

## Architecture

- RV32I. v1.2 adds Zicsr, machine-mode exceptions and FENCE as a no-op; v1.92 adds interrupts. v1.5 adds M. `mrvtest.py` compiles C with `-march=rv32im_zicsr` for cores with M (compared with Spike, since the ISS stays RV32I) and `rv32i_zicsr` for the others, which get multiply/divide from `-lgcc`.
- From v1.6 on, a plain name (`v1.6`, `work`) is RV32I, and extensions are added: `v1.6_zicsr`, `work_m`, `work_zicsr_m`. The plain core is the main one: tune and route that one. An extension that is off must cost nothing.
- v1.0: one instruction in flight. v1.1: 5-stage in-order pipeline (IF/ID/EX/MEM/WB) with MEM->EX and WB->EX forwarding, a load-use stall, and branches/jumps resolved in MEM.
- v1.2: same pipeline; CSR accesses, exceptions and `mret` happen in MEM and share the branch flush (`redirect`).
- Up to v1.3 the register file is read in EX. From v1.31 on it is read in ID, which also picks the forwarding source; load and CSR results are forwarded from WB only, with a one-cycle stall if used right away.
- `ZICSR` (parameter of `mrv32_core`, v1.31 on): 0 leaves out CSRs and traps, and any exception stops the core with `illegal_instr`. `RV32M` (v1.5 on): 0 leaves out the M extension. Both default to 0 from v1.6 on. For v1.31 to v1.5 the tools use a final `b` for no Zicsr and a final `i` for no M: `v1.5b`, `v1.5i`.
- v1.4 fetch: a BTB (`mrv32_btb.sv`) predicts the request after the current one; its tags are partial, so any instruction can carry a prediction and MEM checks them all. There is no static prediction in ID by default. Parameters `BTB_ENTRIES`, `STATIC_PREDICT`, `FETCH_DEPTH`; the measurements behind the defaults are in `HW/RTL/README.md`.
- M: the multiplier works in EX and MEM without stalling, the divider stalls in MEM. Their results are forwarded from WB only, like loads. The multiplier's adder tree is written out by hand because `*` was far too slow.
- v1.6 loads do not stall: they send the request in MEM and pick up the data `LOAD_STAGES` (default 2) stages later, in the last stage before WB (M2). Users of the value wait in ID. The pipeline stalls only if the data is late (`load_wait`), the memory does not accept a request (`port_wait`, from `a_ready`/`b_ready`) or a division runs. Side effects in MEM must be gated by `!stall`.
- v1.61: a taken branch over exactly one instruction drops it in EX (`drop`) instead of flushing (parameter `SKIP`). Nothing may take effect before MEM, or this breaks.
- v1.7 changes only the cache: a write buffer (`WRITE_BUFFER`) and next-line prefetching (`PREFETCH`, set by the testbench for the data cache only). The memory is behind the cache until `dirty` is low. The memory port has burst writes (`m_write`, `m_last`).
- v1.8: same cycles, less area and energy. Synthesis inserts clock gates (older cores: `_cg` in the name), and the register file is made of latches (`RF_LATCHES`, `v1.8_ff` for flip-flops). They open in the first half of WB, so the write enable comes one stage early. `mrv32_clock_gate.sv` and `mrv32_latch.sv` are replaced by library cells in synthesis (`HW/Synth/cells_sky130.sv`).
- v1.9: `mrv32_muldiv.sv` multiplies 8 bits per cycle (6 cycles, stalls in MEM like a division); `FAST_MUL` (`_fm`) keeps the old multiplier. `wfi` waits in MEM for the input `wake` and stops the clock of the whole core (`clk_run`) once no memory answer is on its way (`WFI`, `_nowfi` without). Use `clk_run` for everything in the core. The runner gives Spike a no-op for `wfi`, since it would sleep forever.
- v1.91: same cycles as v1.9, fewer registers. Data registers (PC, operands, immediate, results) only load for instructions that use them (`uses_pc`, `uses_imm`, ...) and keep old values otherwise, so a new use of one needs its condition extended. `pc_ex`, `pc_mem`, `mw_pc` and `pc_wb` exist only for the testbench; hardware uses `pc_kept_ex` and `pc_kept_mem`. The predicted target is checked in EX against the PC of the next instruction (`target_ok_ex`).
- v1.92: interrupts (`irq_timer`, `irq_external`; only with Zicsr) replace the instruction entering ID by an all-zero marker with `irq_id`, which traps in MEM. Tests with `interrupts: true` cut the handlers out of the log and compare the rest with Spike (`Tests/README.md`).
- Up to v1.5 the LSU is blocking: loads stall the pipeline until the data arrives. From v1.3 on, requests are sent in the first MEM cycle and stores do not stall.
- v1.3 fetch: a flush empties the buffer and refetches in the same cycle, dropping stale responses. JAL and backward branches are predicted taken in ID (`predict`); MEM fixes mispredictions (`redirect`). Up to v1.2, wrong-path entries drained one by one.
- Bubbles must be real NOPs: the hazard logic uses the decoded fields without checking the valid bit.
- Memory map: 1 MiB RAM at `0x00000000` (reset PC is 0); UART TX `0x10000000`; TOHOST `0x10000010` (a word write ends the simulation with that exit code); simulation timer for `wake` `0x10000040`, for interrupts `0x10000044` and `0x10000048`. The source of truth is `SW/Link/memmap.mk`, but the RTL repeats the values in `mrv32_pkg.sv`, `mrv32_core.sv` and `peripherals.sv`.

## Tools

Needs `iverilog`, `g++`, `make`, `python3` with PyYAML, and `riscv64-unknown-elf-gcc` (plus its binutils). `gtkwave` is for waveforms. Spike needs `dtc` to build and run. On Ubuntu/Mint: `sudo apt install iverilog gtkwave g++ make python3-yaml gcc-riscv64-unknown-elf device-tree-compiler`. No RISC-V libc is needed.

## Commands

Run from the repo root. Everything is written to `build/`.

```bash
make test                                    # all suites on the working copy (~1 min)
make test SUITE=directed                     # one suite; `make suites` lists them
make test SUITE=benchmarks CORES="v1.0 work" # compare core versions
make run PROG=dotprod                        # one program, by name or path
make run PROG=x.s REF=spike                  # ... compared with Spike instead of the ISS (needed for CSRs/traps)
make sim PROG=x.c                            # only run it on the RTL and show what it prints (mrv_printf)
make pipeline PROG=vadd                      # how instructions move through the pipeline, as text and for the Konata viewer (v1.6 on)
make wave PROG=hazard1                       # compare one program and open GTKWave
make test SUITE=benchmarks                   # metric tables: speed-ups, instruction mix, lost cycles (also .csv)
make test SUITE=benchmarks_large             # larger inputs, several minutes, not part of `all`
make test SUITE=coremark                     # CoreMark/MHz of the plain core and with M, several minutes
make synth CORES=v1.3 PERIOD=5.0             # clock and area estimate, 2-4 min per core; `make timing` for the table
make power CORES=v1.8 PERIOD=4.0             # energy per cycle on parts of CoreMark, after make synth. Also PROG="matmul crc32" or SUITE=benchmarks
make pnr CORES=v1.3 PERIOD=6.5               # full layout, about 30 min
```

Run `make test` after any RTL or ISS change (with `CORES="work work_zicsr work_m work_zicsr_m"` for RTL, plus `make memtest`, and for the caches `make cachetest` and `CORES=work+i64+d64 ARGS=--random-memory`). It compares ISS and RTL at every retired instruction and exits non-zero on failure. On first use, suites download the pinned riscv-tests and build Spike (several minutes).

## Gotchas

- The commit-log format is produced in two places that must match: `log_commit` in `SW/ISS/sim.cpp` and `HW/Sim/mrv_tb.sv`.
- `mrv_tb.sv` reads internal core signals (its "Core probes" section), so renaming those in the core breaks it.
- `test3.s` and `test7.s` are expected failures: they use the MMIO region as RAM. The ISS stores and returns that data, while the RTL returns 0 for MMIO loads.
- The synthesis front end is stricter than Icarus. Options in `HW/Synth/config.mk` let the frozen cores through.
- Icarus silently creates a wire for any undeclared name in a port connection, including package constants. `mrvtest.py` refuses to build such RTL; compute the value in a declared signal instead.
- v1.1 to v1.5 return the previous load's data for a load outside the RAM that follows another load (`load_outside_ram`, `xfail`); v1.6 returns 0.
- v1.0 and v1.1 have known illegal-instruction bugs, marked `xfail` in `Tests/suites/directed.yaml`: v1.1 never stops on them, and v1.0 misses encodings with a bad `funct3`/`funct7`.
- `SW/ISS/Makefile` regenerates the memory map header into `SW/ISS/include/` (lowercase), but the tracked one that everything uses is `SW/ISS/Include/`. After changing `memmap.mk`, copy it over.
- Stale, ignore: `core_tb.sv`, `lsu_tb`, `mem_tb`, `validate.sv`, and `HW/RTL/full.sv` (all sources pasted together for sharing with an AI chat).
