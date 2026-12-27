# MRV32

MRV32 is a minimal RV32I-based RISC-V processor project built from the ground up using open-source tools.

The project explores the complete hardware development flow, from architectural modeling to RTL implementation and physical design.

---

## Project Overview

MRV32 currently consists of two primary components:

1. **Instruction Set Simulator (ISS)**

   A functional reference model of the RV32I ISA used for architectural validation and differential testing.

2. **SystemVerilog RTL Implementation**

   A synthesizable hardware implementation of the processor, developed incrementally from a serialized bring-up core into a fully pipelined design.

---

## Getting Started

### Install

On Ubuntu or Mint:

```bash
sudo apt install iverilog gtkwave g++ make python3-yaml gcc-riscv64-unknown-elf device-tree-compiler
```

Synthesis and layout also need `podman` and a container image of about 3 GB, see `HW/Synth/README.md`.

### Run your first program

Save this as `hello.c`:

```c
#include "mrv32_printf.h"

int main(void) {
    mrv_printf("Hello from MRV32! 6 * 7 = %d\n", 6 * 7);
    return 0;
}
```

```bash
make sim PROG=hello.c
```

This compiles the program, runs it on the RTL and shows what it prints, with the number of instructions and cycles.

### Main commands

Run them from the repository root. Everything is written to `build/`, and `make help` lists all commands.

| Command | What it does |
|---|---|
| `make sim PROG=hello.c` | Run a program on the core and show its output |
| `make run PROG=dotprod` | Run a program and compare every instruction with a reference simulator |
| `make test` | Run all tests |
| `make test SUITE=benchmarks CORES="v1.0 v1.6"` | Compare core versions on the benchmarks |
| `make pipeline PROG=vadd` | Show how instructions move through the pipeline, as text, as a picture and as a page for the browser |
| `make wave PROG=hazard1` | Run a program and open its waveform in GTKWave |
| `make synth CORES=v1.6 PERIOD=4.5` | Estimate clock and area in SKY130 (a few minutes) |
| `make power CORES=v1.8 PERIOD=4.5` | Energy per cycle while running parts of CoreMark, or any program with `PROG=` (after `make synth`) |
| `make pnr CORES=v1.6 PERIOD=4.5` | Full layout with place and route (about 30 minutes) |

`PROG` is a path, or the name of a program in the test suites. The first `make run` or `make test` downloads and builds the
reference simulator Spike, which takes several minutes.

### Choosing a core

`CORES` selects one or more versions. `work`, the default, is the current RTL in `HW/RTL/`.

| Name | Core |
|---|---|
| `v1.6` | RV32I |
| `v1.6_zicsr_m` | with CSRs and traps, and multiplication and division (also separately: `v1.6_zicsr`, `v1.6_m`) |
| `v1.7+i2k+d2k` | with a 2 KB instruction and a 2 KB data cache |
| `v1.8_ff` | with a register file of flip-flops instead of latches, for FPGAs |
| `v1.9_m_fm`, `v1.9_nowfi` | with the large, fast multiplier; without sleep |

Caches only make sense with a slow memory. To see what they bring:

```bash
make test SUITE=benchmarks CORES="v1.7 v1.7+i2k+d2k" ARGS=--slow-memory
```

### Where to read more

- `HW/RTL/README.md`: how each core version works, with results
- `Tests/README.md`: running and writing tests, other memories, pipeline diagrams
- `SW/Programs/MRVBench/README.md`: the benchmarks
- `HW/Synth/README.md` and `HW/Phys/README.md`: clock, area and layout

---

## Current Status

### Instruction Set Simulator (ISS)

- RV32I functional simulator (excluding FENCE, ECALL, EBREAK, and CSRs)
- Used as architectural golden reference
- Supports memory-mapped I/O
- Includes a custom `mrv_printf()` implementation for bare-metal software
- Supports configurable instruction tracing, memory/register-file dumps, and execution statistics

### RTL v1.0 – Serialized Core

- Single instruction in flight
- Structured IF/ID/EX/MEM/WB stage registers
- Blocking memory transactions
- Branch and jump resolution in the MEM stage
- Provides the baseline implementation for architectural and RTL bring-up

### RTL v1.1 – Fully Pipelined Core

- True 5-stage in-order pipeline: IF / ID / EX / MEM / WB
- Multiple instructions in flight
- Hazard detection for data dependencies
- Forwarding paths from later pipeline stages to EX
- Load-use hazard detection and pipeline stalling
- Pipeline flushing following taken branches and jumps
- Branch resolution remains in the MEM stage
- Retains the blocking LSU and memory interface used by the bring-up implementation

### RTL v1.2 – CSRs and Machine-Mode Traps

- Same pipeline and cycle counts as v1.1
- Zicsr instructions, machine-mode CSRs, `mcycle` and `minstret` counters
- Precise exceptions with `ECALL`, `EBREAK` and `MRET` (no interrupts)
- Verified instruction by instruction against the ISS and Spike, including the official `rv32ui` and `rv32mi` tests

### RTL v1.3 – Faster Fetch and Memory Access

- Same instructions, CSRs and traps as v1.2, with 29–43% fewer cycles on the benchmarks
- Fetch unit that drops wrong-path instructions immediately
- Static branch prediction: jumps and backward branches predicted taken
- Loads and stores sent one cycle earlier

### RTL v1.31 – Higher Clock, Optional Zicsr

- Same cycle counts as v1.3 on the benchmarks, with a higher clock: registers are read in ID, and load and CSR results are forwarded from WB only
- v1.31b is the same core without the CSR unit and traps (parameter `ZICSR = 0`)

### RTL v1.4 – Branch Target Buffer

- Branches, jumps and returns predicted during fetch with a 16-entry BTB: 1.21x fewer cycles than v1.31 on average
- BTB size, static prediction and fetch buffer are parameters; `HW/RTL/README.md` has the comparison behind the defaults
- v1.4b is the same core without the CSR unit and traps

### RTL v1.5 – M Extension

- Pipelined multiplier, one multiplication per cycle, and a sequential divider
- 2.3x to 5.4x fewer cycles than v1.4 on the benchmarks that multiply
- v1.5b leaves out the CSR unit and traps, v1.5i leaves out M (parameters `ZICSR` and `RV32M`)

### RTL v1.6 – Memory and Caches

- Loads no longer stop the pipeline: 1.15x fewer cycles than v1.4 on the benchmarks
- Optional instruction and data caches (1, 2 or 4 ways): 8.3x fewer cycles on a memory that takes 10 cycles per request
- Plain `v1.6` is RV32I; `v1.6_zicsr`, `v1.6_m` and `v1.6_zicsr_m` add the extensions
- `make pipeline` shows how a program moves through the pipeline, including cache misses

![Block diagram of v1.6](HW/RTL/mrv32_v1.6.svg)

### RTL v1.61 – Conditional Skip

- v1.6 plus one addition: a taken branch over a single instruction drops that instruction instead of restarting fetch
- 1.04x fewer cycles on average, up to 1.19x with software multiplication, for almost no area

### RTL v1.7 – Write Buffer and Prefetching

- The data cache collects stores to a line and writes them together, and fetches the next line of an array before it is needed
- 1.18x fewer cycles on average on a memory that takes 10 cycles per request (`memcpy` 1.91x), 1.29x with 20 cycles
- `make cachetest` tests the cache on its own with random requests

### RTL v1.8 – Less Area and Energy

- Exactly as many cycles as v1.7, but the plain core is 23% smaller and needs 59% less energy for CoreMark
- Clock gates, larger groups in the clock tree, and a register file made of latches
- `make power` measures the energy of a core while it runs parts of CoreMark

### RTL v1.9 – Small Multiplier and Sleep

- `wfi` stops the clock of the core until its input `wake` is high, for almost no energy
- With M and CSRs, the core is 18% smaller and its clock 12% faster, at the same CoreMark score per second: multiplications take 6 cycles
- `make power` takes any program or suite

### RTL v1.91 – Fewer and Quieter Registers

- Exactly as many cycles as v1.9, with a 4 to 5% faster clock and 10% less energy for CoreMark
- Predicted targets and return addresses no longer travel through the pipeline, and data registers only load what is used

### RTL v1.92 – Interrupts

- With CSRs, the core takes interrupts from a timer and one external line, also out of `wfi`; example in `SW/Programs/Interrupts/blink.c`
- Counters that are clocked less: 8% less energy with M and CSRs, at the same clock and area. The plain core is unchanged

See `HW/RTL/README.md` for the details of each version and `Tests/README.md` for running the tests.

The v1.1 core has been validated against the current MRVBench suite (`vadd`, `memcpy`, and `dotprod`) and achieves an approximately 3× speedup over v1.0 on these benchmarks.

---

## Roadmap

WARNING: Most are just ideas, not really decided steps; they may be rewritten, ignored or changed along the way if more fun or promising ideas arise

### Version 2.0

- Memory hierarchy and cache integration
- Further pipeline and control-flow optimization
- Improved memory-system performance
- Expanded performance characterization

---

## Long-Term Goals

- Memory hierarchy refinement
- Memory-mapped I/O expansion
- Accelerator system integration (e.g. CGRA or systolic array)
- Synthesis and ASIC-style place-and-route for a complete chip

---

## Toolchain

- SystemVerilog RTL
- Open-source simulation and synthesis tools
- Custom C++ instruction set simulator
- ASIC-oriented synthesis and physical-design flow
- OpenROAD-based place-and-route

---

## Purpose

MRV32 is primarily a learning and exploration project in:

- Computer Architecture
- Microarchitecture design
- RTL development
- Verification methodology
- Hardware implementation flow

Performance is secondary to architectural clarity and design discipline.