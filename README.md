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