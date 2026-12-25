# MRV32 RTL

This directory contains the SystemVerilog implementation of the MRV32 processor.

The RTL is developed incrementally through explicitly versioned core implementations. Each `core_v<version>` directory represents a specific architectural/microarchitectural milestone and is preserved as a historical reference. The RTL sources located directly in this directory represent the **current development version** on the active Git branch.

---

## Directory Organization

```text
HW/
└── RTL/
    ├── README.md
    ├── core_v1.0/
    ├── core_v1.1/
    ├── core_v1.2/
    ├── core_v1.3/
    ├── core_v1.31/
    ├── core_v1.4/
    ├── core_v1.5/
    └── <current RTL sources>
```

### Versioned cores

The `core_v<version>` directories are snapshots of specific MRV32 core versions. They are intended to provide stable reference points for:

- comparing microarchitectural changes
- reproducing previous implementations
- measuring performance improvements
- debugging regressions between versions

A versioned directory should be treated as a historical implementation rather than as the active development tree.

### Current RTL

RTL files located directly inside `HW/RTL/` correspond to the implementation currently being developed on the active Git branch. These files may contain changes that are not yet represented by a new versioned snapshot.

When a new core version is considered stable, the corresponding RTL can be preserved in a new `core_v<version>` directory.

---

# Core Versions

## v1.0 — Serialized Core

The first MRV32 RTL implementation was designed primarily as a bring-up and verification core.

### Architecture

- Single-issue execution
- One instruction in flight at a time
- Explicit IF, ID, EX, MEM, and WB stage registers
- RV32I subset implemented through a dedicated decode and ALU datapath
- Branch and jump resolution in the MEM stage
- Writeback and architectural progress controlled through the WB stage

Although the datapath is organized around the familiar five stages, execution is effectively serialized because instructions do not overlap.

### Memory system

The v1.0 implementation uses a blocking load-store unit. Memory operations progress through a small FSM and stall the processor until the transaction completes.

The LSU supports:

- `LB`, `LBU`, `LH`, `LHU`, `LW`
- `SB`, `SH`, `SW`
- byte-enable generation
- sign and zero extension
- alignment checking

### I/O

The core exposes a memory-mapped peripheral interface used by the MRV32 software environment. The simulation environment currently provides UART output and a TOHOST termination mechanism.

### Purpose

v1.0 serves as the baseline implementation against which later microarchitectural revisions can be compared.

---

## v1.1 — Fully Pipelined Core

v1.1 converts the serialized datapath into a true 5-stage in-order pipeline, allowing multiple instructions to be in flight simultaneously.

### Pipeline

```text
IF → ID → EX → MEM → WB
```

Each stage communicates through dedicated pipeline registers carrying both datapath values and control information.

The design retains the same basic RV32I datapath and memory interface while introducing the mechanisms required for overlapping instruction execution. The implemented pipeline explicitly carries instruction-valid, control, register, immediate, and result information between stages.

### Hazard Detection

v1.1 includes a dedicated hazard detection unit responsible for identifying dependencies between instructions in the pipeline.

The current implementation handles:

- register data hazards
- load-use hazards
- detection of whether `rs1`/`rs2` are actually consumed
- pipeline stalling when a load result is not yet available

The load-use dependency is handled separately from normal forwarding because the loaded value is not available early enough for the immediately following dependent instruction.

### Forwarding

The pipeline includes forwarding paths that bypass values from later stages directly back to the EX-stage operands.

The current implementation provides forwarding from:

- MEM-stage results
- WB-stage results

The forwarding logic covers both source operands and accounts for values produced by ALU operations, loads, and jumps.

### Control Hazards

Branches and jumps are resolved in the MEM stage, with the resulting target address fed back to the fetch subsystem.

When a control-flow change is taken, instructions that were fetched along the wrong path are invalidated. The fetch logic maintains an instruction queue and clears queued entries on a taken branch, preventing stale instructions from being delivered to the pipeline.

### Memory Stalls

The v1.1 pipeline retains the blocking LSU inherited from the bring-up design.

A memory instruction can therefore stall the pipeline while its transaction is in progress. The MEM/WB boundary only advances when the LSU reports completion.

This intentionally keeps the memory interface simple while allowing the core datapath itself to benefit from instruction-level overlap.

### Performance

The v1.1 implementation has been validated against the current MRVBench suite:

- `vadd`
- `memcpy`
- `dotprod`

Across these benchmarks, v1.1 achieves an approximately **3× speedup** over v1.0.

The benchmark suite is also used as the first systematic functional regression set for comparing different MRV32 core versions.

### Known limitations

- Illegal instructions are silently skipped instead of stopping the core.
- Some invalid `funct3`/`funct7` encodings execute as a different instruction (for example `DIV` as `XOR`). v1.0 has this problem too.

Both are fixed in v1.2.

---

## v1.2 — CSRs and Machine-Mode Traps

v1.2 keeps the v1.1 pipeline and adds the Zicsr extension and precise machine-mode exceptions. Its cycle counts on MRVBench are the same as v1.1.

### Instructions

- `CSRRW`, `CSRRS`, `CSRRC` and their immediate forms
- `ECALL`, `EBREAK`, `MRET`
- `FENCE` and `WFI`, both as no-ops (single in-order core, no interrupts)

### CSRs

All CSRs live in `mrv32_csr.sv`.

| CSR | Behaviour |
|---|---|
| `mstatus` | `MIE` and `MPIE`; `MPP` is always machine mode |
| `mtvec` | Trap address; exceptions always jump to `BASE`. Resets to 0 |
| `mepc`, `mcause`, `mtval`, `mscratch` | Read/write |
| `mcycle(h)`, `minstret(h)` | 64-bit counters, writable |
| `cycle(h)`, `instret(h)` | Read-only aliases of the counters |
| `misa` | Reads as RV32I |
| `mie`, `mip`, `mstatush`, `mcountinhibit`, `mhartid`, `mvendorid`, `marchid`, `mimpid`, `mconfigptr` | Read as zero |

Accessing any other CSR, or writing a read-only one, is an illegal instruction.

### Traps

| `mcause` | Exception | `mtval` |
|---|---|---|
| 0 | Misaligned jump or taken-branch target | target address |
| 2 | Illegal instruction | instruction bits |
| 3 | `EBREAK` | PC |
| 4 / 6 | Misaligned load / store | data address |
| 11 | `ECALL` | 0 |

CSR accesses, exceptions and `MRET` are all handled in the MEM stage, where branches were already resolved. Taken branches, traps and `MRET` share one redirect signal that flushes the younger instructions and restarts fetch. Older instructions have already left MEM at that point, so traps are precise. CSR results use the existing MEM and WB forwarding paths, so CSR instructions add no stalls.

### Not implemented

- Interrupts
- Access faults: accesses outside RAM and the peripheral range are still ignored, and such loads return 0
- User and supervisor modes, memory protection, `FENCE.I`

A program that traps without setting `mtvec` first restarts at address 0.

### Verification

`make test` checks v1.2 with every retired instruction compared against a reference simulator:

- RV32I programs, random programs and the official `rv32ui` tests against the MRV32 ISS
- random CSR/trap programs, directed trap tests and the official `rv32mi` tests against Spike, the RISC-V reference simulator
- self-checking tests for the cycle counter, whose value depends on the implementation

See `Tests/README.md`.

---

## v1.3 — Faster Fetch and Memory Access

v1.3 has the same instructions, CSRs and traps as v1.2. It only changes how many cycles things take, and needs 29–43% fewer cycles than v1.2 on the original benchmarks.

### Fetch

`mrv32_fetch.sv` is rewritten. On a change of direction it empties its buffer and requests the new address in the same cycle. Responses to older requests are counted and dropped as they arrive, instead of travelling through the pipeline as bubbles.

### Branch prediction

Static prediction in ID, with no tables:

- `JAL` and backward branches are predicted taken and restart fetch right away
- forward branches are predicted not taken
- `JALR` is not predicted

MEM still resolves every branch and only redirects when the prediction was wrong.

### Load-store unit

Requests are sent in the first cycle in MEM instead of the second. Stores no longer stall.

### Cost in cycles

Cycles lost per event, measured with the default memory latency of 2:

| Event | v1.2 | v1.3 |
|---|---|---|
| `JAL`, taken backward branch | 6–10 | 2 |
| Taken forward branch, `JALR`, `MRET`, trap | 6–10 | 4 |
| Backward branch that is not taken (loop exit) | 0 | 4 |
| Load | 3 | 2 |
| Store | 1 | 0 |
| Load followed by an instruction that uses it | +1 | +1 |

The v1.2 range depends on how full its fetch queue is; the benchmarks average 10. Loop exits are the one case that got slower.

### Results

CPI measured with the first version of MRVBench (three programs, whole-program CPI, compiled without optimization). `SW/Programs/MRVBench/README.md` has results for the current suite.

| Program | v1.0 | v1.2 | v1.3 |
|---|---|---|---|
| `dotprod` | 8.67 | 3.27 | 1.98 |
| `memcpy` | 8.95 | 3.13 | 1.98 |
| `vadd` | 9.13 | 2.79 | 1.97 |
| `print1` | 8.75 | 3.62 | 2.07 |
| `print2` | 8.92 | 3.63 | 2.18 |

In the current suite (compiled with `-O2`), v1.3 is 1.80x faster than v1.2 on average. In most kernels the largest remaining cost is refetching after branches and jumps, followed by loads. `make test SUITE=benchmarks` shows the breakdown.

### Memory interface

The fetch unit needs responses in order and at least one cycle after the request, so `instant_mem.sv` no longer works with this version. Memory latencies of 1, 2, 3, 4 and 7 cycles have been tested.

---

## v1.31 — Higher Clock, Optional Zicsr

v1.31 executes the same instructions as v1.3 in the same number of cycles, with one exception (see "CSR results"). It shortens the slowest paths, so that the clock can be faster, and makes the CSR unit optional.

### Shorter paths

- **Load data:** no longer forwarded from MEM to EX. The path existed but was never used, because the load-use stall already keeps the consumer out of EX until the load is in WB. This was proven formally on the v1.3 logic.
- **Operands:** the register file is read in ID instead of EX, and ID also decides where each operand will come from: the value read, MEM or WB. EX only selects. If an instruction has to wait in EX, it saves an operand that leaves WB in the meantime.
- **CSR results:** forwarded from WB only. An instruction that uses a CSR value right after the instruction that reads it waits one cycle, as after a load.

`HW/Synth/README.md` shows what this does to the clock.

### v1.31b — without Zicsr

The parameter `ZICSR` of `mrv32_core` selects whether the CSR unit exists. `ZICSR = 1` (default) is v1.31. `ZICSR = 0` is called **v1.31b**: plain RV32I, without CSRs, counters or traps. Both are the same source, in `core_v1.31/`.

| | v1.31 | v1.31b |
|---|---|---|
| CSR instructions, `ECALL`, `EBREAK`, `MRET`, `WFI` | supported | unsupported instructions |
| `FENCE` | no-op | no-op |
| Unsupported instruction, misaligned access or jump target | trap to `mtvec` | the core stops |

"Stops" means that the core raises `illegal_instr` and stays on the faulting instruction: older instructions complete, and nothing after it takes effect. Only a reset gets it going again.

The test runner and the synthesis scripts accept `v1.31b` like any other version (and `workb` for the working copy without Zicsr).

---

## v1.4 — Branch Target Buffer

v1.4 executes the same instructions as v1.31 and predicts branches and jumps while they are being fetched. `ZICSR = 0` works as in v1.31 and is called **v1.4b**.

### Prediction

`mrv32_btb.sv` is a direct-mapped table with one entry per branch or jump: a partial tag, the target and a 2-bit counter.

- Every request is looked up in the next cycle, just in time to choose the request after it. Keeping the lookup out of the request cycle keeps it off the redirect path.
- Taken branches and jumps get an entry, including `JALR`, so function returns are predicted too. A `JALR` that changes its target is mispredicted once per change.
- MEM checks the direction and target of every prediction. Tags are only 8 bits, so code 16 KiB apart can share an entry and a prediction can hit on any instruction. That costs cycles, never correctness.

Cycles lost per event, with the default memory latency of 2:

| Event | v1.31 | v1.4 |
|---|---|---|
| Taken branch or jump, predicted by the BTB | – | 0 |
| `JAL`, taken backward branch, no entry yet | 2 | 4 |
| Taken forward branch, `JALR`, no entry yet | 4 | 4 |
| Any misprediction | 4 | 4 |

### Shorter paths

Branch targets and return addresses (PC + 4) are added in EX. Before, MEM or WB added them and passed the sum on to fetch or the ALU in the same cycle.

### Parameters and how the defaults were chosen

| Parameter of `mrv32_core` | Default | Meaning |
|---|---|---|
| `BTB_ENTRIES` | 16 | Power of two, or 0 for no BTB |
| `STATIC_PREDICT` | 0 | 1 adds the static prediction of v1.3 in ID, for branches without an entry |
| `FETCH_DEPTH` | 4 | Instructions the fetch unit can buffer (8 up to v1.31) |

Measured on MRVBench (small sizes) and SKY130 (after placement and clock tree, 4 ns target). "Overall" is cycles and clock combined, compared with v1.31:

| Entries | Static | Buffer | Clock | Cell area | Fewer cycles | Overall |
|---|---|---|---|---|---|---|
| v1.31 | yes | 8 | 211 MHz | 0.153 mm² | 1.00x | 1.00x |
| 0 | yes | 8 | 223 MHz | 0.150 mm² | 1.00x | 1.06x |
| 16 | yes | 8 | 221 MHz | 0.183 mm² | 1.21x | 1.27x |
| 8 | no | 8 | 235 MHz | 0.166 mm² | 1.20x | 1.34x |
| 16 | no | 8 | 227 MHz | 0.177 mm² | 1.21x | 1.30x |
| **16** | **no** | **4** | **236 MHz** | **0.167 mm²** | **1.21x** | **1.35x** |
| 32 | no | 8 | 226 MHz | 0.202 mm² | 1.22x | 1.31x |

Differences of a few percent are noise.

- **Entries:** 8 are nearly enough for these small programs. 16 help `dotprod` and `quicksort`, 32 mostly `conv2d` (1.25x instead of 1.15x). Larger programs would gain more from a bigger table.
- **Static prediction:** with 16 or more entries, it saves less than 1.5% of the cycles of any program, and it costs area. It matters more for programs with many branches that run only a few times.
- **Buffer:** 4 is as good as 8 for memory latencies of 2 and 3. At 4 and 5, three kernels took up to 7% and 12% more cycles, so slower memory needs 8 again.

The parameters can still be changed; the combinations above pass the tests. To try others, change the defaults in `mrv32_core.sv`.

---

## v1.5 — M Extension

v1.5 adds hardware multiplication and division (RV32M) to v1.4. The parameter `RV32M` of `mrv32_core` leaves it out when 0.

| Name | Zicsr | M |
|---|---|---|
| **v1.5** | yes | yes |
| **v1.5b** | no | yes |
| **v1.5i** | yes | no: same behaviour and cycle counts as v1.4 |

### Multiplier

`mrv32_mul.sv` computes `MUL`, `MULH`, `MULHSU` and `MULHU`. It starts one multiplication per cycle.

- Long multiplication in binary gives 32 shifted rows, plus two that correct for negative operands.
- Eight layers of full adders reduce the 34 rows to 2: each turns three rows into two with the same sum, without passing carries along. Only the last two rows need a real 64-bit addition.
- Four layers are in EX. The other four and the addition are in MEM.

A first version used four 16x16 products written with `*`. It was correct, but every product and every sum passed its carries all the way through, and the clock dropped from 217 to 135 MHz.

### Divider

`mrv32_div.sv` computes `DIV`, `DIVU`, `REM` and `REMU` by long division, one bit per cycle. The pipeline stalls in MEM until it is done.

### Cost in cycles

| Event | Cycles lost |
|---|---|
| Multiplication | 0 |
| Multiplication or division followed by an instruction that uses the result | 1 |
| Division | 33 |

### Results

C programs only gain if they are compiled for M, which the test runner does for cores that have it. The benchmarks that multiply then need 2.3x (`conv2d`), 4.6x (`dotprod`) and 5.4x (`matmul`) fewer cycles than on v1.4, where every multiplication is a call to a software routine. The other eight do not change. No MRVBench program spends noticeable time dividing. M adds about a third to the cell area and the clock stays within about 5% (`HW/Synth/README.md`).

---

# Future Versions

Future core versions will build incrementally on the current pipeline rather than replacing the architectural model wholesale.

Possible areas of evolution include:

- deeper or more aggressive pipelining
- dynamic branch prediction
- more complete forwarding and hazard optimization
- caches and a more sophisticated memory hierarchy
- higher-throughput memory interfaces
- more hardware performance counters
- interrupts
- accelerator interfaces
- additional ISA extensions

Each new version will be preserved as a separate `core_v<version>` snapshot once its implementation is sufficiently stable.

---

# Relationship with the ISS

The C++ ISS serves as the architectural reference model for the RV32I part of MRV32. It does not model CSRs or traps: it prints a warning and stops when it meets one. From v1.2 on, those features are verified against Spike instead.

The goal of the RTL versions is to preserve the architectural behavior of the ISS while progressively changing the underlying microarchitecture.

In particular:

```text
             Architectural behavior
                      │
                      ▼
                 MRV32 ISS
                      │
                      │ verification reference
                      ▼
              ┌───────────────┐
              │    RTL v1.0   │
              │   serialized  │
              └───────────────┘
                      │
                      ▼
              ┌───────────────┐
              │    RTL v1.1   │
              │  5-stage pipe │
              └───────────────┘
                      │
                      ▼
                future cores
```

The architecture should remain compatible across versions unless a change is explicitly introduced as part of a future architectural revision.