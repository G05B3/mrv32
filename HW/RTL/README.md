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
    ├── core_v1.6/
    ├── core_v1.61/
    ├── core_v1.7/
    ├── core_v1.8/
    ├── core_v1.9/
    ├── core_v1.91/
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

## v1.6 — Memory and Caches

v1.6 is about memory that is slower than the core. Loads no longer stop the pipeline, and there are optional caches. Plain RV32I is now the main core.

![Block diagram](mrv32_v1.6.svg)

### Names

From v1.6 on, a plain version number is RV32I, and extensions are added to the name:

| Name | Parameters of `mrv32_core` |
|---|---|
| **v1.6** | `ZICSR = 0`, `RV32M = 0` (the defaults) |
| **v1.6_zicsr** | `ZICSR = 1` |
| **v1.6_m** | `RV32M = 1` |
| **v1.6_zicsr_m** | both |

The test runner also builds caches into the simulation: `v1.6+i2k+d2k` has 2 KB for instructions and 2 KB for data, `+d1k4w` is 1 KB with 4 ways (2 ways if not given).

### Loads

- A load sends its request in MEM and moves on. `LOAD_STAGES` (default 2) stages between MEM and WB, M1 and M2, give the memory time to answer. Independent instructions follow without waiting, so several loads can be on their way.
- An instruction that needs the loaded value waits in ID until the value can be forwarded: up to 3 cycles if it comes right after the load.
- The pipeline only stops if the memory takes longer than that, or does not accept a request: `a_ready` and `b_ready` are new inputs of the core.
- This also fixes an error in v1.1 to v1.5: there, a load from outside the RAM right after another load returned the data of the first one instead of 0.

### Caches

`mrv32_cache.sv` goes between a port of the core and the memory. The same module serves instructions and data.

- Size, ways (1, 2 or 4) and line size are parameters. Default: 2 KB, 2 ways, 16-byte lines.
- A hit takes 2 cycles, which the pipeline is built for, so hits lose nothing compared with the ideal memory. One request per cycle.
- Stores always go to the memory (write-through), and also to the cache if the line is there. So the memory always has the latest data, which keeps things simple for anything else that reads it.
- The instruction cache does not notice stores, so programs that change their own code do not work with it.
- With more than one way, the one that was not used for longest is replaced (exact with 2 ways, approximate with 4).

### Results

Cycles on MRVBench with the slow memory (`--slow-memory`: one request at a time, 10 cycles each, shared by instructions and data):

| Program | No caches | 2 KB instruction cache | Both caches, 2 KB each | Ideal memory |
|---|---|---|---|---|
| `conv2d` | 327,730 | 47,116 | 31,851 | 30,805 |
| `crc32` | 233,520 | 32,498 | 25,449 | 24,120 |
| `dotprod` | 35,120 | 4,796 | 4,128 | 3,374 |
| `fib` | 106,910 | 21,805 | 9,802 | 8,919 |
| `listwalk` | 31,520 | 11,940 | 4,184 | 3,152 |
| `matmul` | 363,480 | 44,454 | 36,084 | 35,236 |
| `memcpy` | 18,170 | 5,690 | 3,638 | 1,561 |
| `memsweep` | 139,110 | 26,270 | 20,636 | 13,911 |
| `quicksort` | 165,840 | 30,865 | 15,552 | 14,451 |
| `strings` | 154,860 | 41,280 | 18,497 | 17,876 |
| `vadd` | 28,430 | 8,537 | 4,704 | 2,331 |
| **Speed-up over no caches (geomean)** | 1.00x | 4.95x | **8.25x** | 10.59x |

- With a memory that takes 20 cycles, both caches together save 12.9x.
- What is left compared with the ideal memory is mostly the first access to each line: `memcpy`, `vadd` and `memsweep` read long arrays once.
- On the ideal memory, v1.6 needs 1.15x fewer cycles than v1.4, because loads no longer stop the pipeline.

How the default size was chosen: speed-up of the data cache over only a 2 KB instruction cache, average of all programs.

| | 1 way | 2 ways | 4 ways |
|---|---|---|---|
| 1 KB | 1.49x | 1.62x | 1.62x |
| 2 KB | 1.66x | **1.67x** | 1.67x |

With 1 KB and one way, `vadd` is slower than without a data cache: its arrays compete for the same lines. A second way avoids that, and four ways bring nothing more. With the large inputs (`benchmarks_large`) the second way matters at 2 KB too: 1.15x fewer cycles on average than with one way, 1.46x on `strings` and 2.37x on `vadd`. Clock and area are in `HW/Synth/README.md`.

---

## v1.61 — Conditional Skip

v1.61 is v1.6 with one addition. Extensions and caches work as in v1.6: `v1.61_zicsr_m`, `v1.61+i2k+d2k`.

A branch often jumps over just one instruction:

```asm
andi  a3, a1, 1
beqz  a3, 1f        # bit not set: skip the addition
add   a0, a0, a2
1: srli a1, a1, 1
```

In the software multiplication, this branch depends on the data and cannot be predicted well. Taken without a prediction, it used to flush the pipeline and fetch the `srli` again, although it was already there.

- When the branch is in MEM, the instruction after it is in EX. If the branch is taken, `drop` removes only that instruction, and everything behind it continues. This costs 1 cycle instead of 4.
- Any instruction can be dropped, also loads, stores and jumps: nothing takes effect before MEM.
- An instruction in ID that needs the result of the one in EX waits a cycle, until it is known whether that result will exist.
- These branches stay out of the BTB. The normal flush is still used if the instruction has not arrived yet (slow memory), or if fetch followed a prediction made for it.
- `SKIP = 0` turns it off.

### Results

Plain RV32I on the ideal memory, compared with v1.6:

| | Fewer cycles |
|---|---|
| `matmul` | 1.19x |
| `dotprod` | 1.16x |
| `conv2d` | 1.09x |
| the other eight | 1.00x |
| **average (geomean)** | **1.04x** |

The three that gain use the software multiplication, so cores with M gain nothing on these programs. Clock and area are practically the same as for v1.6 (see `HW/Synth/README.md`).

### What was tried and left out

Better branch prediction was the original plan. Even perfect prediction would need only 1.18x fewer cycles than v1.6. Two more ideas were built and measured, on top of the skip (placed for 4 ns, speed is cycles and clock combined):

| | Fewer cycles | Clock | Speed | Cell area |
|---|---|---|---|---|
| v1.6 | 1.00x | 229 MHz | 1.00x | 0.148 mm² |
| **skip (v1.61)** | **1.04x** | **231 MHz** | **1.05x** | **0.148 mm²** |
| + return stack, 4 entries | 1.05x | 232 MHz | 1.06x | 0.154 mm² |
| + local history, 6 bits per BTB entry, 64 counters | 1.07x | 216 MHz | 1.01x | 0.166 mm² |

Differences of 1 or 2% are noise. The return stack only helps `fib`. The local history loses its gain to the clock.

These were only modelled, on recorded runs of v1.6 (fewer cycles than v1.6, without the skip):

| | Fewer cycles |
|---|---|
| BTB with 32 entries | 1.01x |
| Gshare, 256 counters | 1.02x |
| Perceptron | 1.04x |
| Resolving branches in EX | 1.04x |
| TAGE, about 8 KB | 1.05x |

Skipping two or three instructions instead of one brings nothing on these programs.

---

## v1.7 — Write Buffer and Prefetching

v1.7 changes only the cache; the core is the same as in v1.61. Both additions are for the data cache and work best together, because a memory that serves one request at a time is otherwise busy with the other kind of traffic.

### Burst writes

A cache of v1.7 can write several words at consecutive addresses as one request, like it already reads a line. `m_write` is high for every word and `m_last` for the last one. The memories `mem_slow.sv` and `mem_random.sv` accept this (`B_BURSTS`): with 10 cycles for the first word and one for each of the others, a whole line takes 13 cycles instead of 40.

### Write buffer (`WRITE_BUFFER`, on by default)

Collects stores to one line and writes them together:

- when every byte of the line was written
- when a store to another line needs the buffer
- before a load gets that same line from the memory
- on `flush`

While `dirty` is high, the memory does not have the latest data. Nothing else reads the memory today, but a device or accelerator that does must raise `flush` and wait until `dirty` is low.

### Prefetching (`PREFETCH`, on for the data cache)

- A load that misses also fetches the next line. So does the first load that uses a prefetched line, so a loop over an array always has the next line on its way ("tagged next-line" prefetching).
- The cache first checks that the line is not there already, in a cycle without a request or while it waits for a miss anyway.
- A load that needs a line that is already on its way waits for that one. A store to such a line makes it useless, and it is thrown away.
- **Useless prefetches keep the memory busy.** `confidence` counts whether prefetched lines get used. If it is low, only every 16th miss tries again. Without this, `listwalk` on a large list in random order would take about 25% more cycles (0.80x in the model described below).

### Results

Cycles on MRVBench with 2 KB instruction and data caches, compared with v1.61:

| Program | 10-cycle memory | 20-cycle memory |
|---|---|---|
| `conv2d` | 1.02x | 1.03x |
| `crc32` | 1.03x | 1.05x |
| `dotprod` | 1.12x | 1.19x |
| `fib` | 1.08x | 2.06x |
| `listwalk` | 1.10x | 1.09x |
| `matmul` | 1.01x | 1.02x |
| `memcpy` | 1.91x | 2.24x |
| `memsweep` | 1.24x | 1.18x |
| `quicksort` | 1.01x | 1.11x |
| `strings` | 1.02x | 1.04x |
| `vadd` | 1.72x | 1.84x |
| **average (geomean)** | **1.18x** | **1.29x** |

With the large inputs (`benchmarks_large`, 10-cycle memory) the average is 1.19x: `memcpy` 1.96x, `vadd` 1.75x, `memsweep` 1.45x, the others 1.01x to 1.08x. Only `listwalk`, a list in random order, is slightly slower (0.99x).

Clock and area are in `HW/Synth/README.md`: the data cache is about 3% slower than before.

### How the design was chosen

The options were compared in a model that follows recorded runs of v1.61 and is within 4% of the real cycles. Average speed-up on the 10-cycle memory:

| Data cache | Small inputs | Large inputs |
|---|---|---|
| tagged next line, no write buffer | 1.06x | 1.02x |
| write buffer, no prefetching | 1.06x | 1.06x |
| write buffer + next line only on a miss | 1.13x | 1.08x |
| write buffer + tagged next line | 1.19x | 1.15x |
| **write buffer + tagged next line, adaptive** | **1.19x** | **1.17x** |
| write buffer + stride of 16 loads | 1.18x | 1.18x |
| write buffer without burst writes + tagged next line | 1.06x | – |

- One line of write buffer is enough: 2, 4 and 8 lines bring nothing more.
- Without a write buffer, two lines ahead are not better than one, nor is a separate buffer for prefetched lines.
- **Prefetching instructions brings nothing yet** on MRVBench (CoreMark, added later, does miss: see `SW/Programs/CoreMark/`). The programs fit into 2 KB: 120 misses in 115,304 instructions, and no misses at all would only be 1.4% faster. In a 256-byte cache, `quicksort` misses often, but prefetching makes it slower at any distance from 1 to 8 lines: four instructions take the core 4 to 5 cycles and the memory 13, so it falls behind however early it is asked. Looking further ahead needs a memory that overlaps requests, and a better branch predictor to know where to look.

---

## v1.8 — Less Area and Energy

v1.8 takes exactly as many cycles as v1.7. It is about what the core costs: 23% less area and 59% less energy for the plain core. The caches are unchanged.

### Clock gating

Most registers keep their value in most cycles, but still receive a clock edge every time. From v1.8 on, the synthesis tool gives each group of registers with a common enable its own clock gate: a latch that takes over the enable while the clock is low, and an AND. Without the latch, an enable that changes while the clock is high would cause a short false pulse.

This needs no change in the RTL, only an `if (enable)` without anything of higher priority. Registers that are cleared by a flush are not gated, because the flush comes first. That is most of the pipeline, which moves in nearly every cycle anyway.

### Register file made of latches (`RF_LATCHES`, on by default)

A latch with a reset is a third smaller than a flip-flop with a reset. In `mrv32_rf_latch.sv` every register has its own clock gate:

- When an instruction enters WB, the gate of its destination opens for the first half of that cycle and the latches follow the result.
- The result comes from the registers in front of WB and stays put for the whole cycle, so no copy of it is needed. The gate must be told one cycle early, from the stage before WB.
- The new value shows up during the WB cycle instead of after it. ID takes a value that is in WB from there, so nothing depends on it.

`v1.8_ff` is the version with flip-flops (`mrv32_rf.sv`), for FPGAs. `mrv32_clock_gate.sv` and `mrv32_latch.sv` describe the function; synthesis replaces them with cells of the library (`HW/Synth/cells_sky130.sv`).

### Results

After placement and clock tree, 4 ns target. The energy is measured on the parts of CoreMark (`HW/Synth/power.py`), without memories:

| | RV32I: clock | area | energy per iteration | RV32IM + Zicsr: clock | area | energy per iteration |
|---|---|---|---|---|---|---|
| v1.7 | 233 MHz | 0.148 mm² | 258 µJ | 199 MHz | 0.240 mm² | 138 µJ |
| + larger groups in the clock tree | 230 MHz | 0.141 mm² | 197 µJ | 200 MHz | 0.226 mm² | 105 µJ |
| + clock gates | 238 MHz | 0.125 mm² | 113 µJ | 200 MHz | 0.198 mm² | 61 µJ |
| **+ latches (v1.8)** | **229 MHz** | **0.114 mm²** | **107 µJ** | **201 MHz** | **0.191 mm²** | **61 µJ** |

- The first step is a setting of the flow (`HW/Synth/config.mk`), which helps every version.
- The slowest path of the plain core is the same kind with and without latches; the differences in clock are noise.
- Routed, the plain core reaches 213 MHz with 0.110 mm² (v1.6: 217 MHz, 0.144 mm²), see `HW/Phys/README.md`.
- Waiting for a flag in a loop still takes 94 pJ per cycle, almost as much as working (88 to 114 pJ).

---

## v1.9 — Small Multiplier and Sleep

MRV32 is meant to control other hardware, such as an accelerator that does the heavy arithmetic. Two changes fit that: multiplications no longer need the largest block of the core, and the core sleeps while it waits.

### Small multiplier

Up to v1.8, the multiplier added all 32 rows at once and accepted a new multiplication every cycle. `mrv32_muldiv.sv` handles 8 bits of the second operand per cycle, and shares its registers with the divider:

- Every multiplication takes 6 cycles in MEM, whatever the operands are, and stalls the pipeline like a division.
- A step is split over two cycles: 8 rows are reduced to 2 and stored, then added to the rest. In one cycle (5 per multiplication), the core with M and Zicsr only reached 174 MHz.
- `FAST_MUL = 1` (`v1.9_m_fm`) still uses the large one.

### Sleep (`WFI`, on by default)

`wfi` waits until the input `wake` is high. Meanwhile the clock of the whole core stands still, including its clock tree.

- `wfi` waits in MEM. The clock stops once all older instructions have finished and fetch has filled its buffer. An answer of the memory would be lost otherwise.
- **`wake` must stay high until the program has seen the reason.** A short pulse just before the `wfi` would be missed. A device should offer a "done" signal that stays on until it is cleared:

```c
while (!done()) __asm__ volatile("wfi");
```

- `wake` must be in step with `clk`. It does not cause a trap: the program continues after the `wfi`.
- `mcycle` does not count while the clock stands still.
- `WFI = 0` (`v1.9_nowfi`) leaves it out. `wfi` is then a no-op with Zicsr and unsupported without.
- In simulation, a write of N to `0x10000040` keeps `wake` low for N cycles, like a device that works on its own.

### Results

After placement and clock tree, 4 ns target:

| | v1.8 | v1.9 |
|---|---|---|
| RV32I: clock, area | 229 MHz, 0.114 mm² | 229 MHz, 0.115 mm² |
| RV32IM + Zicsr: clock, area | 201 MHz, 0.191 mm² | **225 MHz, 0.156 mm²** |
| RV32IM + Zicsr: CoreMark/MHz | 2.53 | 2.26 |
| RV32IM + Zicsr: CoreMark/s | 508 | 509 |
| RV32IM + Zicsr: energy per iteration | 61 µJ | **55 µJ** |
| RV32IM + Zicsr: CoreMark/s per mm² | 2,660 | **3,250** |
| Energy per cycle asleep | – | below 0.1 pJ |

Energy of RV32IM + Zicsr for the parts of CoreMark:

| | v1.8 | v1.9 |
|---|---|---|
| Lists (with some of the other two) | 42.4 µJ | 41.0 µJ |
| Matrices | **3.6 µJ** | 4.1 µJ |
| State machine | 5.8 µJ | **5.0 µJ** |

- Cycles are the same as for v1.8 without multiplications. The matrix part takes 1.54x as many.
- The plain core only gains the sleep.

---

## v1.91 — Fewer and Quieter Registers

Measured on the same programs, v1.9 needed much more energy than Ibex, and the logic was not the reason: the registers and their clock were (`SW/Programs/CoreMark/README.md`). v1.91 takes exactly as many cycles as v1.9, but has fewer registers and clocks them less often.

- **Predicted targets do not travel with the instructions.** The PC of the next instruction is the predicted target. EX compares it with the real one, without waiting for the carries of the addition, and MEM gets one bit (`target_ok_mem`).
- **Return addresses come from the ALU** (PC + 4) instead of an adder and a register of their own. After a branch that was wrongly predicted taken, MEM adds the 4.
- **One result register in front of WB** (`result_wb`) instead of one for loads and one for everything else.
- **Data registers only load for instructions that use them:** PC, immediate, instruction bits, operands, store data, branch target, results. A flush clears the control signals and leaves the data alone. So `pc_kept_ex` and `pc_kept_mem` are only right for instructions that need their PC. `pc_ex`, `pc_mem`, `mw_pc` and `pc_wb` always are, but only exist for the testbench.
- **Fetch** stores an instruction or a prediction only if the pipeline does not take it right away.
- **The targets of the BTB are latches**, like the register file. The tags are not: a latch passes a new value on later than a flip-flop, and the tags still have to be compared. With both in latches, the plain core only reached 222 MHz.

Two paths became shorter, which also made the plain core smaller:

- **Forwarding:** the operand register is 0 while a value comes from elsewhere, so that EX can OR all sources instead of passing three multiplexers.
- **Branches:** EX compares the operands of `beq` and `bne`, instead of MEM checking all 32 bits of their difference.

### Results

After placement and clock tree, 4 ns target:

| | v1.9 | v1.91 |
|---|---|---|
| RV32I: clock, area | 229 MHz, 0.115 mm² | **240 MHz, 0.110 mm²** |
| RV32I: CoreMark/s | 237 | **248** |
| RV32I: energy per iteration | 107 µJ | **95 µJ** |
| RV32IM + Zicsr: clock, area | 225 MHz, 0.156 mm² | **234 MHz**, 0.155 mm² |
| RV32IM + Zicsr: CoreMark/s | 509 | **530** |
| RV32IM + Zicsr: energy per iteration | 55 µJ | **49 µJ** |
| Flip-flops, RV32I | 1,401 | 1,022 (288 of them became latches) |

- Routed, the plain core reaches 222 MHz with 0.109 mm² (v1.9: 213 MHz, 0.112 mm²).
- The block diagram `mrv32_v1.6.svg` still shows the separate adder for the return address and the choice between result and load data in WB.

---

## v1.92 — Interrupts and Cheaper Counters

Until now the core could sleep, but not react to a device on its own. v1.92 adds interrupts to the cores with Zicsr. The plain core has the same logic and cycles as before, only two more inputs that it ignores.

### Interrupts

Two input lines, `irq_timer` and `irq_external`. Each stays high until the program has served its device.

| CSR | New in v1.92 |
|---|---|
| `mie` | `MTIE` (bit 7) and `MEIE` (bit 11) enable the two lines |
| `mip` | `MTIP` and `MEIP`, read-only: the state of the lines |
| `mcause` | `0x80000007` timer, `0x8000000b` external. The external one goes first |
| `mtvec` | With `MODE` = 1, interrupts jump to `BASE + 4 * cause`. `BASE` is then a multiple of 64: its lower bits become 0 |

- **How one is taken:** while one is pending, the instruction going into ID is replaced by a marker, which is an illegal instruction (all zeros) with an extra bit. In MEM it traps with the PC of the instruction it replaced. Everything older has completed by then and everything younger is flushed, so interrupts are precise, and forwarding, stalls and the conditional skip did not have to change. If the interrupt has vanished on the way, that instruction is fetched again.
- **Latency:** 12 to 15 cycles from the line to the first instruction of the handler in MEM, with a 2-cycle memory. A load, store or division in progress is completed first.
- **Enabling:** writes to `mstatus` and `mie` while a line is high, and every `wfi` with an enabled line, refetch the next instruction, so that a waiting interrupt is taken right there. A window of one instruction (`csrsi`, `csrci`) is enough.
- **Sleep:** a line enabled in `mie` ends `wfi`, even with `mstatus.MIE` = 0. The input `wake` still does too; tie it to 0 if only interrupts should. To sleep without missing an interrupt, check and sleep with `mstatus.MIE` = 0 (`SW/Programs/Interrupts/blink.c`).
- **One cycle late:** the lines go through a register. The instruction right behind the store that serves a device can still be interrupted, but only if interrupts are on at that point, so not in a handler.
- **Not included:** a timer to go with it (`mtime`, `mtimecmp`), an interrupt controller for several devices, software interrupts, and synchronisers for lines from another clock.

### Counters

`mcycle` and `minstret` are now split in parts of 4, 28 and 32 bits (`mrv32_counter.sv`). A part gets a clock only when all bits below it are 1. Before, all 64 bits of `mcycle` were clocked in every cycle.

### Results

After placement and clock tree, 4 ns target:

| RV32IM + Zicsr | v1.91 | v1.92 |
|---|---|---|
| Clock, area | 234 MHz, 0.155 mm² | 234 MHz, 0.155 mm² |
| Energy per cycle (lists, matrices, state machine) | 99, 112, 125 pJ | **90, 103, 116 pJ** |
| Energy per CoreMark iteration | 49 µJ | **45 µJ** |

- The interrupts cost no measurable clock or area. The energy comes from the counters.
- The plain core comes out the same within the noise of the tools (241 MHz, 0.111 mm², 1% more energy per cycle), and was not routed again.

### Tests

Random programs run while two devices interrupt them all the time. The handler is then cut out of the log, and the rest must match Spike, which runs the same program without interrupts (`Tests/suites/irq.yaml`).

---

# Future Versions

Future core versions will build incrementally on the current pipeline rather than replacing the architectural model wholesale.

Possible areas of evolution include:

- deeper or more aggressive pipelining
- dynamic branch prediction
- more complete forwarding and hazard optimization
- a more sophisticated memory hierarchy (write-back, overlapping requests)
- higher-throughput memory interfaces
- more hardware performance counters
- a timer and a bus for devices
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