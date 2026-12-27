# CoreMark

[CoreMark](https://github.com/eembc/coremark) is the usual benchmark for microcontrollers: linked lists, small matrices, a state machine and checksums. This folder only has the part that each platform supplies; `make coremark` downloads CoreMark itself (a fixed revision, unmodified) to `third_party/coremark`.

```bash
make test SUITE=coremark                                # plain core and core with M, several minutes
make test SUITE=coremark CORES="work_m+i2k+d2k" ARGS=--slow-memory
make sim PROG=coremark CORES=work_m                     # shows what it prints
```

Every instruction is compared with Spike, and the program ends with exit code 0 only if its three checksums are right. CoreMark also prints that it must run for 10 seconds: that is a rule for official scores, which a simulation cannot meet (one iteration takes 1 to 2 minutes to simulate). **So these are not official CoreMark results.** The iterations are nearly identical, so one is enough to compare.

`coremark` is compiled with `-O2`, `coremark_o3` with the options behind the published scores of Ibex.

`parts.c` runs one part of CoreMark at a time (lists, matrices, state machine), or a loop that waits for a flag. `make power` uses it to measure energy.

## Results

v1.7, GCC 13.2, `coremark_o3`, one iteration. The core of v1.7 is the same as that of v1.61.

| Core | Memory | CoreMark/MHz |
|---|---|---|
| `v1.7` (RV32I) | 2 cycles | 1.03 |
| `v1.7_m`, `v1.7_zicsr_m` (RV32IM) | 2 cycles | 2.53 |
| `v1.7` | 1 cycle | 1.11 |
| `v1.7_m` | 1 cycle | 2.86 |
| `v1.7+i2k+d2k` | 10 cycles per request, 2 KB caches | 0.97 |
| `v1.7_m+i2k+d2k` | 10 cycles per request, 2 KB caches | 2.19 |
| `v1.7_m+i4k+d2k` | 10 cycles per request, 4 KB for instructions | 2.24 |

With `-O2`: 1.01 and 2.21. M makes CoreMark 2.45 times faster (`-O3`), because the matrix part and the address calculations multiply all the time.

Unlike MRVBench, CoreMark does not fit into a 2 KB instruction cache: 10 misses per 1000 instructions with `coremark_o3` (28 KB of code), 2.7 with `-O2` (10 KB). Its data does: 32 of the loads miss.

## Compared with other cores

### v1.92

All with clock gates and the clock tree settings of `HW/Synth/config.mk`, after placement and clock tree, and with energy measured on the parts of CoreMark (`make power`, `HW/Synth/compare/compare.py`). Cycles and memories as in the reference below: 1 cycle for PicoRV32 and Ibex, 2 cycles for MRV32.

| | Clock | Area | CoreMark/s | per mm² | Energy per cycle | Energy per iteration |
|---|---|---|---|---|---|---|
| PicoRV32 (RV32I) | 295 MHz | **0.071 mm²** | 86 | 1,210 | **34 pJ** | 118 µJ |
| `v1.9` (RV32I) | 229 MHz | 0.115 mm² | 237 | 2,060 | 110 pJ | 107 µJ |
| `v1.91` (RV32I) | 240 MHz | 0.110 mm² | **248** | **2,260** | 99 pJ | **95 µJ** |
| | | | | | | |
| Ibex (RV32IMC, Zicsr) | 119 MHz | **0.138 mm²** | 296 | 2,140 | **77 pJ** | **31 µJ** |
| `v1.9_zicsr_m` (RV32IM) | 225 MHz | 0.156 mm² | 509 | 3,260 | 125 pJ | 55 µJ |
| `v1.91_zicsr_m` (RV32IM) | 234 MHz | 0.155 mm² | **530** | **3,420** | 112 pJ | 49 µJ |
| `v1.92_zicsr_m` (RV32IM) | 234 MHz | 0.155 mm² | **530** | **3,420** | 103 pJ | 45 µJ |

- MRV32 is the fastest and does the most per area. Ibex needs 31% less energy for the same work (37% less than v1.91, 44% less than v1.9). As RV32I, v1.92 is the same as v1.91. Earlier estimates with assumed activity had put Ibex at 36 µJ and v1.9 at 41.
- A slower clock does not close the gap: built for 100 MHz, `v1.9_zicsr_m` still needs 52 µJ.
- v1.9 and v1.91 need 441,930 cycles (2.26 CoreMark/MHz), v1.8 394,950 (2.53), because multiplications take longer. v1.8 took 61 µJ, at 201 MHz and 0.191 mm².
- PicoRV32 and Ibex use the settings of `compare.py`, with targets of 3 and 8 ns that they miss by 0.4 ns. A memory that answers PicoRV32 in one cycle has 3.4 ns for it; the others have 8 to 9 ns. With 2 cycles it would do about 68 CoreMark/s.
- The parts of CoreMark are weighted as on MRV32. Memories are not included.

Where the energy goes, in pJ per cycle (average of the three parts; `v1.9_zicsr_m` built for 200 MHz):

| | Registers | Logic | Clock tree | Total | Flip-flops, without the register file |
|---|---|---|---|---|---|
| Ibex | 15 | 44 | 18 | 77 | about 950 |
| `v1.9_zicsr_m` | 46 | 44 | 30 | 120 | 1,941 |
| `v1.91_zicsr_m`, built for 4 ns | 37 | 43 | 32 | 112 | 1,579 |

The logic costs the same. The difference is the registers and their clock. In the plain core of v1.9, 618 of the 1,401 flip-flops belong to the branch predictor: 464 in its table and 154 in predictions that travel with the instructions. v1.91 follows from this comparison.

### Reference with v1.7

An initial reference for future versions, measured in December 2026 with v1.7, without clock gates and with the default clock tree. All cores run `coremark_o3`: PicoRV32 and the plain core as RV32I, Ibex and the core with M as RV32IM, so compare within these pairs. PicoRV32 and Ibex come with OpenROAD-flow-scripts, which also made the layouts, with the constraints of `HW/Synth` (SKY130, after placement and clock tree). v1.7 has the same core as v1.61, whose layouts are used here (repeated later with the final RTL: 233 MHz and 0.148 mm², 199 MHz and 0.240 mm²).

| | Clock | Area | Layout target | Energy per cycle |
|---|---|---|---|---|
| PicoRV32 (RV32I) | 250 MHz | 0.083 mm² | 4 ns, met | 124 pJ |
| `v1.7` (RV32I) | 231 MHz | 0.148 mm² | 4 ns | 242 pJ |
| Ibex (RV32IMC, Zicsr) | 109 MHz | 0.163 mm² | 6 ns, missed by 3.2 ns | 251 pJ |
| `v1.7_zicsr_m` (RV32IM) | 195 MHz | 0.236 mm² | 4 ns | 321 pJ |

#### CoreMark/MHz with the same memory

| | 1 cycle | 2 cycles |
|---|---|---|
| PicoRV32 | 0.29 | 0.23 |
| `v1.7` | 1.11 | 1.03 |
| Ibex | 2.48 | 1.82 |
| `v1.7_zicsr_m` | 2.86 | 2.53 |

#### Fast memory, as on the same chip

1 cycle for PicoRV32 (4 ns) and Ibex (9 ns), 2 cycles for MRV32 (9 and 10 ns).

| | CoreMark/s | per mm² | Energy per iteration |
|---|---|---|---|
| PicoRV32 | 73 | 870 | 427 µJ |
| `v1.7` | 239 | 1,610 | 235 µJ |
| Ibex | 270 | 1,660 | **101 µJ** |
| `v1.7_zicsr_m` | **494** | **2,090** | 127 µJ |

#### Slow memory, as in a separate chip

One memory for instructions and data that takes about 51 ns per request (`mem_slow.sv`), and serves one at a time. Areas include the caches, but not the memory.

| | Cycles per request | Cycles | CoreMark/s | Area | per mm² |
|---|---|---|---|---|---|
| PicoRV32 | 13 | 14,195,146 | 18 | 0.083 mm² | 212 |
| `v1.7` | 12 | 12,578,508 | 18 | 0.148 mm² | 124 |
| Ibex | 6 | 2,310,828 | 47 | 0.163 mm² | 289 |
| `v1.7_zicsr_m` | 10 | 3,819,690 | 51 | 0.236 mm² | 216 |
| `v1.7+i2k+d2k` | 11 (at 215 MHz) | 1,037,749 | 207 | 1.18 mm² | 175 |
| `v1.7_zicsr_m+i2k+d2k` | 10 | 456,101 | **428** | 1.27 mm² | **336** |

MRV32 is worth its area when the memory can keep up: next to fast memory, or with caches. Without either, it mostly waits, and a smaller core does more per mm². The caches only pay off together with M.

#### How exact this is

- Ibex publishes 2.47 CoreMark/MHz for its `small` configuration, so the measurement agrees with its authors.
- PicoRV32 and Ibex were converted to C++ with Yosys (CXXRTL) to run them. The same conversion of MRV32 takes exactly as many cycles as the normal simulation, also with the slow memory. Ibex's clock gate for sleeping was left out; CoreMark never sleeps.
- Stores of all cores are queued in the slow memory, so none of them waits for its stores.
- Ibex was laid out with a target it could not reach and without the settings made for it. Its clock, area and energy may be better than shown.
- Ibex supports compressed instructions, which cost area but are not used here. They would help with the slow memory. Its optional instruction cache is not part of the bundled version.
- PicoRV32 is without its optional multiplier, compressed instructions, counters and interrupts.
- Energy is a rough estimate: OpenROAD assumes how often signals change, instead of taking it from the program. Memories are not included.
