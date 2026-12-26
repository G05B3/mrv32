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

### v1.9

All with clock gates and the clock tree settings of `HW/Synth/config.mk`, after placement and clock tree. Cycles and memories as in the reference below (1 cycle for PicoRV32 and Ibex, 2 cycles for MRV32).

| | Clock | Area | CoreMark/s | per mm² | Energy per iteration, activity assumed | measured |
|---|---|---|---|---|---|---|
| PicoRV32 (RV32I) | 250 MHz | 0.065 mm² | 72 | 1,120 | 64 µJ | – |
| `v1.8` (RV32I) | 229 MHz | 0.114 mm² | 235 | 2,060 | 75 µJ | 107 µJ |
| Ibex (RV32IMC, Zicsr) | 112 MHz | 0.135 mm² | 278 | 2,060 | **36 µJ** | – |
| `v1.8_zicsr_m` (RV32IM) | 201 MHz | 0.191 mm² | 508 | 2,660 | 52 µJ | 61 µJ |
| `v1.9_zicsr_m` (RV32IM) | 225 MHz | 0.156 mm² | **509** | **3,250** | 41 µJ | 55 µJ |

- v1.9 needs 441,930 cycles (2.26 CoreMark/MHz), v1.8 394,950 (2.53), because multiplications take longer. The plain core is the same in both, apart from the sleep.
- MRV32 is the fastest and does the most per area. Ibex probably still needs slightly less energy.
- Only MRV32 was measured with real activity (`HW/Synth/power.py`). The assumed activity is only good for a rough comparison: it is too low for MRV32 by 15 to 30%, and may be wrong by another amount for the others.
- Ibex still misses its layout target of 6 ns, so its clock may be better than shown.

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
