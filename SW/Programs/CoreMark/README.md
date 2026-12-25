# CoreMark

[CoreMark](https://github.com/eembc/coremark) is the usual benchmark for microcontrollers: linked lists, small matrices, a state machine and checksums. This folder only has the part that each platform supplies; `make coremark` downloads CoreMark itself (a fixed revision, unmodified) to `third_party/coremark`.

```bash
make test SUITE=coremark                                # plain core and core with M, several minutes
make test SUITE=coremark CORES="work_m+i2k+d2k" ARGS=--slow-memory
make sim PROG=coremark CORES=work_m                     # shows what it prints
```

Every instruction is compared with Spike, and the program ends with exit code 0 only if its three checksums are right. CoreMark also prints that it must run for 10 seconds: that is a rule for official scores, which a simulation cannot meet (one iteration takes 1 to 2 minutes to simulate). **So these are not official CoreMark results.** The iterations are nearly identical, so one is enough to compare.

`coremark` is compiled with `-O2`, `coremark_o3` with the options behind the published scores of Ibex.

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

Ibex and PicoRV32 run exactly the same program (`coremark_o3`). They come with OpenROAD-flow-scripts, which also made the layouts, with the constraints of `HW/Synth` (SKY130, after placement and clock tree). Memory answers after one cycle for Ibex and PicoRV32 and after two for MRV32, which is what each was designed for.

| | CoreMark/MHz | Clock | Area | CoreMark/s | CoreMark/s per mm² | Energy per iteration |
|---|---|---|---|---|---|---|
| PicoRV32 (RV32I) | 0.29 | 250 MHz | 0.083 mm² | 73 | 870 | 427 µJ |
| **`v1.61`** (RV32I) | 1.03 | 231 MHz | 0.148 mm² | 239 | 1,610 | 235 µJ |
| Ibex (RV32IMC, Zicsr) | 2.48 | 109 MHz | 0.163 mm² | 270 | 1,660 | **101 µJ** |
| **`v1.61_zicsr_m`** (RV32IM) | 2.53 | 195 MHz | 0.236 mm² | **494** | **2,090** | 127 µJ |

- Ibex and PicoRV32 were converted to C++ with Yosys (CXXRTL) to run them. The same conversion of MRV32 takes exactly as many cycles as the normal simulation. Ibex's clock gate for sleeping was left out for this; CoreMark never sleeps.
- Ibex publishes 2.47 CoreMark/MHz for its `small` configuration, so the measurement agrees with its authors.
- If the memory needs two cycles for all of them, Ibex gets 1.82 and PicoRV32 0.23. If it needs one, MRV32 gets 1.11 and 2.86.
- Energy is only a rough estimate: OpenROAD assumes how often signals change, instead of taking it from the program. Memories are not included.
- Ibex was laid out with a 6 ns target that it missed by far, PicoRV32 met its target of 4 ns. Both could do better with settings made for them.
- PicoRV32 is without its optional multiplier, compressed instructions, counters and interrupts.
