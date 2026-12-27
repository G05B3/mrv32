# Synthesis and Timing

Turns the core into SKY130 standard cells and estimates its clock speed and area, using
[OpenROAD-flow-scripts](https://github.com/The-OpenROAD-Project/OpenROAD-flow-scripts) (Yosys, OpenROAD, OpenSTA) in a container.
Place and route uses the same setup, see `HW/Phys/README.md`.

## Setup

```bash
sudo apt install podman
podman pull docker.io/openroad/orfs:26Q4-848-g6db6cc307   # about 3 GB on disk
```

`ORFS_IMAGE` selects another image version and `CONTAINER=docker` uses Docker. Numbers are only comparable with the same image.

## Commands

From the repo root:

```bash
make synth CORES="v1.2 v1.3" PERIOD=5.0     # synthesise, place and build the clock tree (2-4 min per core)
make timing                                 # table of all results so far
make timing BENCH=build/reports/<file>.json # ... combined with the cycles of a multi-core benchmark run
make gatesim CORES=v1.3 PERIOD=5.0          # compare a netlist with its RTL (run `make test` first)
make synth CORES=v1.6_zicsr_m PERIOD=4.5    # with extensions; before v1.6: v1.31b is without Zicsr, v1.5i without M
make synth CORES=v1.7_cg PERIOD=4.0         # with clock gates (from v1.8 on always)
make power CORES=v1.8 PERIOD=4.0            # energy per cycle while running parts of CoreMark (after make synth)
make power CORES="v1.8 v1.9" PERIOD=4.0 PROG="matmul crc32"  # ... or any programs, or a suite: SUITE=benchmarks
make synth CORES=cache_2k2w PERIOD=4.5      # a cache of the working copy on its own: 2 KB, 2 ways (dcache_2k2w: data cache, with prefetching)
```

Results go to `build/flow/<core>-<period>ns/`. `PERIOD` is the target clock period in ns. The tools stop optimising once
they meet it, so use a target that is slightly too fast to find the limit; `make timing` shows the period
achieved, estimated as the target minus the worst slack.

## Results

Memories are not included. Typical conditions (25 °C, 1.8 V), after placement and clock tree, 4 ns target (faster than any version reaches):

| Core | Clock | Cell area | Fewer cycles than v1.0 | Real speed-up over v1.0 |
|---|---|---|---|---|
| v1.0 | 200 MHz | 0.105 mm² | 1.00x | 1.00x |
| v1.1 | 186 MHz | 0.134 mm² | 2.59x | 2.41x |
| v1.2 | 168 MHz | 0.161 mm² | 2.59x | 2.18x |
| v1.3 | 169 MHz | 0.159 mm² | 4.65x | 3.94x |
| v1.31 | 211 MHz | 0.153 mm² | 4.65x | 4.91x |
| v1.31b (no Zicsr) | 224 MHz | 0.132 mm² | 4.65x | 5.21x |
| v1.4 | 236 MHz | 0.167 mm² | 5.62x | 6.63x |
| v1.4b (no Zicsr) | 224 MHz | 0.144 mm² | 5.62x | 6.30x |
| v1.5 | 213 MHz | 0.224 mm² | 8.12x | 8.64x |
| v1.5b (no Zicsr) | 210 MHz | 0.209 mm² | 8.12x | 8.55x |
| v1.5i (no M) | 225 MHz | 0.166 mm² | 5.62x | 6.32x |
| v1.6 (RV32I) | 229 MHz | 0.148 mm² | 6.45x | 7.40x |
| v1.6_zicsr_m | 197 MHz | 0.235 mm² | 9.74x | 9.58x |
| v1.61, v1.7 (RV32I) | 233 MHz | 0.148 mm² | 6.69x | 7.79x |
| v1.61_zicsr_m, v1.7_zicsr_m | 199 MHz | 0.240 mm² | 9.74x | 9.69x |
| v1.8 (RV32I) | 229 MHz | 0.114 mm² | 6.69x | 7.66x |
| v1.8_zicsr_m | 201 MHz | 0.191 mm² | 9.74x | 9.79x |
| v1.9 (RV32I) | 229 MHz | 0.115 mm² | 6.69x | 7.66x |
| v1.9_zicsr_m | 225 MHz | 0.156 mm² | 8.79x | 9.89x |
| v1.91 (RV32I) | 240 MHz | 0.110 mm² | 6.69x | 8.03x |
| v1.91_zicsr_m | 234 MHz | 0.155 mm² | 8.79x | 10.3x |
| v1.92 (RV32I) | 241 MHz | 0.111 mm² | 6.69x | 8.06x |
| v1.92_zicsr_m | 234 MHz | 0.155 mm² | 8.79x | 10.3x |

All before v1.8 were laid out with the default clock tree of the flow. With the present settings (see *Clock network*) older versions
come out 5 to 6% smaller.

The speed-ups are averages (geometric means) over MRVBench, small sizes. Treat differences of about 5% as noise: v1.4b
has less logic than v1.4 and still came out slower.
Routing costs more speed: v1.3 ends up at 141 MHz, v1.31 at 192 MHz, v1.4 at 213 MHz, v1.5 at 208 MHz, v1.6 at 217 MHz, v1.8 and v1.9 at 213 MHz, v1.91 at 222 MHz (see `HW/Phys/README.md`).

What limits the clock:

- v1.0, v1.1: selecting the operands (register file, forwarding) and using the ALU in the same cycle (EX).
- v1.2: reading a CSR in MEM and forwarding it through the ALU in EX.
- v1.3: load data arriving from memory in MEM and forwarded through the ALU in EX. Fetch address prediction is close behind.
- v1.31, v1.31b: the return address of a jump (PC + 4), added in WB and forwarded through the ALU in EX in the same cycle. Fetch address prediction takes about as long in v1.31b, and slightly less in v1.31.
- v1.4: selecting between load data and other results in WB and forwarding the choice through the ALU. Restarting fetch after a misprediction is close behind.
- v1.5, v1.5b: the second half of the multiplier in MEM (four layers of adders and the final 64-bit addition).
- v1.6: forwarding load data from WB through the ALU in EX. Restarting fetch after a misprediction is close behind and is the limit after routing.
- v1.6_zicsr_m: the second half of the multiplier, as in v1.5.
- v1.91: looking up the next address in the BTB, and forwarding a result through the ALU.

## Clock network and energy

- **Groups:** by default the flow makes groups of one or two registers per branch of the clock tree, and copies every clock gate for
  each group (80 gates became 1,023). `CTS_CLUSTER_SIZE` and `CTS_CLUSTER_DIAMETER` in `config.mk` allow 50 registers within 400 µm.
- **Clock gates:** inserted by Yosys (`INFER_CLKGATES`) from v1.8 on, and for older cores with `_cg` in the name.
- **Energy:** `power.py` simulates the placed netlist while it runs a program and lets OpenROAD compute the power from the recorded
  signals. It takes any program or suite; by default the parts of CoreMark (`SW/Programs/CoreMark/parts.c`). Regions longer than 1300
  cycles are recorded for 1000 cycles only (`LEN=5000` for more), which may not be typical for all of a program. It also gives the
  energy for the whole region, to compare cores that need different numbers of cycles. All of MRVBench takes some time. The estimate in the reports of the flow assumes an activity instead,
  and is 25% too low for a core with clock gates.

Energy per cycle in pJ (4 ns target), without memories:

| | Lists | Matrices | State machine | Waiting in a loop |
|---|---|---|---|---|
| v1.7 (default clock tree) | 245 | 269 | 269 | 253 |
| v1.7 | 182 | 206 | 206 | 190 |
| v1.7_cg | 95 | 120 | 120 | 103 |
| v1.8 | 88 | 114 | 113 | 94 |
| v1.7_zicsr_m (default clock tree) | 326 | 360 | 358 | 335 |
| v1.7_zicsr_m | 245 | 278 | 276 | 253 |
| v1.7_zicsr_m_cg | 133 | 169 | 165 | 141 |
| v1.8_zicsr_m | 133 | 167 | 164 | 138 |
| v1.9 | 89 | 113 | 113 | 96 |
| v1.9_zicsr_m | 112 | 123 | 140 | 116 |
| v1.91 | 77 | 102 | 100 | 82 |
| v1.91_zicsr_m | 99 | 112 | 125 | 101 |
| **v1.92** | **78** | **104** | **101** | **83** |
| **v1.92_zicsr_m** | **90** | **103** | **116** | **93** |

By block, for v1.91 (average of lists, matrices and state machine, each with its part of the clock tree):

| | RV32I | RV32IM + Zicsr |
|---|---|---|
| Logic of all blocks | 41.5 | 43.2 |
| Pipeline registers | 32.2 | 37.1 |
| Branch predictor | 6.2 | 5.8 |
| Register file | 5.6 | 8.4 |
| Fetch PCs and pointers | 5.2 | 4.8 |
| Fetch buffer | 1.6 | 1.8 |
| CSRs (cheaper since v1.92) | | 8.2 |
| Multiplier and divider | | 2.3 |

Asleep in `wfi`, v1.9 needs less than 0.1 pJ per cycle.

## Other cores

`compare/compare.py layout ibex 8.0`, then `compare/compare.py power ibex 8.0` (or `picorv32`, 3.0) lays out Ibex or PicoRV32 with the same
flow and measures their energy on the same programs. Results are in `SW/Programs/CoreMark/README.md`.

## Slower clocks

v1.9 laid out for other clocks, with energy measured as above. Always 1.8 V, and the same number of cycles:

| Built for | RV32I: area | energy per CoreMark iteration | CoreMark/s | RV32IM + Zicsr: area | energy per iteration | CoreMark/s |
|---|---|---|---|---|---|---|
| 4 ns (reaches 229 and 225 MHz) | 0.115 mm² | 107 µJ | 236 | 0.156 mm² | 55 µJ | 509 |
| 200 MHz | 0.109 mm² | 106 µJ | 207 | 0.147 mm² | 53 µJ | 453 |
| 100 MHz | 0.106 mm² | 104 µJ | 103 | 0.143 mm² | 52 µJ | 226 |

- Half the clock saves only 3 to 6% of the energy per task and 8% of the area. Working fast and then sleeping in `wfi` is about as good, and
  finishes sooner. A lower voltage would change that, but was not measured.
- The memory takes 2 cycles in all rows. At a slow clock, 1 cycle may be enough, which is worth 8 to 13% in CoreMark (measured with v1.7).
- The area mode of the flow (`ABC_AREA=1`) is no help: at 100 MHz the cores came out 4 to 6% larger, with 6 to 10% more energy.

## Caches

`cache_2k2w` is one cache on its own (`mrv32_cache.sv`) with its data in a ready-made SRAM block of SKY130. After placement and
clock tree, 4.5 ns target:

| 2 KB cache | Clock | Logic and tags | SRAM block | Total |
|---|---|---|---|---|
| 1 way | 221 MHz | 0.073 mm² | 0.419 mm² | 0.493 mm² |
| **2 ways** (default) | 222 MHz | 0.084 mm² | 0.419 mm² | 0.503 mm² |
| 4 ways | 221 MHz | 0.092 mm² | 0.722 mm² | 0.814 mm² |
| v1.7, 2 ways, instructions | 223 MHz | 0.089 mm² | 0.419 mm² | 0.508 mm² |
| v1.7, 2 ways, data | 215 MHz | 0.109 mm² | 0.419 mm² | 0.528 mm² |

The first three are the cache of v1.6 and v1.61.


- The caches are about as fast as the core (222 MHz with the same target), so they should not slow it down.
- One cache is about 3.5 times as large as the plain core, nearly all of it SRAM.
- Four ways need a block twice as wide, and 2 KB fill only half of it.
- The v1.7 data cache is limited by a store: comparing the tag and then writing the block in the same cycle.
- The timing limits are the other side of those of the core: requests arrive 80% into the cycle (60% for the data cache of v1.7, because the core sends those almost directly from registers: 47% measured), answers must be ready 20% into
  the next one. The block takes the address at the rising clock edge and has the data 0.4 to 0.5 ns after the falling one.
- Only an estimate: the power connections of the block are left out (`cache_pdn.tcl`), and core and caches were not placed together.

The first version reached 176 to 181 MHz. It compared addresses in the cycle in which they arrive, and about 150 registers waited
to know whether the request before missed. Now the requests always move on, and a missed one is taken from the next register.

## Assumptions

- The memories (and caches) are outside the core, on the same clock. Their data arrives 20% into the cycle and requests must be ready 20% before its end (`constraints.sdc`). A real 1 MiB memory may well be slower.
- One corner only. A real chip must also work when slow, hot and at low voltage, where the clock would be clearly lower.

## Netlist check

`make gatesim` runs the RTL and the netlist side by side on random programs, 1000 cycles each, and compares every output and register
(except re-encoded state machines) in every cycle. From v1.6 on, the memory answers after random times. It checks function, not timing, and it only covers logic that the programs use:
for example, the upper bits of the counters never change. With ten random gates changed on purpose, two of these programs caught eight. It is a test, not a proof.

## Files

- `run.sh`: starts the flow for one core. `config.mk`, `constraints.sdc`: its settings and timing constraints.
- `cache.mk`, `cache.sdc`, `cache_macro.tcl`, `cache_pdn.tcl`, `cache_ram_sky130.sv`: the same for a cache on its own.
- `report.py`: the `make timing` tables.
- `report_paths.tcl`: prints the slowest paths of a design (OpenROAD script; needs `ODB` and `SDC`, optionally `SPEF`).
- `gatesim.sh`, `gate_tb.sv`, `add_probes.py`: the netlist check. `NETLIST` selects another netlist, such as the placed one in `build/power/`.
- `power.py`, `power_tb.sv`, `power.tcl`: energy per cycle.
- `cells_sky130.sv`: the clock gate and latch cells that replace two modules of the RTL. `clock_gates.v`: models of the clock gates for simulation.

The RTL uses some signals before declaring them, and `mrv32_lsu.sv` has no package import of its own. Icarus accepts this, while the
synthesis front end needs the options in `config.mk`.
