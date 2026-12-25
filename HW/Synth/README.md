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
make synth CORES=v1.31b PERIOD=4.5          # a final b leaves out Zicsr (v1.31b, workb), a final i leaves out M (v1.5i, worki)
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

The speed-ups are averages (geometric means) over MRVBench, small sizes. Treat differences of about 5% as noise: v1.4b
has less logic than v1.4 and still came out slower.
Routing costs more speed: v1.3 ends up at 141 MHz, v1.31 at 192 MHz, v1.4 at 213 MHz and v1.5 at 208 MHz (see `HW/Phys/README.md`).

What limits the clock:

- v1.0, v1.1: selecting the operands (register file, forwarding) and using the ALU in the same cycle (EX).
- v1.2: reading a CSR in MEM and forwarding it through the ALU in EX.
- v1.3: load data arriving from memory in MEM and forwarded through the ALU in EX. Fetch address prediction is close behind.
- v1.31, v1.31b: the return address of a jump (PC + 4), added in WB and forwarded through the ALU in EX in the same cycle. Fetch address prediction takes about as long in v1.31b, and slightly less in v1.31.
- v1.4: selecting between load data and other results in WB and forwarding the choice through the ALU. Restarting fetch after a misprediction is close behind.
- v1.5, v1.5b: the second half of the multiplier in MEM (four layers of adders and the final 64-bit addition).

## Assumptions

- The memories are outside the core, on the same clock. Their data arrives 20% into the cycle and requests must be ready 20% before its end (`constraints.sdc`). A real 1 MiB memory may well be slower.
- One corner only. A real chip must also work when slow, hot and at low voltage, where the clock would be clearly lower.

## Netlist check

`make gatesim` runs the RTL and the netlist side by side on fifteen random programs, 1000 cycles each, and compares every output and register
(except re-encoded state machines) in every cycle. It checks function, not timing, and it only covers logic that the programs use:
for example, the upper bits of the counters never change. With ten random gates changed on purpose, two of these programs caught eight. It is a test, not a proof.

## Files

- `run.sh`: starts the flow for one core. `config.mk`, `constraints.sdc`: its settings and timing constraints.
- `report.py`: the `make timing` tables.
- `report_paths.tcl`: prints the slowest paths of a design (OpenROAD script; needs `ODB` and `SDC`, optionally `SPEF`).
- `gatesim.sh`, `gate_tb.sv`, `add_probes.py`: the netlist check.

The RTL uses some signals before declaring them, and `mrv32_lsu.sv` has no package import of its own. Icarus accepts this, while the
synthesis front end needs the options in `config.mk`.
