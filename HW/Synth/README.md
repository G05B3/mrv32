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
```

Results go to `build/flow/<core>-<period>ns/`. `PERIOD` is the target clock period in ns. The tools stop optimising once
they meet it, so use a target that is slightly too fast to find the limit; `make timing` shows the period
achieved, estimated as the target minus the worst slack.

## Results

Memories are not included. Typical conditions (25 °C, 1.8 V), after placement and clock tree, 5 ns target:

| Core | Clock | Cell area | Fewer cycles than v1.0 | Real speed-up over v1.0 |
|---|---|---|---|---|
| v1.0 | 199 MHz | 0.100 mm² | 1.00x | 1.00x |
| v1.1 | 186 MHz | 0.130 mm² | 2.59x | 2.42x |
| v1.2 | 167 MHz | 0.158 mm² | 2.59x | 2.17x |
| v1.3 | 167 MHz | 0.154 mm² | 4.65x | 3.90x |

The speed-ups are averages (geometric means) over MRVBench, small sizes. Treat differences of a few percent as noise.
Routing costs more speed: v1.3 ends up at 141 MHz (see `HW/Phys/README.md`).

What limits the clock:

- v1.0, v1.1: selecting the operands (register file, forwarding) and using the ALU in the same cycle (EX).
- v1.2: reading a CSR in MEM and forwarding it through the ALU in EX.
- v1.3: load data arriving from memory in MEM and forwarded through the ALU in EX. Fetch address prediction is close behind.

## Assumptions

- The memories are outside the core, on the same clock. Their data arrives 20% into the cycle and requests must be ready 20% before its end (`constraints.sdc`). A real 1 MiB memory may well be slower.
- One corner only. A real chip must also work when slow, hot and at low voltage, where the clock would be clearly lower.

## Netlist check

`make gatesim` runs the RTL and the netlist side by side on ten random programs, 1000 cycles each, and compares every output and register
(except re-encoded state machines) in every cycle. It checks function, not timing, and it only covers logic that the programs use:
for example, the upper bits of the counters never change. With ten random gates changed on purpose, two of these programs caught eight. It is a test, not a proof.

## Files

- `run.sh`: starts the flow for one core. `config.mk`, `constraints.sdc`: its settings and timing constraints.
- `report.py`: the `make timing` tables.
- `report_paths.tcl`: prints the slowest paths of a design (OpenROAD script; needs `ODB` and `SDC`, optionally `SPEF`).
- `gatesim.sh`, `gate_tb.sv`, `add_probes.py`: the netlist check.

The RTL uses some signals before declaring them, and `mrv32_lsu.sv` has no package import of its own. Icarus accepts this, while the
synthesis front end needs the options in `config.mk`.
