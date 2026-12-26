# Place and Route

Turns the core into a physical SKY130 layout with OpenROAD. Setup, assumptions and settings are shared with synthesis, see
`HW/Synth/README.md`.

```bash
make pnr CORES=v1.6 PERIOD=4.5      # about 30 minutes on a 2-core laptop, mostly detailed routing
make gatesim CORES=v1.6 PERIOD=4.5  # compare the routed netlist with the RTL
```

Everything ends up in `build/flow/<core>-<period>ns/`, in a subfolder `sky130hd/mrv32_<core>/base/` of:

- `results/`: `6_final.gds` (layout), `6_final.v` (netlist), `6_final.odb` (OpenROAD database), `6_final.spef` (wire parasitics)
- `reports/`: `6_finish.rpt` (timing, power), `5_route_drc.rpt` (design-rule violations, empty if there are none), and pictures of
  the layout such as `final_all.webp`

## Results for v1.91

Built for 4.2 ns. Plain RV32I with sleep, without caches.

| | v1.91 |
|---|---|
| Meets setup and hold timing at | **4.5 ns (222 MHz)** |
| Standard cells | 12,546 (0.109 mm²) |
| Layout size | 0.217 mm², 51% filled |
| Wire length | 0.39 m |
| Design-rule and antenna violations | 0 |
| Signal slope / load limit violations | 0 / 0 |
| Hold margin | 0.15 ns |
| Netlist matches the RTL | yes, 10 programs, 4 of them with sleep |

Tried: 4.3 (missed by 0.10 ns), 4.4 (by 0.02), 4.5 and 4.6 ns.

## Results for v1.9

Built for 4.5 ns. Plain RV32I with sleep, without caches.

| | v1.9 |
|---|---|
| Meets setup and hold timing at | **4.7 ns (213 MHz)** |
| Standard cells | 12,904 (0.112 mm²) |
| Layout size | 0.224 mm², 51% filled |
| Wire length | 0.39 m |
| Design-rule and antenna violations | 0 |
| Signal slope / load limit violations | 0 / 0 |
| Netlist matches the RTL | yes, 10 programs, 4 of them with sleep |

Tried: 4.5 (missed by 0.12 ns), 4.6 (by 0.02), 4.7 and 4.8 ns. The first attempt had a hold violation of 0.007 ns, which no slower clock
can fix. Since then, `HOLD_SLACK_MARGIN` in `HW/Synth/config.mk` asks for a margin; the layout now has 0.13 ns, for practically no area.

## Results for v1.8

Built for 4.5 ns, like v1.6. Plain RV32I, without caches.

| | v1.8 | v1.6 |
|---|---|---|
| Meets setup and hold timing at | **4.7 ns (213 MHz)** | 4.6 ns (217 MHz) |
| Standard cells | 12,463 (**0.110 mm²**) | 16,226 (0.144 mm²) |
| Layout size | **0.222 mm²**, 50% filled | 0.280 mm², 52% filled |
| Wire length | 0.38 m | 0.46 m |
| Design-rule and antenna violations | 0 | 0 |
| Signal slope / load limit violations | 0 / 0 | 0 / 0 |
| Netlist matches the RTL | yes, 10 programs | yes, 9 programs |

Tried: 4.5 (missed by 0.14 ns), 4.6 (by 0.06), 4.7, 4.8, 5.0 and 10 ns. The slowest path takes the answer of the data memory
(`b_rvalid`) to the stall of the EX/MEM register. The hold margin is small, 0.01 ns, so a real chip would need more.

## Results for v1.6

Built for 4.5 ns. Plain RV32I, without caches. From v1.6 on, only the plain core is laid out by default.

| | v1.6 |
|---|---|
| Meets setup and hold timing at | **4.6 ns (217 MHz)** |
| Standard cells | 16,226 (0.144 mm²) |
| Layout size | 0.280 mm², 52% filled |
| Wire length | 0.46 m |
| Design-rule and antenna violations | 0 |
| Signal slope / load limit violations | 0 / 0 |
| Netlist matches the RTL | yes, 9 programs |

Tried: 4.5 (missed by 0.03 ns), 4.6 and 4.7 ns. The slowest path checks a prediction in MEM and restarts fetch, as in v1.4b.

## Results for v1.5

Both built for 4.5 ns. v1.5b is the same core without Zicsr.

| | v1.5 | v1.5b |
|---|---|---|
| Meets setup and hold timing at | **4.8 ns (208 MHz)** | **4.9 ns (204 MHz)** |
| Standard cells | 24,658 (0.217 mm²) | 22,049 (0.197 mm²) |
| Layout size | 0.418 mm², 53% filled | 0.373 mm², 54% filled |
| Wire length | 0.72 m | 0.63 m |
| Design-rule and antenna violations | 0 | 0 |
| Signal slope / load limit violations | 0 / 0 | 2 / 1 |
| Netlist matches the RTL | yes, 7 programs | yes, 4 programs |

Tried: 4.5 to 5.2 ns in steps of 0.1, 5.4 and 5.6 ns. The slowest path of both is the second half of the multiplier in MEM: four
layers of adders and the final addition.

## Results for v1.4

Both built for 4.5 ns. v1.4b is the same core without Zicsr.

| | v1.4 | v1.4b |
|---|---|---|
| Meets setup and hold timing at | **4.7 ns (213 MHz)** | **4.7 ns (213 MHz)** |
| Standard cells | 18,699 (0.162 mm²) | 16,073 (0.142 mm²) |
| Layout size | 0.315 mm², 52% filled | 0.272 mm², 53% filled |
| Wire length | 0.57 m | 0.46 m |
| Design-rule and antenna violations | 0 | 0 |
| Signal slope / load limit violations | 0 / 0 | 0 / 0 |
| Netlist matches the RTL | yes, 6 programs | yes, 4 programs |

Tried: 4.5 to 5.0 ns in steps of 0.1, and 5.2 ns. The slowest path of v1.4 selects between load data and other results in WB and
forwards the choice through the ALU. In v1.4b it checks a prediction in MEM and restarts fetch.

## Results for v1.31

Both built for 5.0 ns. v1.31b is the same core without Zicsr.

| | v1.31 | v1.31b |
|---|---|---|
| Meets setup and hold timing at | **5.2 ns (192 MHz)** | **5.2 ns (192 MHz)** |
| Standard cells | 17,775 (0.144 mm²) | 15,082 (0.122 mm²) |
| Layout size | 0.279 mm², 52% filled | 0.238 mm², 52% filled |
| Wire length | 0.55 m | 0.44 m |
| Design-rule and antenna violations | 0 | 0 |
| Signal slope / load limit violations | 0 / 0 | 11 / 1 |
| Netlist matches the RTL | yes, 6 programs | yes, 3 programs |

Tried: 5.0 ns (missed by 0.18 and 0.14 ns) and 5.2 to 6.2 ns in steps of 0.2. The same target hides that v1.31b could go faster,
see `HW/Synth/README.md`. The slowest path of v1.31 decides in MEM whether there is an exception and, if so,
clears the EX/MEM register. In v1.31b it computes PC + 4 for a jump in MEM and forwards it through the ALU.

## Results for v1.3

| | Built for 6.5 ns | Built for 7.2 ns |
|---|---|---|
| Meets setup and hold timing at | **7.1 ns (141 MHz)** | 7.5 ns (133 MHz) |
| Standard cells | 17,650 (0.142 mm²) | 17,398 (0.139 mm²) |
| Layout size | 0.279 mm², 51% filled | 0.279 mm², 51% filled |
| Wire length | 0.57 m | 0.57 m |
| Design-rule and antenna violations | 0 | 0 |
| Signal slope / load limit violations | 3 / 1 | 1 / 1 |
| Netlist matches the RTL | yes, 4 programs | yes, 10 programs |

Neither layout meets the clock it was built for: the tools optimise with estimated wires, and the real ones turn out slower. A finished
layout works at any slower clock, so the first row gives a period at which it was checked and does meet timing (tried: 6.5, 7.0, 7.1, 7.2 and 7.5 ns).

The slowest path of v1.3 takes load data from the memory port through the forwarding logic and the ALU.

This is a study, not something to manufacture: it covers a single corner, has no memories or I/O pads, was not compared with its
schematic (LVS), and some layouts still have the few slope and load violations above.
