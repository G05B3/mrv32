#!/usr/bin/env python3
"""Area, clock and energy of Ibex and PicoRV32, with the same flow and programs as MRV32.

usage: compare.py layout CORE PERIOD_NS     (CORE: ibex or picorv32)
       compare.py power CORE PERIOD_NS      (after layout; the parts of CoreMark, as in `make power`)

Both cores come with OpenROAD-flow-scripts. Ibex is RV32IMC with Zicsr and runs the programs
of v1.9_zicsr_m, PicoRV32 is plain RV32I and runs those of v1.9. Results go to build/compare/.
"""
import importlib.util, json, re, subprocess, sys
from pathlib import Path

spec = importlib.util.spec_from_file_location("power", Path(__file__).parents[1] / "power.py")
power = importlib.util.module_from_spec(spec)
spec.loader.exec_module(power)
ROOT = power.ROOT

CORES = {
    "ibex": ("ibex_core", "clk_i", "v1.9_zicsr_m", """
export VERILOG_FILES = $(sort $(wildcard $(DESIGN_HOME)/src/ibex_sv/*.sv)) $(DESIGN_HOME)/src/ibex_sv/syn/rtl/prim_clock_gating.v
export VERILOG_INCLUDE_DIRS = $(DESIGN_HOME)/src/ibex_sv/vendor/lowrisc_ip/prim/rtl/
# Settings that OpenROAD-flow-scripts uses for Ibex
export ADDER_MAP_FILE :=
export TNS_END_PERCENT = 100
export SWAP_ARITH_OPERATORS = 1
export OPENROAD_HIERARCHICAL = 1
"""),
    "picorv32": ("picorv32", "clk", "v1.9", """
export VERILOG_FILES = $(wildcard $(DESIGN_HOME)/src/picorv32/*.sv)
export VERILOG_TOP_PARAMS = ENABLE_COUNTERS 0 COMPRESSED_ISA 0 ENABLE_PCPI 0 ENABLE_MUL 0 ENABLE_FAST_MUL 0 ENABLE_DIV 0 ENABLE_IRQ 0
"""),
}
COMMON = """export PLATFORM = sky130hd
export DESIGN_NAME = {top}
export DESIGN_NICKNAME = {core}
export SYNTH_HDL_FRONTEND = slang
export SDC_FILE = /mrv32/{work}/constraints.sdc
export CORE_UTILIZATION = 45
export PLACE_DENSITY_LB_ADDON = 0.2
export INFER_CLKGATES = 1
export CTS_CLUSTER_SIZE = 50
export CTS_CLUSTER_DIAMETER = 400
export HOLD_SLACK_MARGIN = 0.05
"""


def layout(core, period, work):
    top, clock, _, extra = CORES[core]
    (ROOT / work).mkdir(parents=True, exist_ok=True)
    (ROOT / work / "config.mk").write_text(COMMON.format(top=top, core=core, work=work) + extra)
    sdc = (ROOT / "HW/Synth/constraints.sdc").read_text().replace("[get_ports clk]", f"[get_ports {clock}]")
    (ROOT / work / "constraints.sdc").write_text(sdc)
    r = power.container(f"make DESIGN_CONFIG=/mrv32/{work}/config.mk cts", WORK_HOME=f"/mrv32/{work}", CLK_PERIOD=period, NUM_CORES=1)
    (ROOT / work / "flow.log").write_text(r.stdout + r.stderr)
    if r.returncode:
        sys.exit(f"error: see {work}/flow.log")
    m = json.loads(next((ROOT / work).glob("logs/*/*/base/4_1_cts.json")).read_text())
    reached = float(period) - m["cts__timing__setup__ws"]
    print(f"{core} at {period} ns: reaches {reached:.2f} ns, {1000 / reached:.0f} MHz, "
          f"{m['cts__design__instance__area__stdcell'] / 1e6:.4f} mm2, hold slack {m['cts__timing__hold__ws']:.2f} ns")


def measure(core, period, work):
    base = f"/mrv32/{work}/results/sky130hd/{core}/base"
    out = ROOT / work / "power"
    out.mkdir(exist_ok=True)
    power.container(f"printf 'read_db {base}/4_1_cts.odb\\nwrite_verilog /mrv32/{work}/power/netlist.v\\nexit\\n' > /tmp/w.tcl\n"
                    "openroad -exit -no_splash /tmp/w.tcl")
    power.write_models(out)
    subprocess.run(["iverilog", "-g2012", "-DIBEX" if core == "ibex" else "-DPICO", "-s", "power_tb", f"-Ppower_tb.PERIOD={period}",
                    "-o", out / "sim.vvp", Path(__file__).parent / "compare_tb.sv", out / "cells.v", out / "netlist.v"], check=True)
    names = ["power_list", "power_matrix", "power_state", "power_wait"]
    runs = {r["test"]: r for r in power.run_programs(names, [CORES[core][2]])}
    jobs = [subprocess.Popen(["vvp", "-n", out / "sim.vvp", f"+PROG={ROOT / runs[n]['dir'] / 'prog.hex'}", f"+VCD={out / n}.vcd"],
                             stdout=subprocess.PIPE, text=True) for n in names]
    for n, j in zip(names, jobs):
        text = j.communicate()[0]
        if "RECORDED" not in text:
            sys.exit(f"error: {n} did not run: {text[-300:]}")
    r = power.container("openroad -exit -no_splash /mrv32/HW/Synth/power.tcl", LAYOUT=f"{base}/4_1_cts", SDC=f"{base}/4_cts.sdc",
                        WORK=f"/mrv32/{work}/power", PROGRAMS=" ".join(names), CLK_PERIOD=period)
    (out / "power.rpt").write_text(r.stdout + r.stderr)
    for n in names:
        (out / f"{n}.vcd").unlink()
    parts = re.split(r"^== (\S+)$", r.stdout, flags=re.M)[1:]
    print(f"{core}: energy per cycle in pJ\n{'program':<14} {'registers':>9} {'logic':>7} {'clock':>7} {'total':>7}")
    for name, text in zip(parts[::2], parts[1::2]):
        v = [float(re.search(rf"^{k}\s.*?(\S+)\s+[\d.]+%$", text, re.M)[1]) * float(period) * 1e3
             for k in ("Sequential", "Combinational", "Clock", "Total")]
        print(f"{name:<14} {v[0]:>9.1f} {v[1]:>7.1f} {v[2]:>7.1f} {v[3]:>7.1f}")


if __name__ == "__main__":
    if len(sys.argv) != 4 or sys.argv[1] not in ("layout", "power") or sys.argv[2] not in CORES:
        sys.exit(__doc__)
    step, core, period = sys.argv[1:]
    (layout if step == "layout" else measure)(core, period, f"build/compare/{core}-{period}ns")
