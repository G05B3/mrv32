#!/usr/bin/env python3
"""Energy of placed cores while they run programs.

usage: power.py [-p PERIOD_NS] [-l CYCLES] [-j JOBS] -c CORE [-c CORE ...] TARGET...

TARGET is what Tests/mrvtest.py takes: a suite, a program name or a source file. It compiles the
programs, checks them on the RTL and tells how long the timed region is (bench_start in
SW/Lib/mrv32_bench.h; the longest one if there are several, or the whole program without any).

Needs `run.sh CORE cts PERIOD`. The netlist is simulated gate by gate, and OpenROAD computes the power
from the recorded signals. A region of up to CYCLES + 300 cycles is recorded completely, a longer
one from cycle 300 on for CYCLES cycles, which may not be typical for all of it.
Memories and caches are not included; the memory answers after 2 cycles.
"""
import argparse, concurrent.futures as cf, json, os, re, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IMAGE = os.environ.get("ORFS_IMAGE", "docker.io/openroad/orfs:26Q4-848-g6db6cc307")
LIB = "platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib"
SKIP = 300


def container(script, **env):
    cmd = [os.environ.get("CONTAINER", "podman"), "run", "--rm", "-v", f"{ROOT}:/mrv32", "-w", "/OpenROAD-flow-scripts/flow"]
    cmd += [a for k, v in env.items() for a in ("-e", f"{k}={v}")]
    return subprocess.run([*cmd, IMAGE, "bash", "-c", "source ../env.sh >/dev/null 2>&1\n" + script],
                          capture_output=True, text=True)


def run_programs(targets, cores):
    """Runs the programs on the RTL and returns the results of the runner."""
    r = subprocess.run([sys.executable, "Tests/mrvtest.py", *targets, *[a for c in cores for a in ("-c", c)]],
                       cwd=ROOT, capture_output=True, text=True)
    report = re.search(r"report: (\S+\.json)", r.stdout)
    if not report:
        sys.exit(r.stdout + r.stderr)
    results = json.loads((ROOT / report[1]).read_text())["results"]
    for x in results:
        if x["status"] not in ("PASS", "XFAIL"):
            print(f"{x['test']} on {x['core']}: {x['status']}, left out (see {x['dir']})")
    return [x for x in results if x["status"] == "PASS"]


def write_models(work):
    """Writes work/cells.v, a model of every cell in work/netlist.v, and returns the netlist."""
    # Registers start with random values, as on a real chip. The library has no function for
    # clock gates (a latch and an AND) and for cells without logic.
    netlist = (work / "netlist.v").read_text()
    models = (ROOT / "build/power/cells.v").read_text().replace("  reg IQ;", "  reg IQ; initial IQ = $random;")
    models = re.sub(r"^module sky130_fd_sc_hd__dlclkp_\d\b.*?^endmodule\n", "", models, flags=re.M | re.S)
    models += (ROOT / "HW/Synth/clock_gates.v").read_text()
    for name in sorted(set(re.findall(r"\bsky130_fd_sc_hd__\w+", netlist)) - set(re.findall(r"^module (\w+)", models, re.M))):
        if "tapvpwrvgnd" not in name:
            sys.exit(f"error: no model for {name}")
        models += f"module {name}(); endmodule\n"
    (work / "cells.v").write_text(models)
    return netlist


def build_simulation(core, period, work):
    layout = f"build/flow/{core}-{period}ns/results/sky130hd/mrv32_{core}/base"
    if not (ROOT / layout / "4_1_cts.odb").is_file():
        sys.exit(f"error: no layout of {core} at {period} ns; run HW/Synth/run.sh {core} cts {period} (make synth)")
    work.mkdir(parents=True, exist_ok=True)
    cells = ROOT / "build/power/cells.v"
    r = container(f"""
        printf 'read_db /mrv32/{layout}/4_1_cts.odb\\nwrite_verilog /mrv32/{work.relative_to(ROOT)}/netlist.v\\nexit\\n' > /tmp/w.tcl
        openroad -exit -no_splash /tmp/w.tcl || exit 1
        [ -s /mrv32/build/power/cells.v ] || yosys -q -p 'read_liberty -ignore_miss_func {LIB};
            proc; opt_clean; write_verilog -noattr /mrv32/build/power/cells.v'""")
    if r.returncode or not cells.is_file():
        sys.exit(f"error: cannot write the netlist\n{r.stdout[-500:]}{r.stderr[-500:]}")
    netlist = write_models(work)
    wake = ["-DHAS_WAKE"] if re.search(r"^\s*input\s+wake\s*;", netlist, re.M) else []
    if re.search(r"^\s*input\s+irq_timer\s*;", netlist, re.M):
        wake.append("-DHAS_IRQ")
    subprocess.run(["iverilog", "-g2012", "-s", "power_tb", f"-Ppower_tb.PERIOD={period}", *wake, "-o", work / "sim.vvp",
                    ROOT / "HW/Synth/power_tb.sv", work / "cells.v", work / "netlist.v"], check=True)
    return layout


def simulate(work, result, length):
    region = max(result.get("regions", []), key=lambda g: g["cycles"], default=None)
    cycles = region["cycles"] if region else result["cycles"]
    skip = SKIP if cycles > length + SKIP else 0
    length = length if skip else cycles
    vcd = work / f"{result['test']}.vcd"
    r = subprocess.run(["vvp", "-n", work / "sim.vvp", f"+PROG={ROOT / result['dir'] / 'prog.hex'}", f"+VCD={vcd}",
                        f"+REGION={region['id'] if region else 0}", f"+SKIP={skip}", f"+LEN={length}"],
                       capture_output=True, text=True)
    if "RECORDED" not in r.stdout:
        sys.exit(f"error: {result['test']} did not run on the netlist: {r.stdout[-300:]}")
    return cycles


def measure(core, period, results, length, jobs):
    work = ROOT / f"build/power/{core}-{period}ns"
    layout = build_simulation(core, period, work)
    with cf.ThreadPoolExecutor(jobs) as pool:
        cycles = dict(zip([r["test"] for r in results], pool.map(lambda r: simulate(work, r, length), results)))
    r = container("openroad -exit -no_splash /mrv32/HW/Synth/power.tcl", LAYOUT=f"/mrv32/{layout}/4_1_cts",
                  SDC=f"/mrv32/{layout}/4_cts.sdc", WORK=f"/mrv32/{work.relative_to(ROOT)}", PROGRAMS=" ".join(cycles))
    (work / "power.rpt").write_text(r.stdout + r.stderr)
    for t in cycles:
        (work / f"{t}.vcd").unlink()
    parts = re.split(r"^== (\S+)$", r.stdout, flags=re.M)[1:]
    if r.returncode or parts[::2] != list(cycles):
        sys.exit(f"error: see {work / 'power.rpt'}")
    table = {}
    for name, text in zip(parts[::2], parts[1::2]):
        v = [float(re.search(rf"^{k}\s.*?(\S+)\s+[\d.]+%$", text, re.M)[1]) * float(period) * 1e3
             for k in ("Sequential", "Combinational", "Clock", "Total")]
        table[name] = dict(zip(("registers", "logic", "clock", "total"), v), cycles=cycles[name])
    (work / "power.json").write_text(json.dumps(table, indent=1))
    return table


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--period", default="4.0")
    ap.add_argument("-l", "--length", type=int, default=1000)
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("-c", "--core", action="append", required=True)
    ap.add_argument("targets", nargs="+")
    args = ap.parse_args()
    # _cg only changes the netlist of older cores, not their RTL
    rtl = {c: c.removesuffix("_cg") for c in args.core}
    results = run_programs(args.targets, list(dict.fromkeys(rtl.values())))
    tables = {}
    for core in args.core:
        mine = [r for r in results if r["core"] == rtl[core]]
        if not mine:
            sys.exit(f"error: no program to measure on {core}")
        t = tables[core] = measure(core, args.period, mine, args.length, args.jobs)
        width = max(14, *map(len, t))
        print(f"\n{core}: energy per cycle in pJ, and for the whole region in nJ")
        print(f"{'program':<{width}} {'registers':>9} {'logic':>7} {'clock':>7} {'total':>7} {'cycles':>9} {'region':>9}")
        for name, v in t.items():
            digits = 1 if v["total"] >= 1 else 3  # asleep
            print(f"{name:<{width}} {v['registers']:>9.{digits}f} {v['logic']:>7.{digits}f} {v['clock']:>7.{digits}f} {v['total']:>7.{digits}f}"
                  f" {v['cycles']:>9,} {v['total'] * v['cycles'] / 1e3:>9,.1f}", flush=True)
    if len(tables) > 1:
        names = [n for n in tables[args.core[0]] if all(n in t for t in tables.values())]
        width = max(14, *map(len, names))
        print("\nEnergy for the whole region in nJ")
        print(f"{'program':<{width}}" + "".join(f" {c:>18}" for c in args.core))
        for n in names:
            print(f"{n:<{width}}" + "".join(f" {t[n]['total'] * t[n]['cycles'] / 1e3:>18,.1f}" for t in tables.values()))


if __name__ == "__main__":
    main()
