#!/bin/sh
# Power of a placed core while it runs the parts of CoreMark: power.sh CORE [PERIOD_NS]
# Needs run.sh CORE cts, and `make test SUITE=power CORES=...` for a core with the same
# extensions. Simulates the netlist gate by gate and lets OpenROAD compute the power from
# the recorded activity. LEN is the number of cycles to record (default 1000).
set -eu
core=$1 period=${2:-4.0}
image=${ORFS_IMAGE:-docker.io/openroad/orfs:26Q4-848-g6db6cc307}
root=$(cd "$(dirname "$0")/../.." && pwd)
results=build/flow/$core-${period}ns/results/sky130hd/mrv32_$core/base
work=build/power/$core-${period}ns; mkdir -p "$root/$work"
programs="power_list power_matrix power_state power_wait"
isa=${core%_cg}
cd "$root"
[ -f "$results/4_1_cts.odb" ] || { echo "error: no layout of $core; run HW/Synth/run.sh $core cts $period" >&2; exit 1; }
podman="${CONTAINER:-podman} run --rm -v $root:/mrv32 -w /OpenROAD-flow-scripts/flow"

# The netlist, and a model of every cell from the timing library
cells=build/power/cells.v
$podman "$image" bash -c "source ../env.sh >/dev/null 2>&1
    echo 'read_db /mrv32/$results/4_1_cts.odb; write_verilog /mrv32/$work/netlist.v; exit' | tr ';' '\n' > /tmp/w.tcl
    openroad -exit -no_splash /tmp/w.tcl >/dev/null
    [ -s /mrv32/$cells ] || yosys -q -p 'read_liberty -ignore_miss_func platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib;
        proc; opt_clean; write_verilog -noattr /mrv32/$cells'"
# Registers start with random values, as on a real chip. The library has no function for
# clock gates (a latch and an AND) and for cells without logic.
python3 - "$cells" "$work" <<'END'
import re, sys
cells = open(sys.argv[1]).read().replace("  reg IQ;", "  reg IQ; initial IQ = $random;")
cells = re.sub(r"^module sky130_fd_sc_hd__dlclkp_\d\b.*?^endmodule\n", "", cells, flags=re.M | re.S)
cells += open("HW/Synth/clock_gates.v").read()
used = set(re.findall(r"\bsky130_fd_sc_hd__\w+", open(f"{sys.argv[2]}/netlist.v").read()))
for name in sorted(used - set(re.findall(r"^module (\w+)", cells, re.M))):
    if "tapvpwrvgnd" not in name:
        sys.exit(f"error: no model for {name}")
    cells += f"module {name}(); endmodule\n"
open(f"{sys.argv[2]}/cells.v", "w").write(cells)
END
iverilog -g2012 -s power_tb -Ppower_tb.PERIOD="$period" -o "$work/sim.vvp" HW/Synth/power_tb.sv "$work/cells.v" "$work/netlist.v"

for p in $programs; do
    hex=$(ls -t build/runs/$p/"$isa"-*/prog.hex 2>/dev/null | head -1)
    [ -n "$hex" ] || { echo "error: run make test SUITE=power CORES=$isa first" >&2; exit 1; }
    vvp -n "$work/sim.vvp" "+PROG=$hex" "+VCD=$work/$p.vcd" "+LEN=${LEN:-1000}" > "$work/$p.out" &
    case $p in *matrix) wait ;; esac   # two at a time
done
wait
for p in $programs; do grep -q RECORDED "$work/$p.out" || { echo "error: $p did not run:" >&2; cat "$work/$p.out" >&2; exit 1; }; done
$podman -e LAYOUT="/mrv32/$results/4_1_cts" -e SDC="/mrv32/$results/4_cts.sdc" -e WORK="/mrv32/$work" -e PROGRAMS="$programs" \
    "$image" bash -c 'source ../env.sh >/dev/null 2>&1; openroad -exit -no_splash /mrv32/HW/Synth/power.tcl' > "$work/power.rpt" 2>&1
rm -f "$work"/*.vcd
python3 - "$work/power.rpt" "$core" "$period" <<'END'
import re, sys
text, core, period = open(sys.argv[1]).read(), sys.argv[2], float(sys.argv[3])
parts = re.split(r"^== (\w+)$", text, flags=re.M)[1:]
if len(parts) != 8 or "rror" in text:
    sys.exit(f"error: see {sys.argv[1]}")
print(f"{core}: energy per cycle in pJ")
print(f"{'program':<14} {'registers':>9} {'logic':>7} {'clock':>7} {'total':>7}")
for name, t in zip(parts[::2], parts[1::2]):
    v = [float(re.search(rf"^{k}\s.*?(\S+)\s+[\d.]+%$", t, re.M)[1]) * period * 1e3 for k in ("Sequential", "Combinational", "Clock", "Total")]
    print(f"{name:<14} {v[0]:>9.1f} {v[1]:>7.1f} {v[2]:>7.1f} {v[3]:>7.1f}")
END
