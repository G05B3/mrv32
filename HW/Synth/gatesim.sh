#!/bin/sh
# Checks a netlist against the RTL it came from: gatesim.sh CORE PERIOD_NS PROGRAM...
# Needs run.sh to have been run for that core and period. Uses the routed netlist if there
# is one, else the synthesised one, or the file NETLIST (power.py writes the placed one to
# build/power/). PROGRAM is the name of a test that has been run before.
# Slow (about 150 cycles per second), so use short programs. Each one stops at its
# end or after MAX_CYCLES (default 1000), and must not show any difference by then.
#
# The netlist's registers start with random values, as on a real chip; SEED picks them.
# Starting them as X would report differences that hardware cannot have: gates pass an X
# on even when a valid flag masks the value.
set -eu
core=$1 period=$2; shift 2
image=${ORFS_IMAGE:-docker.io/openroad/orfs:26Q4-848-g6db6cc307}
root=$(cd "$(dirname "$0")/../.." && pwd)
out=$root/build/gatesim; mkdir -p "$out"
base=${core%%_*} params=
case $core in v*[0-9]b) base=${core%b} params=".ZICSR(0)" ;; v*[0-9]i) base=${core%i} params=".RV32M(0)" ;; esac
case ${core}_ in *_zicsr_*) params=".ZICSR(1)" ;; esac
case ${core}_ in *_m_*) params="$params${params:+,}.RV32M(1)" ;; esac
case ${core}_ in *_ff_*) params="$params${params:+,}.RF_LATCHES(0)" ;; esac
case ${core}_ in *_fm_*) params="$params${params:+,}.FAST_MUL(1)" ;; esac
case ${core}_ in *_nowfi_*) params="$params${params:+,}.WFI(0)" ;; esac
[ -z "$params" ] || params="-DCORE_PARAMS=$params"
dir=$root/HW/RTL; [ "$base" = work ] || dir=$dir/core_$base
ready=; ! grep -q a_ready "$dir/mrv32_core.sv" || ready=-DHAS_READY
! grep -q wfi_wait "$dir/mrv32_core.sv" || ready="$ready -DHAS_WAKE"
! grep -q irq_timer "$dir/mrv32_core.sv" || ready="$ready -DHAS_IRQ"

results=$root/build/flow/$core-${period}ns/results/sky130hd/mrv32_$core/base
netlist=$results/6_final.v
[ -f "$netlist" ] || netlist=$results/1_2_yosys.v
netlist=${NETLIST:-$netlist}
[ -f "$netlist" ] || { echo "error: no netlist for $core at $period ns; run make synth first" >&2; exit 1; }
echo "$core: $(basename "$netlist")"

# Replace every cell with its function, taken from the timing library. Flattening
# and dropping unused cell outputs makes the simulation many times faster.
tag=$(cat "$netlist" "$root/HW/Synth/add_probes.py" | cksum | cut -d' ' -f1)
work=$out/$core-$tag; mkdir -p "$work"
python3 "$root/HW/Synth/add_probes.py" "$netlist" "$work/probed.v" "$work/probes.svh"
[ -s "$work/gates.v" ] || "${CONTAINER:-podman}" run --rm -v "$root:/mrv32" -v "$work/probed.v:/netlist.v:ro" "$image" bash -c "
    cd /OpenROAD-flow-scripts && source env.sh >/dev/null &&
    yosys -q -p 'read_liberty -ignore_miss_func flow/platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib; proc;
        read_verilog -sv /mrv32/HW/Synth/clock_gates.v; proc;
        read_verilog /netlist.v; hierarchy -top mrv32_core; flatten; opt_clean -purge; rename mrv32_core mrv32_core_gates;
        write_verilog -noattr /mrv32/build/gatesim/$core-$tag/gates.v'"

# Own files, so that several checks can run at the same time
own=$(mktemp -d "$work/run.XXXXXX"); trap 'rm -rf "$own"' EXIT
sed -E 's/^(  )reg (.*);$/\1reg \2= $random(seed);/; s/^  input clk;/  integer seed = `SEED;\n  input clk;/' \
    "$work/gates.v" > "$own/init.v"
sim=$own/sim.vvp
iverilog -g2012 $params $ready -I"$work" -s gate_tb -o "$sim" "$dir/mrv32_pkg.sv" \
    -DSEED="${SEED:-1}" $(ls "$dir"/mrv32_*.sv | grep -vE "mrv32_(pkg|cache)") "$root/HW/RTL/mem_dual_port.sv" "$root/HW/RTL/mem_random.sv" \
    "$root/HW/Synth/gate_tb.sv" "$own/init.v" 2>&1 | grep -v "sorry: constant selects" || true
status=0
for test in "$@"; do
    hex=$(ls -t "$root"/build/runs/"$test"/*/prog.hex 2>/dev/null | head -1)
    [ -n "$hex" ] || { echo "error: run the test $test first (make test)" >&2; exit 1; }
    result=$(vvp -n "$sim" "+PROG=$hex" "+MAX_CYCLES=${MAX_CYCLES:-1000}")
    echo "$test: $(echo "$result" | grep -E 'GATES|MISMATCH' | head -7)"
    echo "$result" | grep -q "mismatches=0" || status=1
done
exit $status
