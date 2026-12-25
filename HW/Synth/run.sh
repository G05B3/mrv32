#!/bin/sh
# Runs OpenROAD-flow-scripts on one core, in a container: run.sh CORE TARGET [PERIOD_NS]
#   CORE    v1.0, v1.1, ... or work (the working copy). From v1.6 on, _zicsr and _m add
#           extensions (v1.6_m, work_zicsr_m). Before, a final b (v1.31b) means without
#           Zicsr and a final i (v1.5i) without M
#   TARGET  a target of the flow: synth, floorplan, place, cts, route, finish
# Results go to build/flow/<core>-<period>ns/.
set -eu
core=$1 target=$2 period=${3:-8.0}
image=${ORFS_IMAGE:-docker.io/openroad/orfs:26Q4-848-g6db6cc307}
root=$(cd "$(dirname "$0")/../.." && pwd)

base=${core%%_*} params=
case $core in *b) base=${core%b} params="ZICSR 0" ;; *i) base=${core%i} params="RV32M 0" ;; esac
case ${core}_ in *_zicsr_*) params="ZICSR 1" ;; esac
case ${core}_ in *_m_*) params="$params RV32M 1" ;; esac
dir=HW/RTL
[ "$base" = work ] || dir=HW/RTL/core_$base
[ -f "$root/$dir/mrv32_core.sv" ] || { echo "error: no core '$core'" >&2; exit 1; }
out=build/flow/$core-${period}ns
mkdir -p "$root/$out"

exec "${CONTAINER:-podman}" run --rm -v "$root:/mrv32" -w /OpenROAD-flow-scripts/flow \
    -e CORE="$core" -e CORE_DIR="/mrv32/$dir" -e CLK_PERIOD="$period" -e CORE_PARAMS="$params" -e WORK_HOME="/mrv32/$out" \
    -e NUM_CORES="${JOBS:-2}" "$image" \
    bash -c 'source ../env.sh && make DESIGN_CONFIG=/mrv32/HW/Synth/config.mk "$@"' _ $target
