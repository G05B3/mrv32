#!/bin/sh
# Runs OpenROAD-flow-scripts on one core, in a container: run.sh CORE TARGET [PERIOD_NS]
#   CORE    v1.0, v1.1, ... or work (the working copy)
#   TARGET  a target of the flow: synth, floorplan, place, cts, route, finish
# Results go to build/flow/<core>-<period>ns/.
set -eu
core=$1 target=$2 period=${3:-8.0}
image=${ORFS_IMAGE:-docker.io/openroad/orfs:26Q4-848-g6db6cc307}
root=$(cd "$(dirname "$0")/../.." && pwd)

dir=HW/RTL
[ "$core" = work ] || dir=HW/RTL/core_$core
[ -f "$root/$dir/mrv32_core.sv" ] || { echo "error: no core '$core'" >&2; exit 1; }
out=build/flow/$core-${period}ns
mkdir -p "$root/$out"

exec "${CONTAINER:-podman}" run --rm -v "$root:/mrv32" -w /OpenROAD-flow-scripts/flow \
    -e CORE="$core" -e CORE_DIR="/mrv32/$dir" -e CLK_PERIOD="$period" -e WORK_HOME="/mrv32/$out" \
    -e NUM_CORES="${JOBS:-2}" "$image" \
    bash -c 'source ../env.sh && make DESIGN_CONFIG=/mrv32/HW/Synth/config.mk "$@"' _ $target
