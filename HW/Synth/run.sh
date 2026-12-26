#!/bin/sh
# Runs OpenROAD-flow-scripts on one core, in a container: run.sh CORE TARGET [PERIOD_NS]
#   CORE    v1.0, v1.1, ... or work (the working copy). From v1.6 on, _zicsr and _m add
#           extensions (v1.6_m, work_zicsr_m). Before, a final b (v1.31b) means without
#           Zicsr and a final i (v1.5i) without M
#           _ff makes the register file of flip-flops instead of latches (v1.8 on)
#           _fm uses the large, fast multiplier, _nowfi leaves out the sleep (v1.9 on)
#           The tool inserts clock gates from v1.8 on. Before, _cg at the end asks for them (v1.7_cg)
#           _area at the end synthesises for area instead of speed, for slow clocks
#           cache_2k2w is an instruction cache of the working copy on its own: 2 KB, 2 ways.
#           dcache_2k2w is a data cache: with prefetching
#   TARGET  a target of the flow: synth, floorplan, place, cts, route, finish
# Results go to build/flow/<core>-<period>ns/.
set -eu
core=$1 target=$2 period=${3:-8.0}
image=${ORFS_IMAGE:-docker.io/openroad/orfs:26Q4-848-g6db6cc307}
root=$(cd "$(dirname "$0")/../.." && pwd)

base=${core%%_*} params=
case $core in v*[0-9]b) base=${core%b} params="ZICSR 0" ;; v*[0-9]i) base=${core%i} params="RV32M 0" ;; esac
case ${core}_ in *_zicsr_*) params="ZICSR 1" ;; esac
case ${core}_ in *_m_*) params="$params RV32M 1" ;; esac
dir=HW/RTL config=config.mk sram=
requests=0.8 gates=0 area=0
case ${core}_ in *_ff_*) params="$params RF_LATCHES 0" ;; esac
case ${core}_ in *_fm_*) params="$params FAST_MUL 1" ;; esac
case ${core}_ in *_nowfi_*) params="$params WFI 0" ;; esac
case $core in *_cg) gates=1 ;; esac
case $core in cache_*|dcache_*)
    size=${core#*cache_} ways=${core%w}
    ways=${ways##*k} size=${size%%k*} base=work config=cache.mk
    params="BYTES $((size * 1024)) WAYS $ways"
    case $core in d*) params="$params PREFETCH 1" requests=0.6 ;; esac
    sram=sky130_sram_1rw1r_64x256_8
    [ "$ways" != 4 ] || sram=sky130_sram_1rw1r_128x256_8 ;;
esac
[ "$base" = work ] || dir=HW/RTL/core_$base
[ -f "$root/$dir/mrv32_core.sv" ] || { echo "error: no core '$core'" >&2; exit 1; }
# v1.8 and later are made for clock gates
[ ! -f "$root/$dir/mrv32_clock_gate.sv" ] || [ "$config" != config.mk ] || gates=1
case ${core}_ in *_area_*) area=1 ;; esac
out=build/flow/$core-${period}ns
mkdir -p "$root/$out"

exec "${CONTAINER:-podman}" run --rm -v "$root:/mrv32" -w /OpenROAD-flow-scripts/flow \
    -e CORE="$core" -e CORE_DIR="/mrv32/$dir" -e CLK_PERIOD="$period" -e CORE_PARAMS="$params" -e SRAM="$sram" -e REQUESTS="$requests" -e CLOCK_GATES="$gates" -e ABC_AREA="$area" -e WORK_HOME="/mrv32/$out" \
    -e NUM_CORES="${JOBS:-2}" "$image" \
    bash -c 'source ../env.sh && make DESIGN_CONFIG=/mrv32/HW/Synth/'$config' "$@"' _ $target
