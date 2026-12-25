#!/bin/sh
# Tests mrv32_cache on its own with random requests (HW/Sim/cache_tb.sv), in several shapes and
# with both slow memories: cachetest.sh [SEED] [REQUESTS]. About a minute with the defaults
set -eu
cd "$(dirname "$0")/.."
seed=${1:-1} requests=${2:-15000}
out=build/cachetest; mkdir -p $out

for memory in random slow; do
    # bytes, ways, write buffer, prefetch. Tiny caches replace lines all the time
    for shape in "64 2 1 1" "128 4 1 1" "32 1 1 1" "2048 2 1 1" "512 1 1 1" "256 2 0 1" "128 2 1 0" "256 2 0 0"; do
        echo $memory $shape
    done
done | xargs -P "${JOBS:-3}" -L 1 sh -c '
    seed=$1 requests=$2 out=$3 memory=$4 bytes=$5 ways=$6 buffer=$7 prefetch=$8
    sim=$out/$memory-$bytes-$ways-$buffer-$prefetch-$seed-$requests
    define=; [ $memory = random ] || define=-DSLOW_MEM
    iverilog -g2012 $define -s cache_tb -Pcache_tb.BYTES=$bytes -Pcache_tb.WAYS=$ways \
        -Pcache_tb.WRITE_BUFFER=$buffer -Pcache_tb.PREFETCH=$prefetch -Pcache_tb.SEED=$seed \
        -Pcache_tb.REQUESTS=$requests -o $sim HW/RTL/mrv32_pkg.sv HW/RTL/mrv32_cache_ram.sv \
        HW/RTL/mrv32_cache.sv HW/RTL/mem_slow.sv HW/RTL/mem_random.sv HW/Sim/cache_tb.sv 2>$sim.err || cat $sim.err
    vvp $sim | grep -v "finish" | sed "s/^/$memory memory: /"
    rm -f $sim
' _ "$seed" "$requests" $out | tee $out/result.txt
[ "$(grep -c ': PASS' $out/result.txt)" = 16 ] || { echo "FAIL"; exit 1; }
