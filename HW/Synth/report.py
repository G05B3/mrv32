#!/usr/bin/env python3
"""Summarise the results in build/flow/: clock, area, and real speed on MRVBench.

usage: report.py [BENCHMARK_REPORT.json]

The achievable clock period of a run is its target period minus its worst slack. With a
benchmark report from Tests/mrvtest.py (several cores), it is combined with the cycle counts.
"""
import json, math, re, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STAGES = [("6_report.json", "finish", "routed"), ("4_1_cts.json", "cts", "placed")]


def runs():
    for d in sorted((ROOT / "build/flow").glob("*-*ns")):
        core, target = re.fullmatch(r"(.+)-([\d.]+)ns", d.name).groups()
        for name, prefix, stage in STAGES:
            for f in d.glob(f"logs/*/*/base/{name}"):
                m = json.loads(f.read_text())
                yield {"core": core, "stage": stage, "target": float(target),
                       "period": float(target) - m[f"{prefix}__timing__setup__ws"],
                       "hold": m[f"{prefix}__timing__hold__ws"],
                       "cells": m[f"{prefix}__design__instance__count__stdcell"],
                       "area": m[f"{prefix}__design__instance__area__stdcell"]}


def main():
    rows = list(runs())
    if not rows:
        sys.exit("error: no results in build/flow; run `make synth` first")
    print(f"{'core':<6} {'stage':<7} {'target':>7} {'achieved':>9} {'clock':>8} {'hold slack':>11} {'cells':>7} {'area':>10}")
    for r in rows:
        print(f"{r['core']:<6} {r['stage']:<7} {r['target']:>4.1f} ns {r['period']:>6.2f} ns {1000 / r['period']:>4.0f} MHz"
              f" {r['hold']:>8.2f} ns {r['cells']:>7,} {r['area'] / 1e6:>6.3f} mm2")

    if len(sys.argv) < 2:
        return
    cycles = {}
    for r in json.loads(Path(sys.argv[1]).read_text())["results"]:
        if "regions" in r:
            cycles.setdefault(r["core"], {})[r["test"]] = r["cycles"]
    # Compare cores at the same target: the tightest one that all of them have
    placed = {(r["core"], r["target"]): r["period"] for r in rows if r["stage"] == "placed"}
    cores = sorted(c for c in cycles if any(k[0] == c for k in placed))
    common = set.intersection(*({t for c, t in placed if c == core} for core in cores)) if cores else set()
    if not common:
        sys.exit("error: the cores in the benchmark report have no common target period in build/flow")
    target = 5.0 if 5.0 in common else min(common)
    base = cores[0]
    print(f"\nMRVBench compared with {base} (geometric mean; clock after placement, {target} ns target)")
    print(f"{'core':<6} {'clock':>8} {'fewer cycles':>13} {'real speed-up':>14}")
    for c in cores:
        tests = cycles[base].keys() & cycles[c].keys()
        gain = math.exp(sum(math.log(cycles[base][t] / cycles[c][t]) for t in tests) / len(tests))
        p = placed[c, target]
        print(f"{c:<6} {1000 / p:>4.0f} MHz {gain:>12.2f}x {gain * placed[base, target] / p:>13.2f}x")


if __name__ == "__main__":
    main()
