#!/usr/bin/env python3
"""
mrvtest.py - run programs on the ISS and the RTL, and compare every retired instruction.

  Tests/mrvtest.py all                       run a suite (Tests/suites/all.yaml)
  Tests/mrvtest.py benchmarks -c v1.0 -c work   compare core versions
  Tests/mrvtest.py dotprod                   run one program, by name or by path
  Tests/mrvtest.py dotprod --wave            ... and open the waveform
  Tests/mrvtest.py --list                    list suites

Cores (-c): "work" is HW/RTL, "v1.0" is HW/RTL/core_v1.0; a directory path also works.
Every run is stored in build/runs/<test>/<core>-<hash>/. The hash covers everything that
can change the result: program image, RTL, testbench, ISS and run settings.
Exits with 1 if anything fails. See Tests/README.md for the suite format.
"""
import argparse, concurrent.futures as cf, datetime, glob, hashlib, json, os, re
import shutil, subprocess, sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_random

ROOT = Path(__file__).resolve().parent.parent
RTL, SIM, SW = ROOT / "HW/RTL", ROOT / "HW/Sim", ROOT / "SW"
SUITES, BUILD = ROOT / "Tests/suites", ROOT / "build"
PREFIX = os.environ.get("RISCV_PREFIX", "riscv64-unknown-elf-")
TIMEOUT = 300  # seconds of wall time per tool invocation
DEFAULTS = {"max_instrs": 20000, "cflags": [], "xfail": None, "expect": None}
TEST_KEYS = {"name", "source", "asm", "random", "exclude"} | set(DEFAULTS)


class TestError(Exception):
    """A problem with the setup (suite, tools, compilation), not a core mismatch."""


def sh(cmd, **kw):
    try:
        r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True,
                           errors="replace", timeout=TIMEOUT, **kw)
    except FileNotFoundError:
        raise TestError(f"{cmd[0]} not found; is it installed?")
    except subprocess.TimeoutExpired:
        raise TestError(f"{Path(str(cmd[0])).name} took more than {TIMEOUT}s")
    if r.returncode:
        raise TestError(f"{Path(str(cmd[0])).name} failed:\n{(r.stderr or r.stdout).strip()[:2000]}")
    return r


def digest(*parts):
    h = hashlib.sha256()
    for p in parts:
        data = p.read_bytes() if isinstance(p, Path) else str(p).encode()
        h.update(str(len(data)).encode() + b":" + data)
    return h.hexdigest()


def rel(p):
    p = Path(p)
    return str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else str(p)


# ------------------------------------------------------------------ suites

def expand(entry, defaults, origin):
    """Turn one YAML entry into a list of concrete tests."""
    if unknown := set(entry) - TEST_KEYS:
        raise TestError(f"{origin}: unknown key(s): {', '.join(sorted(unknown))}")
    base = {**DEFAULTS, **defaults, **{k: v for k, v in entry.items() if k in DEFAULTS}}
    if isinstance(base["cflags"], str):
        base["cflags"] = base["cflags"].split()

    if "source" in entry:
        paths = [Path(p) for p in sorted(glob.glob(str(ROOT / entry["source"])))]
        paths = [p for p in paths if p.stem not in entry.get("exclude", [])]
        if not paths:
            hint = " (run `make riscv-tests` first)" if "third_party" in entry["source"] else ""
            raise TestError(f"{origin}: nothing matches {entry['source']}{hint}")
        if "name" in entry and len(paths) > 1:
            raise TestError(f"{origin}: 'name' needs a source that matches one file")
        return [{**base, "name": entry.get("name", p.stem), "path": p} for p in paths]

    gen = BUILD / "gen"
    gen.mkdir(parents=True, exist_ok=True)
    if "random" in entry:
        r = entry["random"]
        first, last = r["seeds"]
        out = []
        for seed in range(first, last + 1):
            name = f"random_{seed}_{r.get('length', 300)}"
            path = gen / f"{name}.s"
            path.write_text(gen_random.generate(seed, r.get("length", 300)))
            out.append({**base, "name": name, "path": path})
        return out
    if "asm" in entry and "name" in entry:
        path = gen / f"{entry['name']}.s"
        path.write_text(".globl _start\n_start:\n" + entry["asm"])
        return [{**base, "name": entry["name"], "path": path}]
    raise TestError(f"{origin}: each test needs 'source', 'random', or 'name' + 'asm'")


def load_suite(name, seen=()):
    path = SUITES / f"{name}.yaml"
    if name in seen:
        raise TestError(f"suite '{name}' includes itself")
    if not path.is_file():
        raise TestError(f"no suite named '{name}'")
    doc = yaml.safe_load(path.read_text()) or {}
    if unknown := set(doc) - {"description", "include", "cores", "defaults", "tests"}:
        raise TestError(f"{path.name}: unknown key(s): {', '.join(sorted(unknown))}")
    defaults = doc.get("defaults", {})
    if unknown := set(defaults) - set(DEFAULTS):
        raise TestError(f"{path.name}: unknown default(s): {', '.join(sorted(unknown))}")
    tests = [t for inc in doc.get("include", []) for t in load_suite(inc, (*seen, name))[0]]
    for entry in doc.get("tests", []):
        tests += expand(entry, defaults, path.name)
    return tests, doc.get("cores", ["work"])


def resolve(target):
    if (SUITES / f"{target}.yaml").is_file():
        return load_suite(target)
    path = Path(target)
    if not path.is_file():
        found = [p for p in (SW / "Programs").rglob(f"{target}.*") if p.suffix in (".c", ".s", ".S")]
        # Prefer the C source when a compiler-generated .s sits next to it
        found = [p for p in found if p.suffix == ".c"] or found
        if len(found) != 1:
            raise TestError(f"'{target}' is not a suite, a file, or a unique program name")
        path = found[0]
    path = path.resolve()
    return [{**DEFAULTS, "name": path.stem, "path": path}], ["work"]


# ------------------------------------------------------------------ builds

def build_iss():
    srcs = [SW / "ISS/sim.cpp", SW / "ISS/Include/mrv_memmap.h"]
    key = digest(*srcs, sh(["g++", "--version"]).stdout)
    out = BUILD / "iss" / key[:12] / "mrv_iss"
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp = out.with_suffix(f".{os.getpid()}")
        sh(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", f"-I{SW}/ISS/Include", srcs[0], "-o", tmp])
        tmp.rename(out)
    return {"path": out, "hash": key}


def build_core(core):
    d = RTL if core == "work" else RTL / f"core_{core}"
    if not d.is_dir():
        d = Path(core).resolve()
    if not (d / "mrv32_core.sv").is_file():
        raise TestError(f"no core '{core}'")
    pkg, top = d / "mrv32_pkg.sv", d / "mrv32_core.sv"
    middle = sorted(p for p in d.glob("mrv32_*.sv") if p not in (pkg, top))
    srcs = [pkg, *middle, top, RTL / "mem_dual_port.sv", RTL / "peripherals.sv", SIM / "mrv_tb.sv"]
    version = subprocess.run(["iverilog", "-V"], capture_output=True, text=True).stdout.split("\n")[0] \
        if shutil.which("iverilog") else ""
    key = digest(*srcs, version)
    out = BUILD / "rtl" / key[:12] / "sim.vvp"
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp = out.with_suffix(f".{os.getpid()}")
        sh(["iverilog", "-g2012", "-s", "mrv_tb", "-o", tmp, *srcs])
        tmp.rename(out)
    label = core if d.is_relative_to(RTL) else d.name
    return {"path": out, "hash": key, "name": label, "iverilog": version}


def compile_program(test):
    """Compile to an ELF and a hex image. Returns the test with 'elf', 'hex' and 'image'."""
    src = test["path"]
    out = BUILD / "elf" / f"{test['name']}-{digest(src, src.read_bytes().hex(), *test['cflags'])[:12]}"
    out.mkdir(parents=True, exist_ok=True)
    elf, hexf = out / "prog.elf", out / "prog.hex"
    cmd = [f"{PREFIX}gcc", "-march=rv32i", "-mabi=ilp32", "-ffreestanding", "-nostdlib",
           "-nostartfiles", f"-I{SW}/ISS/Include", f"-I{SW}/Lib"]
    if src.suffix == ".c":
        cmd += [f"-T{SW}/Link/link.ld", f"-Wl,-L{SW}/Link", *test["cflags"], SW / "Link/crt0.s", src, "-lgcc"]
    elif src.suffix == ".S":  # riscv-tests style: preprocessed, brings its own _start
        tests_dir = ROOT / "third_party/riscv-tests/isa/macros/scalar"
        cmd += [f"-I{ROOT}/Tests/env", f"-I{tests_dir}", f"-T{SW}/Link/link.ld", f"-Wl,-L{SW}/Link",
                *test["cflags"], src]
    elif src.suffix == ".s":
        cmd += ["-Ttext=0x0", *test["cflags"], src]
    else:
        raise TestError(f"unsupported source type: {src.name}")
    sh([*cmd, "-o", elf])
    sh([f"{PREFIX}objcopy", "-O", "verilog", elf, hexf])
    return {**test, "elf": elf, "hex": hexf, "image": digest(hexf)}


# ------------------------------------------------------------------ run + compare

def compare(iss_log, rtl_log, expect):
    """Returns None if everything agrees, otherwise a description of the first problem."""
    iss, rtl = iss_log.read_text().splitlines(), rtl_log.read_text().splitlines()
    if not iss or not iss[-1].startswith("END "):
        return "ISS stopped early (see iss.out)"
    if not rtl or not rtl[-1].startswith("END "):
        return "RTL simulation stopped early (see rtl.out)"
    for i in range(max(len(iss), len(rtl))):
        a = iss[i] if i < len(iss) else "(nothing)"
        b = rtl[i] if i < len(rtl) else "(nothing)"
        if a != b:
            before = f"\n  after: {iss[i-1]}" if i else ""
            return f"first difference at instruction {i + 1}{before}\n  ISS:   {a}\n  RTL:   {b}"
    end = iss[-1][4:]
    if expect and end != expect:
        return f"both ended with '{end}', expected '{expect}'"
    if end == "limit" and expect != "limit":
        return "reached max_instrs before the program ended"
    return None


def run_one(test, core, iss, args, git):
    settings = {"max_instrs": args.max_instrs or test["max_instrs"]}
    max_cycles = settings["max_instrs"] * 60 + 1000
    key = digest(test["image"], core["hash"], iss["hash"], json.dumps(settings, sort_keys=True))
    d = BUILD / "runs" / test["name"] / f"{core['name']}-{key[:12]}"
    xfail = test["xfail"]
    if isinstance(xfail, dict):
        xfail = xfail.get(core["name"])

    d.mkdir(parents=True, exist_ok=True)
    result_file = d / "result.json"
    result_file.unlink(missing_ok=True)
    for f in ("prog.elf", "prog.hex"):
        shutil.copyfile(test[f.split(".")[1]], d / f)

    stats, detail, status = {}, None, None
    try:
        r = subprocess.run([iss["path"], "--show-stats=false", "--halt-on-loop", "--commit-log=iss.log",
                            f"--max-steps={settings['max_instrs']}", "prog.elf"],
                           cwd=d, capture_output=True, text=True, errors="replace", timeout=TIMEOUT)
        (d / "iss.out").write_text(r.stdout + r.stderr)
        if r.returncode:
            raise TestError(f"ISS crashed: {r.stderr.strip()[-300:]}")
        plus = ["+PROG=prog.hex", "+LOG=rtl.log", f"+MAX_INSTRS={settings['max_instrs']}", f"+MAX_CYCLES={max_cycles}"]
        if args.vcd:
            plus.append("+VCD=wave.vcd")
        r = sh(["vvp", "-n", core["path"], *plus], cwd=d)
        (d / "rtl.out").write_text(r.stdout + r.stderr)
        if m := re.search(r"MRV_STATS cycles=(\d+) instret=(\d+)", r.stdout):
            cycles, instret = map(int, m.groups())
            stats = {"cycles": cycles, "instret": instret, "cpi": round(cycles / max(instret, 1), 3)}
        detail = compare(d / "iss.log", d / "rtl.log", test["expect"])
        status = "FAIL" if detail else "PASS"
        if xfail:
            status = "XFAIL" if detail else "XPASS"
    except (TestError, subprocess.TimeoutExpired) as e:
        status, detail = "ERROR", str(e)

    result = {
        "test": test["name"], "core": core["name"], "status": status, "detail": detail, **stats,
        "xfail": xfail, "hash": key, "dir": rel(d), "source": rel(test["path"]), "cflags": test["cflags"],
        "settings": settings, "expect": test["expect"],
        "inputs": {"program": test["image"], "rtl": core["hash"], "iss": iss["hash"]},
        "tools": {"iverilog": core["iverilog"], "gcc": git["gcc"]},
        "git": {"commit": git["commit"], "dirty": git["dirty"]},
        "date": datetime.datetime.now().isoformat(timespec="seconds"),
    }
    result_file.write_text(json.dumps(result, indent=2) + "\n")
    return result


def provenance():
    def git(*a):
        r = subprocess.run(["git", "-C", ROOT, *a], capture_output=True, text=True)
        return r.stdout.strip()
    return {"commit": git("rev-parse", "HEAD"), "dirty": bool(git("status", "--porcelain")),
            "gcc": sh([f"{PREFIX}gcc", "--version"]).stdout.split("\n")[0]}


# ------------------------------------------------------------------ reporting

BAD = {"FAIL", "ERROR", "XPASS"}


def report(results, cores, label, verbose):
    by_test = {}
    for r in results:
        by_test.setdefault(r["test"], {})[r["core"]] = r
    width = max(len(t) for t in by_test)
    print(f"\n{'':{width}}" + "".join(f"  {c:>18}" for c in cores))
    for t, row in by_test.items():
        cells = []
        for c in cores:
            r = row[c]
            cells.append(f"{r['status']:<5} " + (f"CPI {r['cpi']:>5.2f}" if "cpi" in r else ""))
        print(f"{t:{width}}" + "".join(f"  {x:>18}" for x in cells))

    shown = BAD | ({"XFAIL"} if verbose else set())
    for r in results:
        if r["status"] in shown:
            print(f"\n{r['status']} {r['test']} on {r['core']}  ({r['dir']})")
            print("  " + (r["detail"] or f"passed, but was expected to fail: {r['xfail']}"))

    counts = {}
    for r in results:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out = BUILD / "reports" / f"{stamp}-{re.sub(r'[^A-Za-z0-9_.-]+', '_', label)}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"targets": label, "counts": counts, "results": results}, indent=2) + "\n")
    print("\n" + ", ".join(f"{n} {s}" for s, n in sorted(counts.items())) + f"   report: {rel(out)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("targets", nargs="*", metavar="TARGET", help="suite name, program name, or source file")
    ap.add_argument("-c", "--core", action="append", help="core to run (repeatable; default: from the suite, or 'work')")
    ap.add_argument("-k", "--filter", help="only run tests whose name contains this text")
    ap.add_argument("-n", "--max-instrs", type=int, help="override the instruction limit")
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("-v", "--verbose", action="store_true", help="also explain expected failures")
    ap.add_argument("--vcd", action="store_true", help="write wave.vcd in each run folder")
    ap.add_argument("--wave", action="store_true", help="like --vcd, then open GTKWave (single run only)")
    ap.add_argument("--list", action="store_true", help="list the available suites")
    args = ap.parse_args()

    if args.list or not args.targets:
        for p in sorted(SUITES.glob("*.yaml")):
            print(f"{p.stem:14} {(yaml.safe_load(p.read_text()) or {}).get('description', '')}")
        return 0 if args.list else 2

    tests, cores = [], []
    for t in args.targets:
        ts, cs = resolve(t)
        tests += ts
        cores += cs
    cores = list(dict.fromkeys(args.core or cores))
    if args.filter:
        tests = [t for t in tests if args.filter in t["name"]]
    if not tests:
        raise TestError("no tests selected")
    unique = {}
    for t in tests:
        old = unique.setdefault(t["name"], t)
        if old != t:
            raise TestError(f"two different tests are both named '{t['name']}'; give one a 'name'")
    tests = list(unique.values())
    if args.wave and len(tests) * len(cores) != 1:
        raise TestError("--wave needs exactly one test and one core")
    args.vcd = args.vcd or args.wave

    git, iss, built = provenance(), build_iss(), [build_core(c) for c in cores]
    names = [c["name"] for c in built]
    if len(set(names)) != len(names):
        raise TestError("two of the selected cores have the same name")
    with cf.ThreadPoolExecutor(max(1, args.jobs)) as pool:
        tests = list(pool.map(compile_program, tests))
        results = list(pool.map(lambda tc: run_one(tc[0], tc[1], iss, args, git),
                                [(t, c) for t in tests for c in built]))
    report(results, names, "+".join(args.targets), args.verbose)

    if args.vcd:
        for r in results:
            print(f"waveform: {r['dir']}/wave.vcd")
    if args.wave:
        subprocess.Popen(["gtkwave", str(ROOT / results[0]["dir"] / "wave.vcd")],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    return 1 if any(r["status"] in BAD for r in results) else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except TestError as e:
        sys.exit(f"error: {e}")
