#!/usr/bin/env python3
"""
mrvtest.py - run programs on a reference simulator and the RTL, and compare every retired
instruction. The reference is the MRV32 ISS, or Spike for programs that use CSRs and traps.

  Tests/mrvtest.py all                       run a suite (Tests/suites/all.yaml)
  Tests/mrvtest.py benchmarks -c v1.0 -c work   compare core versions
  Tests/mrvtest.py dotprod                   run one program, by name or by path
  Tests/mrvtest.py dotprod --wave            ... and open the waveform
  Tests/mrvtest.py prog.c --ref spike        compare with Spike (needed for CSRs and traps)
  Tests/mrvtest.py prog.c --sim              just run it on the RTL and show what it prints
  Tests/mrvtest.py --list                    list suites

Cores (-c): "work" is HW/RTL, "v1.0" is HW/RTL/core_v1.0; a directory path also works.
Every run is stored in build/runs/<test>/<core>-<hash>/. The hash covers everything that
can change the result: program image, RTL, testbench, reference and run settings.
Exits with 1 if anything fails. See Tests/README.md for the suite format.
"""
import argparse, concurrent.futures as cf, csv, datetime, glob, hashlib, json, math, os, re
import shutil, subprocess, sys, threading, time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_random, pipeline

ROOT = Path(__file__).resolve().parent.parent
RTL, SIM, SW = ROOT / "HW/RTL", ROOT / "HW/Sim", ROOT / "SW"
SUITES, BUILD = ROOT / "Tests/suites", ROOT / "build"
PREFIX = os.environ.get("RISCV_PREFIX", "riscv64-unknown-elf-")
TIMEOUT = 300  # seconds of wall time per tool invocation (long simulations get more)
SPIKE_TIMEOUT = 60
DEFAULTS = {"max_instrs": 20000, "cflags": [], "xfail": None, "expect": None, "reference": "iss", "skip": [], "only": [], "needs": [], "lacks": [], "suffix": "",
            "fast_memory": False, "interrupts": False, "with": [], "iterations": 0}
REFERENCES = ("iss", "spike", "none")
# Spike has its own devices in the first pages, so its programs are linked here and the
# RTL gets a jump from the reset address.
SPIKE_BASE, RAM_END = 0x10000, 0x100000
RESET_STUB = "@00000000\n6F 00 01 00\n"  # j 0x10000
TOHOST = 0x10000010
SPIKE_ARGS = ["--priv=m",
              f"-m{SPIKE_BASE:#x}:{RAM_END - SPIKE_BASE:#x},0x10000000:0x1000"]
TEST_KEYS = {"name", "source", "asm", "random", "exclude"} | set(DEFAULTS)


class TestError(Exception):
    """A problem with the setup (suite, tools, compilation), not a core mismatch."""


def sh(cmd, timeout=TIMEOUT, **kw):
    try:
        r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True,
                           errors="replace", timeout=timeout, **kw)
    except FileNotFoundError:
        raise TestError(f"{cmd[0]} not found; is it installed?")
    except subprocess.TimeoutExpired:
        raise TestError(f"{Path(str(cmd[0])).name} took more than {timeout}s")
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
    extra = [base["with"]] if isinstance(base["with"], str) else base["with"]
    base["with"] = [Path(p) for pattern in extra for p in sorted(glob.glob(str(ROOT / pattern)))]
    if extra and not base["with"]:
        raise TestError(f"{origin}: nothing matches {', '.join(extra)}" + " (run `make coremark` first)" * ("coremark" in extra[0]))
    if base["iterations"]:
        base["cflags"] = [*base["cflags"], f"-DITERATIONS={base['iterations']}"]
    if base["reference"] not in REFERENCES:
        raise TestError(f"{origin}: reference must be one of {', '.join(REFERENCES)}")
    if base["reference"] == "none" and not base["expect"]:
        raise TestError(f"{origin}: a test without a reference needs 'expect'")

    if "source" in entry:
        paths = [Path(p) for p in sorted(glob.glob(str(ROOT / entry["source"])))]
        paths = [p for p in paths if p.stem not in entry.get("exclude", [])]
        if not paths:
            hint = " (run `make riscv-tests` first)" if "third_party" in entry["source"] else ""
            raise TestError(f"{origin}: nothing matches {entry['source']}{hint}")
        if "name" in entry and len(paths) > 1:
            raise TestError(f"{origin}: 'name' needs a source that matches one file")
        return [{**base, "name": entry.get("name", p.stem) + base["suffix"], "path": p} for p in paths]

    gen = BUILD / "gen"
    gen.mkdir(parents=True, exist_ok=True)
    if "random" in entry:
        r = entry["random"]
        first, last = r["seeds"]
        out = []
        for seed in range(first, last + 1):
            kind = "random" + "_csr" * bool(r.get("csr")) + "_m" * bool(r.get("m")) + "_wfi" * bool(r.get("wfi")) + "_irq" * bool(r.get("irq"))
            name = f"{kind}_{seed}_{r.get('length', 300)}"
            path = gen / f"{name}.s"
            path.write_text(gen_random.generate(seed, r.get("length", 300), r.get("csr", False), r.get("m", False), r.get("wfi", False), r.get("irq", False)))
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
    # A test defined in a suite keeps its settings (flags, reference, expected ending)
    for suite in sorted(SUITES.glob("*.yaml")):
        try:
            found = [t for t in load_suite(suite.stem)[0]
                     if t["name"] == target or t["path"] == Path(target).resolve()]
        except TestError:
            continue  # e.g. riscv-tests not downloaded
        if len(found) == 1:
            return found, ["work"]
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


def find_spike(has_m):
    path = os.environ.get("SPIKE") or ROOT / "third_party/spike/bin/spike"
    if not Path(path).is_file():
        path = shutil.which("spike")
    if not path:
        raise TestError("Spike not found (run `make spike`, or set SPIKE=<path>)")
    if not shutil.which("dtc"):
        raise TestError("Spike needs dtc (sudo apt install device-tree-compiler)")
    spike_args = [f"--isa=rv32i{'m' if has_m else ''}_zicsr_zicntr", *SPIKE_ARGS]
    key = digest(Path(path), *spike_args)
    dtb = BUILD / "spike" / key[:12] / "mrv32.dtb"
    if not dtb.exists():
        # Spike's own UART overlaps our MMIO page and rejects word writes (TOHOST).
        # Drop it from the device tree, so that the page behaves as plain memory.
        dtb.parent.mkdir(parents=True, exist_ok=True)
        dts = sh([path, *(a.split(",")[0] for a in spike_args), "--dump-dts", "/dev/null"]).stdout
        dts, n = re.subn(r"\n[^\n]*ns16550@10000000 \{.*?\};", "", dts, flags=re.S)
        dts = re.sub(r"\n[^\n]*stdout-path[^\n]*", "", dts)
        if n != 1:
            raise TestError("cannot remove the UART from Spike's device tree")
        (dtb.parent / "mrv32.dts").write_text(dts)
        sh(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", dtb, dtb.parent / "mrv32.dts"])
    return {"path": Path(path), "hash": key, "dtb": dtb, "args": spike_args}


# From v1.6 on a plain name means RV32I, and _zicsr and _m add extensions, in any combination.
# From v1.8 on _ff makes the register file of flip-flops instead of latches. From v1.9 on _fm uses the
# large, fast multiplier and _nowfi leaves out the sleep.
EXTENSIONS = {"zicsr": ".ZICSR(1)", "m": ".RV32M(1)", "ff": ".RF_LATCHES(0)", "fm": ".FAST_MUL(1)", "nowfi": ".WFI(0)"}
# Before that a plain name had them all: a final b means without Zicsr, a final i without M
VARIANTS = {"v1.31b": ("v1.31", ".ZICSR(0)"), "v1.4b": ("v1.4", ".ZICSR(0)"),
            "v1.5b": ("v1.5", ".ZICSR(0)"), "v1.5i": ("v1.5", ".RV32M(0)")}


def cache_config(core):
    """Splits work+i2k+d2k4w (instruction and data cache) into the core name and {kind: (bytes, ways)}. 2 ways if not given."""
    name, *caches = core.split("+")
    sizes = {}
    for c in caches:
        m = re.fullmatch(r"([id])(\d+)(k?)(?:([124])w)?", c)
        size = int(m[2]) * (1024 if m[3] else 1) if m else 0
        ways = int(m[4] or 2) if m else 1
        if size < 32 * ways or size & (size - 1):
            raise TestError(f"'{c}' in '{core}' is not a cache: use +i or +d, a power of two of at least 32 bytes per way, "
                            "and 1w, 2w or 4w for the ways (2 if left out), as in work+i2k+d2k4w")
        sizes[m[1]] = size, ways
    return name, sizes


def core_config(core):
    """Folder name and parameters of a core name such as work_zicsr_m."""
    if core in VARIANTS:
        return VARIANTS[core]
    m = re.fullmatch(rf"(.+?)((?:_(?:{'|'.join(EXTENSIONS)}))*)", core)
    return m[1], ",".join(p for e, p in EXTENSIONS.items() if e in m[2].split("_"))


def build_core(core, args):
    latency = args.slow_memory or args.random_memory or args.mem_latency
    core_name, caches = cache_config(core)
    if caches and not (args.slow_memory or args.random_memory):
        raise TestError("caches need --slow-memory (or --random-memory): the ideal memory is as fast as a cache")
    source_name, params = core_config(core_name)
    d = RTL if source_name == "work" else RTL / f"core_{source_name}"
    if not d.is_dir():
        d = Path(source_name).resolve()
    if not (d / "mrv32_core.sv").is_file():
        raise TestError(f"no core '{core}'")
    pkg, top = d / "mrv32_pkg.sv", d / "mrv32_core.sv"
    middle = sorted(p for p in d.glob("mrv32_*.sv") if p not in (pkg, top) and not p.name.startswith("mrv32_cache"))
    srcs = [pkg, *middle, top, RTL / ("mem_slow.sv" if args.slow_memory else "mem_random.sv" if args.random_memory else "mem_dual_port.sv"), RTL / "peripherals.sv", SIM / "mrv_tb.sv"]
    version = subprocess.run(["iverilog", "-V"], capture_output=True, text=True).stdout.split("\n")[0] \
        if shutil.which("iverilog") else ""
    source = top.read_text()
    defines = []
    if "load_wait" in source:
        defines = ["-DHAS_LOAD_WAIT"]
        if latency == 1:  # the core must not expect data later than it comes
            params = ",".join(filter(None, [params, ".LOAD_STAGES(1)"]))
    elif "load_stall" in source:
        flush = "redirect" if "redirect" in source else "take_branch"
        defines = ["-DHAS_LOAD_STALL", f"-DFLUSH_SIGNAL=core.{flush}"]
    profile = bool(defines)
    if "a_ready" in source:
        defines.append("-DHAS_READY")
    elif caches:
        raise TestError(f"{core_name} cannot work with a cache (v1.6 and later can)")
    if "trap_vector" in source:
        defines.append("-DHAS_TRAPS")
    if "skip_possible" in source:
        defines.append("-DHAS_SKIP")
    if "irq_timer" in source:
        defines.append("-DHAS_IRQ")
    if "wfi_wait" in source:
        defines.append("-DHAS_WAKE")
    if caches:
        srcs[1:1] = [d / "mrv32_cache_ram.sv", d / "mrv32_cache.sv"]
        if "m_last" in srcs[2].read_text():
            defines.append("-DHAS_BURST")
        defines += [f"-D{kind.upper()}CACHE_{what}={n}" for kind, cache in caches.items() for what, n in zip(("BYTES", "WAYS"), cache)]
    if params:
        defines.append(f"-DCORE_PARAMS={params}")
    if args.slow_memory:
        defines.append("-DSLOW_MEM")
    elif args.random_memory:
        defines.append("-DRANDOM_MEM")
    key = digest(*srcs, version, latency, *defines)
    out = BUILD / "rtl" / key[:12] / "sim.vvp"
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp = out.with_suffix(f".{os.getpid()}")
        r = sh(["iverilog", "-g2012", "-Wimplicit", "-s", "mrv_tb", f"-Pmrv_tb.RD_LATENCY={latency}", *defines, "-o", tmp, *srcs])
        # An undeclared name in a port connection (even a package constant) becomes an unconnected wire
        # (v1.0 and v1.1 have some; the frozen cores stay as they are)
        implicit = [line for line in r.stderr.splitlines() if "implicit" in line]
        if implicit and not d.name.startswith("core_v"):
            tmp.unlink()
            raise TestError("undeclared names in the RTL:\n  " + "\n  ".join(implicit))
        tmp.rename(out)
    label = core if d.is_relative_to(RTL) else Path(core).name

    def has(parameter):
        value = re.search(rf"\.{parameter}\((\d)\)", params) or re.search(rf"parameter bit {parameter} = 1'b(\d)", source)
        return bool(value) and value[1] == "1"
    features = {name for name, there in {
        "zicsr": has("ZICSR") if "parameter bit ZICSR" in source else (d / "mrv32_csr.sv").is_file(),
        "m": has("RV32M"), "wfi": has("WFI")}.items() if there}
    if "irq_timer" in source and "zicsr" in features:
        features.add("irq")
    return {"path": out, "hash": key, "name": label, "iverilog": version, "profile": profile,
            "features": features, "has_ready": "a_ready" in source, "has_m": "m" in features}


def compile_program(test, has_m=False):
    """Compile to an ELF and a hex image. Returns the test with 'elf', 'hex' and 'image'.
    has_m lets the compiler use the M extension; assembly may always contain it."""
    src = test["path"]
    spike = test["reference"] == "spike"
    folders = sorted({p.parent for p in [src, *test["with"]]}) if test["with"] else []
    parts = [*test["with"], *(h for f in folders for h in sorted(f.glob("*.h")))]
    out = BUILD / "elf" / f"{test['name']}-{digest(src, src, spike, has_m, *test['cflags'], *parts)[:12]}"
    out.mkdir(parents=True, exist_ok=True)
    script = (SW / "Link/link.ld").read_text()
    if spike:
        region = "ORIGIN = MRV_RAM_BASE, LENGTH = MRV_RAM_SIZE"
        if region not in script:
            raise TestError("cannot relocate SW/Link/link.ld for Spike: RAM region not found")
        script = script.replace(region, f"ORIGIN = {SPIKE_BASE:#x}, LENGTH = {RAM_END - SPIKE_BASE:#x}")
    ld = out / "link.ld"
    ld.write_text(script)
    elf, hexf = out / "prog.elf", out / "prog.hex"
    march = "rv32im_zicsr" if has_m or src.suffix != ".c" else "rv32i_zicsr"
    cmd = [f"{PREFIX}gcc", f"-march={march}", "-mabi=ilp32", "-ffreestanding", "-nostdlib",
           "-nostartfiles", f"-I{SW}/ISS/Include", f"-I{SW}/Lib"]
    if src.suffix == ".c":
        cmd += [f"-T{ld}", f"-Wl,-L{SW}/Link", *test["cflags"], *(f"-I{f}" for f in folders),
                SW / "Link/crt0.s", src, *test["with"], "-lgcc"]
    elif src.suffix == ".S":  # riscv-tests style: preprocessed, brings its own _start
        rvt = ROOT / "third_party/riscv-tests"
        cmd += [f"-I{ROOT}/Tests/env", f"-I{rvt}/isa/macros/scalar", f"-I{rvt}/env", f"-T{ld}", f"-Wl,-L{SW}/Link",
                *test["cflags"], src]
    elif src.suffix == ".s":
        cmd += [f"-Ttext={SPIKE_BASE if spike else 0:#x}", *test["cflags"], src]
    else:
        raise TestError(f"unsupported source type: {src.name}")
    if spike:
        cmd.append("-Wl,-n")  # keep the ELF headers out of the page below SPIKE_BASE
    sh([*cmd, "-o", elf])
    sh([f"{PREFIX}objcopy", "-O", "verilog", elf, hexf])
    if spike:
        hexf.write_text(RESET_STUB + hexf.read_text())
    return {**test, "elf": elf, "hex": hexf, "image": digest(hexf)}


def uses_m(test, core, args):
    """C programs use the M extension on the cores that have it."""
    return core["has_m"] and test["path"].suffix == ".c" and not args.no_m and args.ref != "iss"


# ------------------------------------------------------------------ run + compare

SPIKE_LINE = re.compile(r"core\s+0: 3 0x([0-9a-f]{8}) \(0x[0-9a-f]+\)(.*)")


def convert_spike_log(lines, max_instrs):
    """Translate Spike's commit log to our format, ending it by the same rules as mrv_tb.sv."""
    out, last_pc, started = [], None, False
    for line in lines:
        m = SPIKE_LINE.match(line)
        if not m:
            continue
        pc, rest = m.groups()
        started = started or int(pc, 16) == SPIKE_BASE  # skip Spike's boot ROM
        if not started:
            continue
        entry, end = pc, None
        if rd := re.search(r" x(\d+)\s+0x([0-9a-f]{8})", rest):
            entry += f" x{rd[1]}={rd[2]}"
        if st := re.search(r" mem 0x([0-9a-f]{8}) 0x([0-9a-f]+)", rest):
            size = len(st[2]) // 2
            entry += f" mem{size}[{st[1]}]={st[2]:0>8}"
            if int(st[1], 16) == TOHOST and size == 4:
                end = f"tohost {int(st[2], 16)}"
        out.append(entry)
        if not end and pc == last_pc:
            end = "loop"
        if not end and len(out) >= max_instrs:
            end = "limit"
        if end:
            return out + [f"END {end}"]
        last_pc = pc
    return out


def read_program(hexfile):
    """The program image as {address: byte}."""
    memory, addr = {}, 0
    for word in hexfile.read_text().split():
        if word[0] == "@":
            addr = int(word[1:], 16)
        else:
            memory[addr] = int(word, 16)
            addr += 1
    return memory


def remove_handlers(lines, hexfile):
    """Cuts interrupt handlers out of a commit log, each from its IRQ line to its mret. The program
    must not notice them, so the rest has to look as if there had been no interrupt."""
    memory = read_program(hexfile)
    out, inside, last_pc = [], False, None
    for line in lines:
        if line.startswith("IRQ "):
            inside = True
        elif line.startswith("END "):
            return out + ["END in an interrupt handler" if inside else line]
        elif inside:
            pc = int(line[:8], 16)
            inside = bytes(memory.get(pc + i, 0) for i in range(4)) != MRET
        else:
            out.append(line)
            if line[:8] == last_pc:  # an interrupt can hide the first round of the final loop from mrv_tb.sv
                return out + ["END loop"]
            last_pc = line[:8]
    return out


def compare(ref_log, rtl_log, expect, spike, hexfile, interrupts):
    """Returns None if everything agrees, otherwise a description of the first problem."""
    rtl = rtl_log.read_text().splitlines()
    if interrupts:
        if not any(line.startswith("IRQ ") for line in rtl):
            return "there was no interrupt"
        if ref_log is not None:
            rtl = remove_handlers(rtl, hexfile)
    if not rtl or not rtl[-1].startswith("END "):
        return "RTL simulation stopped early (see rtl.out)"
    if ref_log is None:  # self-checking test
        return None if rtl[-1][4:] == expect else f"ended with '{rtl[-1][4:]}', expected '{expect}'"
    if spike:
        rtl = rtl[1:]  # the jump from the reset address
    iss = ref_log.read_text().splitlines()
    if not iss or not iss[-1].startswith("END "):
        return "the reference stopped early (see ref.out)"
    for i in range(max(len(iss), len(rtl))):
        a = iss[i] if i < len(iss) else "(nothing)"
        b = rtl[i] if i < len(rtl) else "(nothing)"
        if a != b:
            before = f"\n  after: {iss[i-1]}" if i else ""
            name = "Spike:" if spike else "ISS:  "
            return f"first difference at instruction {i + 1}{before}\n  {name} {a}\n  RTL:   {b}"
    end = iss[-1][4:]
    if expect and end != expect:
        return f"both ended with '{end}', expected '{expect}'"
    if end == "limit" and expect != "limit":
        return "reached max_instrs before the program ended"
    return None


WFI, NOP, MRET, ENABLE = (n.to_bytes(4, "little") for n in (0x10500073, 0x00000013, 0x30200073, 0x304f9073))


def run_spike(ref, d, max_instrs):
    # Spike does not know when a program is over, so read its log live and stop it then.
    # (--instructions is no use here: every trap costs a whole batch of 5000.)
    # At a wfi, Spike would sleep forever, because nothing here interrupts it. For the program wfi is
    # a no-op that takes a while, so Spike gets exactly that. The same for `csrw mie, x31`, which enables
    # interrupts: they never come at the same moment in Spike, so it runs without (see remove_handlers).
    program = (d / "prog.elf").read_bytes()
    elf = "prog.elf"
    if WFI in program or ENABLE in program:
        elf = "spike.elf"
        words = [program[i:i + 4] for i in range(0, len(program), 4)]
        (d / elf).write_bytes(b"".join(NOP if w in (WFI, ENABLE) else w for w in words))
    p = subprocess.Popen([ref["path"], *ref["args"], f"--dtb={ref['dtb']}", f"--pc={SPIKE_BASE:#x}",
                          "--log-commits", elf], cwd=d, text=True, errors="replace",
                         stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    timer = threading.Timer(SPIKE_TIMEOUT, p.kill)
    timer.start()
    messages = []

    def lines():
        for line in p.stderr:
            if not line.startswith("core "):
                messages.append(line)
            yield line

    try:
        log = convert_spike_log(lines(), max_instrs)
    finally:
        timer.cancel()
        p.kill()
        p.wait()
        p.stderr.close()
    (d / "ref.out").write_text("".join(messages))
    (d / "ref.log").write_text("\n".join(log) + "\n")
    if not log or not log[-1].startswith("END "):
        last = log[-1] if log else "nothing"
        raise TestError(f"Spike got stuck or stopped after: {last}\n"
                        "  (a trap without a handler? memory accesses must stay within "
                        f"{SPIKE_BASE:#x}-{RAM_END:#x} or the MMIO page)\n  {''.join(messages)[-300:].strip()}")


def run_reference(kind, ref, d, max_instrs, has_m, expect):
    """Run the reference simulator in folder d and leave its commit log in ref.log."""
    if kind == "spike":
        return run_spike(ref, d, max_instrs)
    r = subprocess.run([ref["path"], "--show-stats=false", "--halt-on-loop", "--commit-log=ref.log",
                        f"--max-steps={max_instrs}", "prog.elf"],
                       cwd=d, capture_output=True, text=True, errors="replace", timeout=TIMEOUT)
    (d / "ref.out").write_text(r.stdout + r.stderr)
    if r.returncode:
        raise TestError(f"ISS failed: {r.stderr.strip()[-300:]}")
    if has_m and expect != "illegal" and (d / "ref.log").read_text().endswith("END illegal\n"):
        raise TestError("the ISS stopped at an illegal instruction. If it is a multiplication or division:\n"
                        "  the ISS only models RV32I, so rerun with Spike: --ref spike (make: REF=spike)")
    if (d / "ref.log").read_text().endswith("END unsupported\n"):
        raise TestError("this program uses CSR or trap instructions, which the ISS does not model;\n"
                        "  rerun it with Spike: --ref spike (make: REF=spike)")


def make_stats(values, profile):
    cycles, instret, load, store, use, div, imiss, dmiss, sleep = map(int, values)
    stats = {"cycles": cycles, "instret": instret, "cpi": round(cycles / max(instret, 1), 3)}
    if profile:
        stats["lost"] = {"load": load, "store": store, "load_use": use, "divide": div,
                         "sleep": sleep, "refetch": cycles - instret - load - store - use - div - sleep}
        stats["imiss"], stats["dmiss"] = imiss, dmiss
    return stats


BENCH_MARK = "mem4[10000030]="
OPCODES = {0x03: "loads", 0x23: "stores", 0x63: "branches", 0x6F: "jumps", 0x67: "jumps"}


def instruction_mix(log, hexfile, timed):
    """Count the retired instructions by type, in the timed regions only if there are any."""
    memory = read_program(hexfile)
    mix = dict.fromkeys(("loads", "stores", "branches", "jumps", "muldiv", "other", "taken"), 0)
    active, previous, kind = not timed, None, None
    with open(log) as f:
        for line in f:
            if line.startswith("END"):
                break
            if line.startswith("IRQ "):
                previous = None
                continue
            pc = int(line[:8], 16)
            if previous is not None and kind == "branches" and pc != previous + 4:
                mix["taken"] += 1
            opcode, funct7 = memory.get(pc, 0) & 0x7F, memory.get(pc + 3, 0) >> 1
            kind = "muldiv" if opcode == 0x33 and funct7 == 1 else OPCODES.get(opcode, "other")
            previous = pc if active else None
            if active:
                mix[kind] += 1
            if timed and BENCH_MARK in line:  # the closing marker belongs to the region
                active = int(line.split("=")[1], 16) != 0
    return mix


def run_one(test, core, refs, args, git):
    kind = test["reference"]
    ref = refs[kind, core["has_m"]]
    settings = {"max_instrs": args.max_instrs or test["max_instrs"], "reference": kind,
                "mem_latency": args.mem_latency, "slow_memory": args.slow_memory, "random_memory": args.random_memory}
    max_cycles = settings["max_instrs"] * (60 + 10 * (args.slow_memory or args.random_memory or args.mem_latency)) + 1000
    key = digest(test["image"], core["hash"], ref["hash"], json.dumps(settings, sort_keys=True))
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
        if kind != "none":
            run_reference(kind, ref, d, settings["max_instrs"], core["has_m"], test["expect"])
        plus = ["+PROG=prog.hex", "+LOG=rtl.log", f"+MAX_INSTRS={settings['max_instrs']}", f"+MAX_CYCLES={max_cycles}",
                f"+STOP_ON_ILLEGAL={int(kind == 'iss' or test['expect'] == 'illegal')}"]
        if args.vcd:
            plus.append("+VCD=wave.vcd")
        r = sh(["vvp", "-n", core["path"], *plus], timeout=max(TIMEOUT, settings["max_instrs"] // 4000), cwd=d)
        (d / "rtl.out").write_text(r.stdout + r.stderr)
        if m := re.search(r"MRV_STATS cycles=(\d+) instret=(\d+) load=(\d+) store=(\d+) load_use=(\d+) div=(\d+) imiss=(\d+) dmiss=(\d+) sleep=(\d+)", r.stdout):
            stats = make_stats(m.groups(), core["profile"])
            regions = re.findall(r"MRV_REGION id=(\d+) cycles=(\d+) instret=(\d+) load=(\d+) store=(\d+) "
                                 r"load_use=(\d+) div=(\d+) imiss=(\d+) dmiss=(\d+) sleep=(\d+)", r.stdout)
            if regions:  # report the timed part only; keep the whole program as "total"
                total = stats
                stats = make_stats([sum(int(g[i]) for g in regions) for i in range(1, 10)], core["profile"])
                stats["total"] = total
                stats["regions"] = [{"id": int(g[0]), **make_stats(g[1:], core["profile"])} for g in regions]
            stats["mix"] = instruction_mix(d / "rtl.log", d / "prog.hex", bool(regions))
        detail = compare(None if kind == "none" else d / "ref.log", d / "rtl.log", test["expect"], kind == "spike", d / "prog.hex", test["interrupts"])
        status = "FAIL" if detail else "PASS"
        if xfail:
            status = "XFAIL" if detail else "XPASS"
    except (TestError, subprocess.TimeoutExpired) as e:
        status, detail = "ERROR", str(e)

    result = {
        "test": test["name"], "core": core["name"], "status": status, "detail": detail, **stats,
        "xfail": xfail, "hash": key, "dir": rel(d), "source": rel(test["path"]), "cflags": test["cflags"],
        "iterations": test["iterations"], "settings": settings, "expect": test["expect"],
        "inputs": {"program": test["image"], "rtl": core["hash"], "reference": ref["hash"]},
        "tools": {"iverilog": core["iverilog"], "gcc": git["gcc"]},
        "git": {"commit": git["commit"], "dirty": git["dirty"]},
        "date": datetime.datetime.now().isoformat(timespec="seconds"),
    }
    result_file.write_text(json.dumps(result, indent=2) + "\n")
    return result


def console_lines(lines):
    """What the program printed: drops the testbench's own messages, and the newline before each."""
    blank = None
    for line in lines:
        if line.startswith(("MRV_STATS ", "MRV_REGION ", "[TOHOST] ")) or "$finish called at" in line:
            blank = None
            continue
        if blank is not None:
            yield blank
        blank = line if line == "\n" else None
        if blank is None:
            yield line
    if blank is not None:
        yield blank


ENDINGS = {"loop": "ended in an endless loop", "illegal": "STOPPED: illegal instruction",
           "limit": "STOPPED: instruction limit reached", "timeout": "STOPPED: cycle limit reached",
           "hang": "STOPPED: the core hangs"}


def simulate(test, core, args):
    """Run one program on the RTL alone, showing its output as it appears."""
    d = BUILD / "sim" / f"{test['name']}-{core['name']}"
    d.mkdir(parents=True, exist_ok=True)
    cmd = ["vvp", "-n", core["path"], f"+PROG={test['hex']}", "+LOG=/dev/null",
           f"+MAX_INSTRS={args.max_instrs or 2**31 - 1}", f"+MAX_CYCLES={2**31 - 1}",
           f"+STOP_ON_ILLEGAL={2 if 'zicsr' in core['features'] else 1}"]
    if args.vcd:
        cmd.append("+VCD=wave.vcd")
    if args.pipeline is not None:
        if not core["has_ready"]:
            raise TestError(f"{core['name']} has no pipeline trace (v1.6 and later have)")
        cmd.append("+PIPE=pipeline.log")
    if shutil.which("stdbuf"):
        cmd = ["stdbuf", "-oL", *cmd]  # line by line, instead of all at the end
    stats = []

    def lines(stream):
        for line in stream:
            if line.startswith("MRV_STATS "):
                stats.append(line)
            yield line

    start = time.monotonic()
    p = subprocess.Popen([str(c) for c in cmd], cwd=d, stdout=subprocess.PIPE, text=True, errors="replace")
    try:
        for line in console_lines(lines(p.stdout)):
            print(line, end="", flush=True)
    except KeyboardInterrupt:
        p.kill()
        print("\ninterrupted")
        return 1
    finally:
        p.wait()
    m = re.search(r"cycles=(\d+) instret=(\d+) .*end=(.*)", stats[0]) if stats else None
    if not m:
        raise TestError("the simulation stopped early")
    cycles, instrs, end = int(m[1]), int(m[2]), m[3]
    code = int(end.split()[1]) if end.startswith("tohost") else None
    how = ENDINGS.get(end, end) if code is None else f"exit code {code}"
    print(f"--- {core['name']}: {how} | {instrs:,} instructions, {cycles:,} cycles, CPI {cycles / max(instrs, 1):.2f}"
          f" | {time.monotonic() - start:.1f} s")
    if args.pipeline is not None:
        first, _, count = args.pipeline.partition(":")
        text, total = pipeline.convert(d / "pipeline.log", test["elf"], d / "pipeline.kanata", d / "pipeline.svg", d / "pipeline.html",
                                       f"{test['name']} on {core['name']}", int(first) if first else None, int(count or 40))
        print(f"\n{text}\n\nThis part as a picture, for a browser: {rel(d / 'pipeline.svg')}\n"
              f"All {total:,} fetched instructions, to slide through in a browser: {rel(d / 'pipeline.html')}\n"
              f"  or in the Konata viewer: {rel(d / 'pipeline.kanata')}")
    return 0 if code is not None or end == "loop" else 1  # the exit code is for the user to judge


def provenance():
    def git(*a):
        r = subprocess.run(["git", "-C", ROOT, *a], capture_output=True, text=True)
        return r.stdout.strip()
    return {"commit": git("rev-parse", "HEAD"), "dirty": bool(git("status", "--porcelain")),
            "gcc": sh([f"{PREFIX}gcc", "--version"]).stdout.split("\n")[0]}


# ------------------------------------------------------------------ reporting

BAD = {"FAIL", "ERROR", "XPASS"}


def table(title, header, rows):
    """Print rows of text: first column left-aligned, the others right-aligned."""
    widths = [max(len(str(r[i])) for r in [header, *rows]) for i in range(len(header))]
    print(f"\n{title}" if title else "")
    for r in [header, ["-" * w for w in widths], *rows]:
        print("  ".join(str(x).ljust(w) if i == 0 else str(x).rjust(w) for i, (x, w) in enumerate(zip(r, widths))))


def ratio(a, b, fmt="{:.2f}"):
    return fmt.format(a / b) if b else "-"


def percent(a, b):
    return ratio(100 * a, b, "{:.0f}%")


def metric_tables(by_test, cores, profile):
    timed = {t: row for t, row in by_test.items() if any("regions" in r for r in row.values())}

    if timed and len(cores) > 1:
        rows, gains = [], {c: [] for c in cores[1:]}
        for t, row in timed.items():
            cycles = [row.get(c, {}).get("cycles") for c in cores]
            cells = [f"{n:,}" if n else "-" for n in cycles]
            for c, n in zip(cores[1:], cycles[1:]):
                if n and cycles[0]:
                    gains[c].append(cycles[0] / n)
                cells.append(f"{cycles[0] / n:.2f}x" if n and cycles[0] else "-")
            rows.append([t, *cells])
        means = [f"{math.exp(sum(map(math.log, g)) / len(g)):.2f}x" if g else "-" for g in gains.values()]
        rows.append(["average (geomean)", *[""] * len(cores), *means])
        table(f"Speed-up over {cores[0]} (cycles, timed regions)",
              ["", *cores, *[f"{c} gain" for c in cores[1:]]], rows)

    rows = [[t, c, r["iterations"], f"{r['cycles']:,}", f"{1e6 * r['iterations'] / r['cycles']:.2f}"]
            for t, row in timed.items() for c in cores if "regions" in (r := row.get(c, {})) and r["iterations"]]
    if rows:
        table("Score: iterations per second for each MHz (for CoreMark: CoreMark/MHz)", ["", "core", "iterations", "cycles", "score"], rows)

    regions = []
    for t, row in timed.items():
        ids = next(([g["id"] for g in r["regions"]] for r in row.values() if "regions" in r), [])
        if len(ids) > 1:
            for i, n in enumerate(ids):
                found = [row.get(c, {}).get("regions", []) for c in cores]
                regions.append([f"{t} [{n}]", *[f"{g[i]['cycles']:,}" if i < len(g) else "-" for g in found]])
    if regions:
        table("Cycles in each timed region, for programs with several", ["", *cores], regions)

    # --profile extends the last two tables to every program
    shown = by_test if profile else timed
    rows = []
    for t, row in shown.items():
        seen = set()  # cores with and without M run different code; show each version once
        for c in cores:
            r = row.get(c, {})
            if "mix" in r and r["inputs"]["program"] not in seen:
                seen.add(r["inputs"]["program"])
                m = r["mix"]
                rows.append([t, c, f"{r['instret']:,}", *[percent(m[k], r["instret"]) for k in
                             ("loads", "stores", "branches", "jumps", "muldiv", "other")], percent(m["taken"], m["branches"])])
    if rows:
        table("Instruction mix (% of instructions; last column: % of branches that are taken)",
              ["", "core", "instrs", "loads", "stores", "branches", "jumps", "mul/div", "other", "taken"], rows)

    rows = []
    for t, row in shown.items():
        for c in cores:
            r = row.get(c, {})
            if "lost" in r and "mix" in r:
                lost, m = r["lost"], r["mix"]
                rows.append([t, c, f"{r['cycles']:,}", *[percent(n, r["cycles"]) for n in
                             (r["instret"], lost["load"], lost["store"], lost["load_use"], lost["divide"], lost["sleep"], lost["refetch"])],
                             ratio(lost["load"], m["loads"]), ratio(lost["refetch"], m["taken"] + m["jumps"])])
    if rows:
        table("Where the cycles go (% of cycles), and average cycles lost per load and per taken branch or jump\n"
              "(late use = waiting for the result of a load, CSR read, multiplication or division;\n"
              " fetch = waiting for instructions after branches, jumps and traps, or for a slow memory)",
              ["", "core", "cycles", "working", "load", "store", "late use", "mul/div", "sleep", "fetch", "per load", "per jump"], rows)


    rows = [[t, c, r["imiss"], f"{1000 * r['imiss'] / max(r['instret'], 1):.1f}",
             *([r["dmiss"], percent(r["dmiss"], r["mix"]["loads"])] if "+d" in c else ["-", "-"])]
            for t, row in shown.items() for c in cores if "+" in c and "imiss" in (r := row.get(c, {}))]
    if rows:
        table("Cache misses: for instructions, also per 1000 instructions, and for loads, also in % of all loads",
              ["", "core", "instr", "per 1000", "load", "of loads"], rows)


def write_csv(path, results):
    lost, mix = ("load", "store", "load_use", "divide", "sleep", "refetch"), \
        ("loads", "stores", "branches", "taken", "jumps", "muldiv", "other")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["test", "core", "status", "region", "instret", "cycles", "cpi",
                    *[f"lost_{k}" for k in lost], *[f"n_{k}" for k in mix]])
        for r in results:
            for region, s in [("all", r), *[(g["id"], g) for g in r.get("regions", [])]]:
                w.writerow([r["test"], r["core"], r["status"], region,
                            *[s.get(k, "") for k in ("instret", "cycles", "cpi")],
                            *[s.get("lost", {}).get(k, "") for k in lost], *[s.get("mix", {}).get(k, "") for k in mix]])


def report(results, cores, label, verbose, profile):
    by_test = {}
    for r in results:
        by_test.setdefault(r["test"], {})[r["core"]] = r

    rows = []
    for t, row in by_test.items():
        for c in cores:
            r = row.get(c, {"status": "skipped"})
            numbers = [f"{r['instret']:,}", f"{r['cycles']:,}", f"{r['cpi']:.2f}"] if "cpi" in r else ["-"] * 3
            rows.append([t, c, r["status"], *numbers])
    table("", ["", "core", "result", "instrs", "cycles", "CPI"], rows)
    metric_tables(by_test, cores, profile)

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
    write_csv(out.with_suffix(".csv"), results)
    print("\n" + ", ".join(f"{n} {s}" for s, n in sorted(counts.items())) + f"   report: {rel(out)} (and .csv)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("targets", nargs="*", metavar="TARGET", help="suite name, program name, or source file")
    ap.add_argument("-c", "--core", action="append", help="core to run (repeatable; default: from the suite, or 'work')")
    ap.add_argument("--ref", choices=("iss", "spike"),
                    help="reference simulator (default: from the suite, or 'iss'). Self-checking tests and "
                         "tests that must end in 'illegal' keep their own")
    ap.add_argument("--sim", action="store_true", help="only run one program on the RTL and show what it prints: "
                    "no reference, no comparison, no instruction limit (unless -n)")
    ap.add_argument("--pipeline", nargs="?", const="", metavar="FIRST:COUNT", help="with --sim: show how instructions move "
                    "through the pipeline (default: 40 from the start of the timed part, or of the program)")
    ap.add_argument("--no-m", action="store_true", help="compile C programs without the M extension on every core "
                    "(implied by --ref iss)")
    ap.add_argument("-k", "--filter", help="only run tests whose name contains this text")
    ap.add_argument("-n", "--max-instrs", type=int, help="override the instruction limit")
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("-v", "--verbose", action="store_true", help="also explain expected failures")
    ap.add_argument("--profile", action="store_true", help="show the instruction mix and where the cycles go for every program, not only MRVBench")
    ap.add_argument("--mem-latency", type=int, default=2, metavar="N", help="memory read latency (default: 2)")
    ap.add_argument("--slow-memory", type=int, nargs="?", const=10, metavar="N", help="one memory for instructions and "
                    "data that serves one request at a time, N cycles each (default without N: 10)")
    ap.add_argument("--random-memory", type=int, nargs="?", const=8, metavar="N", help="a memory that answers after a "
                    "random time, N cycles at most (default without N: 8). Finds bugs that fixed timing hides")
    ap.add_argument("--vcd", action="store_true", help="write wave.vcd in each run folder")
    ap.add_argument("--wave", action="store_true", help="like --vcd, then open GTKWave (single run only)")
    ap.add_argument("--list", action="store_true", help="list the available suites")
    args = ap.parse_args()

    if args.mem_latency < 1:
        raise TestError("--mem-latency must be at least 1")
    if args.slow_memory is not None and args.slow_memory < 1:
        raise TestError("--slow-memory must be at least 1")
    if args.random_memory is not None and (args.random_memory < 2 or args.slow_memory):
        raise TestError("--random-memory must be at least 2, and excludes --slow-memory")
    if args.pipeline is not None and not (args.sim and re.fullmatch(r"\d*(:\d+)?", args.pipeline)):
        raise TestError("--pipeline needs --sim, and FIRST:COUNT must be two numbers, as in 100:40")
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
    tests = [t for t in unique.values() if not ((args.slow_memory or args.random_memory) and t["fast_memory"])]
    if not tests:
        raise TestError("the selected test only works without --slow-memory and --random-memory")
    if args.wave and len(tests) * len(cores) != 1:
        raise TestError("--wave needs exactly one test and one core")
    args.vcd = args.vcd or args.wave

    if args.sim:
        if len(tests) != 1:
            raise TestError("--sim needs exactly one program")
        built = [build_core(c, args) for c in cores]
        test = {**tests[0], "reference": "none"}
        status = max([simulate(compile_program(test, uses_m(test, c, args)), c, args) for c in built])
        wave = BUILD / "sim" / f"{test['name']}-{built[0]['name']}" / "wave.vcd"
        if args.vcd:
            print(f"waveform: {rel(wave)}")
        if args.wave:
            subprocess.Popen(["gtkwave", str(wave)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        return status

    if args.ref:
        tests = [t if t["reference"] == "none" or t["expect"] == "illegal" else {**t, "reference": args.ref}
                 for t in tests]

    git, built = provenance(), [build_core(c, args) for c in cores]
    names = [c["name"] for c in built]
    if len(set(names)) != len(names):
        raise TestError("two of the selected cores have the same name")
    with cf.ThreadPoolExecutor(max(1, args.jobs)) as pool:
        runs = []  # (test, core, compiled with M)
        for t in tests:
            for c in built:
                if (c["name"] not in t["skip"] and (not t["only"] or c["name"] in t["only"])
                        and set(t["needs"]) <= c["features"] and not set(t["lacks"]) & c["features"]):
                    m = uses_m(t, c, args)
                    # The ISS only models RV32I
                    runs.append(({**t, "reference": "spike"} if m and t["reference"] == "iss" else t, c, m))
        makers = {"iss": lambda m: build_iss(), "spike": find_spike, "none": lambda m: {"hash": ""}}
        refs = {k: makers[k[0]](k[1]) for k in {(t["reference"], c["has_m"]) for t, c, _ in runs}}
        jobs = {}
        for t, _, m in runs:
            jobs.setdefault((t["name"], t["reference"], m), (t, m))
        programs = dict(zip(jobs, pool.map(lambda j: compile_program(*j), jobs.values())))
        results = list(pool.map(lambda r: run_one(programs[r[0]["name"], r[0]["reference"], r[2]], r[1], refs, args, git),
                                runs))
    if not results:
        raise TestError("every selected test is skipped on this core")
    if len(tests) == 1 and (out := ROOT / results[0]["dir"] / "rtl.out").is_file():
        with open(out, errors="replace") as f:
            text = "".join(console_lines(f))
        if text:
            print(f"Output of {tests[0]['name']} on {results[0]['core']}:\n{text.rstrip()}")
    report(results, names, "+".join(args.targets), args.verbose, args.profile)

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
