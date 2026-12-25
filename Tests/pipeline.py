#!/usr/bin/env python3
"""Shows how instructions move through the pipeline, from the trace that mrv_tb.sv writes with +PIPE.

Used by `make pipeline`. convert() writes a file for the Konata viewer (https://github.com/shioyadan/Konata)
and returns a text diagram of a part of it.

The trace has one line per cycle: what is in each stage, and the signals that say what moves. Following
those gives every instruction its own row. The next line then has to agree, or the trace is refused.
"""
import re, subprocess

LETTERS = {"IF": "F", "ID": "D", "EX": "X", "MEM": "M", "WB": "W"}


class Instr:
    def __init__(self, pc):
        self.pc, self.stages, self.end, self.flushed = pc, [], None, False   # stages: (name, first cycle)

    def enter(self, stage, cycle):
        self.stages.append((stage, cycle))


def follow(path):
    """Read the trace. Returns the instructions in fetch order, and the first cycle of a timed region, if any."""
    instrs, fetching = [], []
    where = None                       # stage name -> instruction or None
    region_start = None
    with open(path) as f:
        for line in f:
            if not line.endswith("\n"):
                break                  # the simulation ended while writing the last line
            cycle, region, request, stages, moves = line.split("|")
            cycle = int(cycle)
            if region_start is None and int(region):
                region_start = cycle
            seen = {}
            for name, cell in zip(("ID", "EX", "MEM"), stages.split()):
                seen[name] = None if cell == "-" else int(cell, 16)
            later = stages.split()[3:]                     # M1, M2, ..., WB
            names = [f"M{k}" for k in range(1, len(later))] + ["WB"]
            seen.update((n, None if c == "-" else int(c, 16)) for n, c in zip(names, later))
            if where is None:
                where = dict.fromkeys(seen)
            for name, pc in seen.items():
                if (where[name].pc if where[name] else None) != pc:
                    raise ValueError(f"cycle {cycle}: {name} has {pc}, expected {where[name] and hex(where[name].pc)}")

            stall, load_stall, load_wait, redirect, refetch, deliver, trap = (c == "1" for c in moves.strip())
            now = dict(where)
            trapped = now["MEM"] if trap and redirect else None   # does not complete
            # From the last stage to the first
            if now["WB"]:
                now["WB"].end = cycle + 1
            where["WB"] = None
            if not load_wait:
                chain = ["MEM", *names]
                for before, after in reversed(list(zip(chain, chain[1:]))):
                    where[after] = now[before] if before != "MEM" or not (stall or trapped) else None
            if not stall:
                where["MEM"] = None if redirect else now["EX"]
                where["EX"] = None if redirect or load_stall else now["ID"]
            if redirect:
                where["ID"] = None
            elif not stall and not load_stall:
                where["ID"] = fetching.pop(0) if deliver else None
            gone = fetching if refetch else []
            if redirect:
                gone = [*gone, now["EX"], now["ID"], trapped]
            for i in gone:
                if i:
                    i.end, i.flushed = cycle + 1, True
            if refetch:
                fetching = []
            if request.strip() != "-":
                i = Instr(int(request, 16))
                i.enter("IF", cycle)
                instrs.append(i)
                fetching.append(i)
            for name, i in where.items():
                if i and i.stages[-1][0] != name:
                    i.enter(name, cycle + 1)
    return instrs, region_start


def disassemble(elf):
    text = {}
    r = subprocess.run(["riscv64-unknown-elf-objdump", "-d", "-M", "numeric", str(elf)], capture_output=True, text=True)
    for line in r.stdout.splitlines():
        if m := re.match(r"\s*([0-9a-f]+):\t[0-9a-f ]+\t(.*)", line):
            text[int(m[1], 16)] = re.sub(r"\s+", " ", m[2].split("#")[0]).strip()
    return text


def write_konata(path, instrs, text):
    events = []                        # (cycle, order, line)
    retired = 0
    for n, i in enumerate(instrs):
        start = i.stages[0][1]
        events.append((start, n, f"I\t{n}\t{n}\t0"))
        events.append((start, n, f"L\t{n}\t0\t{i.pc:08x}: {text.get(i.pc, '?')}"))
        events += [(cycle, n, f"S\t{n}\t0\t{stage}") for stage, cycle in i.stages]
        if i.end is not None:
            events.append((i.end, n, f"R\t{n}\t{retired}\t{int(i.flushed)}"))
            retired += not i.flushed
    events.sort(key=lambda e: e[:2])
    with open(path, "w") as f:
        f.write("Kanata\t0004\n")
        now = None
        for cycle, _, line in events:
            if now is None:
                f.write(f"C=\t{cycle}\n")
            elif cycle != now:
                f.write(f"C\t{cycle - now}\n")
            now = cycle
            f.write(line + "\n")


def diagram(instrs, text, first, count):
    rows = instrs[first:first + count]
    if not rows:
        return "no instructions there"
    start = rows[0].stages[0][1]
    width = max(len(text.get(i.pc, "?")) for i in rows)
    last = max(i.end or i.stages[-1][1] + 1 for i in rows)
    out = [f"cycle {start}, one column per cycle",
           " " * (width + 12) + "".join(f"{c:<10}" for c in range(0, last - start, 10)).rstrip()]
    for i in rows:
        end = i.end or i.stages[-1][1] + 1
        cells = " " * (i.stages[0][1] - start)
        for (stage, a), b in zip(i.stages, [c for _, c in i.stages[1:]] + [end]):
            cells += LETTERS.get(stage, stage[1:]) + "." * (b - a - 1)
        out.append(f"{i.pc:08x}  {text.get(i.pc, '?'):<{width}}  {cells}{'x' if i.flushed else ''}".rstrip())
    out.append("F fetch, D decode, X execute, M memory, 1 2 waiting for load data, W write back; "
               ". waits there, x thrown away")
    return "\n".join(out)


def convert(trace, elf, konata, first=None, count=40):
    instrs, region_start = follow(trace)
    text = disassemble(elf)
    write_konata(konata, instrs, text)
    if first is None:                  # the timed part of a benchmark, or the beginning
        first = next((n for n, i in enumerate(instrs) if region_start and i.stages[0][1] >= region_start), 0)
    return diagram(instrs, text, first, count), len(instrs)
