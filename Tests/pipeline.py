#!/usr/bin/env python3
"""Shows how instructions move through the pipeline, from the trace that mrv_tb.sv writes with +PIPE.

Used by `make pipeline`. convert() writes the whole run for the Konata viewer (https://github.com/shioyadan/Konata),
a page to slide through it in a browser, a picture (SVG) of a part of it, and returns the same part as text.

The trace has one line per cycle: what is in each stage, and the signals that say what moves. Following
those gives every instruction its own row. The next line then has to agree, or the trace is refused.
"""
import html, json, re, subprocess
from pathlib import Path

# Letter, name, fill and letter colour in the picture. The fills stay apart for colour-blind readers in this order
STAGES = {"IF": ("F", "fetch", "#257de0", "#ffffff"), "ID": ("D", "decode", "#f47230", "#191919"),
          "EX": ("X", "execute", "#00b894", "#191919"), "MEM": ("M", "memory", "#f2a600", "#191919"),
          "WAIT": ("", "stages for load data", "#ee7fac", "#191919"), "WB": ("W", "write back", "#008a17", "#ffffff")}
DARK = dict(zip(STAGES, ("#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23")))
MISS = "#d00000"                       # line under a stage that waits because of a cache miss
LETTERS = {"IF": "F", "ID": "D", "EX": "X", "MEM": "M", "WB": "W"}


class Instr:
    def __init__(self, pc):
        self.pc, self.stages, self.end, self.flushed = pc, [], None, False   # stages: (name, first cycle)
        self.fetch_miss = self.load_miss = False

    def enter(self, stage, cycle):
        self.stages.append((stage, cycle))

    def missed(self, stage):
        """Did a cache miss make it wait in this stage? Loads wait for their data in the last stage before WB."""
        if stage == "IF":
            return self.fetch_miss
        return self.load_miss and stage == max((s for s, _ in self.stages if re.fullmatch(r"M\d+", s)), default=None)


def follow(path):
    """Read the trace. Returns the instructions in fetch order, and the first cycle of a timed region, if any."""
    instrs, fetching = [], []
    where = None                       # stage name -> instruction or None
    region_start = None
    accessing = None                   # the last instruction that sent a request to the data memory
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

            stall, load_stall, load_wait, redirect, refetch, deliver, trap, access, fetch_miss, load_miss, drop = (c == "1" for c in moves.strip())
            now = dict(where)
            # A cache looks up the last request that it accepted before this cycle
            if fetch_miss:
                instrs[-1].fetch_miss = True
            if load_miss:
                accessing.load_miss = True
            if access:
                accessing = now["MEM"]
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
                where["MEM"] = None if redirect or drop else now["EX"]
                where["EX"] = None if redirect or load_stall else now["ID"]
            if redirect:
                where["ID"] = None
            elif not stall and not load_stall:
                where["ID"] = fetching.pop(0) if deliver else None
            gone = fetching if refetch else []
            if drop:
                gone = [*gone, now["EX"]]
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
        misses = [name for name, m in (("fetch", i.fetch_miss), ("load", i.load_miss)) if m]
        if misses:
            events.append((start, n, f"L\t{n}\t1\tcache miss: {', '.join(misses)}"))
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
            cells += LETTERS.get(stage, stage[1:]) + ("!" if i.missed(stage) else ".") * (b - a - 1)
        out.append(f"{i.pc:08x}  {text.get(i.pc, '?'):<{width}}  {cells}{'x' if i.flushed else ''}".rstrip())
    out.append("F fetch, D decode, X execute, M memory, 1 2 waiting for load data, W write back; "
               ". waits there, ! waits there after a cache miss, x thrown away")
    return "\n".join(out)


def picture(path, instrs, text, first, count, title):
    """The same part as diagram(), as an SVG file. Pale means that the instruction waits in that stage."""
    rows = instrs[first:first + count]
    if not rows:
        return
    start = rows[0].stages[0][1]
    last = max(i.end or i.stages[-1][1] + 1 for i in rows)
    cell = 16 if last - start <= 150 else 10 if last - start <= 400 else 6
    height, top = 20, 84
    left = 90 + 7 * max(len(text.get(i.pc, "?")) for i in rows)
    right, bottom = left + cell * (last - start), top + height * len(rows)
    width = max(right + 40, 900)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{bottom + 16}" font-size="12" '
           'font-family="system-ui, sans-serif" fill="#191919">',
           f'<rect width="{width}" height="{bottom + 16}" fill="#ffffff"/>',
           f'<text x="12" y="22" font-size="15" font-weight="600">{html.escape(title)}</text>']
    x = 12
    for letter, name, fill, _ in STAGES.values():
        out.append(f'<rect x="{x}" y="34" width="12" height="12" rx="2" fill="{fill}"/>'
                   f'<text x="{x + 17}" y="44" fill="#666666">{name}</text>')
        x += 32 + 6.6 * len(name)
    out.append(f'<text x="{x}" y="44" fill="#666666">pale = waits there, × = thrown away</text>')
    out.append(f'<rect x="{x + 232}" y="43" width="12" height="3" fill="{MISS}"/>'
               f'<text x="{x + 249}" y="44" fill="#666666">cache miss</text>')
    for c in range(0, last - start + 1, 5):
        at = left + cell * c
        out.append(f'<line x1="{at}" y1="{top - 4}" x2="{at}" y2="{bottom}" stroke="#e6e6e6"/>')
        if c % 10 == 0:
            out.append(f'<text x="{at}" y="{top - 9}" fill="#666666" text-anchor="middle">{start + c}</text>')
    out.append(f'<text x="{left - 24}" y="{top - 9}" fill="#666666" text-anchor="end">cycle</text>')
    for n, i in enumerate(rows):
        y, end = top + height * n, i.end or i.stages[-1][1] + 1
        ink = "#8c8c8c" if i.flushed else "#191919"
        out.append(f'<text x="12" y="{y + 14}" font-family="monospace" fill="{ink}" xml:space="preserve">'
                   f'{i.pc:05x}  {html.escape(text.get(i.pc, "?"))}</text>')
        out.append(f'<g opacity="{0.45 if i.flushed else 1}">')
        for (stage, a), b in zip(i.stages, [c for _, c in i.stages[1:]] + [end]):
            letter, name, fill, on_fill = STAGES.get(stage, STAGES["WAIT"])
            letter = letter or stage[1:]
            x = left + cell * (a - start)
            out.append(f'<g><title>{html.escape(text.get(i.pc, "?"))}\n{name}: cycle {a}'
                       f'{f" to {b - 1}" if b - a > 1 else ""}{", cache miss" if i.missed(stage) else ""}{", then thrown away" if i.flushed and b == end else ""}</title>')
            if b - a > 1:
                out.append(f'<rect x="{x + cell - 1}" y="{y + 2}" width="{cell * (b - a - 1)}" height="{height - 4}" fill="{fill}" opacity="0.3"/>')
            out.append(f'<rect x="{x + 1}" y="{y + 2}" width="{cell - 2}" height="{height - 4}" rx="2" fill="{fill}"/>')
            if cell >= 10:
                out.append(f'<text x="{x + cell / 2}" y="{y + 14}" font-size="11" text-anchor="middle" fill="{on_fill}">{letter}</text>')
            if i.missed(stage):
                out.append(f'<rect x="{x + 1}" y="{y + height - 4}" width="{cell * (b - a) - 2}" height="3" fill="{MISS}"/>')
            out.append('</g>')
        out.append('</g>')
        if i.flushed:
            out.append(f'<text x="{left + cell * (end - start) + 4}" y="{y + 14}" fill="#666666">×</text>')
    out.append("</svg>")
    path.write_text("\n".join(out) + "\n")


def write_page(path, instrs, text, first, title):
    """The whole run in one HTML file, which draws only what is visible."""
    names = ["IF", "ID", "EX", "MEM", *sorted({s for i in instrs for s, _ in i.stages if re.fullmatch(r"M\d+", s)}), "WB"]
    stages = []
    for s in names:
        letter, name, fill, on_fill = STAGES.get(s, STAGES["WAIT"])
        stages.append([letter or s[1:], name if letter else f"load data {s[1:]}", fill, DARK.get(s, DARK["WAIT"]), on_fill])
    rows = []
    for i in instrs:
        end = i.end or i.stages[-1][1] + 1
        row = [i.pc, i.stages[0][1], i.flushed + 2 * i.fetch_miss + 4 * i.load_miss]
        for (stage, a), b in zip(i.stages, [c for _, c in i.stages[1:]] + [end]):
            row += [names.index(stage), b - a]
        rows.append(row)
    data = json.dumps({"title": title, "stages": stages, "text": {i.pc: text.get(i.pc, "?") for i in instrs},
                       "rows": rows, "first": first}, separators=(",", ":")).replace("</", "<\\/")
    template = Path(__file__).with_name("pipeline_view.html").read_text()
    path.write_text(template.replace("/*DATA*/null", data))


def convert(trace, elf, konata, svg, page, title, first=None, count=40):
    instrs, region_start = follow(trace)
    text = disassemble(elf)
    write_konata(konata, instrs, text)
    if first is None:                  # the timed part of a benchmark, or the beginning
        first = next((n for n, i in enumerate(instrs) if region_start and i.stages[0][1] >= region_start), 0)
    if instrs:
        write_page(page, instrs, text, min(first, len(instrs) - 1), title)
    picture(svg, instrs, text, first, count, title)
    return diagram(instrs, text, first, count), len(instrs)
