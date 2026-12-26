#!/usr/bin/env python3
"""Expose the registers of a netlist, so gate_tb.sv can compare them with the RTL.

usage: add_probes.py NETLIST OUT_NETLIST OUT_INCLUDE

Synthesis names each flip-flop and latch after its RTL register, e.g. `fetch.buffer[3][19]$_DFFE_PP_`.
The netlist gets an output `probe` with one bit per register, and the include file lists the
same bits of the RTL. State machines are left out, because synthesis re-encodes them. It may do
the same to the ALU operation.
"""
import re, sys

netlist, out, include = sys.argv[1:]
text = open(netlist).read()
rtl, gates = [], []
leave_out = r"\bstate(\[\d+\])?$" + (r"|^aluop_ex\[\d+\]$" if re.search(r"\\aluop_ex\[[4-9]\]\$", text) else "")
for name, pins in re.findall(r"^\s*sky130_fd_sc_hd__(?:\w*df|dlrt|dlxt)\w+\s+\\(\S+)\s*\((.*?)\);", text, re.M | re.S):
    name = name.split("$")[0]
    if re.search(leave_out, name):
        continue
    if m := re.fullmatch(r"((?:gen_rf\.)?mrv_rf)\.registers\[(\d+)\]", name):  # declared as [0:30], so entry 0 is on top
        n = int(m[2])
        name = f"{m[1]}.registers[{30 - n // 32}][{n % 32}]"
    elif m := re.fullmatch(r"(fetch\.(?:wantq|readyq))\[(\d)\]", name):  # declared as [0:7], same thing
        name = f"{m[1]}[{7 - int(m[2])}]"
    elif m := re.fullmatch(r"(fetch\.(?:btb\.gen_table\.)?targets\[\d+\])\[(\d+)\]", name):  # declared as [..:2], named from 0
        name = f"{m[1]}[{int(m[2]) + 2}]"
    elif m := re.fullmatch(r"(gen_m\.mul\.saved)\[(\d+)\]", name):  # 8 rows of 64 bits, numbered in one go
        name = f"{m[1]}[{int(m[2]) // 64}][{int(m[2]) % 64}]"
    elif m := re.fullmatch(r"(mw_result|mw_pc|mw_rd|mw_size)\[(\d+)\]", name):  # one entry per stage from M1 on, numbered in one go
        width = {"mw_rd": 5, "mw_size": 4}.get(m[1], 32)
        name = f"{m[1]}[{int(m[2]) // width + 1}][{int(m[2]) % width}]"
    elif m := re.fullmatch(r"gen_rf_latch\.rf\.gen_reg\[(\d+)\]\.bits\.gen_bit\[(\d+)\]\.latch", name):  # library cells
        name = f"gen_rf_latch.rf.registers[{m[1]}][{m[2]}]"
    elif m := re.fullmatch(r"(fetch\.btb\.gen_table)\.gen_latch\.gen_entry(\[\d+\])\.bits\.gen_bit\[(\d+)\]\.latch", name):
        name = f"{m[1]}.targets{m[2]}[{int(m[3]) + 2}]"
    rtl.append("rtl." + name)
    gates.append(re.search(r"\.Q\s*\((.*?)\)\s*(?:,|$)", pins, re.S)[1].strip() + " ")

n = len(rtl)
text = re.sub(r"(module mrv32_core\s*\()", rf"\1probe, ", text, count=1)
text = re.sub(r"(module mrv32_core\s*\(.*?\);)", lambda m: f"{m[1]}\n output [{n - 1}:0] probe;\n assign probe = {{" +
              ",\n  ".join(gates) + "};\n", text, count=1, flags=re.S)
open(out, "w").write(text)
with open(include, "w") as f:
    f.write(f"localparam integer PROBES = {n};\nwire [PROBES-1:0] rtl_probe = {{{', '.join(rtl)}}};\n")
print(f"comparing {n} registers")
