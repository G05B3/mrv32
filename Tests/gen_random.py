"""Random RV32I program generator. The same seed and length always give the same program."""
import random

ALU = "add sub and or xor sll srl sra slt sltu".split()
ALU_IMM = "addi andi ori xori slti sltiu".split()
SHIFT_IMM = "slli srli srai".split()
LOADS = [("lb", 1), ("lbu", 1), ("lh", 2), ("lhu", 2), ("lw", 4)]
STORES = [("sb", 1), ("sh", 2), ("sw", 4)]
BRANCHES = "beq bne blt bge bltu bgeu".split()


def generate(seed, length):
    r = random.Random(seed)
    # Few registers and a small data window, so that dependencies are frequent.
    # x10 = data pointer and x11 = jalr target are never picked as destinations.
    reg = lambda: f"x{r.randint(0, 9)}"
    out = [f"# seed={seed} length={length}", ".globl _start", "_start:", "    li x10, 0x8000"]
    out += [f"    li x{i}, {r.getrandbits(32) - 2**31}" for i in range(1, 10)]
    for i in range(length):
        target = f"L{min(length, i + r.randint(1, 5))}"  # forward only: always terminates
        k = r.random()
        if k < .30:   ins = f"{r.choice(ALU)} {reg()}, {reg()}, {reg()}"
        elif k < .50: ins = f"{r.choice(ALU_IMM)} {reg()}, {reg()}, {r.randint(-2048, 2047)}"
        elif k < .56: ins = f"{r.choice(SHIFT_IMM)} {reg()}, {reg()}, {r.randint(0, 31)}"
        elif k < .60: ins = f"{r.choice(['lui', 'auipc'])} {reg()}, {r.getrandbits(20)}"
        elif k < .75: op, a = r.choice(LOADS); ins = f"{op} {reg()}, {r.randrange(0, 64, a)}(x10)"
        elif k < .85: op, a = r.choice(STORES); ins = f"{op} {reg()}, {r.randrange(0, 64, a)}(x10)"
        elif k < .96: ins = f"{r.choice(BRANCHES)} {reg()}, {reg()}, {target}"
        elif k < .98: ins = f"jal {reg()}, {target}"
        else:         ins = f"la x11, {target}\n    jalr {reg()}, 0(x11)"
        out.append(f"L{i}:\n    {ins}")
    out += [f"L{length}:", "end:", "    j end", ""]
    return "\n".join(out)
