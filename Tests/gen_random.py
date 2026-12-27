"""Random program generator. The same arguments always give the same program.

With csr=True the programs also use CSR instructions, and trap on purpose: illegal
instructions, misaligned accesses and jumps, ecall, ebreak. These need Spike as reference.
With wfi=True they sleep until a timer (HW/RTL/peripherals.sv) wakes them, often right after other instructions.
With irq=True two devices interrupt them all the time, at moments that depend on the timing. The handler only
uses x20 to x31, so the program itself must not notice (mrvtest.py removes the handler from the log).
With m=True they multiply and divide, often with operands that are special cases.
"""
import random

ALU = "add sub and or xor sll srl sra slt sltu".split()
ALU_IMM = "addi andi ori xori slti sltiu".split()
SHIFT_IMM = "slli srli srai".split()
LOADS = [("lb", 1), ("lbu", 1), ("lh", 2), ("lhu", 2), ("lw", 4)]
STORES = [("sb", 1), ("sh", 2), ("sw", 4)]
MULDIV = "mul mul mulh mulhsu mulhu div divu rem remu".split()
SPECIAL = [0, 0, 1, -1, -1, 2, -2**31, 2**31 - 1, 0xffff, 0x10000, -0x8000]
BRANCHES = "beq bne blt bge bltu bgeu".split()

# CSRs whose value does not depend on timing or on the implementation
CSRS = "mstatus mscratch mepc mcause mtval minstret minstreth".split()
READ_ONLY = "mhartid 0xc02 0xc82".split()   # 0xc02/0xc82 = instret/instreth
ILLEGAL = ["0x00000000", "0xffffffff", "0x02208133", "0x0220c133", "0x02109113", "0x00009167",
           "0x7c0010f3", "0x12345073"]  # M extension, bad funct3/funct7, unknown CSRs
# Not fence.i: Spike always accepts it, while MRV32 traps (tested in the directed suite)

# Records everything about the trap in registers, then skips the faulting instruction
HANDLER = """
    .align 2
handler:
    csrr x12, mcause
    csrr x13, mtval
    csrr x14, mstatus
    csrr x15, minstret
    csrr x16, mepc
    addi x16, x16, 4
    csrw mepc, x16
    mret
"""


# For irq=True. x28 = devices, x30 = state of a random number generator (xorshift). Exceptions go on to HANDLER.
# Each interrupt starts the device that caused it again. Checks mcause, mstatus and that the device was ready.
IRQ_START = """
    li x28, 0x10000000
    li x30, {seed}
    csrwi mstatus, 0
    li x31, 0x80
    csrs mstatus, x31
    li x31, 9
    sw x31, 0x44(x28)
    li x31, 30
    sw x31, 0x48(x28)
    li x31, 0x880
    csrw mie, x31               # Spike does not get this instruction
    csrsi mstatus, 8
"""
IRQ_HANDLER = """
    .align 6
irq_handler:
    csrr x20, mcause
    bgez x20, handler
    slli x21, x30, 13
    xor  x30, x30, x21
    srli x21, x30, 17
    xor  x30, x30, x21
    slli x21, x30, 5
    xor  x30, x30, x21
    andi x21, x30, {mask}
    addi x21, x21, 1
    srli x22, x30, 30           # a long pause every now and then, or the program might never get to run
    bnez x22, 1f
    addi x21, x21, 1000
1:
    andi x22, x20, 15
    li   x23, 1
    sll  x23, x23, x22
    csrr x24, mip
    and  x24, x24, x23
    beqz x24, late
    csrr x24, mstatus
    andi x24, x24, 0x88
    li   x25, 0x80
    bne  x24, x25, bad
    li   x25, 7
    beq  x22, x25, 1f
    li   x25, 11
    bne  x22, x25, bad
    sw   x21, 0x48(x28)
    mret
1:  sw   x21, 0x44(x28)
    mret
late:                           # the core sees a line one cycle late: right behind the store that serves a
    csrr x24, mepc              # device (sw .., ..(x28)), the interrupt may still come, but not later
    lw   x24, -4(x24)
    li   x25, 0xff07f
    and  x24, x24, x25
    li   x25, 0xe2023
    bne  x24, x25, bad
    mret
bad:
    li   x25, 0xbad
    sw   x25, 0x10(x28)
"""


def irq_instruction(r, reg, target):
    k = r.random()
    if k < .35: return f"{r.choice(['csrrsi', 'csrrci'])} {r.choice(['x0', reg()])}, mstatus, 8"
    if k < .55: return f"{r.choice('csrrw csrrs csrrc'.split())} {reg()}, mscratch, {reg()}"
    if k < .65: return f".word {r.choice(ILLEGAL)}"
    if k < .75:
        op, a = r.choice([x for x in LOADS + STORES if x[1] > 1])
        return f"{op} {reg()}, {r.randrange(0, 60)}(x10)"
    if k < .80: return f"la x11, {target}\n    jalr {reg()}, {r.choice([1, 2, 3])}(x11)"
    if k < .87: return "wfi"
    if k < .95:  # start a device again, maybe just when it interrupts: then the interrupt must vanish
        return f"li x31, {r.randint(1, 60)}\n    sw x31, {r.choice(['0x44', '0x48'])}(x28)"
    return r.choice(["ecall", "ebreak", "fence"])


def system_instruction(r, reg, target):
    k = r.random()
    if k < .55:
        op = r.choice("csrrw csrrs csrrc".split())
        if r.random() < .5:
            return f"{op} {reg()}, {r.choice(CSRS)}, {reg()}"
        return f"{op}i {reg()}, {r.choice(CSRS)}, {r.randint(0, 31)}"
    if k < .62: return f"csrrs {reg()}, {r.choice(READ_ONLY)}, {r.choice(['x0', reg()])}"  # a write traps
    if k < .70: return f".word {r.choice(ILLEGAL)}"
    if k < .80:
        op, a = r.choice([x for x in LOADS + STORES if x[1] > 1])
        return f"{op} {reg()}, {r.randrange(0, 60)}(x10)"
    if k < .85: return f"la x11, {target}\n    jalr {reg()}, {r.choice([1, 2, 3])}(x11)"
    if k < .90: return f"la x11, {target}\n    csrw mepc, x11\n    mret"
    return r.choice(["ecall", "ebreak", "fence"])


def generate(seed, length, csr=False, m=False, wfi=False, irq=False):
    r = random.Random(seed)
    # Few registers and a small data window, so that dependencies are frequent.
    # x10 = data pointer and x11 = jalr target are never picked as destinations.
    reg = lambda: f"x{r.randint(0, 9)}"
    out = [f"# seed={seed} length={length}", ".globl _start", "_start:"]
    if csr:
        out += ["    la x11, handler", "    csrw mtvec, x11", "    csrwi minstret, 0", "    csrwi minstreth, 0"]
    if irq:
        out += ["    la x11, irq_handler", "    csrw mtvec, x11", IRQ_START.format(seed=seed * 2654435761 % 2**32 | 1)]
    out.append("    li x10, 0x18000")  # RAM on both the RTL and Spike
    out += [f"    li x{i}, {r.getrandbits(32) - 2**31}" for i in range(1, 10)]
    loop_starts = {}
    for i in range(length):
        # Every so often, a short counted loop over the next few instructions. x17 is only
        # used here. Branches may jump into a loop: x17 <= 0 leaves it at the bottom.
        if not loop_starts and r.random() < .06:
            size = r.randint(1, 8)
            if i + size < length:
                loop_starts[i + size] = i
                out.append(f"    li x17, {r.randint(1, 6)}\nB{i}:")
        if i in loop_starts:
            out.append(f"    addi x17, x17, -1\n    bgtz x17, B{loop_starts.pop(i)}")
        target = f"L{min(length, i + r.randint(1, 5))}"  # forward only: always terminates
        if csr and r.random() < .3:
            out.append(f"L{i}:\n    {system_instruction(r, reg, target)}")
            continue
        if irq and r.random() < .25:
            out.append(f"L{i}:\n    {irq_instruction(r, reg, target)}")
            continue
        if m and r.random() < .35:
            if r.random() < .3:
                out.append(f"    li {reg()}, {r.choice(SPECIAL)}")
            out.append(f"L{i}:\n    {r.choice(MULDIV)} {reg()}, {reg()}, {reg()}")
            continue
        if wfi and r.random() < .15:
            # Sometimes the timer runs out before the wfi, or was never started
            if r.random() < .8:
                out.append(f"    li x18, 0x10000000\n    li x19, {r.choice([0, 1, 2, 3, 5, 8, 12, 20, 40, 90])}\n    sw x19, 0x40(x18)")
            out.append(f"L{i}:\n    wfi")
            continue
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
    if csr:
        out.append(HANDLER)
    if irq:  # long and short pauses between interrupts, by seed
        out.append(IRQ_HANDLER.format(mask=[15, 63, 255][seed % 3]) + HANDLER.replace("csrr x15, minstret", "nop"))
    return "\n".join(out)
