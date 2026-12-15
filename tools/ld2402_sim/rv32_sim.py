"""Instruction-level RV32IM simulator for the driver test harness.

harness.cpp is compiled with the ESP32-C6 compiler family for plain RV32IM (the
same instructions the ESP32-C6 runs; its "compressed" forms are only a shorter way
of storing them). This file runs that machine code one instruction at a time, so
the driver can be checked against a model of the radar without a board.

What the counts mean: instructions, loads, taken jumps, multiplies and divides are
exact for this compiler output. The time in microseconds is an ESTIMATE made from
them with the cost model in `estimate_cycles`.
"""

from pathlib import Path

MASK = 0xFFFFFFFF
BASE = 0x10000
MEMORY_BYTES = 0x40000
RETURN_ADDRESS = 0xFFFFFFF0
CPU_HZ = 160_000_000

# cost model, in processor clock cycles
CYCLES_BASE = 1          # every instruction
CYCLES_LOAD = 1          # extra for reading memory
CYCLES_TAKEN = 2         # extra for a jump or a branch that is taken
CYCLES_MULTIPLY = 1      # extra for a multiply
CYCLES_DIVIDE = 34       # extra for a divide or remainder
SAFETY_FACTOR = 1.5      # code runs from flash through a cache, interrupts happen, the model is not exact

(LUI, AUIPC, JAL, JALR, BEQ, BNE, BLT, BGE, BLTU, BGEU, LB, LH, LW, LBU, LHU, SB, SH, SW,
 ADDI, SLTI, SLTIU, XORI, ORI, ANDI, SLLI, SRLI, SRAI,
 ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND,
 MUL, MULH, MULHSU, MULHU, DIV, DIVU, REM, REMU) = range(45)


def signed(value):
    return value - 0x100000000 if value & 0x80000000 else value


def sign_extend(value, bits):
    return value - (1 << bits) if value & (1 << (bits - 1)) else value


def decode(word):
    opcode = word & 0x7F
    rd = (word >> 7) & 31
    funct3 = (word >> 12) & 7
    rs1 = (word >> 15) & 31
    rs2 = (word >> 20) & 31
    funct7 = word >> 25
    if opcode == 0x37:
        return (LUI, rd, 0, 0, word & 0xFFFFF000)
    if opcode == 0x17:
        return (AUIPC, rd, 0, 0, word & 0xFFFFF000)
    if opcode == 0x6F:
        offset = ((word >> 31) << 20) | (((word >> 12) & 0xFF) << 12) | (((word >> 20) & 1) << 11) | (((word >> 21) & 0x3FF) << 1)
        return (JAL, rd, 0, 0, sign_extend(offset, 21))
    if opcode == 0x67:
        return (JALR, rd, rs1, 0, sign_extend(word >> 20, 12))
    if opcode == 0x63:
        offset = ((word >> 31) << 12) | (((word >> 7) & 1) << 11) | (((word >> 25) & 0x3F) << 5) | (((word >> 8) & 0xF) << 1)
        kind = {0: BEQ, 1: BNE, 4: BLT, 5: BGE, 6: BLTU, 7: BGEU}[funct3]
        return (kind, 0, rs1, rs2, sign_extend(offset, 13))
    if opcode == 0x03:
        kind = {0: LB, 1: LH, 2: LW, 4: LBU, 5: LHU}[funct3]
        return (kind, rd, rs1, 0, sign_extend(word >> 20, 12))
    if opcode == 0x23:
        kind = {0: SB, 1: SH, 2: SW}[funct3]
        return (kind, 0, rs1, rs2, sign_extend(((word >> 25) << 5) | ((word >> 7) & 31), 12))
    if opcode == 0x13:
        immediate = sign_extend(word >> 20, 12)
        if funct3 == 1:
            return (SLLI, rd, rs1, 0, rs2)
        if funct3 == 5:
            return (SRAI if funct7 & 0x20 else SRLI, rd, rs1, 0, rs2)
        kind = {0: ADDI, 2: SLTI, 3: SLTIU, 4: XORI, 6: ORI, 7: ANDI}[funct3]
        return (kind, rd, rs1, 0, immediate)
    if opcode == 0x33:
        if funct7 == 1:
            kind = (MUL, MULH, MULHSU, MULHU, DIV, DIVU, REM, REMU)[funct3]
        elif funct7 == 0x20:
            kind = {0: SUB, 5: SRA}[funct3]
        else:
            kind = (ADD, SLL, SLT, SLTU, XOR, SRL, OR, AND)[funct3]
        return (kind, rd, rs1, rs2, 0)
    raise ValueError(f"instruction not supported: {word:#010x}")


class Machine:
    def __init__(self, folder):
        folder = Path(folder)
        self.memory = bytearray(MEMORY_BYTES)
        image = (folder / "harness.bin").read_bytes()
        self.memory[0:len(image)] = image
        self.symbols = {}
        for line in (folder / "harness.sym").read_text().splitlines():
            parts = line.split()
            if len(parts) == 3:
                self.symbols[parts[2]] = int(parts[0], 16)
        self.decoded = {}
        self.counts = {"instructions": 0, "loads": 0, "taken": 0, "multiplies": 0, "divides": 0}

    # ---- memory helpers for the tests --------------------------------------------
    def address(self, name):
        return self.symbols[name]

    def read_bytes(self, name, length, offset=0):
        start = self.symbols[name] - BASE + offset
        return bytes(self.memory[start:start + length])

    def write_bytes(self, name, data, offset=0):
        start = self.symbols[name] - BASE + offset
        self.memory[start:start + len(data)] = data

    def read_words(self, name, count):
        raw = self.read_bytes(name, 4 * count)
        return [int.from_bytes(raw[4 * i:4 * i + 4], "little") for i in range(count)]

    # ---- run one function ----------------------------------------------------------
    def call(self, name, *arguments, limit=20_000_000):
        memory = self.memory
        decoded = self.decoded
        x = [0] * 32
        x[1] = RETURN_ADDRESS
        x[2] = BASE + MEMORY_BYTES - 16
        for index, argument in enumerate(arguments):
            x[10 + index] = argument & MASK
        pc = self.symbols[name]
        instructions = loads = taken = multiplies = divides = 0

        while pc != RETURN_ADDRESS:
            entry = decoded.get(pc)
            if entry is None:
                offset = pc - BASE
                entry = decode(int.from_bytes(memory[offset:offset + 4], "little"))
                decoded[pc] = entry
            kind, rd, rs1, rs2, immediate = entry
            instructions += 1
            if instructions > limit:
                raise RuntimeError(f"{name} did not finish")
            next_pc = pc + 4
            result = None

            if kind == ADDI:
                result = (x[rs1] + immediate) & MASK
            elif kind == ADD:
                result = (x[rs1] + x[rs2]) & MASK
            elif kind == LBU:
                result = memory[((x[rs1] + immediate) & MASK) - BASE]
                loads += 1
            elif kind == LW:
                at = ((x[rs1] + immediate) & MASK) - BASE
                result = memory[at] | (memory[at + 1] << 8) | (memory[at + 2] << 16) | (memory[at + 3] << 24)
                loads += 1
            elif kind == SW:
                at = ((x[rs1] + immediate) & MASK) - BASE
                value = x[rs2]
                memory[at] = value & 0xFF
                memory[at + 1] = (value >> 8) & 0xFF
                memory[at + 2] = (value >> 16) & 0xFF
                memory[at + 3] = value >> 24
            elif kind == SB:
                memory[((x[rs1] + immediate) & MASK) - BASE] = x[rs2] & 0xFF
            elif kind == BNE:
                if x[rs1] != x[rs2]:
                    next_pc = pc + immediate
                    taken += 1
            elif kind == BEQ:
                if x[rs1] == x[rs2]:
                    next_pc = pc + immediate
                    taken += 1
            elif kind == BLTU:
                if x[rs1] < x[rs2]:
                    next_pc = pc + immediate
                    taken += 1
            elif kind == BGEU:
                if x[rs1] >= x[rs2]:
                    next_pc = pc + immediate
                    taken += 1
            elif kind == BLT:
                if signed(x[rs1]) < signed(x[rs2]):
                    next_pc = pc + immediate
                    taken += 1
            elif kind == BGE:
                if signed(x[rs1]) >= signed(x[rs2]):
                    next_pc = pc + immediate
                    taken += 1
            elif kind == ANDI:
                result = x[rs1] & (immediate & MASK)
            elif kind == SLLI:
                result = (x[rs1] << immediate) & MASK
            elif kind == SRLI:
                result = x[rs1] >> immediate
            elif kind == SRAI:
                result = (signed(x[rs1]) >> immediate) & MASK
            elif kind == MUL:
                result = (x[rs1] * x[rs2]) & MASK
                multiplies += 1
            elif kind == DIVU:
                result = MASK if x[rs2] == 0 else x[rs1] // x[rs2]
                divides += 1
            elif kind == REMU:
                result = x[rs1] if x[rs2] == 0 else x[rs1] % x[rs2]
                divides += 1
            elif kind == DIV:
                dividend, divisor = signed(x[rs1]), signed(x[rs2])
                if divisor == 0:
                    result = MASK
                else:
                    quotient = abs(dividend) // abs(divisor)
                    result = (-quotient if (dividend < 0) != (divisor < 0) else quotient) & MASK
                divides += 1
            elif kind == REM:
                dividend, divisor = signed(x[rs1]), signed(x[rs2])
                if divisor == 0:
                    result = x[rs1]
                else:
                    remainder = abs(dividend) % abs(divisor)
                    result = (-remainder if dividend < 0 else remainder) & MASK
                divides += 1
            elif kind == SUB:
                result = (x[rs1] - x[rs2]) & MASK
            elif kind == OR:
                result = x[rs1] | x[rs2]
            elif kind == AND:
                result = x[rs1] & x[rs2]
            elif kind == XOR:
                result = x[rs1] ^ x[rs2]
            elif kind == SLL:
                result = (x[rs1] << (x[rs2] & 31)) & MASK
            elif kind == SRL:
                result = x[rs1] >> (x[rs2] & 31)
            elif kind == SRA:
                result = (signed(x[rs1]) >> (x[rs2] & 31)) & MASK
            elif kind == SLTU:
                result = 1 if x[rs1] < x[rs2] else 0
            elif kind == SLT:
                result = 1 if signed(x[rs1]) < signed(x[rs2]) else 0
            elif kind == SLTIU:
                result = 1 if x[rs1] < (immediate & MASK) else 0
            elif kind == SLTI:
                result = 1 if signed(x[rs1]) < immediate else 0
            elif kind == XORI:
                result = x[rs1] ^ (immediate & MASK)
            elif kind == ORI:
                result = x[rs1] | (immediate & MASK)
            elif kind == LUI:
                result = immediate
            elif kind == AUIPC:
                result = (pc + immediate) & MASK
            elif kind == JAL:
                result = next_pc
                next_pc = (pc + immediate) & MASK
                taken += 1
            elif kind == JALR:
                result = next_pc
                next_pc = (x[rs1] + immediate) & MASK & ~1
                taken += 1
            elif kind == LHU:
                at = ((x[rs1] + immediate) & MASK) - BASE
                result = memory[at] | (memory[at + 1] << 8)
                loads += 1
            elif kind == LB:
                result = sign_extend(memory[((x[rs1] + immediate) & MASK) - BASE], 8) & MASK
                loads += 1
            elif kind == LH:
                at = ((x[rs1] + immediate) & MASK) - BASE
                result = sign_extend(memory[at] | (memory[at + 1] << 8), 16) & MASK
                loads += 1
            elif kind == SH:
                at = ((x[rs1] + immediate) & MASK) - BASE
                memory[at] = x[rs2] & 0xFF
                memory[at + 1] = (x[rs2] >> 8) & 0xFF
            elif kind == MULHU:
                result = (x[rs1] * x[rs2]) >> 32
                multiplies += 1
            elif kind == MULH:
                result = ((signed(x[rs1]) * signed(x[rs2])) >> 32) & MASK
                multiplies += 1
            elif kind == MULHSU:
                result = ((signed(x[rs1]) * x[rs2]) >> 32) & MASK
                multiplies += 1
            else:
                raise ValueError(kind)

            if result is not None and rd:
                x[rd] = result
            pc = next_pc

        self.counts = {
            "instructions": instructions,
            "loads": loads,
            "taken": taken,
            "multiplies": multiplies,
            "divides": divides,
        }
        return x[10]


def estimate_cycles(counts):
    return (counts["instructions"] * CYCLES_BASE + counts["loads"] * CYCLES_LOAD + counts["taken"] * CYCLES_TAKEN
            + counts["multiplies"] * CYCLES_MULTIPLY + counts["divides"] * CYCLES_DIVIDE)


def estimate_microseconds(counts):
    return estimate_cycles(counts) * SAFETY_FACTOR / CPU_HZ * 1e6
