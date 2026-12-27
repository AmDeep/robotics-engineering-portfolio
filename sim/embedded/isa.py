"""Small, explicit RV32I instruction interpreter for architecture exercises.

This interprets a documented instruction subset from typed instructions; it is
not a binary decoder, complete RISC-V emulator, or substitute for QEMU/Renode.
"""

from __future__ import annotations

from dataclasses import dataclass

from .platform import SimulationError

MASK32 = 0xFFFF_FFFF


@dataclass(frozen=True)
class RV32Instruction:
    opcode: str
    rd: int = 0
    rs1: int = 0
    rs2: int = 0
    immediate: int = 0


class RV32Interpreter:
    """Execute ADD, ADDI, LUI, LW, SW, BEQ, and EBREAK in a bounded memory map."""

    def __init__(self, program: list[RV32Instruction], *,
                 memory_base: int = 0x2000_0000,
                 memory_bytes: int = 4096,
                 memory_wait_cycles: int = 2) -> None:
        if not program or memory_bytes < 4 or memory_wait_cycles < 0:
            raise SimulationError("invalid RV32 interpreter configuration")
        if memory_base < 0 or memory_base + memory_bytes > 1 << 32:
            raise SimulationError("RV32 memory map exceeds address width")
        self.program = tuple(program)
        self.memory_base = memory_base
        self.memory_bytes = memory_bytes
        self.memory_wait_cycles = memory_wait_cycles
        self.registers = [0] * 32
        self.memory: dict[int, int] = {}
        self.pc = 0
        self.steps = 0
        self.cycles = 0
        self.halted = False

    @staticmethod
    def _check_register(index: int) -> None:
        if not 0 <= index < 32:
            raise SimulationError("RV32 register index must be x0..x31")

    def _read(self, index: int) -> int:
        self._check_register(index)
        return 0 if index == 0 else self.registers[index]

    def _write(self, index: int, value: int) -> None:
        self._check_register(index)
        if index:
            self.registers[index] = value & MASK32
        self.registers[0] = 0

    @staticmethod
    def _signed(value: int, bits: int) -> int:
        if not -(1 << (bits - 1)) <= value < (1 << bits):
            raise SimulationError(f"immediate does not fit RV32 {bits}-bit field")
        value &= (1 << bits) - 1
        sign = 1 << (bits - 1)
        return value - (1 << bits) if value & sign else value

    def _memory_address(self, base: int, offset: int) -> int:
        address = (base + offset) & MASK32
        if address % 4:
            raise SimulationError("RV32 word access must be four-byte aligned")
        if not self.memory_base <= address <= self.memory_base + self.memory_bytes - 4:
            raise SimulationError("RV32 memory access is outside mapped SRAM")
        return address

    def step(self) -> None:
        if self.halted:
            return
        if self.pc % 4:
            raise SimulationError("RV32 instruction address must be aligned")
        index = self.pc // 4
        if not 0 <= index < len(self.program):
            raise SimulationError("RV32 program counter left the loaded program")
        instruction = self.program[index]
        op = instruction.opcode.upper()
        old_pc = self.pc
        self.pc += 4
        if op == "ADD":
            self._write(instruction.rd,
                        self._read(instruction.rs1) + self._read(instruction.rs2))
        elif op == "ADDI":
            immediate = self._signed(instruction.immediate, 12)
            self._write(instruction.rd, self._read(instruction.rs1) + immediate)
        elif op == "LUI":
            immediate = instruction.immediate
            if not 0 <= immediate <= 0xF_FFFF:
                raise SimulationError("LUI immediate must be an unsigned 20-bit field")
            value = immediate << 12
            if immediate & 0x8_0000:
                value |= 0xF000_0000
            self._write(instruction.rd, value)
        elif op in {"LW", "SW"}:
            offset = self._signed(instruction.immediate, 12)
            address = self._memory_address(self._read(instruction.rs1), offset)
            if op == "LW":
                self._write(instruction.rd, self.memory.get(address, 0))
            else:
                self.memory[address] = self._read(instruction.rs2)
            self.cycles += self.memory_wait_cycles
        elif op == "BEQ":
            offset = self._signed(instruction.immediate, 13)
            if offset % 2:
                raise SimulationError("BEQ target must be half-word aligned")
            if self._read(instruction.rs1) == self._read(instruction.rs2):
                target = old_pc + offset
                if target % 4:
                    raise SimulationError("RV32 branch target must be word aligned")
                self.pc = target
        elif op == "EBREAK":
            self.halted = True
        else:
            raise SimulationError(f"unsupported RV32 instruction: {op}")
        self.steps += 1
        self.cycles += 1

    def run(self, max_steps: int = 1000) -> int:
        if max_steps < 1:
            raise SimulationError("instruction budget must be positive")
        while not self.halted and self.steps < max_steps:
            self.step()
        if not self.halted:
            raise SimulationError("RV32 program exceeded its instruction budget")
        return self.steps
