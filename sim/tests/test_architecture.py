import unittest

from sim.embedded.isa import RV32Instruction, RV32Interpreter
from sim.embedded.memory_hierarchy import (
    MemoryHierarchy, SetAssociativeCache,
)
from sim.embedded.platform import SimulationError


class ArchitectureTests(unittest.TestCase):
    def test_rv32_program_executes_arithmetic_memory_and_branch(self):
        program = [
            RV32Instruction("ADDI", rd=1, rs1=0, immediate=7),
            RV32Instruction("ADDI", rd=2, rs1=0, immediate=5),
            RV32Instruction("ADD", rd=3, rs1=1, rs2=2),
            RV32Instruction("LUI", rd=4, immediate=0x20000),
            RV32Instruction("SW", rs1=4, rs2=3, immediate=0),
            RV32Instruction("LW", rd=5, rs1=4, immediate=0),
            RV32Instruction("BEQ", rs1=5, rs2=3, immediate=8),
            RV32Instruction("ADDI", rd=6, rs1=0, immediate=1),
            RV32Instruction("EBREAK"),
        ]
        machine = RV32Interpreter(program, memory_wait_cycles=2)
        self.assertEqual(machine.run(), 8)
        self.assertEqual(machine.registers[3], 12)
        self.assertEqual(machine.registers[5], 12)
        self.assertEqual(machine.registers[6], 0)
        self.assertEqual(machine.registers[0], 0)
        self.assertEqual(machine.cycles, 12)

    def test_rv32_wraparound_faults_and_instruction_budget(self):
        wrap = RV32Interpreter([
            RV32Instruction("ADDI", rd=1, rs1=0, immediate=-1),
            RV32Instruction("ADDI", rd=2, rs1=1, immediate=1),
            RV32Instruction("EBREAK"),
        ])
        wrap.run()
        self.assertEqual(wrap.registers[1], 0xFFFF_FFFF)
        self.assertEqual(wrap.registers[2], 0)

        bad_memory = RV32Interpreter([
            RV32Instruction("LUI", rd=1, immediate=0x20000),
            RV32Instruction("ADDI", rd=1, rs1=1, immediate=1),
            RV32Instruction("LW", rd=2, rs1=1),
        ])
        with self.assertRaises(SimulationError):
            bad_memory.run()
        loop = RV32Interpreter([RV32Instruction("BEQ", rs1=0, rs2=0)])
        with self.assertRaises(SimulationError):
            loop.run(max_steps=3)

    def test_two_level_cache_latency_hits_and_evictions(self):
        l1 = SetAssociativeCache(32, 2, 1, hit_cycles=1, miss_cycles=3)
        l2 = SetAssociativeCache(64, 4, 2, hit_cycles=12, miss_cycles=30)
        memory = MemoryHierarchy(l1, l2, backing_memory_cycles=80)
        self.assertEqual(
            [memory.read(address) for address in (0, 0, 32, 64, 64)],
            [113, 1, 15, 113, 1],
        )
        self.assertEqual(l1.hits, 2)
        self.assertEqual(l1.misses, 3)
        self.assertEqual(l1.evictions, 1)
        self.assertEqual(l2.hits, 1)
        self.assertEqual(memory.backing_memory_accesses, 2)

    def test_cache_rejects_invalid_addresses_and_geometry(self):
        cache = SetAssociativeCache(16, 2, 1, 1, 4)
        with self.assertRaises(SimulationError):
            cache.access(-1)
        with self.assertRaises(SimulationError):
            SetAssociativeCache(12, 2, 1, 1, 4)


if __name__ == "__main__":
    unittest.main()
