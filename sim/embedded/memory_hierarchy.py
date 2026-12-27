"""Deterministic set-associative cache and latency model."""

from __future__ import annotations

from dataclasses import dataclass

from .platform import SimulationError


@dataclass
class _Line:
    tag: int
    last_used: int


class SetAssociativeCache:
    """LRU cache model; address mapping uses line, set, and tag fields."""

    def __init__(self, line_bytes: int, set_count: int, ways: int,
                 hit_cycles: int, miss_cycles: int) -> None:
        if (line_bytes < 1 or line_bytes & (line_bytes - 1) or
                min(set_count, ways) < 1 or min(hit_cycles, miss_cycles) < 0):
            raise SimulationError("invalid cache geometry or timing")
        self.line_bytes = line_bytes
        self.set_count = set_count
        self.ways = ways
        self.hit_cycles = hit_cycles
        self.miss_cycles = miss_cycles
        self._sets: list[list[_Line]] = [[] for _ in range(set_count)]
        self.clock = 0
        self.hits = 0
        self.misses = 0
        self.evictions = 0

    def access(self, address: int) -> bool:
        if address < 0:
            raise SimulationError("cache address cannot be negative")
        self.clock += 1
        line_number = address // self.line_bytes
        set_index = line_number % self.set_count
        tag = line_number // self.set_count
        cache_set = self._sets[set_index]
        for line in cache_set:
            if line.tag == tag:
                line.last_used = self.clock
                self.hits += 1
                return True
        self.misses += 1
        if len(cache_set) >= self.ways:
            cache_set.remove(min(cache_set, key=lambda line: line.last_used))
            self.evictions += 1
        cache_set.append(_Line(tag, self.clock))
        return False


class MemoryHierarchy:
    """Two cache levels plus fixed backing-memory latency."""

    def __init__(self, l1: SetAssociativeCache, l2: SetAssociativeCache,
                 backing_memory_cycles: int) -> None:
        if backing_memory_cycles < 0:
            raise SimulationError("backing memory latency cannot be negative")
        self.l1 = l1
        self.l2 = l2
        self.backing_memory_cycles = backing_memory_cycles
        self.total_cycles = 0
        self.backing_memory_accesses = 0

    def read(self, address: int) -> int:
        if self.l1.access(address):
            elapsed = self.l1.hit_cycles
        elif self.l2.access(address):
            elapsed = self.l1.miss_cycles + self.l2.hit_cycles
        else:
            self.backing_memory_accesses += 1
            elapsed = (self.l1.miss_cycles + self.l2.miss_cycles +
                       self.backing_memory_cycles)
        self.total_cycles += elapsed
        return elapsed
