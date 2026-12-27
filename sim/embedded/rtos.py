"""Deterministic RTOS scheduling and synchronization models."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from collections import deque
from math import ceil

from .platform import SimulationError


class TaskState(str, Enum):
    READY = "ready"
    RUNNING = "running"
    BLOCKED = "blocked"
    DONE = "done"


@dataclass
class Task:
    name: str
    priority: int
    remaining_ticks: int
    state: TaskState = TaskState.READY
    effective_priority: int | None = None

    @property
    def run_priority(self) -> int:
        return self.priority if self.effective_priority is None else self.effective_priority


class FixedPriorityScheduler:
    """Preemptive fixed-priority scheduler with FIFO tie-breaking."""

    def __init__(self, context_switch_ticks: int = 1) -> None:
        if context_switch_ticks < 0:
            raise SimulationError("context switch cost cannot be negative")
        self.context_switch_ticks = context_switch_ticks
        self.tasks: list[Task] = []
        self.current: Task | None = None
        self.ticks = 0
        self.context_switches = 0
        self.dispatch_log: list[str] = []

    def add_task(self, name: str, priority: int, execution_ticks: int) -> Task:
        if not name or priority < 0 or execution_ticks < 1:
            raise SimulationError("invalid task declaration")
        if any(task.name == name for task in self.tasks):
            raise SimulationError("task names must be unique")
        task = Task(name, priority, execution_ticks)
        self.tasks.append(task)
        return task

    def run(self, max_ticks: int = 10_000) -> list[str]:
        while any(task.state != TaskState.DONE for task in self.tasks):
            if self.ticks >= max_ticks:
                raise SimulationError("scheduler exceeded simulation time limit")
            ready = [task for task in self.tasks if task.state in
                     (TaskState.READY, TaskState.RUNNING)]
            if not ready:
                raise SimulationError("deadlock: no runnable tasks remain")
            selected = max(ready, key=lambda task: task.run_priority)
            if selected is not self.current:
                if self.current and self.current.state == TaskState.RUNNING:
                    self.current.state = TaskState.READY
                selected.state = TaskState.RUNNING
                self.current = selected
                self.context_switches += 1
                self.ticks += self.context_switch_ticks
            selected.remaining_ticks -= 1
            self.ticks += 1
            self.dispatch_log.append(selected.name)
            if selected.remaining_ticks == 0:
                selected.state = TaskState.DONE
                self.current = None
        return self.dispatch_log[:]


class CountingSemaphore:
    def __init__(self, initial: int, maximum: int) -> None:
        if maximum < 1 or not 0 <= initial <= maximum:
            raise SimulationError("invalid semaphore bounds")
        self.count = initial
        self.maximum = maximum

    def take(self) -> bool:
        if self.count == 0:
            return False
        self.count -= 1
        return True

    def give(self) -> None:
        if self.count == self.maximum:
            raise SimulationError("semaphore overflow")
        self.count += 1


class PriorityMutex:
    """Single-owner mutex with a simple priority-inheritance demonstration."""

    def __init__(self) -> None:
        self.owner: Task | None = None
        self.waiters: list[Task] = []

    def acquire(self, task: Task) -> bool:
        if self.owner is None:
            self.owner = task
            return True
        if self.owner is task:
            raise SimulationError("non-recursive mutex reacquired by owner")
        self.waiters.append(task)
        self.owner.effective_priority = max(
            self.owner.run_priority, task.run_priority,
            *(waiter.run_priority for waiter in self.waiters)
        )
        task.state = TaskState.BLOCKED
        return False

    def release(self, task: Task) -> Task | None:
        if self.owner is not task:
            raise SimulationError("only mutex owner may release")
        task.effective_priority = None
        self.owner = None
        if not self.waiters:
            return None
        next_task = max(self.waiters, key=lambda waiter: waiter.run_priority)
        self.waiters.remove(next_task)
        next_task.state = TaskState.READY
        self.owner = next_task
        return next_task


class BoundedQueue:
    def __init__(self, capacity: int) -> None:
        if capacity < 1:
            raise SimulationError("queue capacity must be positive")
        self.capacity = capacity
        self._items: deque[object] = deque()
        self.dropped = 0

    def send(self, item: object) -> bool:
        if len(self._items) == self.capacity:
            self.dropped += 1
            return False
        self._items.append(item)
        return True

    def receive(self) -> object | None:
        return self._items.popleft() if self._items else None

    def __len__(self) -> int:
        return len(self._items)


def wait_for_cycle(waiting_on: dict[str, str]) -> list[str] | None:
    """Return one wait-for cycle, useful for deadlock test fixtures."""
    for start in waiting_on:
        path: list[str] = []
        current = start
        while current in waiting_on:
            if current in path:
                return path[path.index(current):] + [current]
            path.append(current)
            current = waiting_on[current]
    return None


def simulate_interrupt_latency(cpu_hz: int, entry_cycles: int,
                               critical_section_cycles: int,
                               higher_priority_cycles: int = 0) -> float:
    if min(cpu_hz, entry_cycles, critical_section_cycles,
           higher_priority_cycles) < 0 or cpu_hz == 0:
        raise SimulationError("invalid latency assumptions")
    cycles = entry_cycles + critical_section_cycles + higher_priority_cycles
    return cycles * 1_000_000.0 / cpu_hz


@dataclass(frozen=True)
class PeriodicTask:
    """Fixed-priority response-time analysis input, with larger priority first."""

    name: str
    priority: int
    execution_ticks: int
    period_ticks: int
    deadline_ticks: int
    blocking_ticks: int = 0


@dataclass(frozen=True)
class ResponseTimeResult:
    name: str
    response_ticks: int
    deadline_ticks: int
    converged: bool

    @property
    def schedulable(self) -> bool:
        return self.converged and self.response_ticks <= self.deadline_ticks


def fixed_priority_response_times(
        tasks: list[PeriodicTask], max_iterations: int = 100
        ) -> list[ResponseTimeResult]:
    """Compute classic fixed-priority response-time bounds (no release jitter).

    The model assumes independent periodic tasks, bounded blocking supplied by
    the caller, preemptive fixed-priority dispatch, and no unmodeled interrupts.
    It is an educational bound, not a target WCET measurement.
    """
    if max_iterations < 1 or not tasks:
        raise SimulationError("response-time analysis needs tasks and iterations")
    names: set[str] = set()
    for task in tasks:
        if (not task.name or task.name in names or task.priority < 0 or
                task.execution_ticks < 1 or task.period_ticks < 1 or
                task.deadline_ticks < 1 or task.blocking_ticks < 0):
            raise SimulationError("invalid periodic task parameters")
        names.add(task.name)
    ordered = sorted(tasks, key=lambda task: task.priority, reverse=True)
    if len({task.priority for task in ordered}) != len(ordered):
        raise SimulationError("assign unique priorities for response-time analysis")

    results: list[ResponseTimeResult] = []
    for index, task in enumerate(ordered):
        response = task.execution_ticks + task.blocking_ticks
        converged = False
        for _ in range(max_iterations):
            interference = sum(
                ceil(response / higher.period_ticks) * higher.execution_ticks
                for higher in ordered[:index]
            )
            updated = task.execution_ticks + task.blocking_ticks + interference
            if updated == response:
                converged = True
                break
            response = updated
            if response > task.deadline_ticks:
                break
        results.append(ResponseTimeResult(
            task.name, response, task.deadline_ticks, converged
        ))
    return results
