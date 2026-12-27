import unittest

from sim.embedded.platform import SimulationError
from sim.embedded.rtos import (
    BoundedQueue, CountingSemaphore, FixedPriorityScheduler, PeriodicTask,
    PriorityMutex, Task, TaskState, fixed_priority_response_times,
    simulate_interrupt_latency, wait_for_cycle,
)


class RTOSTests(unittest.TestCase):
    def test_fixed_priority_preemption_and_context_switch_cost(self):
        scheduler = FixedPriorityScheduler(context_switch_ticks=1)
        scheduler.add_task("low", 1, 3)
        scheduler.add_task("high", 4, 2)
        order = scheduler.run()
        self.assertEqual(order[:2], ["high", "high"])
        self.assertEqual(order[-3:], ["low", "low", "low"])
        self.assertGreaterEqual(scheduler.context_switches, 2)

    def test_semaphore_bounds_and_queue_overrun(self):
        semaphore = CountingSemaphore(1, 2)
        self.assertTrue(semaphore.take())
        self.assertFalse(semaphore.take())
        semaphore.give()
        self.assertEqual(semaphore.count, 1)
        queue = BoundedQueue(1)
        self.assertTrue(queue.send(10))
        self.assertFalse(queue.send(11))
        self.assertEqual(queue.dropped, 1)
        self.assertEqual(queue.receive(), 10)

    def test_priority_inheritance_and_mutex_ownership(self):
        low = Task("low", 1, 2)
        high = Task("high", 5, 1)
        mutex = PriorityMutex()
        self.assertTrue(mutex.acquire(low))
        self.assertFalse(mutex.acquire(high))
        self.assertEqual(low.run_priority, 5)
        self.assertIs(mutex.release(low), high)
        self.assertEqual(high.state, TaskState.READY)
        self.assertIsNone(mutex.release(high))
        with self.assertRaises(SimulationError):
            mutex.release(low)

    def test_deadlock_cycle_detection(self):
        self.assertIsNone(wait_for_cycle({"task-a": "lock-a"}))
        cycle = wait_for_cycle({"task-a": "task-b", "task-b": "task-a"})
        self.assertEqual(cycle[0], cycle[-1])

    def test_interrupt_latency_is_an_assumption_calculation(self):
        latency = simulate_interrupt_latency(168_000_000, 12, 40, 20)
        self.assertAlmostEqual(latency, 0.428571, places=5)
        with self.assertRaises(SimulationError):
            simulate_interrupt_latency(0, 1, 1)

    def test_fixed_priority_response_time_and_deadline_miss(self):
        tasks = [
            PeriodicTask("sensor", 7, 1, 5, 5),
            PeriodicTask("logger", 3, 2, 10, 10, blocking_ticks=1),
        ]
        results = fixed_priority_response_times(tasks)
        self.assertEqual([item.response_ticks for item in results], [1, 4])
        self.assertTrue(all(item.schedulable for item in results))

        overloaded = fixed_priority_response_times([
            PeriodicTask("fast", 8, 3, 4, 4),
            PeriodicTask("slow", 2, 5, 6, 6),
        ])
        self.assertFalse(overloaded[1].schedulable)
        self.assertGreater(overloaded[1].response_ticks, 6)
        with self.assertRaises(SimulationError):
            fixed_priority_response_times([
                PeriodicTask("bad", 1, 0, 5, 5)
            ])


if __name__ == "__main__":
    unittest.main()
