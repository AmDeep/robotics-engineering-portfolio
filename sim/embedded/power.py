"""Power-mode and watchdog models with explicit assumed currents."""

from __future__ import annotations

from dataclasses import dataclass

from .platform import SimulationError


@dataclass(frozen=True)
class PowerProfile:
    active_ma: float
    light_sleep_ma: float
    deep_sleep_ma: float
    supply_v: float


class PowerManager:
    def __init__(self, profile: PowerProfile) -> None:
        if min(profile.active_ma, profile.light_sleep_ma,
               profile.deep_sleep_ma, profile.supply_v) < 0:
            raise SimulationError("power values cannot be negative")
        self.profile = profile
        self.energy_mwh = 0.0
        self.elapsed_s = 0.0

    def step(self, mode: str, seconds: float) -> None:
        if seconds < 0:
            raise SimulationError("time cannot be negative")
        currents = {
            "active": self.profile.active_ma,
            "light": self.profile.light_sleep_ma,
            "deep": self.profile.deep_sleep_ma,
        }
        if mode not in currents:
            raise SimulationError("unknown power state")
        self.energy_mwh += self.profile.supply_v * currents[mode] * seconds / 3600.0
        self.elapsed_s += seconds

    @property
    def average_current_ma(self) -> float:
        return 0.0 if self.elapsed_s == 0 else (
            self.energy_mwh * 3600.0 / self.profile.supply_v / self.elapsed_s
        )


class Watchdog:
    def __init__(self, timeout_s: float) -> None:
        if timeout_s <= 0:
            raise SimulationError("watchdog timeout must be positive")
        self.timeout_s = timeout_s
        self.since_feed_s = 0.0
        self.reset_count = 0

    def feed(self) -> None:
        self.since_feed_s = 0.0

    def advance(self, seconds: float) -> bool:
        if seconds < 0:
            raise SimulationError("time cannot be negative")
        self.since_feed_s += seconds
        if self.since_feed_s >= self.timeout_s:
            self.reset_count += 1
            self.since_feed_s = 0.0
            return True
        return False
