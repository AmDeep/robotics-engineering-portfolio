"""Synthetic mobile-robot world, sensors, ROS-like graph, and domain randomization."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from collections import deque


@dataclass(frozen=True)
class Pose2:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Vector3:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class Transform3:
    translation: Vector3
    yaw: float = 0.0

    def apply(self, point: Vector3) -> Vector3:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Vector3(
            self.translation.x + c * point.x - s * point.y,
            self.translation.y + s * point.x + c * point.y,
            self.translation.z + point.z,
        )

    def inverse_apply(self, point: Vector3) -> Vector3:
        dx, dy = point.x - self.translation.x, point.y - self.translation.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Vector3(c * dx + s * dy, -s * dx + c * dy,
                       point.z - self.translation.z)


class DifferentialDriveWorld:
    """Contactless differential-drive dynamics with configurable friction."""

    def __init__(self, pose: Pose2 = Pose2(0, 0, 0), wheel_radius_m: float = 0.05,
                 track_m: float = 0.30, friction: float = 0.04,
                 max_speed_m_s: float = 0.8) -> None:
        self.pose = pose
        self.radius = wheel_radius_m
        self.track = track_m
        self.friction = friction
        self.max_speed = max_speed_m_s
        self.path: list[Pose2] = [pose]
        self.left_speed = 0.0
        self.right_speed = 0.0

    def step(self, left_command: float, right_command: float, dt_s: float) -> Pose2:
        if not -1 <= left_command <= 1 or not -1 <= right_command <= 1 or dt_s <= 0:
            raise ValueError("invalid wheel command or time step")
        # First-order wheel response and Coulomb-like damping; intentionally
        # simplified to avoid claiming contact or chassis-dynamics fidelity.
        alpha = min(1.0, dt_s / max(0.005, self.friction))
        target_l = left_command * self.max_speed
        target_r = right_command * self.max_speed
        self.left_speed += alpha * (target_l - self.left_speed)
        self.right_speed += alpha * (target_r - self.right_speed)
        linear = (self.left_speed + self.right_speed) / 2.0
        angular = (self.right_speed - self.left_speed) / self.track
        yaw_mid = self.pose.yaw + angular * dt_s / 2.0
        self.pose = Pose2(
            self.pose.x + linear * math.cos(yaw_mid) * dt_s,
            self.pose.y + linear * math.sin(yaw_mid) * dt_s,
            (self.pose.yaw + angular * dt_s + math.pi) % (2 * math.pi) - math.pi,
        )
        self.path.append(self.pose)
        return self.pose


class DifferentialBackend:
    """Simulation adapter exposing Gazebo-like and Isaac-like parameter sets."""

    PROFILES = {
        "gazebo-like": {"dt_s": 0.002, "friction": 0.04, "max_speed": 0.8},
        "isaac-like": {"dt_s": 0.005, "friction": 0.025, "max_speed": 0.8},
    }

    def __init__(self, name: str) -> None:
        if name not in self.PROFILES:
            raise ValueError("backend must be gazebo-like or isaac-like")
        self.name = name
        profile = self.PROFILES[name]
        self.dt_s = profile["dt_s"]
        self.world = DifferentialDriveWorld(
            friction=profile["friction"], max_speed_m_s=profile["max_speed"]
        )

    def drive_for(self, left: float, right: float, seconds: float) -> Pose2:
        steps = round(seconds / self.dt_s)
        for _ in range(steps):
            self.world.step(left, right, self.dt_s)
        return self.world.pose


class SyntheticLidar:
    def __init__(self, obstacles: list[tuple[float, float]],
                 max_range_m: float = 5.0, angular_step_deg: float = 5.0) -> None:
        self.obstacles = obstacles
        self.max_range = max_range_m
        self.angles = [math.radians(value)
                       for value in range(-90, 91, round(angular_step_deg))]

    def scan(self, pose: Pose2, radius_m: float = 0.10) -> list[float]:
        results = []
        for relative_angle in self.angles:
            heading = pose.yaw + relative_angle
            nearest = self.max_range
            for ox, oy in self.obstacles:
                dx, dy = ox - pose.x, oy - pose.y
                along = dx * math.cos(heading) + dy * math.sin(heading)
                cross = abs(-dx * math.sin(heading) + dy * math.cos(heading))
                if along >= 0 and cross <= radius_m:
                    nearest = min(nearest, along)
            results.append(nearest)
        return results


class SyntheticIMU:
    def __init__(self, seed: int, gyro_sigma: float = 0.002,
                 accel_sigma: float = 0.01) -> None:
        self.random = random.Random(seed)
        self.gyro_sigma = gyro_sigma
        self.accel_sigma = accel_sigma

    def sample(self, angular_rate_rad_s: float,
               acceleration_m_s2: float) -> tuple[float, float]:
        return (
            angular_rate_rad_s + self.random.gauss(0, self.gyro_sigma),
            acceleration_m_s2 + self.random.gauss(0, self.accel_sigma),
        )


class WheelImuYawFusion:
    """Scalar Kalman fusion of gyro yaw-rate prediction and encoder yaw."""

    def __init__(self, yaw_rad: float = 0.0, variance: float = 0.1,
                 gyro_noise_variance: float = 0.0025,
                 encoder_variance: float = 0.02) -> None:
        if min(variance, gyro_noise_variance, encoder_variance) <= 0:
            raise ValueError("filter variances must be positive")
        self.yaw = yaw_rad
        self.variance = variance
        self.gyro_noise_variance = gyro_noise_variance
        self.encoder_variance = encoder_variance

    def update(self, gyro_rate_rad_s: float, encoder_yaw_rad: float,
               dt_s: float) -> float:
        if dt_s <= 0:
            raise ValueError("filter dt must be positive")
        self.yaw = self._wrap(self.yaw + gyro_rate_rad_s * dt_s)
        self.variance += self.gyro_noise_variance * dt_s * dt_s
        innovation = self._wrap(encoder_yaw_rad - self.yaw)
        gain = self.variance / (self.variance + self.encoder_variance)
        self.yaw = self._wrap(self.yaw + gain * innovation)
        self.variance *= 1.0 - gain
        return self.yaw

    @staticmethod
    def _wrap(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi


class SyntheticCamera:
    def __init__(self, width: int = 32, height: int = 24) -> None:
        if width < 4 or height < 4:
            raise ValueError("camera dimensions too small")
        self.width, self.height = width, height

    def detect_green_blob(self, center_x: int, center_y: int,
                          radius: int = 2) -> tuple[float, float, int]:
        pixels = [
            (x, y)
            for y in range(self.height)
            for x in range(self.width)
            if (x - center_x) ** 2 + (y - center_y) ** 2 <= radius ** 2
        ]
        if not pixels:
            return (math.nan, math.nan, 0)
        return (
            sum(x for x, _ in pixels) / len(pixels),
            sum(y for _, y in pixels) / len(pixels),
            len(pixels),
        )


class OccupancyMapper:
    def __init__(self, width: int = 40, height: int = 40,
                 resolution_m: float = 0.1) -> None:
        self.width, self.height = width, height
        self.resolution = resolution_m
        self.cells = [[0 for _ in range(width)] for _ in range(height)]
        self.hits = 0

    def integrate_scan(self, pose: Pose2, angles: list[float],
                       ranges: list[float]) -> None:
        if len(angles) != len(ranges):
            raise ValueError("scan angles and ranges must match")
        for relative, distance in zip(angles, ranges):
            if distance <= 0:
                continue
            wx = pose.x + distance * math.cos(pose.yaw + relative)
            wy = pose.y + distance * math.sin(pose.yaw + relative)
            gx = round(wx / self.resolution) + self.width // 2
            gy = round(wy / self.resolution) + self.height // 2
            if 0 <= gx < self.width and 0 <= gy < self.height:
                self.cells[gy][gx] = min(10, self.cells[gy][gx] + 1)
                self.hits += 1

    def occupied_count(self) -> int:
        return sum(value > 0 for row in self.cells for value in row)


@dataclass(frozen=True)
class QoS:
    depth: int
    reliable: bool

    def __post_init__(self) -> None:
        if self.depth < 1:
            raise ValueError("QoS queue depth must be positive")


class ROSLikeGraph:
    """In-process ROS 2-style node/topic/QoS model; no ROS middleware."""

    def __init__(self) -> None:
        self.publishers: dict[str, list[str]] = {}
        self.subscriptions: dict[str, tuple[str, QoS, deque]] = {}
        self.dropped: dict[str, int] = {}

    def publish(self, node: str, topic: str, message: object) -> bool:
        subscribers = [
            (name, qos, queue) for name, (sub_topic, qos, queue)
            in self.subscriptions.items() if sub_topic == topic
        ]
        if any(qos.reliable and len(queue) == qos.depth
               for _, qos, queue in subscribers):
            return False
        self.publishers.setdefault(topic, []).append(node)
        for name, qos, queue in subscribers:
            if len(queue) == qos.depth:
                queue.popleft()
                self.dropped[name] = self.dropped.get(name, 0) + 1
            queue.append(message)
        return True

    def subscribe(self, node: str, topic: str, qos: QoS) -> None:
        if node in self.subscriptions:
            raise ValueError("node can have one subscription in this lab")
        self.subscriptions[node] = (topic, qos, deque())
        self.dropped[node] = 0

    def take(self, node: str) -> object | None:
        return self.subscriptions[node][2].popleft() \
            if self.subscriptions[node][2] else None


class SafetyMonitor:
    def __init__(self, max_temperature_c: float = 75.0,
                 max_current_a: float = 4.0, stale_after_s: float = 0.1) -> None:
        self.max_temperature = max_temperature_c
        self.max_current = max_current_a
        self.stale_after = stale_after_s
        self.latched = False
        self.reason: str | None = None

    def sample(self, temperature_c: float, current_a: float,
               sensor_age_s: float, estop: bool = False) -> bool:
        causes = []
        if temperature_c >= self.max_temperature:
            causes.append("over-temperature")
        if abs(current_a) >= self.max_current:
            causes.append("over-current")
        if sensor_age_s >= self.stale_after:
            causes.append("stale-sensor")
        if estop:
            causes.append("emergency-stop")
        if causes:
            self.latched = True
            self.reason = ",".join(causes)
        return not self.latched

    def reset(self, safe: bool) -> bool:
        if not safe:
            return False
        self.latched = False
        self.reason = None
        return True


def randomized_drive_trials(seed: int, trials: int = 20) -> list[float]:
    """Run a fixed command across perturbed friction and report final x."""
    randomizer = random.Random(seed)
    endpoints = []
    for _ in range(trials):
        friction = randomizer.uniform(0.02, 0.08)
        speed = randomizer.uniform(0.65, 0.9)
        world = DifferentialDriveWorld(friction=friction, max_speed_m_s=speed)
        for _ in range(100):
            world.step(0.5, 0.5, 0.01)
        endpoints.append(world.pose.x)
    return endpoints


def astar_grid(width: int, height: int, blocked: set[tuple[int, int]],
               start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
    """Four-connected A* for a small discrete navigation example."""
    frontier = [(0, start)]
    came_from: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
    cost = {start: 0}
    while frontier:
        frontier.sort(key=lambda item: item[0], reverse=True)
        _, current = frontier.pop()
        if current == goal:
            path = []
            while current is not None:
                path.append(current)
                current = came_from[current]
            return list(reversed(path))
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (current[0] + dx, current[1] + dy)
            if not (0 <= nxt[0] < width and 0 <= nxt[1] < height) \
                    or nxt in blocked:
                continue
            new_cost = cost[current] + 1
            if nxt not in cost or new_cost < cost[nxt]:
                cost[nxt] = new_cost
                priority = new_cost + abs(goal[0] - nxt[0]) + abs(goal[1] - nxt[1])
                frontier.append((priority, nxt))
                came_from[nxt] = current
    return []
