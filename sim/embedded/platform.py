"""Small deterministic MCU/peripheral model used by software-in-the-loop labs.

Electrical and timing constants are scenario assumptions, not measurements of
any specific evaluation board. Models intentionally expose their limits.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable


class SimulationError(ValueError):
    """Invalid target request or peripheral operation."""


@dataclass(frozen=True)
class BoardProfile:
    name: str
    architecture: str
    cpu_hz: int
    flash_bytes: int
    ram_bytes: int
    gpio_pins: int
    adc_bits: int
    timer_bits: int
    supply_v: float


BOARD_PROFILES = {
    "stm32f4": BoardProfile("STM32F4 reference", "ARM Cortex-M4", 168_000_000,
                            1_048_576, 196_608, 80, 12, 16, 3.3),
    "esp32s3": BoardProfile("ESP32-S3 reference", "Xtensa LX7", 240_000_000,
                            8_388_608, 524_288, 45, 12, 64, 3.3),
    "atmega328p": BoardProfile("ATmega328P reference", "AVR 8-bit", 16_000_000,
                               32_768, 2_048, 23, 10, 16, 5.0),
}


class RegisterMap:
    """Aligned 32-bit MMIO model with per-register writable masks."""

    def __init__(self) -> None:
        self._values: dict[int, int] = {}
        self._writable_masks: dict[int, int] = {}
        self.write_log: list[tuple[int, int]] = []

    def map_register(self, address: int, reset: int = 0,
                     writable_mask: int = 0xFFFFFFFF) -> None:
        self._check_address(address)
        if address in self._values:
            raise SimulationError(f"register already mapped at 0x{address:08X}")
        self._values[address] = reset & 0xFFFFFFFF
        self._writable_masks[address] = writable_mask & 0xFFFFFFFF

    def read(self, address: int) -> int:
        self._check_address(address)
        if address not in self._values:
            raise SimulationError(f"unmapped read at 0x{address:08X}")
        return self._values[address]

    def write(self, address: int, value: int) -> None:
        self._check_address(address)
        if address not in self._values:
            raise SimulationError(f"unmapped write at 0x{address:08X}")
        mask = self._writable_masks[address]
        old = self._values[address]
        self._values[address] = ((old & ~mask) | (value & mask)) & 0xFFFFFFFF
        self.write_log.append((address, self._values[address]))

    @staticmethod
    def _check_address(address: int) -> None:
        if not 0 <= address <= 0xFFFFFFFF or address % 4:
            raise SimulationError("MMIO address must be aligned 32-bit address")


class SimulatedCPU:
    """Register-width and memory-latency model, not a machine-code emulator."""

    def __init__(self, architecture: str, cpu_hz: int) -> None:
        if architecture not in {"ARMv7-M", "RV32I", "AArch64", "AVR"}:
            raise SimulationError("unsupported architecture model")
        self.architecture = architecture
        self.cpu_hz = cpu_hz
        self.register_bits = 64 if architecture == "AArch64" else (
            8 if architecture == "AVR" else 32)
        self.registers = [0] * (32 if self.register_bits != 8 else 32)
        self.cycle_count = 0
        self.memory_regions: list[tuple[int, int, str, int]] = []
        self.interrupts: list[tuple[int, str, int]] = []
        self.exception_count = 0

    def map_memory(self, start: int, size: int, kind: str,
                   wait_cycles: int = 0) -> None:
        if start < 0 or size <= 0 or wait_cycles < 0:
            raise SimulationError("invalid memory region")
        end = start + size
        if any(start < other_end and end > other_start
               for other_start, other_end, _, _ in self.memory_regions):
            raise SimulationError("memory regions overlap")
        self.memory_regions.append((start, end, kind, wait_cycles))

    def add(self, destination: int, left: int, right: int) -> int:
        if not all(0 <= index < len(self.registers)
                   for index in (destination, left, right)):
            raise SimulationError("register index out of range")
        mask = (1 << self.register_bits) - 1
        result = (self.registers[left] + self.registers[right]) & mask
        self.cycle_count += 1
        if self.architecture == "RV32I" and destination == 0:
            return 0
        self.registers[destination] = result
        return result

    def access_memory(self, address: int) -> int:
        for start, end, _, wait in self.memory_regions:
            if start <= address < end:
                self.cycle_count += 1 + wait
                return 1 + wait
        self.exception_count += 1
        raise SimulationError(f"memory fault at 0x{address:X}")

    def interrupt(self, irq: int, name: str, service_cycles: int) -> int:
        if irq < 0 or service_cycles < 0:
            raise SimulationError("invalid interrupt")
        latency = 12 if self.architecture != "AVR" else 4
        self.cycle_count += latency + service_cycles
        self.interrupts.append((irq, name, latency))
        return latency


class VirtualGPIO:
    def __init__(self, pin_count: int) -> None:
        self.pin_count = pin_count
        self.mode = ["input"] * pin_count
        self.level = [False] * pin_count

    def configure(self, pin: int, mode: str) -> None:
        self._pin(pin)
        if mode not in {"input", "output", "alternate", "analog"}:
            raise SimulationError("unsupported GPIO mode")
        self.mode[pin] = mode

    def write(self, pin: int, level: bool) -> None:
        self._pin(pin)
        if self.mode[pin] != "output":
            raise SimulationError("GPIO write requires output mode")
        self.level[pin] = bool(level)

    def read(self, pin: int) -> bool:
        self._pin(pin)
        return self.level[pin]

    def _pin(self, pin: int) -> None:
        if not 0 <= pin < self.pin_count:
            raise SimulationError("GPIO pin outside target")


class VirtualTimer:
    def __init__(self, clock_hz: int, counter_bits: int) -> None:
        if clock_hz <= 0 or counter_bits not in {8, 16, 32, 64}:
            raise SimulationError("invalid timer configuration")
        self.clock_hz = clock_hz
        self.counter_bits = counter_bits
        self.prescaler = 0
        self.period_counts = 1
        self.counter = 0
        self.compare_counts = 0
        self.overflow_count = 0

    def configure(self, prescaler: int, period_counts: int,
                  duty_basis_points: int = 0) -> None:
        maximum = (1 << self.counter_bits)
        if prescaler < 0 or not 1 <= period_counts <= maximum:
            raise SimulationError("timer period exceeds counter width")
        if not 0 <= duty_basis_points <= 10_000:
            raise SimulationError("PWM duty outside 0..10000 basis points")
        self.prescaler = prescaler
        self.period_counts = period_counts
        self.compare_counts = round(period_counts * duty_basis_points / 10_000)

    @property
    def pwm_hz(self) -> float:
        return self.clock_hz / ((self.prescaler + 1) * self.period_counts)

    def tick(self, ticks: int = 1) -> list[bool]:
        if ticks < 0:
            raise SimulationError("timer cannot tick backwards")
        output: list[bool] = []
        for _ in range(ticks):
            output.append(self.counter < self.compare_counts)
            self.counter += 1
            if self.counter >= self.period_counts:
                self.counter = 0
                self.overflow_count += 1
        return output


class VirtualADC:
    def __init__(self, bits: int, reference_v: float) -> None:
        if bits < 1 or reference_v <= 0:
            raise SimulationError("invalid ADC configuration")
        self.bits = bits
        self.reference_v = reference_v
        self.conversion_count = 0

    def convert(self, voltage_v: float) -> int:
        if not math.isfinite(voltage_v):
            raise SimulationError("ADC input must be finite")
        full_scale = (1 << self.bits) - 1
        code = round(max(0.0, min(self.reference_v, voltage_v))
                     * full_scale / self.reference_v)
        self.conversion_count += 1
        return code

    def voltage(self, code: int) -> float:
        full_scale = (1 << self.bits) - 1
        if not 0 <= code <= full_scale:
            raise SimulationError("ADC code outside range")
        return self.reference_v * code / full_scale


class VirtualDAC:
    def __init__(self, bits: int, reference_v: float) -> None:
        self.adc = VirtualADC(bits, reference_v)

    def output(self, code: int) -> float:
        return self.adc.voltage(code)


@dataclass
class DCmotor:
    """First-order electrical, second-order mechanical motor approximation."""

    resistance_ohm: float = 2.0
    torque_constant_nm_a: float = 0.02
    back_emf_v_per_rad_s: float = 0.02
    inertia_kg_m2: float = 0.001
    viscous_friction_nm_s: float = 0.0005
    supply_v: float = 12.0
    angular_velocity_rad_s: float = 0.0
    angle_rad: float = 0.0
    current_a: float = 0.0

    def step(self, duty: float, dt_s: float, load_torque_nm: float = 0.0) -> None:
        if not -1.0 <= duty <= 1.0 or dt_s <= 0 or self.resistance_ohm <= 0:
            raise SimulationError("invalid motor input")
        voltage = duty * self.supply_v
        self.current_a = (voltage - self.back_emf_v_per_rad_s
                          * self.angular_velocity_rad_s) / self.resistance_ohm
        torque = self.torque_constant_nm_a * self.current_a
        acceleration = (torque - self.viscous_friction_nm_s
                        * self.angular_velocity_rad_s - load_torque_nm) \
            / self.inertia_kg_m2
        self.angular_velocity_rad_s += acceleration * dt_s
        self.angle_rad += self.angular_velocity_rad_s * dt_s


class VirtualI2CBus:
    def __init__(self) -> None:
        self.devices: dict[int, Callable[[int], int]] = {}
        self.transactions: list[tuple[str, int, int]] = []

    def attach(self, address_7bit: int, reader: Callable[[int], int]) -> None:
        if not 0 <= address_7bit <= 0x7F or address_7bit in self.devices:
            raise SimulationError("invalid or duplicate I2C address")
        self.devices[address_7bit] = reader

    def read_word(self, address_7bit: int, register: int) -> int:
        if address_7bit not in self.devices:
            raise SimulationError("I2C NACK: no device at address")
        self.transactions.append(("read", address_7bit, register))
        return self.devices[address_7bit](register) & 0xFFFF


class VirtualUART:
    def __init__(self, baud: int, ring_capacity: int = 64) -> None:
        if baud <= 0 or ring_capacity < 2:
            raise SimulationError("invalid UART configuration")
        self.baud = baud
        self.capacity = ring_capacity
        self.ring: list[int] = []
        self.overflows = 0
        self.frames = 0

    def receive(self, byte: int, peer_baud: int) -> bool:
        if not 0 <= byte <= 255 or peer_baud <= 0:
            raise SimulationError("invalid UART byte or peer rate")
        if abs(peer_baud - self.baud) / self.baud > 0.02:
            return False
        self.frames += 1
        if len(self.ring) >= self.capacity:
            self.overflows += 1
            return False
        self.ring.append(byte)
        return True

    def read(self) -> int | None:
        return self.ring.pop(0) if self.ring else None


class VirtualDMA:
    def __init__(self, maximum_transfer: int) -> None:
        self.maximum_transfer = maximum_transfer
        self.completed = 0

    def transfer(self, source: bytes, destination: bytearray,
                 length: int) -> int:
        if length < 0 or length > self.maximum_transfer:
            raise SimulationError("DMA length exceeds configured bound")
        if length > len(source) or length > len(destination):
            raise SimulationError("DMA buffer shorter than transfer")
        destination[:length] = source[:length]
        self.completed += 1
        return length


def voltage_divider_mv(vin_mv: float, top_ohm: float, bottom_ohm: float) -> float:
    if vin_mv < 0 or top_ohm <= 0 or bottom_ohm <= 0:
        raise SimulationError("invalid voltage-divider values")
    return vin_mv * bottom_ohm / (top_ohm + bottom_ohm)


def rc_cutoff_hz(resistance_ohm: float, capacitance_f: float) -> float:
    if resistance_ohm <= 0 or capacitance_f <= 0:
        raise SimulationError("R and C must be positive")
    return 1.0 / (2.0 * math.pi * resistance_ohm * capacitance_f)


def thermistor_celsius(resistance_ohm: float, nominal_ohm: float = 10_000.0,
                       beta_k: float = 3950.0, nominal_k: float = 298.15) -> float:
    if min(resistance_ohm, nominal_ohm, beta_k, nominal_k) <= 0:
        raise SimulationError("thermistor parameters must be positive")
    inverse_k = 1.0 / nominal_k + math.log(resistance_ohm / nominal_ohm) / beta_k
    if inverse_k <= 0:
        raise SimulationError("thermistor equation outside valid domain")
    return 1.0 / inverse_k - 273.15
