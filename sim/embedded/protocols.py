"""Protocol-level models for buses, DMA, and analyzer traces."""

from __future__ import annotations

from dataclasses import dataclass
import struct

from .platform import SimulationError


@dataclass(frozen=True)
class CANFrame:
    identifier: int
    data: bytes
    extended: bool = False

    def __post_init__(self) -> None:
        maximum_id = 0x1FFFFFFF if self.extended else 0x7FF
        if not 0 <= self.identifier <= maximum_id or len(self.data) > 8:
            raise SimulationError("CAN identifier or payload exceeds classic CAN")

    @property
    def dlc(self) -> int:
        return len(self.data)

    @property
    def wire_bits_upper_bound(self) -> int:
        # Conservative classical-CAN frame length, including inter-frame space.
        header = 67 if self.extended else 47
        return header + 8 * self.dlc + (self.dlc + 3) // 4 + 3


class VirtualCANBus:
    def __init__(self, bitrate: int = 500_000) -> None:
        if bitrate <= 0:
            raise SimulationError("CAN bitrate must be positive")
        self.bitrate = bitrate
        self.received: list[CANFrame] = []

    def arbitrate(self, frames: list[CANFrame]) -> CANFrame | None:
        if not frames:
            return None
        winner = min(frames, key=lambda frame: (
            frame.identifier, frame.extended, frame.data
        ))
        self.received.append(winner)
        return winner

    def duration_us(self, frame: CANFrame) -> float:
        return frame.wire_bits_upper_bound * 1_000_000.0 / self.bitrate


@dataclass(frozen=True)
class USBSetupPacket:
    request_type: int
    request: int
    value: int
    index: int
    length: int

    @classmethod
    def parse(cls, packet: bytes) -> "USBSetupPacket":
        if len(packet) != 8:
            raise SimulationError("USB setup packet must be exactly 8 bytes")
        request_type, request, value, index, length = struct.unpack("<BBHHH", packet)
        return cls(request_type, request, value, index, length)


class VirtualSPIBus:
    def __init__(self, mode: int = 0, maximum_hz: int = 25_000_000) -> None:
        if mode not in range(4) or maximum_hz <= 0:
            raise SimulationError("invalid SPI bus configuration")
        self.mode = mode
        self.maximum_hz = maximum_hz
        self.transactions = 0

    def transfer(self, transmitted: bytes, response: bytes, clock_hz: int,
                 device_mode: int) -> bytes:
        if not 1 <= clock_hz <= self.maximum_hz or device_mode != self.mode:
            raise SimulationError("SPI clock or polarity/phase mismatch")
        if len(response) < len(transmitted):
            raise SimulationError("SPI response shorter than transfer")
        self.transactions += 1
        return response[:len(transmitted)]


def uart_sample_bits(byte: int, data_bits: int = 8,
                     stop_bits: int = 1) -> list[int]:
    """Return start, LSB-first data, and stop symbols for analyzer fixtures."""
    if not 0 <= byte <= 255 or data_bits not in {7, 8} or stop_bits not in {1, 2}:
        raise SimulationError("invalid UART frame format")
    samples = [0]
    samples.extend((byte >> bit) & 1 for bit in range(data_bits))
    samples.extend([1] * stop_bits)
    return samples


def write_vcd(path: str, samples: dict[str, list[int]],
              timescale_ns: int = 100) -> None:
    """Write a minimal VCD waveform for logic-analyzer/oscilloscope exercises."""
    if not samples or timescale_ns <= 0:
        raise SimulationError("VCD needs signals and positive timescale")
    lengths = {len(values) for values in samples.values()}
    if len(lengths) != 1 or any(value not in (0, 1) for values in samples.values()
                                 for value in values):
        raise SimulationError("VCD signals must be equal-length digital samples")
    identifiers = {name: chr(33 + index) for index, name in enumerate(samples)}
    with open(path, "w", encoding="ascii") as stream:
        stream.write("$date deterministic simulation $end\n")
        stream.write(f"$timescale {timescale_ns} ns $end\n$scope module virtual_board $end\n")
        for name, identifier in identifiers.items():
            stream.write(f"$var wire 1 {identifier} {name} $end\n")
        stream.write("$upscope $end\n$enddefinitions $end\n")
        for tick in range(next(iter(lengths))):
            stream.write(f"#{tick * timescale_ns}\n")
            for name, values in samples.items():
                stream.write(f"{values[tick]}{identifiers[name]}\n")
