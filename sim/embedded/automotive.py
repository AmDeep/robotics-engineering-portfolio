"""Educational automotive communication timing and diagnostic models."""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil

from .platform import SimulationError


@dataclass(frozen=True)
class CANFDFrame:
    identifier: int
    data: bytes
    extended: bool = False
    bit_rate_switch: bool = True

    def __post_init__(self) -> None:
        max_id = 0x1FFF_FFFF if self.extended else 0x7FF
        if not 0 <= self.identifier <= max_id or len(self.data) > 64:
            raise SimulationError("CAN-FD identifier or payload is out of range")


class VirtualCANFDBus:
    """Estimate frame time with explicit conservative stuffing assumptions."""

    def __init__(self, nominal_bitrate: int = 500_000,
                 data_bitrate: int = 2_000_000,
                 stuffing_factor: float = 1.2) -> None:
        if (min(nominal_bitrate, data_bitrate) <= 0 or
                not 1.0 <= stuffing_factor <= 1.5):
            raise SimulationError("invalid CAN-FD timing assumptions")
        self.nominal_bitrate = nominal_bitrate
        self.data_bitrate = data_bitrate
        self.stuffing_factor = stuffing_factor

    def duration_us(self, frame: CANFDFrame) -> float:
        arbitration_bits = 67 if frame.extended else 47
        crc_bits = 17 if len(frame.data) <= 16 else 21
        data_phase_bits = ceil(
            (8 * len(frame.data) + crc_bits + 13) * self.stuffing_factor
        )
        if frame.bit_rate_switch and frame.data:
            return (arbitration_bits * 1_000_000 / self.nominal_bitrate +
                    data_phase_bits * 1_000_000 / self.data_bitrate)
        return ((arbitration_bits + data_phase_bits) * 1_000_000 /
                self.nominal_bitrate)


class UDSEducationalNode:
    """Subset responder for session control, ReadDataByIdentifier, and tester present."""

    def __init__(self, identifiers: dict[int, bytes]) -> None:
        if any(not 0 <= did <= 0xFFFF for did in identifiers):
            raise SimulationError("UDS data identifiers must be 16-bit values")
        self.identifiers = dict(identifiers)
        self.session = 0x01

    @staticmethod
    def _negative(service: int, code: int) -> bytes:
        return bytes((0x7F, service, code))

    def handle(self, request: bytes) -> bytes | None:
        if not request:
            raise SimulationError("UDS request cannot be empty")
        service = request[0]
        if service == 0x10:
            if len(request) != 2:
                return self._negative(service, 0x13)
            requested_session = request[1] & 0x7F
            if requested_session not in (0x01, 0x02, 0x03):
                return self._negative(service, 0x12)
            self.session = requested_session
            return bytes((0x50, requested_session, 0x00, 0x32, 0x01, 0xF4))
        if service == 0x22:
            if len(request) < 3 or (len(request) - 1) % 2:
                return self._negative(service, 0x13)
            response = bytearray((0x62,))
            for offset in range(1, len(request), 2):
                did = (request[offset] << 8) | request[offset + 1]
                value = self.identifiers.get(did)
                if value is None:
                    return self._negative(service, 0x31)
                response.extend((request[offset], request[offset + 1]))
                response.extend(value)
            return bytes(response)
        if service == 0x3E:
            if len(request) != 2 or request[1] & 0x7F != 0:
                return self._negative(service, 0x13 if len(request) != 2 else 0x12)
            if request[1] & 0x80:
                return None
            return bytes((0x7E, request[1]))
        return self._negative(service, 0x11)


class CommunicationWatchdog:
    """Latch a safe-output request when periodic vehicle messages go stale."""

    def __init__(self, timeout_ms: int) -> None:
        if timeout_ms < 1:
            raise SimulationError("communication timeout must be positive")
        self.timeout_ms = timeout_ms
        self.last_heartbeat_ms: int | None = None
        self.safe_outputs_requested = True

    def heartbeat(self, now_ms: int) -> bool:
        if now_ms < 0 or (self.last_heartbeat_ms is not None and
                          now_ms < self.last_heartbeat_ms):
            raise SimulationError("heartbeat time must be monotonic")
        self.last_heartbeat_ms = now_ms
        self.safe_outputs_requested = False
        return True

    def evaluate(self, now_ms: int) -> bool:
        if now_ms < 0 or (self.last_heartbeat_ms is not None and
                          now_ms < self.last_heartbeat_ms):
            raise SimulationError("watchdog time must not move backwards")
        if (self.last_heartbeat_ms is None or
                now_ms - self.last_heartbeat_ms >= self.timeout_ms):
            self.safe_outputs_requested = True
        return not self.safe_outputs_requested
