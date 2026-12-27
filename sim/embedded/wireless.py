"""Seeded BLE and Wi-Fi protocol-level scenarios; no radio is emulated."""

from __future__ import annotations

from dataclasses import dataclass

from .platform import SimulationError


@dataclass(frozen=True)
class Advertisement:
    address: str
    service_uuid: str
    payload: bytes

    def __post_init__(self) -> None:
        if len(self.payload) > 31:
            raise SimulationError("legacy BLE advertisement payload exceeds 31 bytes")


class VirtualBLEPeripheral:
    def __init__(self, address: str, service_uuid: str, mtu: int = 23) -> None:
        if mtu < 23:
            raise SimulationError("BLE ATT MTU must be at least 23")
        self.advertisement = Advertisement(address, service_uuid, b"")
        self.mtu = mtu
        self.connected = False
        self.notifications: list[bytes] = []

    def advertise(self, payload: bytes) -> None:
        self.advertisement = Advertisement(
            self.advertisement.address, self.advertisement.service_uuid, payload
        )

    def connect(self, requested_mtu: int) -> int:
        if requested_mtu < 23:
            raise SimulationError("requested BLE MTU below minimum")
        self.mtu = min(self.mtu, requested_mtu)
        self.connected = True
        return self.mtu

    def notify(self, payload: bytes) -> list[bytes]:
        if not self.connected:
            raise SimulationError("BLE notifications require a connection")
        chunk_size = self.mtu - 3
        chunks = [payload[index:index + chunk_size]
                  for index in range(0, len(payload), chunk_size)]
        self.notifications.extend(chunks)
        return chunks


class VirtualWiFiLink:
    """A repeatable lossy link driven by an explicit delivery pattern."""

    def __init__(self, delivery_pattern: list[bool], max_retries: int = 3) -> None:
        if not delivery_pattern or max_retries < 0:
            raise SimulationError("link needs a delivery pattern and retry limit")
        self.pattern = delivery_pattern
        self.max_retries = max_retries
        self.transmissions = 0
        self.delivered_packets = 0

    def send(self, payload: bytes) -> bool:
        if not payload:
            raise SimulationError("empty Wi-Fi application payload")
        for _ in range(self.max_retries + 1):
            delivered = self.pattern[self.transmissions % len(self.pattern)]
            self.transmissions += 1
            if delivered:
                self.delivered_packets += 1
                return True
        return False
