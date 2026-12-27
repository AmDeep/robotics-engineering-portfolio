"""Flash, EEPROM, and block-device models for persistence fault injection."""

from __future__ import annotations

from dataclasses import dataclass
from collections.abc import Callable
import zlib

from .platform import SimulationError


SECTOR_BYTES = 512


class VirtualFlash:
    """Flash cells only transition 1->0 until an aligned sector erase."""

    def __init__(self, size_bytes: int, sector_bytes: int = 256) -> None:
        if size_bytes <= 0 or sector_bytes <= 0 or size_bytes % sector_bytes:
            raise SimulationError("flash size must be a positive sector multiple")
        self.data = bytearray(b"\xff" * size_bytes)
        self.sector_bytes = sector_bytes
        self.erase_counts = [0] * (size_bytes // sector_bytes)

    def program(self, offset: int, content: bytes) -> None:
        self._bounds(offset, len(content))
        for index, value in enumerate(content):
            old = self.data[offset + index]
            if value | old != old:
                raise SimulationError("flash cannot program 0 bits back to 1")
            self.data[offset + index] = old & value

    def erase(self, sector: int) -> None:
        if not 0 <= sector < len(self.erase_counts):
            raise SimulationError("flash sector outside device")
        start = sector * self.sector_bytes
        self.data[start:start + self.sector_bytes] = b"\xff" * self.sector_bytes
        self.erase_counts[sector] += 1

    def read(self, offset: int, length: int) -> bytes:
        self._bounds(offset, length)
        return bytes(self.data[offset:offset + length])

    def _bounds(self, offset: int, length: int) -> None:
        if offset < 0 or length < 0 or offset + length > len(self.data):
            raise SimulationError("flash access outside device")


@dataclass(frozen=True)
class JournalRecord:
    sequence: int
    payload: bytes
    checksum: int


class WearLevelledEEPROM:
    """Rotating record journal with checksum and deterministic wear counts."""

    def __init__(self, slots: int, max_payload: int) -> None:
        if slots < 2 or max_payload < 1:
            raise SimulationError("EEPROM journal needs 2+ slots and payload space")
        self.slots: list[JournalRecord | None] = [None] * slots
        self.max_payload = max_payload
        self.write_count = 0

    def write(self, payload: bytes) -> int:
        if not payload or len(payload) > self.max_payload:
            raise SimulationError("EEPROM payload outside configured bounds")
        current = self.latest()
        sequence = 0 if current is None else current.sequence + 1
        index = sequence % len(self.slots)
        record = JournalRecord(sequence, bytes(payload), zlib.crc32(payload))
        self.slots[index] = record
        self.write_count += 1
        return index

    def latest(self) -> JournalRecord | None:
        valid = [record for record in self.slots
                 if record is not None and zlib.crc32(record.payload) == record.checksum]
        return max(valid, key=lambda record: record.sequence, default=None)

    def inject_corruption(self, slot: int) -> None:
        if not 0 <= slot < len(self.slots) or self.slots[slot] is None:
            raise SimulationError("no journal record in slot")
        record = self.slots[slot]
        self.slots[slot] = JournalRecord(record.sequence, record.payload,
                                         record.checksum ^ 1)


class VirtualSDCard:
    """Sparse 512-byte sectors with an intentionally tiny log-file layer."""

    def __init__(self, sector_count: int) -> None:
        if sector_count < 8:
            raise SimulationError("virtual card is too small")
        self.sector_count = sector_count
        self.sectors: dict[int, bytes] = {}
        self.files: dict[str, bytes] = {}
        self.initialized = False
        self.write_count = 0
        self.read_count = 0

    def initialize_spi(self, clock_hz: int, mode: int = 0) -> None:
        if not 100_000 <= clock_hz <= 25_000_000 or mode != 0:
            raise SimulationError("SD initialization requires SPI mode 0 and safe clock")
        self.initialized = True

    def write_sector(self, index: int, data: bytes) -> None:
        self._ready()
        if not 0 <= index < self.sector_count or len(data) != SECTOR_BYTES:
            raise SimulationError("invalid SD sector write")
        self.sectors[index] = bytes(data)
        self.write_count += 1

    def read_sector(self, index: int) -> bytes:
        self._ready()
        if not 0 <= index < self.sector_count:
            raise SimulationError("invalid SD sector read")
        self.read_count += 1
        return self.sectors.get(index, b"\xff" * SECTOR_BYTES)

    def append_file(self, path: str, content: bytes) -> None:
        self._ready()
        if not path.startswith("/") or ".." in path.split("/"):
            raise SimulationError("file path must be absolute and confined")
        self.files[path] = self.files.get(path, b"") + bytes(content)

    def read_file(self, path: str) -> bytes:
        self._ready()
        return self.files[path]

    def _ready(self) -> None:
        if not self.initialized:
            raise SimulationError("SD card must complete SPI initialization first")


@dataclass(frozen=True)
class FirmwareSlot:
    version: int
    image: bytes
    checksum: int


class DualSlotBootloader:
    """A/B update transaction with version, checksum, signature and health gates."""

    def __init__(self, initial_version: int, initial_image: bytes) -> None:
        if initial_version < 0 or not initial_image:
            raise SimulationError("bootloader needs a valid initial image")
        initial = FirmwareSlot(initial_version, bytes(initial_image),
                               zlib.crc32(initial_image))
        self.slots: list[FirmwareSlot | None] = [initial, None]
        self.active_slot = 0
        self.rollback_count = 0

    @property
    def active(self) -> FirmwareSlot:
        slot = self.slots[self.active_slot]
        if slot is None:
            raise SimulationError("active boot slot is empty")
        return slot

    def update(self, version: int, image: bytes, expected_crc: int,
               signature: bytes,
               verify: Callable[[int, bytes, bytes], bool],
               health_check: Callable[[FirmwareSlot], bool]) -> bool:
        current = self.active
        if version <= current.version or not image or not signature:
            return False
        if zlib.crc32(image) != expected_crc or not verify(version, image, signature):
            return False
        candidate_index = 1 - self.active_slot
        candidate = FirmwareSlot(version, bytes(image), expected_crc)
        self.slots[candidate_index] = candidate
        if not health_check(candidate):
            self.slots[candidate_index] = None
            self.rollback_count += 1
            return False
        self.active_slot = candidate_index
        return True
