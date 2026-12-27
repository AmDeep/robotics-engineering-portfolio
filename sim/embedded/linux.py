"""User/kernel boundary, boot, filesystem, network, and build-recipe examples."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import io
import json
import tarfile
from pathlib import PurePosixPath

from .platform import SimulationError


class ModuleState(str, Enum):
    UNLOADED = "unloaded"
    LOADED = "loaded"
    FAILED = "failed"


class VirtualKernelModule:
    """Models init/exit resource ownership and reverse-order cleanup."""

    def __init__(self, resources: tuple[str, ...]) -> None:
        self.resources = resources
        self.state = ModuleState.UNLOADED
        self.acquired: list[str] = []

    def load(self, fail_after: int | None = None) -> bool:
        if self.state not in (ModuleState.UNLOADED, ModuleState.FAILED):
            raise SimulationError("module load requires unloaded or clean failure state")
        for index, resource in enumerate(self.resources):
            if fail_after == index:
                self.acquired.clear()
                self.state = ModuleState.FAILED
                return False
            self.acquired.append(resource)
        self.state = ModuleState.LOADED
        return True

    def unload(self) -> list[str]:
        released = list(reversed(self.acquired))
        self.acquired.clear()
        self.state = ModuleState.UNLOADED
        return released


class VirtualGPIOCharacterDevice:
    """Read/write/ioctl contract model; it does not call Linux syscalls."""

    GPIO_GET_VALUE = 0x8001
    GPIO_SET_DIRECTION = 0x8002

    def __init__(self, value: bool = False) -> None:
        self.value = value
        self.direction = "input"
        self.open_count = 0

    def open(self, writable: bool = False) -> "GPIOHandle":
        self.open_count += 1
        return GPIOHandle(self, writable)


class GPIOHandle:
    def __init__(self, device: VirtualGPIOCharacterDevice, writable: bool) -> None:
        self.device = device
        self.writable = writable
        self.closed = False

    def read(self) -> bytes:
        self._check_open()
        return b"1\n" if self.device.value else b"0\n"

    def write(self, payload: bytes) -> int:
        self._check_open()
        if not self.writable:
            raise SimulationError("read-only GPIO descriptor")
        if payload not in (b"0", b"1", b"0\n", b"1\n"):
            raise SimulationError("GPIO value must be 0 or 1")
        if self.device.direction != "output":
            raise SimulationError("GPIO must be configured as output")
        self.device.value = payload.strip() == b"1"
        return len(payload)

    def ioctl(self, request: int, value: int | None = None) -> int:
        self._check_open()
        if request == VirtualGPIOCharacterDevice.GPIO_GET_VALUE:
            return int(self.device.value)
        if request == VirtualGPIOCharacterDevice.GPIO_SET_DIRECTION:
            if not self.writable or value not in (0, 1):
                raise SimulationError("GPIO direction ioctl denied or invalid")
            self.device.direction = "output" if value else "input"
            return 0
        raise SimulationError("unsupported GPIO ioctl")

    def close(self) -> None:
        self.closed = True

    def _check_open(self) -> None:
        if self.closed:
            raise SimulationError("descriptor is closed")


class VirtualFilesystem:
    """Atomic rename journal model for power-loss-safe configuration writes."""

    def __init__(self) -> None:
        self.files: dict[str, bytes] = {}
        self.pending: tuple[str, bytes] | None = None
        self.fsync_count = 0
        self.rename_count = 0

    def write_atomic(self, path: str, payload: bytes,
                     fail_before_rename: bool = False) -> bool:
        self._validate_path(path)
        temporary = path + ".tmp"
        self.files[temporary] = bytes(payload)
        self.fsync_count += 1
        if fail_before_rename:
            self.pending = (path, self.files[temporary])
            return False
        self.files[path] = self.files.pop(temporary)
        self.rename_count += 1
        self.fsync_count += 1
        return True

    def recover(self) -> None:
        if self.pending is not None:
            path, payload = self.pending
            self.files[path] = payload
            self.files.pop(path + ".tmp", None)
            self.pending = None
            self.rename_count += 1

    def read(self, path: str) -> bytes:
        self._validate_path(path)
        return self.files[path]

    @staticmethod
    def _validate_path(path: str) -> None:
        if not path.startswith("/") or ".." in path.split("/"):
            raise SimulationError("filesystem path escapes sandbox")


class LoopbackReliableTransport:
    """Sequence/ack/retry teaching model over a deterministic packet link."""

    def __init__(self, delivered: list[bool], retries: int = 3) -> None:
        if not delivered or retries < 0:
            raise SimulationError("transport requires packet outcomes")
        self.delivered = delivered
        self.retries = retries
        self.attempts = 0
        self.sequence = 0

    def send(self, payload: bytes) -> tuple[int, bool]:
        if not payload:
            raise SimulationError("empty transport payload")
        sequence = self.sequence
        self.sequence += 1
        accepted = False
        for _ in range(self.retries + 1):
            accepted = self.delivered[self.attempts % len(self.delivered)]
            self.attempts += 1
            if accepted:
                break
        return sequence, accepted


@dataclass(frozen=True)
class BuildRecipe:
    name: str
    system: str
    target_triplet: str
    kernel_version: str
    rootfs: str
    packages: tuple[str, ...]

    def validate(self) -> None:
        if self.system not in {"Buildroot", "Yocto"}:
            raise SimulationError("recipe system must be Buildroot or Yocto")
        if not self.target_triplet or not self.kernel_version or not self.rootfs:
            raise SimulationError("cross-build recipe lacks target metadata")
        if not self.packages:
            raise SimulationError("recipe must declare at least one package")


def validate_build_recipes(recipes: list[BuildRecipe]) -> int:
    names: set[str] = set()
    for recipe in recipes:
        recipe.validate()
        if recipe.name in names:
            raise SimulationError("duplicate embedded image recipe")
        names.add(recipe.name)
    return len(names)


def build_simulated_rootfs(recipe: BuildRecipe, files: dict[str, bytes],
                           output_path: str) -> list[str]:
    """Package a tiny deterministic initramfs-like archive, not a Linux image."""
    recipe.validate()
    normalized: dict[str, bytes] = {}
    for path, payload in files.items():
        candidate = PurePosixPath(path)
        if candidate.is_absolute() or ".." in candidate.parts or not candidate.parts:
            raise SimulationError("rootfs entries must remain under archive root")
        normalized[str(candidate)] = bytes(payload)
    manifest = json.dumps({
        "image": recipe.name,
        "build_system": recipe.system,
        "target_triplet": recipe.target_triplet,
        "kernel_version": recipe.kernel_version,
        "filesystem": recipe.rootfs,
        "packages": list(recipe.packages),
        "simulated": True,
    }, sort_keys=True).encode("utf-8")
    normalized["etc/portfolio-build.json"] = manifest
    with tarfile.open(output_path, "w:gz") as archive:
        for path, payload in sorted(normalized.items()):
            info = tarfile.TarInfo(path)
            info.size = len(payload)
            info.mtime = 0
            info.mode = 0o644
            archive.addfile(info, io.BytesIO(payload))
    return sorted(normalized)
