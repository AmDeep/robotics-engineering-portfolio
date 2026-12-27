"""JTAG TAP and SWD request models for probe/debugger learning."""

from __future__ import annotations

from .platform import SimulationError


TAP_TRANSITIONS = {
    "Test-Logic-Reset": ("Run-Test/Idle", "Test-Logic-Reset"),
    "Run-Test/Idle": ("Run-Test/Idle", "Select-DR-Scan"),
    "Select-DR-Scan": ("Capture-DR", "Select-IR-Scan"),
    "Capture-DR": ("Shift-DR", "Exit1-DR"),
    "Shift-DR": ("Shift-DR", "Exit1-DR"),
    "Exit1-DR": ("Pause-DR", "Update-DR"),
    "Pause-DR": ("Pause-DR", "Exit2-DR"),
    "Exit2-DR": ("Shift-DR", "Update-DR"),
    "Update-DR": ("Run-Test/Idle", "Select-DR-Scan"),
    "Select-IR-Scan": ("Capture-IR", "Test-Logic-Reset"),
    "Capture-IR": ("Shift-IR", "Exit1-IR"),
    "Shift-IR": ("Shift-IR", "Exit1-IR"),
    "Exit1-IR": ("Pause-IR", "Update-IR"),
    "Pause-IR": ("Pause-IR", "Exit2-IR"),
    "Exit2-IR": ("Shift-IR", "Update-IR"),
    "Update-IR": ("Run-Test/Idle", "Select-DR-Scan"),
}


class JTAGTap:
    def __init__(self) -> None:
        self.state = "Test-Logic-Reset"
        self.history = [self.state]

    def clock(self, tms: int) -> str:
        if tms not in (0, 1):
            raise SimulationError("TMS must be a bit")
        self.state = TAP_TRANSITIONS[self.state][tms]
        self.history.append(self.state)
        return self.state

    def reset(self) -> None:
        for _ in range(5):
            self.clock(1)


def swd_request(ap: bool, read: bool, address: int) -> int:
    if address not in (0x0, 0x4, 0x8, 0xC):
        raise SimulationError("SWD register address must be word-aligned low bits")
    a2 = (address >> 2) & 1
    a3 = (address >> 3) & 1
    fields = [1, int(ap), int(read), a2, a3]
    parity = sum(fields[1:]) & 1
    bits = fields + [parity, 0, 1]
    return sum(bit << index for index, bit in enumerate(bits))


def swd_request_valid(request: int) -> bool:
    if request < 0 or request > 0xFF:
        return False
    bits = [(request >> index) & 1 for index in range(8)]
    return (
        bits[0] == 1 and bits[6] == 0 and bits[7] == 1
        and (sum(bits[1:5]) & 1) == bits[5]
    )
