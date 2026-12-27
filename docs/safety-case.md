# Educational safety case and fault coverage

This is an instructional hazard-control exercise, not a standards assessment,
certification, or permission to operate a robot around people.

| Hazard | Assumed safe response | Executable evidence |
| --- | --- | --- |
| E-stop asserted | Latch motion inhibit until explicit safe reset | `SafetyMonitor`, fault-latch test |
| Current above 4 A | Latch and command zero effort | Over-current fault injection |
| Sensor sample older than 100 ms | Latch and require explicit reset | Stale-data condition in `SafetyMonitor` |
| Temperature at/above 75 °C | Latch and inhibit drive | Thermal threshold model |
| Firmware health check fails after update | Keep old A/B slot active | Dual-slot bootloader rollback test |
| Watchdog not serviced for 500 ms | Model a reset event | Watchdog test |
| Network command delivery fails | Return failure; do not invent an ACK | Wi-Fi and loopback retry tests |
| Scheduler has no runnable task | Report deadlock instead of silently continuing | Fixed-priority scheduler model |

The current thresholds are simulation assumptions. A real safety process also
needs hazard analysis, independent stop paths, fault-tolerant hardware,
validated timing, environmental testing, traceability, review, and the
applicable standards. No SIL/ASIL level or compliance is claimed.
