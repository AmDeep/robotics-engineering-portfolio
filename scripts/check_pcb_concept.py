#!/usr/bin/env python3
"""Validate the educational board concept's BOM, net names, and load budget."""

import csv
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "hardware/encoder-imu"


def main() -> int:
    with (BOARD / "bom.csv").open(newline="", encoding="utf-8") as stream:
        bom = list(csv.DictReader(stream))
    with (BOARD / "netlist.csv").open(newline="", encoding="utf-8") as stream:
        netlist = list(csv.DictReader(stream))
    ET.parse(BOARD / "board-concept.svg")

    required_refs = {"J1", "U1", "U2", "J2", "J3-J4", "R1-R2", "C1-C4"}
    present_refs = {row["Ref"] for row in bom}
    required_nets = {"VIN_5V", "GND", "VDD_3V3", "I2C_SDA", "I2C_SCL",
                     "ENC_L_A", "ENC_L_B", "ENC_R_A", "ENC_R_B"}
    present_nets = {row["Net"] for row in netlist}
    if not required_refs <= present_refs:
        raise SystemExit(f"missing BOM references: {sorted(required_refs - present_refs)}")
    if not required_nets <= present_nets:
        raise SystemExit(f"missing interface nets: {sorted(required_nets - present_nets)}")

    supply_v, regulator_ma = 5.0, 150.0
    loads_ma = {"imu": 8.0, "host_logic": 10.0, "i2c_pullups": 1.4, "led": 2.0}
    total_ma = sum(loads_ma.values())
    regulator_loss_w = (supply_v - 3.3) * total_ma / 1000.0
    if total_ma >= regulator_ma or regulator_loss_w >= 0.1:
        raise SystemExit("assumed regulator budget exceeds concept constraints")
    print(
        f"PCB concept check passed: {len(bom)} BOM rows, {len(netlist)} nets, "
        f"{total_ma:.2f} mA assumed 3V3 load, {regulator_loss_w:.4f} W linear loss."
    )
    print("This structural check is not KiCad ERC/DRC or fabrication approval.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
