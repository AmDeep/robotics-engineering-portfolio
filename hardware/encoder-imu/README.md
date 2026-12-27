# Encoder and IMU carrier — reference design

This is an educational low-voltage carrier concept, not a manufacturing release.
It is intentionally limited to sensing and logic-level interfaces; **it is not
a motor driver**.

## Assumed requirements

- 5 V protected input, 3.3 V logic rail, 150 mA regulator design target.
- 6-axis IMU connected over I²C at 400 kHz; optional SPI footprint is reserved.
- Two quadrature encoder inputs, 3.3 V logic, up to 20 kHz edge rate per channel.
- 4-pin host connector: 3V3, GND, SDA, SCL; encoder signals use a separate 6-pin
  connector (3V3, GND, A/B for each wheel).
- 40 mm × 30 mm two-layer board concept, four 2.2 mm mounting holes.

## Files

- `board-concept.svg`: annotated top-level placement/routing concept.
- `bom.csv`: functional BOM with assumptions, not approved manufacturer part
  numbers.
- `netlist.csv`: proposed signal/power connections.
- `verification.md`: budget arithmetic and simulated checks.

## Electrical boundaries

Use 4.7 kΩ I²C pull-ups to 3.3 V, a 100 nF decoupling capacitor at each IC,
series resistors on encoder inputs, and low-capacitance ESD protection at the
connectors. Check the selected IMU datasheet, pull-up loading, connector pinout,
creepage, regulator thermal dissipation, and encoder voltage before creating a
fabrication design. Do not connect a motor winding or motor supply to this
carrier.

This repository does not include KiCad-generated schematic/board files and has
not run KiCad electrical-rule or design-rule checks. The SVG and CSV files make
the interfaces reviewable; they are not a substitute for a validated PCB CAD
project.
