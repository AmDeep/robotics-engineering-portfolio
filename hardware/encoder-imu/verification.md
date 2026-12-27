# Reference board budget and simulation

These calculations are first-pass assumptions for the concept BOM, not measured
part specifications.

## 3.3 V rail budget

| Load | Assumed peak current |
| --- | ---: |
| IMU | 8 mA |
| MCU/input capture | 10 mA |
| I²C pull-ups, both lines low | 1.40 mA (`2 × 3.3 V / 4.7 kΩ`) |
| Status LED | 2 mA |
| **Total** | **21.40 mA** |

At 5 V input, a linear 3.3 V regulator would dissipate approximately
`(5.0 - 3.3) × 0.0214 = 0.0364 W` at this assumed load. A 150 mA output target
provides current margin in this scenario, but does not prove regulator
stability, thermal margin, transient response, or battery runtime. Select the
regulator and protection parts from current datasheets before layout.

## Encoder input

The example uses 1 kΩ series resistors and optional 10 kΩ pull-ups to 3.3 V.
Each asserted open-collector channel then sinks about `3.3 V / 10 kΩ = 0.33 mA`.
At a 20 kHz edge rate, validate rise time against cable capacitance; the
first-order `10 kΩ × 100 pF` RC assumption gives a 1 μs time constant. Reduce
pull-up resistance or add a Schmitt-trigger buffer only after checking the
encoder output ratings and EMC constraints.

## Acceptance sequence before fabrication

1. Run schematic ERC and PCB DRC with exact selected symbols, footprints, and
   manufacturing rules.
2. Measure 3.3 V startup, ripple, and regulator temperature under the actual
   sensor/host load.
3. Check I²C rise time with the assembled bus/cable and verify at 100/400 kHz.
4. Inject encoder edges through the expected cable, then check missed counts,
   phase order, and noise rejection.
5. Verify connector pinout, ESD behavior, mounting clearances, and all external
   voltage limits.

None of those physical checks has been run. This package includes only the
interface proposal, a simulated current budget, a bill of materials, and a
visual placement concept.
