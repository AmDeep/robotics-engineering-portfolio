# QEMU / Renode exercise

The dependency-free `SimulatedCPU` and `VirtualGPIO` modules provide a small
reference machine for memory-map, register, interrupt, and DMA exercises. They
are **not** QEMU or Renode emulators and do not execute the cross-assembled
objects.

When QEMU/Renode and a target ELF are available:

1. Build the ARMv7-M or AArch64 example with a matching cross-compiler and
   linker script.
2. Define flash, SRAM, GPIO, timer, UART, and interrupt-controller addresses
   from the chosen board manual.
3. Run a blink/timer/UART scenario under the emulator and capture output.
4. Compare event counts and register values to the virtual-board JSON output.
5. Record emulator version, board model, ELF hash, clock, and deviations.

The checked-in workflow only cross-assembles small architecture examples; it
does not claim emulator execution.
