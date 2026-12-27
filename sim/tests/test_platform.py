import tempfile
import unittest
from pathlib import Path

from sim.embedded.debug import JTAGTap, swd_request, swd_request_valid
from sim.embedded.platform import (
    BOARD_PROFILES, DCmotor, RegisterMap, SimulatedCPU, SimulationError,
    VirtualADC, VirtualDAC, VirtualDMA, VirtualGPIO, VirtualI2CBus,
    VirtualTimer, VirtualUART, rc_cutoff_hz, thermistor_celsius,
    voltage_divider_mv,
)
from sim.embedded.power import PowerManager, PowerProfile, Watchdog
from sim.embedded.protocols import (
    CANFrame, USBSetupPacket, VirtualCANBus, VirtualSPIBus, uart_sample_bits,
    write_vcd,
)
from sim.embedded.storage import (
    DualSlotBootloader, VirtualFlash, VirtualSDCard, WearLevelledEEPROM,
)
import zlib


class PlatformTests(unittest.TestCase):
    def test_board_profiles_and_cpu_wraparound(self):
        self.assertEqual(BOARD_PROFILES["stm32f4"].architecture, "ARM Cortex-M4")
        self.assertEqual(BOARD_PROFILES["atmega328p"].adc_bits, 10)
        cpu = SimulatedCPU("RV32I", 100_000_000)
        cpu.registers[1] = 0xFFFFFFFF
        cpu.registers[2] = 1
        self.assertEqual(cpu.add(3, 1, 2), 0)
        cpu.add(0, 1, 2)
        self.assertEqual(cpu.registers[0], 0)
        avr = SimulatedCPU("AVR", 16_000_000)
        avr.registers[1:3] = [250, 10]
        self.assertEqual(avr.add(4, 1, 2), 4)
        arm64 = SimulatedCPU("AArch64", 1_000_000_000)
        arm64.registers[1:3] = [(1 << 64) - 1, 1]
        self.assertEqual(arm64.add(0, 1, 2), 0)

    def test_memory_map_bounds_latency_and_mmio_mask(self):
        cpu = SimulatedCPU("ARMv7-M", 168_000_000)
        cpu.map_memory(0x20000000, 1024, "sram", wait_cycles=0)
        self.assertEqual(cpu.access_memory(0x20000010), 1)
        with self.assertRaises(SimulationError):
            cpu.map_memory(0x20000300, 1024, "overlap")
        with self.assertRaises(SimulationError):
            cpu.access_memory(0x1000)
        registers = RegisterMap()
        registers.map_register(0x40000000, 0xFFFF0000, 0x000000FF)
        registers.write(0x40000000, 0x12345678)
        self.assertEqual(registers.read(0x40000000), 0xFFFF0078)

    def test_gpio_direction_bounds_and_bit_registers(self):
        gpio = VirtualGPIO(23)
        with self.assertRaises(SimulationError):
            gpio.write(4, True)
        gpio.configure(4, "output")
        gpio.write(4, True)
        self.assertTrue(gpio.read(4))
        with self.assertRaises(SimulationError):
            gpio.configure(23, "output")

    def test_timer_pwm_frequency_and_overflow(self):
        timer = VirtualTimer(72_000_000, 16)
        timer.configure(71, 50, 6000)
        self.assertEqual(timer.pwm_hz, 20_000)
        self.assertEqual(sum(timer.tick(50)), 30)
        self.assertEqual(timer.overflow_count, 1)
        with self.assertRaises(SimulationError):
            timer.configure(0, 65_537)

    def test_adc_dac_and_analog_models(self):
        adc = VirtualADC(12, 3.3)
        self.assertEqual(adc.convert(-1), 0)
        self.assertEqual(adc.convert(4), 4095)
        self.assertAlmostEqual(adc.voltage(2048), 3.3 * 2048 / 4095)
        dac = VirtualDAC(12, 3.3)
        self.assertEqual(dac.output(0), 0)
        self.assertAlmostEqual(voltage_divider_mv(3300, 10_000, 10_000), 1650)
        self.assertAlmostEqual(rc_cutoff_hz(1000, 100e-9), 1591.549, places=2)
        self.assertAlmostEqual(thermistor_celsius(10_000), 25.0, places=3)

    def test_motor_dynamics_both_directions(self):
        motor = DCmotor()
        for _ in range(100):
            motor.step(0.5, 0.001)
        self.assertGreater(motor.angular_velocity_rad_s, 0)
        self.assertGreater(motor.current_a, 0)
        motor.step(-0.5, 0.001)
        self.assertLess(motor.current_a, 0)

    def test_i2c_ack_and_nack(self):
        bus = VirtualI2CBus()
        bus.attach(0x48, lambda register: 0x1900 if register == 0 else 0)
        self.assertEqual(bus.read_word(0x48, 0), 0x1900)
        with self.assertRaises(SimulationError):
            bus.read_word(0x49, 0)

    def test_uart_baud_mismatch_and_ring_overrun(self):
        uart = VirtualUART(115_200, ring_capacity=2)
        self.assertTrue(uart.receive(65, 115_107))
        self.assertTrue(uart.receive(66, 115_107))
        self.assertFalse(uart.receive(67, 115_107))
        self.assertEqual(uart.overflows, 1)
        self.assertFalse(uart.receive(68, 9_600))
        self.assertEqual(uart.read(), 65)

    def test_dma_transfer_bounds(self):
        dma = VirtualDMA(8)
        target = bytearray(4)
        self.assertEqual(dma.transfer(b"data", target, 4), 4)
        self.assertEqual(target, b"data")
        with self.assertRaises(SimulationError):
            dma.transfer(b"123456789", bytearray(9), 9)

    def test_flash_one_to_zero_and_sector_erase(self):
        flash = VirtualFlash(512, 256)
        flash.program(0, b"\xf0")
        flash.program(0, b"\xe0")
        self.assertEqual(flash.read(0, 1), b"\xe0")
        with self.assertRaises(SimulationError):
            flash.program(0, b"\xff")
        flash.erase(0)
        self.assertEqual(flash.read(0, 1), b"\xff")
        self.assertEqual(flash.erase_counts[0], 1)

    def test_ab_bootloader_signature_health_and_rollback(self):
        boot = DualSlotBootloader(1, b"known-good")
        verify = lambda version, image, signature: signature == (
            f"sig-{version}".encode() + image
        )
        candidate = b"firmware-v2"
        checksum = zlib.crc32(candidate)
        self.assertFalse(boot.update(
            2, candidate, checksum, b"bad",
            verify, lambda slot: True
        ))
        self.assertFalse(boot.update(
            2, candidate, checksum, b"sig-2" + candidate,
            verify, lambda slot: False
        ))
        self.assertEqual(boot.active.version, 1)
        self.assertEqual(boot.rollback_count, 1)
        self.assertTrue(boot.update(
            2, candidate, checksum, b"sig-2" + candidate,
            verify, lambda slot: True
        ))
        self.assertEqual(boot.active.image, candidate)
        self.assertFalse(boot.update(
            1, b"old", zlib.crc32(b"old"), b"sig-1old",
            verify, lambda slot: True
        ))

    def test_eeprom_wear_level_and_corruption_recovery(self):
        journal = WearLevelledEEPROM(3, 8)
        for value in (b"one", b"two", b"tri", b"four"):
            journal.write(value)
        latest = journal.latest()
        self.assertEqual(latest.payload, b"four")
        journal.inject_corruption(latest.sequence % 3)
        self.assertEqual(journal.latest().payload, b"tri")

    def test_sd_spi_initialization_sectors_and_files(self):
        card = VirtualSDCard(128)
        with self.assertRaises(SimulationError):
            card.write_sector(0, bytes(512))
        card.initialize_spi(400_000)
        card.write_sector(2, b"R" * 512)
        self.assertEqual(card.read_sector(2), b"R" * 512)
        card.append_file("/logs/telemetry.bin", b"record")
        self.assertEqual(card.read_file("/logs/telemetry.bin"), b"record")
        with self.assertRaises(SimulationError):
            card.append_file("/../escape", b"bad")

    def test_classic_can_arbitration_and_usb_setup(self):
        bus = VirtualCANBus(500_000)
        low = CANFrame(0x300, b"\x01")
        high = CANFrame(0x100, b"\x02\x03")
        self.assertEqual(bus.arbitrate([low, high]), high)
        self.assertGreater(bus.duration_us(high), 0)
        with self.assertRaises(SimulationError):
            CANFrame(0x800, b"")
        packet = bytes((0x80, 6, 0, 1, 0, 0, 64, 0))
        self.assertEqual(USBSetupPacket.parse(packet).length, 64)
        with self.assertRaises(SimulationError):
            USBSetupPacket.parse(packet[:-1])

    def test_spi_mode_clock_and_duplex(self):
        bus = VirtualSPIBus(mode=0, maximum_hz=1_000_000)
        self.assertEqual(bus.transfer(b"\x9F", b"\xEF", 400_000, 0), b"\xEF")
        with self.assertRaises(SimulationError):
            bus.transfer(b"\x00", b"\x00", 2_000_000, 0)
        with self.assertRaises(SimulationError):
            bus.transfer(b"\x00", b"\x00", 400_000, 3)

    def test_power_budget_and_watchdog(self):
        manager = PowerManager(PowerProfile(40, 8, 0.2, 3.3))
        manager.step("active", 10)
        manager.step("deep", 90)
        self.assertAlmostEqual(manager.average_current_ma, 4.18, places=2)
        watchdog = Watchdog(0.5)
        self.assertFalse(watchdog.advance(0.4))
        self.assertTrue(watchdog.advance(0.2))
        self.assertEqual(watchdog.reset_count, 1)

    def test_jtag_swd_and_waveform_capture(self):
        tap = JTAGTap()
        tap.clock(0)
        tap.clock(1)
        tap.clock(0)
        self.assertIn("Capture-DR", tap.history)
        tap.reset()
        self.assertEqual(tap.state, "Test-Logic-Reset")
        request = swd_request(ap=True, read=True, address=0x8)
        self.assertTrue(swd_request_valid(request))
        self.assertFalse(swd_request_valid(request ^ 0x20))
        self.assertEqual(len(uart_sample_bits(0xA5)), 10)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.vcd"
            write_vcd(str(path), {"pwm": [0, 1, 1, 0], "irq": [0, 0, 1, 0]})
            self.assertIn("$var wire 1", path.read_text())


if __name__ == "__main__":
    unittest.main()
