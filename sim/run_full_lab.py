#!/usr/bin/env python3
"""Run deterministic software-in-the-loop robotics and embedded scenarios."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import zlib

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.embedded.debug import JTAGTap, swd_request_valid, swd_request
from sim.embedded.automotive import (
    CANFDFrame, CommunicationWatchdog, UDSEducationalNode, VirtualCANFDBus,
)
from sim.embedded.isa import RV32Instruction, RV32Interpreter
from sim.embedded.linux import (
    BuildRecipe, LoopbackReliableTransport, VirtualFilesystem,
    VirtualGPIOCharacterDevice, VirtualKernelModule, build_simulated_rootfs,
    validate_build_recipes,
)
from sim.embedded.platform import (
    BOARD_PROFILES, DCmotor, SimulatedCPU, VirtualADC, VirtualDMA, VirtualGPIO,
    VirtualI2CBus, VirtualTimer, VirtualUART, thermistor_celsius,
)
from sim.embedded.power import PowerManager, PowerProfile, Watchdog
from sim.embedded.memory_hierarchy import (
    MemoryHierarchy, SetAssociativeCache,
)
from sim.embedded.protocols import (
    CANFrame, VirtualCANBus,
)
from sim.embedded.protocols import uart_sample_bits, write_vcd
from sim.embedded.rtos import (
    FixedPriorityScheduler, PeriodicTask, Task, PriorityMutex,
    fixed_priority_response_times, simulate_interrupt_latency,
)
from sim.embedded.storage import (
    DualSlotBootloader, VirtualFlash, VirtualSDCard, WearLevelledEEPROM,
)
from sim.embedded.wireless import VirtualBLEPeripheral, VirtualWiFiLink
from sim.robotics_world import (
    DifferentialBackend, OccupancyMapper, Pose2, QoS, ROSLikeGraph,
    SafetyMonitor, SyntheticCamera, SyntheticIMU, SyntheticLidar, Transform3,
    Vector3, WheelImuYawFusion, astar_grid, randomized_drive_trials,
)


def run(output_dir: Path) -> dict[str, object]:
    output_dir.mkdir(parents=True, exist_ok=True)

    gpio = VirtualGPIO(BOARD_PROFILES["stm32f4"].gpio_pins)
    gpio.configure(5, "output")
    gpio.write(5, True)

    timer = VirtualTimer(72_000_000, 16)
    timer.configure(71, 50, 6000)
    pwm = timer.tick(500)

    motor = DCmotor()
    for _ in range(1000):
        motor.step(0.35, 0.001)

    adc = VirtualADC(12, 3.3)
    divider_code = adc.convert(1.65)
    sensor_voltage = adc.voltage(divider_code)
    sensor_resistance = 10_000.0 * sensor_voltage / (3.3 - sensor_voltage)
    temperature = thermistor_celsius(sensor_resistance)

    i2c = VirtualI2CBus()
    i2c.attach(0x48, lambda register: 0x1900 if register == 0 else 0)
    tmp102_word = i2c.read_word(0x48, 0)
    uart = VirtualUART(115_200, 16)
    uart_bytes = [ord("R"), ord("B"), ord("T")]
    uart_ok = [uart.receive(byte, 115_107) for byte in uart_bytes]

    card = VirtualSDCard(1024)
    card.initialize_spi(400_000)
    sector = bytearray(512)
    sector[:8] = b"SIMLOG01"
    card.write_sector(1, sector)
    sector_roundtrip = card.read_sector(1) == bytes(sector)

    dma = VirtualDMA(64)
    dma_target = bytearray(8)
    dma.transfer(b"ROBOTICS", dma_target, len(dma_target))
    can_bus = VirtualCANBus()
    can_winner = can_bus.arbitrate([
        CANFrame(0x220, b"slow"), CANFrame(0x100, b"stop")
    ])
    canfd_bus = VirtualCANFDBus(500_000, 2_000_000)
    canfd_duration_us = canfd_bus.duration_us(
        CANFDFrame(0x123, bytes(range(64)), bit_rate_switch=True)
    )
    uds = UDSEducationalNode({
        0xF190: b"1HGBH41JXMN109186",
        0xF40C: (3500).to_bytes(2, "big"),
    })
    uds_vin_response = uds.handle(b"\x22\xF1\x90")
    if uds_vin_response is None:
        raise RuntimeError("VIN read unexpectedly suppressed its diagnostic response")
    vehicle_watchdog = CommunicationWatchdog(timeout_ms=50)
    vehicle_watchdog.heartbeat(10)
    vehicle_link_state = [
        vehicle_watchdog.evaluate(59),
        vehicle_watchdog.evaluate(60),
    ]
    flash = VirtualFlash(4096, 256)
    flash.program(0, b"\xF0\x0F")
    flash.erase(0)
    journal = WearLevelledEEPROM(4, 16)
    journal.write(b"calibration-v1")
    journal.write(b"calibration-v2")
    firmware = DualSlotBootloader(1, b"baseline")
    candidate = b"candidate-v2"
    firmware_rollback = not firmware.update(
        2, candidate, zlib.crc32(candidate), b"signature",
        lambda version, image, signature: True,
        lambda slot: False,
    )
    firmware_updated = firmware.update(
        2, candidate, zlib.crc32(candidate), b"signature",
        lambda version, image, signature: True,
        lambda slot: True,
    )

    virtual_cpu = SimulatedCPU("ARMv7-M", 168_000_000)
    virtual_cpu.map_memory(0x08000000, 1_048_576, "flash", wait_cycles=2)
    virtual_cpu.map_memory(0x20000000, 196_608, "sram")
    virtual_cpu.registers[1:3] = [19, 23]
    isa_result = virtual_cpu.add(0, 1, 2)
    flash_access_cycles = virtual_cpu.access_memory(0x08000100)
    interrupt_entry_cycles = virtual_cpu.interrupt(5, "timer-update", 24)
    rv32 = RV32Interpreter([
        RV32Instruction("ADDI", rd=1, rs1=0, immediate=7),
        RV32Instruction("ADDI", rd=2, rs1=0, immediate=5),
        RV32Instruction("ADD", rd=3, rs1=1, rs2=2),
        RV32Instruction("LUI", rd=4, immediate=0x20000),
        RV32Instruction("SW", rs1=4, rs2=3),
        RV32Instruction("LW", rd=5, rs1=4),
        RV32Instruction("BEQ", rs1=5, rs2=3, immediate=8),
        RV32Instruction("ADDI", rd=6, rs1=0, immediate=1),
        RV32Instruction("EBREAK"),
    ])
    rv32_steps = rv32.run()
    l1 = SetAssociativeCache(32, 2, 1, hit_cycles=1, miss_cycles=3)
    l2 = SetAssociativeCache(64, 4, 2, hit_cycles=12, miss_cycles=30)
    hierarchy = MemoryHierarchy(l1, l2, backing_memory_cycles=80)
    cache_cycles = [hierarchy.read(address) for address in (0, 0, 32, 64, 64)]

    scheduler = FixedPriorityScheduler(context_switch_ticks=1)
    scheduler.add_task("sensor", 5, 4)
    scheduler.add_task("logger", 2, 2)
    schedule = scheduler.run()
    low_owner, high_waiter = Task("logger", 1, 1), Task("safety", 7, 1)
    mutex = PriorityMutex()
    mutex.acquire(low_owner)
    mutex.acquire(high_waiter)
    inherited_priority = low_owner.run_priority
    mutex.release(low_owner)
    mutex.release(high_waiter)
    response_times = fixed_priority_response_times([
        PeriodicTask("sensor", 7, 1, 5, 5),
        PeriodicTask("logger", 3, 2, 10, 10, blocking_ticks=1),
    ])
    latency_us = simulate_interrupt_latency(168_000_000, 12, 24, 8)

    power = PowerManager(PowerProfile(45.0, 7.0, 0.25, 3.3))
    power.step("active", 10)
    power.step("light", 20)
    power.step("deep", 70)
    watchdog = Watchdog(0.5)
    watchdog_reset = watchdog.advance(0.6)

    ble = VirtualBLEPeripheral("C0:FF:EE:00:00:01", "robot-telemetry", mtu=64)
    ble.advertise(b"RBT")
    ble.connect(48)
    ble_chunks = ble.notify(bytes(range(100)))
    wifi = VirtualWiFiLink([False, False, True], max_retries=3)
    wifi_ok = wifi.send(b"robot-status")

    linux_device = VirtualGPIOCharacterDevice()
    handle = linux_device.open(writable=True)
    handle.ioctl(linux_device.GPIO_SET_DIRECTION, 1)
    handle.write(b"1")
    gpio_readback = handle.read().decode().strip()
    fs = VirtualFilesystem()
    fs.write_atomic("/etc/robot.conf", b"mode=safe")
    transport = LoopbackReliableTransport([False, True], retries=2)
    network_sequence, network_ok = transport.send(b"status")
    module = VirtualKernelModule(("char-device", "sysfs"))
    module.load()
    module_unload_order = module.unload()
    recipes_validated = validate_build_recipes([
        BuildRecipe("buildroot-demo", "Buildroot", "aarch64-linux-gnu",
                    "6.6", "ext4", ("busybox",)),
        BuildRecipe("yocto-demo", "Yocto", "arm-poky-linux-gnueabi",
                    "6.6", "wic", ("systemd",)),
    ])
    with tempfile.TemporaryDirectory(prefix="portfolio-rootfs-") as temp_dir:
        rootfs_file = Path(temp_dir) / "portfolio-rootfs.tar.gz"
        simulated_rootfs_paths = build_simulated_rootfs(
            BuildRecipe("robot-demo", "Buildroot", "aarch64-linux-gnu",
                        "6.6", "ext4", ("busybox",)),
            {"bin/robot-agent": b"reference simulator payload"},
            str(rootfs_file),
        )
        simulated_rootfs_bytes = rootfs_file.stat().st_size

    tap = JTAGTap()
    tap.reset()
    tap.clock(0)
    tap.clock(1)
    tap.clock(0)
    swd_valid = swd_request_valid(swd_request(True, True, 0x8))

    robot = DifferentialBackend("gazebo-like")
    robot.drive_for(0.5, 0.5, 1.0)
    path_file = output_dir / "robot_path.csv"
    with path_file.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["x_m", "y_m", "yaw_rad"])
        for pose in robot.world.path:
            writer.writerow([f"{pose.x:.6f}", f"{pose.y:.6f}", f"{pose.yaw:.6f}"])

    obstacles = [(0.8, 0.0), (0.5, 0.6), (1.2, 0.8)]
    lidar = SyntheticLidar(obstacles, angular_step_deg=5.0)
    scan = lidar.scan(Pose2(0, 0, 0))
    mapper = OccupancyMapper()
    mapper.integrate_scan(Pose2(0, 0, 0), lidar.angles, scan)
    camera = SyntheticCamera()
    camera_x, camera_y, camera_pixels = camera.detect_green_blob(19, 12)
    imu = SyntheticIMU(11).sample(0.2, 0.05)
    yaw_filter = WheelImuYawFusion()
    for sample_index in range(100):
        yaw_filter.update(0.2, 0.002 * sample_index, 0.01)
    graph = ROSLikeGraph()
    graph.subscribe("localizer", "/scan", QoS(10, reliable=True))
    scan_published = graph.publish("lidar", "/scan", tuple(scan))
    received_scan = graph.take("localizer")
    transform = Transform3(Vector3(1, 0, 0), math.pi / 2).apply(Vector3(1, 0, 0))
    planned_path = astar_grid(
        8, 8, {(3, 0), (3, 1), (3, 2), (3, 3)}, (0, 0), (7, 0)
    )
    randomized = randomized_drive_trials(seed=2026, trials=50)
    safety = SafetyMonitor()
    safe_sample = safety.sample(25, 0.4, 0.01)
    fault_latched = not safety.sample(25, 4.5, 0.01)

    pwm_uart = uart_sample_bits(ord("R")) * 16
    analyzer_signals = {
        "pwm": pwm,
        "uart_tx": (pwm_uart + [1] * len(pwm))[:len(pwm)],
        "gpio_led": [int(gpio.read(5))] * len(pwm),
    }
    vcd_file = output_dir / "pwm_uart.vcd"
    write_vcd(str(vcd_file), analyzer_signals)

    report = {
        "notice": "All values are deterministic software simulations, not board measurements.",
        "embedded": {
            "profiles": {key: value.architecture for key, value in BOARD_PROFILES.items()},
            "gpio_led": int(gpio.read(5)),
            "pwm_hz": round(timer.pwm_hz, 3),
            "pwm_high_cycles_of_500": sum(pwm),
            "motor_speed_rad_s": round(motor.angular_velocity_rad_s, 6),
            "motor_current_a": round(motor.current_a, 6),
            "adc_code_1v65": divider_code,
            "thermistor_temperature_c": round(temperature, 4),
            "tmp102_register": f"0x{tmp102_word:04X}",
            "uart_bytes_accepted": sum(uart_ok),
            "sd_sector_roundtrip": sector_roundtrip,
            "dma_payload": bytes(dma_target).decode("ascii"),
            "can_arbitration_winner": f"0x{can_winner.identifier:03X}",
            "can_fd_64_byte_frame_us": round(canfd_duration_us, 3),
            "uds_vin_response_hex": uds_vin_response.hex(),
            "uds_session": uds.session,
            "vehicle_link_healthy_at_49_50_ms": vehicle_link_state,
            "flash_erase_count": flash.erase_counts[0],
            "eeprom_latest_record": journal.latest().payload.decode(),
            "bootloader_health_failure_rolled_back": firmware_rollback,
            "bootloader_valid_image_activated": firmware_updated,
            "bootloader_active_version": firmware.active.version,
            "armv7m_virtual_add_result": isa_result,
            "flash_wait_cycles": flash_access_cycles,
            "modeled_timer_irq_entry_cycles": interrupt_entry_cycles,
            "rv32i_steps_to_ebreak": rv32_steps,
            "rv32i_registers_x3_x5_x6": [
                rv32.registers[3], rv32.registers[5], rv32.registers[6]
            ],
            "rv32i_simulated_cycles": rv32.cycles,
            "cache_read_cycles": cache_cycles,
            "cache_l1_hits": l1.hits,
            "cache_l1_misses": l1.misses,
            "cache_backing_memory_accesses": hierarchy.backing_memory_accesses,
            "rtos_first_dispatches": schedule[:4],
            "mutex_inherited_priority": inherited_priority,
            "rtos_response_times_ticks": {
                result.name: result.response_ticks for result in response_times
            },
            "rtos_deadlines_met": {
                result.name: result.schedulable for result in response_times
            },
            "modeled_interrupt_latency_us": round(latency_us, 6),
            "power_average_current_ma": round(power.average_current_ma, 6),
            "watchdog_reset_injected": watchdog_reset,
            "ble_notification_chunks": [len(chunk) for chunk in ble_chunks],
            "wifi_delivery_after_retries": wifi_ok,
            "linux_gpio_readback": gpio_readback,
            "filesystem_config": fs.read("/etc/robot.conf").decode(),
            "network_sequence_delivered": [network_sequence, network_ok],
            "kernel_module_unload_order": module_unload_order,
            "build_recipes_validated": recipes_validated,
            "simulated_rootfs_paths": simulated_rootfs_paths,
            "jtag_state_after_reset_and_scan": tap.state,
            "swd_request_parity_valid": swd_valid,
        },
        "robotics": {
            "gazebo_like_fixed_step_s": robot.dt_s,
            "gazebo_like_final_pose": {
                "x_m": round(robot.world.pose.x, 6),
                "y_m": round(robot.world.pose.y, 6),
                "yaw_rad": round(robot.world.pose.yaw, 6),
            },
            "lidar_valid_ranges": sum(0 < value < lidar.max_range for value in scan),
            "occupancy_cells_observed": mapper.occupied_count(),
            "camera_blob_centroid_px": [round(camera_x, 3), round(camera_y, 3)],
            "camera_blob_pixels": camera_pixels,
            "imu_seeded_sample": [round(value, 6) for value in imu],
            "wheel_imu_fused_yaw_rad": round(yaw_filter.yaw, 6),
            "ros_like_reliable_scan_delivered": scan_published and received_scan is not None,
            "frame_transform_xy_m": [round(transform.x, 6), round(transform.y, 6)],
            "astar_waypoints": len(planned_path),
            "domain_randomization_trials": len(randomized),
            "domain_randomization_x_range_m": round(max(randomized) - min(randomized), 6),
            "safety_nominal_sample_passed": safe_sample,
            "safety_overcurrent_latched": fault_latched,
        },
        "artifacts": {
            "robot_path_csv": path_file.name,
            "logic_analyzer_vcd": vcd_file.name,
            "simulated_rootfs_entries": simulated_rootfs_paths,
            "simulated_rootfs_archive_bytes": simulated_rootfs_bytes,
            "samples_in_path": len(robot.world.path),
        },
    }
    (output_dir / "full_lab_results.json").write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=ROOT / "build/sim-results")
    args = parser.parse_args()
    report = run(args.output)
    print(json.dumps({
        "results": str(args.output / "full_lab_results.json"),
        "robot_path_samples": report["artifacts"]["samples_in_path"],
        "pwm_hz": report["embedded"]["pwm_hz"],
        "motor_speed_rad_s": report["embedded"]["motor_speed_rad_s"],
        "temperature_c": report["embedded"]["thermistor_temperature_c"],
        "can_winner": report["embedded"]["can_arbitration_winner"],
        "astar_waypoints": report["robotics"]["astar_waypoints"],
        "domain_randomization_range_m": report["robotics"]["domain_randomization_x_range_m"],
        "vcd": str(args.output / report["artifacts"]["logic_analyzer_vcd"]),
        "simulated_rootfs_bytes": report["artifacts"]["simulated_rootfs_archive_bytes"],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
