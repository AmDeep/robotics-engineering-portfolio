import unittest

from sim.embedded.automotive import (
    CANFDFrame, CommunicationWatchdog, UDSEducationalNode,
    VirtualCANFDBus,
)
from sim.embedded.platform import SimulationError


class AutomotiveTests(unittest.TestCase):
    def test_can_fd_data_rate_switch_and_payload_limits(self):
        bus = VirtualCANFDBus()
        frame = CANFDFrame(0x123, bytes(range(64)), bit_rate_switch=True)
        slower = CANFDFrame(0x123, bytes(range(64)), bit_rate_switch=False)
        self.assertLess(bus.duration_us(frame), bus.duration_us(slower))
        self.assertGreater(bus.duration_us(frame), 0)
        with self.assertRaises(SimulationError):
            CANFDFrame(0x800, b"")
        with self.assertRaises(SimulationError):
            CANFDFrame(0x123, bytes(65))

    def test_uds_read_data_session_control_and_negative_responses(self):
        node = UDSEducationalNode({
            0xF190: b"1HGBH41JXMN109186",
            0xF40C: (3500).to_bytes(2, "big"),
        })
        self.assertEqual(node.handle(b"\x22\xF1\x90"),
                         b"\x62\xF1\x90" + b"1HGBH41JXMN109186")
        self.assertEqual(node.handle(b"\x10\x03")[:2], b"\x50\x03")
        self.assertEqual(node.session, 3)
        self.assertEqual(node.handle(b"\x22\x12\x34"), b"\x7F\x22\x31")
        self.assertEqual(node.handle(b"\x22\xF1"), b"\x7F\x22\x13")
        self.assertEqual(node.handle(b"\x99"), b"\x7F\x99\x11")
        self.assertIsNone(node.handle(b"\x3E\x80"))
        self.assertEqual(node.handle(b"\x3E\x00"), b"\x7E\x00")

    def test_communication_timeout_requests_safe_outputs(self):
        watchdog = CommunicationWatchdog(timeout_ms=50)
        self.assertFalse(watchdog.evaluate(0))
        watchdog.heartbeat(10)
        self.assertTrue(watchdog.evaluate(59))
        self.assertFalse(watchdog.evaluate(60))
        watchdog.heartbeat(61)
        self.assertTrue(watchdog.evaluate(110))
        with self.assertRaises(SimulationError):
            watchdog.heartbeat(60)


if __name__ == "__main__":
    unittest.main()
