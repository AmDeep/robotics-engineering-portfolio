import unittest

from sim.embedded.platform import SimulationError
from sim.embedded.wireless import Advertisement, VirtualBLEPeripheral, VirtualWiFiLink


class WirelessTests(unittest.TestCase):
    def test_ble_advertise_connect_mtu_and_notifications(self):
        peripheral = VirtualBLEPeripheral("C0:FF:EE:00:00:01", "1234", mtu=64)
        peripheral.advertise(b"robot")
        self.assertEqual(peripheral.connect(32), 32)
        chunks = peripheral.notify(bytes(range(60)))
        self.assertEqual([len(chunk) for chunk in chunks], [29, 29, 2])
        with self.assertRaises(SimulationError):
            Advertisement("device", "service", bytes(32))

    def test_wifi_packet_loss_retry_and_failure(self):
        recovering = VirtualWiFiLink([False, True], max_retries=2)
        self.assertTrue(recovering.send(b"position"))
        self.assertEqual(recovering.transmissions, 2)
        dropping = VirtualWiFiLink([False], max_retries=1)
        self.assertFalse(dropping.send(b"command"))


if __name__ == "__main__":
    unittest.main()
