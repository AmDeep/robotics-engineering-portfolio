import unittest
import tarfile
import tempfile

from sim.embedded.linux import (
    BuildRecipe, LoopbackReliableTransport, ModuleState,
    build_simulated_rootfs,
    VirtualFilesystem, VirtualGPIOCharacterDevice, VirtualKernelModule,
    validate_build_recipes,
)
from sim.embedded.platform import SimulationError


class LinuxTargetTests(unittest.TestCase):
    def test_module_lifecycle_rolls_back_partial_init(self):
        module = VirtualKernelModule(("char-major", "device", "sysfs"))
        self.assertFalse(module.load(fail_after=2))
        self.assertEqual(module.state, ModuleState.FAILED)
        self.assertEqual(module.acquired, [])
        self.assertTrue(module.load())
        self.assertEqual(module.unload(), ["sysfs", "device", "char-major"])

    def test_gpio_device_permissions_and_ioctl(self):
        device = VirtualGPIOCharacterDevice()
        readonly = device.open()
        self.assertEqual(readonly.read(), b"0\n")
        with self.assertRaises(SimulationError):
            readonly.write(b"1")
        writable = device.open(writable=True)
        writable.ioctl(device.GPIO_SET_DIRECTION, 1)
        writable.write(b"1\n")
        self.assertEqual(writable.ioctl(device.GPIO_GET_VALUE), 1)
        writable.close()
        with self.assertRaises(SimulationError):
            writable.read()

    def test_filesystem_atomic_write_and_recovery(self):
        fs = VirtualFilesystem()
        self.assertTrue(fs.write_atomic("/etc/robot.conf", b"v1"))
        self.assertFalse(fs.write_atomic("/etc/robot.conf", b"v2", True))
        self.assertEqual(fs.read("/etc/robot.conf"), b"v1")
        fs.recover()
        self.assertEqual(fs.read("/etc/robot.conf"), b"v2")
        with self.assertRaises(SimulationError):
            fs.write_atomic("/../../etc/passwd", b"bad")

    def test_loopback_retry_sequence_and_total_loss(self):
        link = LoopbackReliableTransport([False, True, True], retries=2)
        self.assertEqual(link.send(b"telemetry"), (0, True))
        self.assertEqual(link.send(b"command"), (1, True))
        dead_link = LoopbackReliableTransport([False], retries=1)
        self.assertEqual(dead_link.send(b"lost"), (0, False))

    def test_buildroot_and_yocto_metadata_manifests(self):
        recipes = [
            BuildRecipe("rootfs-minimal", "Buildroot", "aarch64-linux-gnu",
                        "6.6", "ext4", ("busybox", "dropbear")),
            BuildRecipe("robot-image", "Yocto", "arm-poky-linux-gnueabi",
                        "6.6", "wic", ("systemd", "robot-agent")),
        ]
        self.assertEqual(validate_build_recipes(recipes), 2)
        with self.assertRaises(SimulationError):
            validate_build_recipes([BuildRecipe("bad", "Yocto", "", "", "", ())])

    def test_simulated_rootfs_package_manifest_and_path_confinement(self):
        recipe = BuildRecipe("robot-image", "Yocto", "aarch64-linux-gnu",
                             "6.6", "ext4", ("busybox",))
        with tempfile.TemporaryDirectory() as directory:
            archive_path = f"{directory}/rootfs.tar.gz"
            paths = build_simulated_rootfs(
                recipe, {"bin/robot-demo": b"simulated executable"}, archive_path
            )
            self.assertIn("etc/portfolio-build.json", paths)
            with tarfile.open(archive_path, "r:gz") as archive:
                manifest = archive.extractfile("etc/portfolio-build.json").read()
                self.assertIn(b'"simulated": true', manifest)
                self.assertEqual(
                    archive.extractfile("bin/robot-demo").read(),
                    b"simulated executable"
                )
        with self.assertRaises(SimulationError):
            build_simulated_rootfs(recipe, {"../escape": b"bad"}, "/tmp/unused.tgz")


if __name__ == "__main__":
    unittest.main()
