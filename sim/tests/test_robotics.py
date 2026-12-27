import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from sim.robotics_world import (
    DifferentialBackend, DifferentialDriveWorld, OccupancyMapper, Pose2,
    QoS, ROSLikeGraph, SafetyMonitor, SyntheticCamera, SyntheticIMU,
    SyntheticLidar, Transform3, Vector3, astar_grid, randomized_drive_trials,
    WheelImuYawFusion,
)


class RoboticsSimulationTests(unittest.TestCase):
    def test_coordinate_transform_composition_roundtrip(self):
        frame = Transform3(Vector3(1.0, 2.0, 0.5), math.pi / 2)
        point = Vector3(1.0, 0.0, 0.0)
        transformed = frame.apply(point)
        self.assertAlmostEqual(transformed.x, 1.0)
        self.assertAlmostEqual(transformed.y, 3.0)
        recovered = frame.inverse_apply(transformed)
        self.assertAlmostEqual(recovered.x, point.x)
        self.assertAlmostEqual(recovered.y, point.y)

    def test_gazebo_and_isaac_like_integrators_are_distinct(self):
        gazebo = DifferentialBackend("gazebo-like")
        isaac = DifferentialBackend("isaac-like")
        pose_g = gazebo.drive_for(0.5, 0.5, 1.0)
        pose_i = isaac.drive_for(0.5, 0.5, 1.0)
        self.assertGreater(pose_g.x, 0)
        self.assertGreater(pose_i.x, 0)
        self.assertNotEqual(gazebo.dt_s, isaac.dt_s)

    def test_differential_drive_curvature_and_limits(self):
        world = DifferentialDriveWorld()
        pose = world.step(0.0, 0.5, 0.01)
        self.assertGreater(pose.yaw, 0)
        self.assertGreater(len(world.path), 1)
        with self.assertRaises(ValueError):
            world.step(2.0, 0.0, 0.01)

    def test_lidar_camera_imu_and_occupancy_mapping(self):
        lidar = SyntheticLidar([(1.0, 0.0), (0.0, 1.5)])
        scan = lidar.scan(Pose2(0, 0, 0))
        self.assertLess(min(scan), lidar.max_range)
        imu_a = SyntheticIMU(7).sample(0.4, 0.1)
        imu_b = SyntheticIMU(7).sample(0.4, 0.1)
        self.assertEqual(imu_a, imu_b)
        camera = SyntheticCamera(32, 24)
        cx, cy, pixels = camera.detect_green_blob(12, 9)
        self.assertEqual((cx, cy), (12.0, 9.0))
        self.assertGreater(pixels, 0)
        mapper = OccupancyMapper()
        mapper.integrate_scan(Pose2(0, 0, 0), lidar.angles, scan)
        self.assertGreater(mapper.occupied_count(), 0)

    def test_ros_like_graph_best_effort_and_reliable_qos(self):
        graph = ROSLikeGraph()
        graph.subscribe("viz", "/scan", QoS(depth=2, reliable=False))
        graph.publish("lidar", "/scan", 1)
        graph.publish("lidar", "/scan", 2)
        graph.publish("lidar", "/scan", 3)
        self.assertEqual(graph.take("viz"), 2)
        self.assertEqual(graph.dropped["viz"], 1)

        reliable = ROSLikeGraph()
        reliable.subscribe("control", "/imu", QoS(depth=1, reliable=True))
        self.assertTrue(reliable.publish("imu", "/imu", "fresh"))
        self.assertFalse(reliable.publish("imu", "/imu", "backpressured"))
        self.assertEqual(reliable.take("control"), "fresh")

    def test_mapping_plan_avoids_blocked_cells(self):
        blocked = {(2, 0), (2, 1), (2, 2)}
        path = astar_grid(5, 5, blocked, (0, 0), (4, 0))
        self.assertTrue(path)
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (4, 0))
        self.assertTrue(all(cell not in blocked for cell in path))

    def test_domain_randomization_reproducibility_and_spread(self):
        first = randomized_drive_trials(seed=15, trials=20)
        second = randomized_drive_trials(seed=15, trials=20)
        self.assertEqual(first, second)
        self.assertGreater(max(first) - min(first), 0.02)

    def test_safety_fault_latch_and_reset(self):
        safety = SafetyMonitor()
        self.assertTrue(safety.sample(25, 0.5, 0.01))
        self.assertFalse(safety.sample(30, 0.5, 0.01, estop=True))
        self.assertFalse(safety.sample(20, 0.2, 0.01))
        self.assertFalse(safety.reset(safe=False))
        self.assertTrue(safety.reset(safe=True))
        self.assertTrue(safety.sample(20, 0.2, 0.01))

    def test_wheel_imu_yaw_fusion_reduces_encoder_residual(self):
        estimator = WheelImuYawFusion()
        estimated = estimator.update(0.3, 0.31, 0.1)
        self.assertAlmostEqual(estimated, 0.2634, places=3)
        self.assertGreater(estimator.variance, 0)

    def test_ros_urdf_and_gazebo_assets_are_well_formed(self):
        root = Path(__file__).resolve().parents[2]
        package = ET.parse(root / "ros2/robot_sensor_bridge/package.xml").getroot()
        urdf = ET.parse(root / "ros2/robot_sensor_bridge/urdf/planar_arm.urdf").getroot()
        sdf = ET.parse(root / "sim/gazebo/empty_world.sdf").getroot()
        links = {link.attrib["name"] for link in urdf.findall("link")}
        for joint in urdf.findall("joint"):
            self.assertIn(joint.find("parent").attrib["link"], links)
            self.assertIn(joint.find("child").attrib["link"], links)
        self.assertEqual(package.tag, "package")
        self.assertEqual(sdf.tag, "sdf")
        self.assertGreaterEqual(len(links), 3)


if __name__ == "__main__":
    unittest.main()
