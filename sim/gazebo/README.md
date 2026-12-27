# Gazebo starter world

`empty_world.sdf` defines a 1 ms physics step, ground plane, lighting, and the
Gazebo Sim systems needed to open the world. Run it with a Gazebo Sim version
that supports SDF 1.9:

```sh
gz sim sim/gazebo/empty_world.sdf
```

This is a starter world, not a validated robot model or dynamics benchmark.
Spawn the supplied `ros2/robot_sensor_bridge/urdf/planar_arm.urdf` through
`robot_state_publisher` and your chosen ROS-Gazebo bridge before comparing
simulation output. Plugin names and bridge packages depend on the Gazebo/ROS 2
release.
