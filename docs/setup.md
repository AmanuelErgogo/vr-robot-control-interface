# Setup and compatibility

The historical code uses ROS 1 Catkin and rospy, and legacy omni.isaac.orbit APIs with an Isaac Sim 2022.2.0 path. Exact versions are not reproduced. ROS 1 is end-of-life; isolate the legacy environment. Modern Isaac Lab is not a drop-in replacement.

## ROS workspace (proposed, not executed)

Source a compatible ROS 1 setup.bash, then run from the repository root:

```bash
bash scripts/setup_ros1.sh
source ros_ws/devel/setup.bash
```

The script builds the packages and obtains the original pinned ROS TCP Endpoint revision; it does not start robot motion. Install ROS dependencies (rospy, roscpp, std_msgs, geometry_msgs, sensor_msgs, tf, message generation/runtime) as needed. Start roscore separately. Inspect the endpoint launch configuration and bind only on a trusted isolated network. Use passive checks in [ros-interface.md](ros-interface.md).

## Isaac Orbit

Original entry point: ros_ws/src/teleop_isaac/scripts/teleop_demo.py. It imports legacy Orbit xArm and xArm-with-spoon configurations and contains a machine-specific USD path. Recover matching Orbit revision and assets before execution. Original install/run scripts were excluded because they contain obsolete clone URLs and hard-coded paths and network settings. Validated simulation launch instructions remain outstanding.

## xArm7

Source in backends/xarm7/xarm7_env. Historical dependencies include xArm Python SDK, PyBullet, numpy, torch, gym, gymnasium, h5py and rospy. The URDF references meshes excluded pending rights review. Recover the original mesh tree and verify the environment. Do not execute legacy scripts on hardware as-is: fixed addresses, calibration and motion/reset logic require review. See [safety.md](safety.md).
