# VR Robot Control

**Standalone virtual reality and mixed-reality interface for robot teleoperation and imitation learning demonstration collection.**

Originally developed for Oculus Quest 2 and tested with xArm7 and NVIDIA Isaac Sim / Isaac Orbit. Two historical interaction modes: immersive teleoperation through a synchronized digital twin, and passthrough (see-through) interaction with a physical robot.

> Research prototype, release preparation. Recovered backend source is included; the Unity application and robot assets still require recovery. The recovered backend uses ROS 1 (rospy, Catkin), despite the original ROS2 poster title. No current hardware or simulator validation has been performed.

## Architecture

```mermaid
flowchart LR
  VR["Quest 2: VR / passthrough"] <-->|Unity ROS TCP| ROS["ROS messages"]
  ROS <--> SIM["Isaac Orbit"]
  ROS <--> ARM["xArm7"]
  ARM --> DATA["HDF5 demonstrations"]
  DATA --> IL["Imitation learning"]
```

This is the intended historical architecture; frontend feedback and both modes need verification from the original Unity project.

## Repository

| Component | Location | Status |
| --- | --- | --- |
| Quest frontend | [frontend](frontend/README.md) | Original archive; not extracted |
| ROS messages and demos | [ros_ws/src](ros_ws/src) | Recovered |
| Isaac Orbit integration | [teleop_isaac](ros_ws/src/teleop_isaac) | Legacy source |
| xArm7 and demonstration collector | [backends/xarm7](backends/xarm7/xarm7_env) | Legacy source; missing meshes |
| Documentation | [docs](docs) | Setup and release notes |

## Getting started

1. Read [setup](docs/setup.md) and [safety](docs/safety.md).
2. Recover the [Unity project](frontend/README.md).
3. Build the ROS workspace in a compatible ROS 1 environment using `bash scripts/setup_ros1.sh`.
4. Verify the [ROS interface](docs/ros-interface.md) without a robot driver running.
5. Review the [dataset collection guide](docs/datasets.md).

## Research and citation

Original poster (author-reported): *A Standalone ROS2-Based Virtual Reality Environment for Interacting and Teaching Robots through Imitation Learning*, IEEE UK and Ireland RAS Chapter Conference, Sheffield, UK, December 2023. Full bibliographic details remain to be confirmed.

Related downstream learning experiments: [HiLoTEL](https://github.com/AmanuelErgogo/hilotel).

If you use this software, cite the repository and specific commit. See [CITATION.cff](CITATION.cff).

```bibtex
@misc{ergogo_vr_robot_control,
  author = {Ergogo, Amanuel Tadesse},
  title = {VR Robot Control: A Standalone VR Interface for Robot Teleoperation and Imitation Learning Data Collection},
  howpublished = {Software repository},
  url = {https://github.com/AmanuelErgogo/vr-robot-control-interface}
}
```

## Contributing and release status

See [CONTRIBUTING.md](CONTRIBUTING.md), [source provenance](docs/provenance.md) and [release checklist](docs/release-checklist.md). Redistribution rights and third-party licenses must be confirmed before public release. No new blanket license is asserted.
