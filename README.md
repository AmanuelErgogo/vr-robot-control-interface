# VR Robot Control

A standalone Unity application for Meta Quest 2, designed for robot teleoperation and imitation learning demonstration collection through ROS.

[Project page](https://amanuelergogo.github.io/vr-robot-control-interface/) · [Research poster](https://drive.google.com/file/d/1oxrhoqfXLEz6uhx2jR5hOlY7O13KEUc4/view) · [Full video](https://www.youtube.com/watch?v=nnZ88tiQztM)

## Demonstration

[Watch the video collage](https://amanuelergogo.github.io/vr-robot-control-interface/#demo) (looping preview) · [MP4](https://github.com/AmanuelErgogo/vr-robot-control-interface/blob/gh-pages/assets/vr-robot-collage-realtime.mp4)

Real-time control, pick and place, stacking, and insertion.

## Features

- VR teleoperation and passthrough interaction.
- Controller-based robot motion and gripper control.
- 60 Hz nominal control and 30 Hz reported visual feedback.
- ROS messaging and HDF5 demonstration collection through the accompanying backend.

Tested with NVIDIA Isaac Sim / Orbit (predecessor of Isaac Lab) and a physical 7-DoF UFACTORY xArm 7. Newer Isaac Lab versions have not been validated.

> Research prototype: the Unity project is archived and its source and build have not yet been recovered into this repository. The recovered backend uses ROS 1; the original poster describes ROS 2. Licensing and reproducibility validation are pending.

## Architecture

```mermaid
flowchart LR
  VR["Unity app on Quest 2: VR / passthrough"] <-->|Unity ROS TCP| ROS["ROS messages"]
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
