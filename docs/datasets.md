# Demonstration collection

Historical entry point: backends/xarm7/xarm7_env/collect_demonstrations.py. RobomimicDataCollector writes HDF5 episodes; collector records obs, actions, next_obs, dones and success. Arguments include --task, --device, --num_demos and --filename. Actual shapes, timing, image availability and success semantics require verification. No LeRobot compatibility is claimed.

Start with a passive controller-only recording without a robot driver:

```bash
mkdir -p recordings
rosbag record -O recordings/controller_demo.bag /vr/right_controller_pose /vr/joy_command
```

This is not a complete imitation learning dataset. Synchronize executed robot actions, observations, task labels, episode boundaries and any camera streams before training. Legacy tools under backends/xarm7/xarm7_env/tools support inspection, merging and splitting. Validate on copies. Publish separately versioned datasets with schema, consent/rights, sampling rates and reproducible examples. See HiLoTEL for downstream experiments.
