# ROS interface

Source-derived, not verified with the headset.

| Topic | Type | Purpose |
| --- | --- | --- |
| /vr/right_controller_pose | unity_robotics_demo_msgs/PosRot | Controller position and quaternion |
| /vr/joy_command | sensor_msgs/Joy | Buttons and axes |
| /isaac/cmd_vel/xy | geometry_msgs/Twist | Alternative mobile input |
| /isaac/cmd_vel/z | geometry_msgs/Twist | Alternative mobile input |
| /isaac/cmd_vel/rot_xy | geometry_msgs/Twist | Alternative mobile input |

PosRot fields: pos_x, pos_y, pos_z, rot_x, rot_y, rot_z, rot_w (float32). Isaac subscriber maps position (-z,-x,y), quaternion (-z,-x,y,w) and uses axes[3] > 0.8 as follow gate. Physical-arm callbacks differ. Validate units, frame, quaternion conventions and calibration. Legacy delta quaternion subtraction is not a verified relative rotation. The older workspace README uses underscore-style topic names; inspect the actual frontend. Feedback contract is not confirmed.

Passive checks without a robot driver:

```bash
rostopic list
rostopic type /vr/right_controller_pose
rostopic echo -n 1 /vr/right_controller_pose
rostopic hz /vr/right_controller_pose
rostopic echo -n 1 /vr/joy_command
```

Historical advertised rates: 60 Hz control, 30 Hz visual feedback; not rebenchmarked.
