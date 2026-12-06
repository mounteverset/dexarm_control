# dexarm_control

ROS 2 Jazzy hardware interface for the Rotrics DexArm V3.2 and stock firmware V2.4.4. The plugin `dexarm_control/DexArmSystem` exports position feedback and optional position commands through `ros2_control`. The stock serial protocol lives in `src/stock_firmware.*`.

From the colcon workspace, build and launch read-only encoder feedback:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select dexarm_control
source install/setup.bash
ros2 launch dexarm_control dexarm.launch.py port:=/dev/ttyACM0
```

The standalone launch uses the encoder-only model in `urdf/` and publishes `/joint_states`. The calibrated arm geometry lives in `dexarm_description` and MoveIt bringup in `dexarm_moveit_config`. The tests in `test/` emulate the serial firmware and exercise the installed ROS launch.

For calibrated full-range leader–follower tracking (`teleop_follow.launch.py`), see [the teleop follow guide](docs/teleop_follow.md). For the original bounded direct-serial fallback (`teleop_pair.launch.py`), see [the teleop pair handoff](docs/teleop_pair_bench.md).
