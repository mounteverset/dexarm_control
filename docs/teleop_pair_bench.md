# DexArm leader–follower: first bench handoff

The software changes are in the existing `dexarm_control` Git working tree.
No new repository, commit, push, firmware change, or physical robot test was
needed. The existing `.vscode/settings.json` change was left alone.

## What changed

- `launch/teleop_pair.launch.py` starts one bridge with separately selected
  leader and follower serial devices and an optional ROS namespace.
- `src/teleop_pair.cpp` uses each arm's stored calibration and publishes new
  observations only after serial encoder replies. Arming captures both starting
  poses; small leader joint deltas are applied relative to the follower's own
  start. It never forwards absolute leader ticks to the second device.
- The bridge starts read-only. Adding the opt-in motion flag still leaves
  following disarmed until the explicit service call. The optional stepper
  release is sent to the leader only, after validating both serial devices.
- The initial bench mode uses one blocking stock `M894` move at a time with
  measured feedback, no motion queue, no retries, a 0.035 rad per-axis envelope,
  and a maximum five-encoder-tick step per axis. The first serial fault disables
  following until restart. A fault or disarm prevents new commands, but cannot
  guarantee interruption of an already accepted firmware move. Keep the
  follower's physical power switch accessible; the bridge is not a safety system.
- `test/test_teleop_pair.py` uses two independent pseudoterminals. It checks
  read-only startup, leader-only stepper release, no initial jump between
  different encoder poses, bounded relative tracking, and a latched dropout.

## First connection: read-only

Clear the bench. No plants or grippers for the first check. Close Studio,
MoveIt, and any other serial owner of either arm. Label cables while identifying
ports (one at a time if needed). Prefer distinct `/dev/serial/by-id/` paths, or
`/dev/serial/by-path/` if the IDs are not unique; `/dev/ttyACM*` is fine after
confirming which physical unit each entry represents. The stock driver expects
**DexArm V3.2 and firmware V2.4.4** on both arms.

```bash
cd ~/dexarm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=87
ls -l /dev/serial/by-id/ /dev/serial/by-path/ 2>/dev/null

# Examples only. Substitute the ports you actually confirmed.
export LEADER=/dev/ttyACM0
export FOLLOWER=/dev/ttyACM1

ros2 launch dexarm_control teleop_pair.launch.py \
  leader_port:="$LEADER" follower_port:="$FOLLOWER"
```

With the same ROS setup, localhost setting, and domain in a separate terminal:

```bash
timeout 5s ros2 topic echo /dexarm_pair/leader/joint_states --once
timeout 5s ros2 topic echo /dexarm_pair/follower/joint_states --once
```

Stop the read-only launch with Ctrl-C before reopening either serial port.

## Supervised tracking only

This has not run on real arms. Use comparable, safe starting poses, the same
base orientation, and enough clearance for both arms. Position or home using
your normal safe setup as needed before launching. Have the leader physically
supported before allowing its steppers to release. Keep hands away from the
follower. If anything is unexpected, stop; don't widen the envelope to force it.

```bash
ros2 launch dexarm_control teleop_pair.launch.py \
  leader_port:="$LEADER" follower_port:="$FOLLOWER" \
  enable_motion:=true release_leader:=true
```

Once both arms are steady and the path is clear, from the second terminal:

```bash
timeout 5s ros2 service call /dexarm_pair/teleop_pair/arm std_srvs/srv/Trigger '{}'
```

Move the leader a tiny amount on one axis (within about 2 degrees of the armed
start). The follower should move incrementally from its own start. Compare
`/dexarm_pair/follower/teleop_target` (targets sent) with
`/dexarm_pair/follower/joint_states` (measured serial feedback). To stop sending
targets in a normal test, use:

```bash
timeout 5s ros2 service call /dexarm_pair/teleop_pair/disarm std_srvs/srv/Trigger '{}'
```

Use the physical power switch for an unexpected motion; do not rely on the
service as an emergency stop. Ctrl-C closes serial access, but does not restore
the leader's holding torque. Keep supporting it and follow normal startup
procedures before reusing it. There is no gripper, wrist, collision checking,
MoveIt scene, or LeRobot integration in this first bridge.

## Verification

Built `dexarm_control` locally against ROS 2 Jazzy. All nine cases passed:
four stock-firmware unit tests, three existing serial bring-up tests, and two
two-device teleop tests. The simulated dropout stopped new target commands
and prevented rearming after encoder replies resumed. No actual serial port,
stepper, or controller was used; physical tracking speed and stopping behavior
are still unverified.

Reproduce with ROS Jazzy and the workspace overlay sourced:

```bash
cd ~/dexarm
colcon build --packages-select dexarm_control
source install/setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test --packages-select dexarm_control
colcon test-result --test-result-base build/dexarm_control/test_results --verbose
```

## MoveIt mock follow-up

With ROS 2 Jazzy and an isolated localhost ROS domain, launched
`ros2 launch dexarm_moveit_config moveit_demo.launch.py hardware:=mock rviz:=false port:=/nonexistent/dexarm-test`.
Confirmed `mock_components/GenericSystem` was the active hardware component. A
standalone MoveGroup base-joint move from 0 to 0.1 rad planned and executed,
with the reported final base position 0.09907 rad.

A separate one-shot test harness ran the two virtual serial arms and forwarded a
relative target from the pair's `follower/teleop_target` to MoveGroup, using
the calibrated base-axis sign. MoveIt planned and executed the -0.013806 rad
target through the trajectory controller, and the mock state reached
-0.013756 rad. With the mock controller still active, the serial bridge stopped
issuing targets and refused to rearm after simulated leader dropout.

This checks one target through MoveIt, not continuous following or collision
avoidance by the direct serial bridge. No physical arm or serial device was
used. The production pair launch remains unchanged and does not use MoveIt.
