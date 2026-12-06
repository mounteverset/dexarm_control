# DexArm leader–follower: calibrated full-range tracking (`teleop_follow`)

Full-range joint-space leader–follower teleoperation using two independent namespaced `ros2_control` `DexArmSystem` drivers and the `teleop_follow` bridge node. The original bounded direct-serial launch (`teleop_pair.launch.py`) remains unchanged as a fallback.

## Architecture

- **One owner per serial port:** `<namespace>/leader` and `<namespace>/follower` each run an isolated `ros2_control_node` (`dexarm_control/DexArmSystem`) and `robot_state_publisher` with remapped `/tf` and `/tf_static` (no shared TF).
- **Calibrated model joints:** Both arms publish calibrated URDF angles (`bases`, `B_Rot-In_1`, `Join-In_2`) using each arm's stored `M889` calibration zero and factory signs/offsets. Raw ticks are never copied across arms.
- **Leader role:** Always `allow_motion:=false`; sends `M18` (`release_steppers:=true`) only after confirming serial connection and encoder reads.
- **Follower role:** Never releases steppers (`release_steppers:=false`); streams targets via `ForwardCommandController` into `DexArmSystem` (`motion_mode:=g1` buffered `G0`/`M2001` with automatic `M894` fallback for `|bases| >= 90°`, and `M410` quick-stop on shutdown).
- **Iterative catch-up & tracking (`teleop_follow`):**
  - Starts immediately on launch once both arms publish fresh finite joint states and the follower controller is subscribed.
  - Smoothly converges from unequal starting poses at `align_max_velocity` (default `0.6 rad/s`), tracking live leader movement even during initial catch-up.
  - Transitions to live tracking (`track_max_velocity`, default `1.2 rad/s`) once measured follower error is within `align_tolerance` (`0.05 rad`).
  - Projects all targets strictly inside URDF joint limits and the 35°–155° coupled elbow angle band so boundary contact slides smoothly instead of rejecting commands.
  - Enforces a `max_lead` anti-windup leash (`0.35 rad`) ahead of measured follower state so catch-up commands never queue up.
  - Latches a fault and stops publishing follower commands if leader or follower joint states become `NaN` or stale beyond timeout (no auto-resume until restart).

## Usage

### Mock bring-up (no hardware)

```bash
cd ~/dexarm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ros2 launch dexarm_control teleop_follow.launch.py \
  hardware:=mock \
  leader_initial_positions:="0.85 0.25 0.70" \
  follower_initial_positions:="-0.35 0.70 0.25"
```

### Real stock-firmware pair (supervised bench)

Hold or support the leader arm before launch (leader steppers release via `M18` on activation). Keep the follower's physical power switch accessible; Ctrl-C sends `M410` on shutdown but is not a physical emergency stop. For `motion_mode:=g1`, home the follower with `M1112` first if required by stock firmware, or pass `motion_mode:=m894` for encoder-space moves.

```bash
cd ~/dexarm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=87

export LEADER=/dev/ttyACM0
export FOLLOWER=/dev/ttyACM1

ros2 launch dexarm_control teleop_follow.launch.py \
  leader_port:="$LEADER" follower_port:="$FOLLOWER"
```

Optional tuning arguments: `align_max_velocity:=0.6`, `track_max_velocity:=1.2`, `max_acceleration:=2.5`, `max_lead:=0.35`, `motion_mode:=g1|m894`, `release_leader:=true|false`, `enable_motion:=true|false`.

### Separate observability topics

- `/dexarm_pair/leader/joint_states` — measured calibrated leader state
- `/dexarm_pair/follower/teleop_target` — accepted follower joint targets
- `/dexarm_pair/follower/joint_states` — measured calibrated follower state
