import errno
import math
import os
import pty
import random
import re
import select
import signal
import subprocess
import threading
import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


JOINT_NAMES = ("bases", "B_Rot-In_1", "Join-In_2")
TICKS_PER_TURN = 4096
RAD_PER_TICK = math.tau / TICKS_PER_TURN

# Exact factory calibration matching dexarm_calibrated.urdf.xacro.
CAL_SIGNS = (-1.0, 1.0, -1.0)
CAL_OFFSETS = (0.0, -0.34051654866505565, -0.565425965808625)

# Exact Marlin V2.4.4 kinematics constants matching stock_firmware.hpp.
MARLIN_ARM_MM = 150.0
MARLIN_MATH_TRANS = 57.296
MARLIN_START_B_DEG = 105.24
MARLIN_START_C_DEG = 99.60
MARLIN_OFFSET_MM = 101.5 + 12.5

G0_RE = re.compile(
    r"G0\s+X([+-]?\d+(?:\.\d+)?)\s+Y([+-]?\d+(?:\.\d+)?)\s+Z([+-]?\d+(?:\.\d+)?)"
)


def joints_to_ticks(joints, zero):
    ticks = []
    for q, sign, offset, z in zip(joints, CAL_SIGNS, CAL_OFFSETS, zero):
        enc_rad = sign * (q - offset)
        raw = z + round(enc_rad / RAD_PER_TICK)
        ticks.append(raw % TICKS_PER_TURN)
    return tuple(ticks)


def ticks_to_enc_rad(ticks, zero):
    out = []
    for t, z in zip(ticks, zero):
        delta = (t - z + 3 * TICKS_PER_TURN // 2) % TICKS_PER_TURN - TICKS_PER_TURN // 2
        out.append(delta * RAD_PER_TICK)
    return out


def marlin_fk(enc_rad):
    a_deg, b_deg, c_deg = [math.degrees(v) for v in enc_rad]
    b_rad = (MARLIN_START_B_DEG - b_deg) / MARLIN_MATH_TRANS
    c_rad = (MARLIN_START_C_DEG + c_deg) / MARLIN_MATH_TRANS
    a_rad = a_deg / MARLIN_MATH_TRANS
    l1 = MARLIN_ARM_MM * math.cos(b_rad) + MARLIN_ARM_MM * math.sin(c_rad) + MARLIN_OFFSET_MM
    x = l1 * math.sin(a_rad)
    y = l1 * math.cos(a_rad)
    z = MARLIN_ARM_MM * math.sin(b_rad) - MARLIN_ARM_MM * math.cos(c_rad)
    return (x, y, z)


def marlin_ik_to_ticks(x, y, z, zero):
    a_rad = math.atan2(x, y)
    r = math.hypot(x, y) - MARLIN_OFFSET_MM
    d = math.hypot(r, z)
    cos_psi = max(-1.0, min(1.0, d / (2.0 * MARLIN_ARM_MM)))
    psi = math.acos(cos_psi)
    phi = math.atan2(z, r)
    b_rad = phi + psi
    c_rad = phi - psi + math.pi / 2.0
    a_deg = a_rad * MARLIN_MATH_TRANS
    b_deg = MARLIN_START_B_DEG - b_rad * MARLIN_MATH_TRANS
    c_deg = c_rad * MARLIN_MATH_TRANS - MARLIN_START_C_DEG
    enc_rad = [math.radians(a_deg), math.radians(b_deg), math.radians(c_deg)]
    return tuple((z0 + round(r0 / RAD_PER_TICK)) % TICKS_PER_TURN for r0, z0 in zip(enc_rad, zero))


def extract_joints(msg):
    by_name = dict(zip(msg.name, msg.position))
    return [by_name[n] for n in JOINT_NAMES]


def elbow_angle(q):
    theta1 = 1.496267580945714 - q[1]
    theta2 = -0.3978742544234389 - q[2]
    return math.pi - (theta1 - theta2)


class EmulatedDexArm:
    def __init__(self, zero, initial_joints, min_z_mm=-1e9):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.zero = tuple(zero)
        self.min_z_mm = min_z_mm
        self.ticks = joints_to_ticks(initial_joints, self.zero)
        self.commands = []
        self.drop = threading.Event()
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def set_joints(self, joints):
        with self.lock:
            self.ticks = joints_to_ticks(joints, self.zero)

    def run(self):
        buffer = b""
        while not self.stop.is_set():
            if not select.select([self.master], [], [], 0.05)[0]:
                continue
            try:
                buffer += os.read(self.master, 512)
            except OSError as error:
                if error.errno != errno.EIO:
                    raise
                self.stop.wait(0.01)
                continue
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                cmd = line.strip().decode()
                if not cmd:
                    continue
                with self.lock:
                    self.commands.append(cmd)
                if self.drop.is_set():
                    continue
                if cmd == "M2011":
                    reply = b"Hardware V3.2\r\n"
                elif cmd == "M2010":
                    reply = b"Firmware V2.4.4\r\n"
                elif cmd == "M503":
                    zx, zy, zz = self.zero
                    reply = (
                        f"echo:  M889 X{zx} Y{zy} Z{zz}\r\n"
                        f"echo:FRONT_MODULE_OFFSET101.50\r\n"
                    ).encode()
                elif cmd == "M893":
                    with self.lock:
                        x, y, z = self.ticks
                    reply = f"M894 X{x} Y{y} Z{z}\r\n".encode()
                elif cmd == "M114":
                    with self.lock:
                        pt = marlin_fk(ticks_to_enc_rad(self.ticks, self.zero))
                    reply = f"X:{pt[0]:.2f} Y:{pt[1]:.2f} Z:{pt[2]:.2f} E:0.00\r\n".encode()
                elif cmd in ("G90", "M2001", "M205 B0", "M18", "M410") or cmd.startswith("M204 "):
                    reply = b""
                elif cmd.startswith("G0 "):
                    match = G0_RE.match(cmd)
                    if not match:
                        reply = b"Error: bad G0\r\n"
                    else:
                        x, y, z = float(match.group(1)), float(match.group(2)), float(match.group(3))
                        if z < self.min_z_mm:
                            reply = b"Z beyond limit.....\r\n"
                        else:
                            with self.lock:
                                self.ticks = marlin_ik_to_ticks(x, y, z, self.zero)
                            reply = b""
                elif cmd.startswith("M894 "):
                    with self.lock:
                        self.ticks = tuple(int(axis[1:]) for axis in cmd.split()[1:])
                    reply = b""
                else:
                    reply = f"Error: unexpected command {cmd}\r\n".encode()
                try:
                    os.write(self.master, reply + b"ok\r\n")
                except OSError:
                    return

    def motion_commands(self):
        with self.lock:
            return [c for c in self.commands if c.startswith("G0 ") or c.startswith("M894 ")]

    def has_command(self, cmd):
        with self.lock:
            return cmd in self.commands

    def close(self):
        self.stop.set()
        self.worker.join(timeout=1.5)
        os.close(self.slave)
        os.close(self.master)


def _run_launch(log_path, args):
    log_file = log_path.open("w")
    process = subprocess.Popen(
        ["ros2", "launch", "dexarm_control", "teleop_follow.launch.py", *args],
        stdout=log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    return process, log_file


def _stop_launch(process, log_file):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=2)
    if log_file:
        log_file.close()


def test_mock_converges_from_unequal_start_and_tracks_all_axes(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randrange(51, 99)))

    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("teleop_follow_mock_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    leader_msgs = []
    follower_msgs = []
    target_msgs = []
    subs = [
        node.create_subscription(JointState, "/mock_pair/leader/joint_states", leader_msgs.append, 10),
        node.create_subscription(JointState, "/mock_pair/follower/joint_states", follower_msgs.append, 10),
        node.create_subscription(JointState, "/mock_pair/follower/teleop_target", target_msgs.append, 10),
    ]
    leader_cmd = node.create_publisher(
        Float64MultiArray, "/mock_pair/leader/joint_position_controller/commands", 10
    )

    log_path = tmp_path / "mock_follow.log"
    process, log_file = _run_launch(log_path, [
        "hardware:=mock",
        "namespace:=mock_pair",
        "leader_initial_positions:=0.85 0.25 0.70",
        "follower_initial_positions:=-0.35 0.70 0.25",
        "align_max_velocity:=1.0",
        "track_max_velocity:=1.5",
    ])

    def until(check, timeout=14.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                break
            executor.spin_once(timeout_sec=0.04)
            if check():
                return
        pytest.fail(log_path.read_text())

    try:
        # Follower converges smoothly from unequal starting pose to leader pose.
        until(
            lambda: leader_msgs and follower_msgs and target_msgs
            and all(
                abs(a - b) < 0.02
                for a, b in zip(extract_joints(leader_msgs[-1]), extract_joints(follower_msgs[-1]))
            ),
            timeout=14.0,
        )
        # Verify gradual multi-step convergence (not a single instantaneous jump).
        assert len(target_msgs) >= 5
        assert tuple(target_msgs[-1].name) == JOINT_NAMES

        # Move leader across all three axes with distinct signs and verify follower tracks.
        until(lambda: leader_cmd.get_subscription_count() > 0, timeout=5.0)
        for goal in ([-0.50, 0.25, 0.70], [-0.50, 0.90, 0.70], [-0.50, 0.90, 0.10]):
            leader_cmd.publish(Float64MultiArray(data=goal))
            until(
                lambda g=goal: all(abs(f - x) < 0.02 for f, x in zip(extract_joints(follower_msgs[-1]), g)),
                timeout=8.0,
            )

        # Command leader past coupled elbow max (>155 deg); follower must stay within elbow limit.
        leader_cmd.publish(Float64MultiArray(data=[0.0, 1.48, -0.58]))
        target_count = len(target_msgs)
        until(lambda: len(target_msgs) >= target_count + 15, timeout=5.0)
        assert elbow_angle(extract_joints(follower_msgs[-1])) <= 2.7053
    finally:
        _stop_launch(process, log_file)
        executor.shutdown()
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_dual_serial_emulator_converges_tracks_signed_axes_and_latches_dropout(
    tmp_path, monkeypatch
):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randrange(101, 150)))

    # Distinct M889 calibration zeros and distinct initial poses; enforce a simulated
    # Marlin Z soft limit on the follower to verify non-fatal firmware limit recovery.
    leader = EmulatedDexArm(zero=(100, 200, 300), initial_joints=(0.60, 0.35, 0.65))
    follower = EmulatedDexArm(
        zero=(2500, 1800, 900), initial_joints=(-0.25, 0.70, 0.35), min_z_mm=-100.0
    )

    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("teleop_follow_serial_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    leader_msgs = []
    follower_msgs = []
    target_msgs = []
    subs = [
        node.create_subscription(JointState, "/emu_pair/leader/joint_states", leader_msgs.append, 10),
        node.create_subscription(JointState, "/emu_pair/follower/joint_states", follower_msgs.append, 10),
        node.create_subscription(JointState, "/emu_pair/follower/teleop_target", target_msgs.append, 10),
    ]

    log_path = tmp_path / "serial_follow.log"
    process, log_file = _run_launch(log_path, [
        "hardware:=real",
        f"leader_port:={leader.port}",
        f"follower_port:={follower.port}",
        "namespace:=emu_pair",
        "motion_mode:=g1",
        "release_leader:=true",
        "align_max_velocity:=1.0",
        "track_max_velocity:=1.5",
        "leader_timeout_sec:=0.4",
    ])

    def until(check, timeout=14.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                break
            executor.spin_once(timeout_sec=0.04)
            if check():
                return
        pytest.fail(log_path.read_text())

    try:
        # Wait for convergence from unequal initial poses across distinct M889 zeros.
        until(
            lambda: leader_msgs and follower_msgs and target_msgs
            and all(
                math.isfinite(a) and math.isfinite(b) and abs(a - b) < 0.025
                for a, b in zip(extract_joints(leader_msgs[-1]), extract_joints(follower_msgs[-1]))
            ),
            timeout=14.0,
        )
        assert leader.has_command("M18")
        assert not follower.has_command("M18")
        assert not leader.motion_commands()
        assert any(c.startswith("G0 ") for c in follower.motion_commands())

        # Independent signed motion checks on bases (X, -1), B_Rot-In_1 (Y, +1), Join-In_2 (Z, -1).
        for next_pose in ((-0.40, 0.35, 0.65), (-0.40, 0.85, 0.65), (-0.40, 0.85, 0.15)):
            leader.set_joints(next_pose)
            until(
                lambda p=next_pose: all(
                    math.isfinite(f) and abs(f - g) < 0.025
                    for f, g in zip(extract_joints(follower_msgs[-1]), p)
                ),
                timeout=8.0,
            )

        # Push leader past lower/upper joint and elbow limits; follower must clamp cleanly
        # without triggering a measured-limit fault in DexArmSystem.
        for extreme_pose in ((-0.20, -0.45, -0.70), (0.0, 1.55, -0.65)):
            leader.set_joints(extreme_pose)
            count = len(target_msgs)
            until(lambda c=count: len(target_msgs) >= c + 12, timeout=5.0)
            latest_f = extract_joints(follower_msgs[-1])
            assert all(math.isfinite(v) for v in latest_f)
            assert 0.61 <= elbow_angle(latest_f) <= 2.71
            assert "DexArm serial loop stopped" not in log_path.read_text()

        # Trigger a Marlin "Z beyond limit" rejection inside URDF limits, then verify the
        # follower stays alive and immediately resumes tracking once the leader returns.
        leader.set_joints((0.0, 1.25, 1.05))
        until(lambda: "Firmware soft-limit rejection" in log_path.read_text(), timeout=8.0)
        assert "DexArm serial loop stopped" not in log_path.read_text()

        recovery_pose = (0.15, 0.55, 0.50)
        leader.set_joints(recovery_pose)
        until(
            lambda: all(
                math.isfinite(f) and abs(f - g) < 0.025
                for f, g in zip(extract_joints(follower_msgs[-1]), recovery_pose)
            ),
            timeout=8.0,
        )

        # Simulate leader serial dropout while follower controller remains active.
        leader.drop.set()
        until(lambda: "Teleop fault latched" in log_path.read_text(), timeout=8.0)
        moves_after_fault = list(follower.motion_commands())
        targets_after_fault = len(target_msgs)

        # Even if leader serial replies later resume at a new pose, no new follower moves occur.
        leader.set_joints((0.50, 0.40, 0.50))
        leader.drop.clear()
        time.sleep(0.5)
        for _ in range(10):
            executor.spin_once(timeout_sec=0.03)
        assert len(target_msgs) == targets_after_fault
        assert follower.motion_commands() == moves_after_fault
        assert not leader.motion_commands()
    finally:
        _stop_launch(process, log_file)
        # Clean shutdown in G1 mode must send M410 quick-stop to the follower.
        assert follower.has_command("M410")
        executor.shutdown()
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown(context=context)
        leader.close()
        follower.close()
