import errno
import os
import pty
import random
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
from std_srvs.srv import Trigger


class Firmware:
    def __init__(self, ticks):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.ticks = ticks
        self.commands = []
        self.drop = threading.Event()
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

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
                command = line.strip().decode()
                if not command:
                    continue
                self.commands.append(command)
                if self.drop.is_set():
                    continue
                if command == "M2011":
                    reply = b"Hardware V3.2\r\n"
                elif command == "M2010":
                    reply = b"Firmware V2.4.4\r\n"
                elif command == "M503":
                    reply = b"echo:  M889 X4095 Y100 Z200\r\n"
                elif command == "M893":
                    x, y, z = self.ticks
                    reply = f"M894 X{x} Y{y} Z{z}\r\n".encode()
                elif command.startswith("M894 "):
                    self.ticks = tuple(int(axis[1:]) for axis in command.split()[1:])
                    reply = b""
                elif command == "M18":
                    reply = b""
                else:
                    reply = b"Error: unexpected test command\r\n"
                os.write(self.master, reply + b"ok\r\n")

    def moves(self):
        return [s for s in self.commands if s.startswith("M894 ")]

    def close(self):
        self.stop.set()
        self.worker.join(timeout=1)
        os.close(self.slave)
        os.close(self.master)


@pytest.fixture
def pair(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randrange(51, 101)))
    leader = Firmware((100, 110, 210))
    follower = Firmware((200, 120, 220))
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("teleop_pair_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    observations = {"leader": [], "follower": []}
    subscriptions = [node.create_subscription(
        JointState, f"/bench/{side}/joint_states", observations[side].append, 10
    ) for side in observations]
    arm = node.create_client(Trigger, "/bench/teleop_pair/arm")
    log_path = tmp_path / "pair.log"
    process = None

    def start(*args):
        nonlocal process
        with log_path.open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "dexarm_control", "teleop_pair.launch.py",
                 f"leader_port:={leader.port}", f"follower_port:={follower.port}",
                 "namespace:=bench", *args],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )

    def until(check, timeout=9):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                break
            executor.spin_once(timeout_sec=0.05)
            if check():
                return
        pytest.fail(log_path.read_text())

    try:
        yield leader, follower, arm, observations, log_path, start, until
    finally:
        if process and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
        executor.shutdown()
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown(context=context)
        leader.close()
        follower.close()


def test_defaults_only_read_the_two_serial_ports(pair):
    leader, follower, arm, observations, _, start, until = pair
    start()
    until(lambda: all(len(x) >= 3 for x in observations.values()))
    expected = {"M2011", "M2010", "M503", "M893"}
    assert set(leader.commands) == set(follower.commands) == expected
    assert not arm.service_is_ready()


def test_relative_follow_only_after_arm_then_latch_leader_dropout(pair):
    leader, follower, arm, observations, log, start, until = pair
    start("enable_motion:=true", "release_leader:=true")
    until(lambda: arm.service_is_ready() and all(observations.values()))
    assert not leader.moves() and not follower.moves()
    assert "M18" in leader.commands and "M18" not in follower.commands

    armed = arm.call_async(Trigger.Request())
    until(armed.done)
    assert armed.result().success
    until(lambda: len(observations["leader"]) >= 5)
    assert not follower.moves()  # Different initial ticks must not produce a jump.
    leader.ticks = (109, 110, 210)
    until(lambda: "M894 X209 Y120 Z220" in follower.moves())
    assert follower.moves()[0] == "M894 X205 Y120 Z220"
    assert not leader.moves()

    leader.drop.set()
    until(lambda: "Serial fault; following disabled until restart" in log.read_text())
    previous = list(follower.moves())
    leader.ticks = (99, 110, 210)
    leader.drop.clear()
    rejected = arm.call_async(Trigger.Request())
    until(rejected.done)
    assert not rejected.result().success
    assert follower.moves() == previous
