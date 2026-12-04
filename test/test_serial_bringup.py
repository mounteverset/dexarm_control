import errno
import math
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
from controller_manager_msgs.srv import ListHardwareComponents
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


ENCODER_STEP = math.tau / 4096


@pytest.fixture
def bench(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(random.randrange(101, 200)))
    master, slave = pty.openpty()
    port = os.ttyname(slave)
    queries = []
    sample = [0, 100, 199]
    stop = threading.Event()
    malformed = threading.Event()
    lose_move_feedback = threading.Event()

    def firmware():
        buffer = b""
        suppress_encoders = False
        while not stop.is_set():
            if not select.select([master], [], [], 0.05)[0]:
                continue
            try:
                buffer += os.read(master, 512)
            except OSError as error:
                if error.errno != errno.EIO:
                    raise
                stop.wait(0.01)
                continue
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                command = line.strip().decode()
                queries.append(command)
                if command == "M2011":
                    reply = b"Hardware V3.2\r\n"
                elif command == "M2010":
                    reply = b"Firmware V2.4.4\r\n"
                elif command == "M503":
                    reply = b"echo:  M889 X4095 Y100 Z200\r\n"
                elif command == "M893":
                    if suppress_encoders:
                        continue
                    x, y, z = [4096, *sample[1:]] if malformed.is_set() else sample
                    reply = f"M894 X{x} Y{y} Z{z}\r\n".encode()
                elif command.startswith("M894 "):
                    # The next encoder poll still returns a position if this ack is lost.
                    stop.wait(0.27)
                    sample[:] = [int(axis[1:]) for axis in command.split()[1:]]
                    suppress_encoders = lose_move_feedback.is_set()
                    continue
                else:
                    reply = b"Error: unexpected test command\r\n"

                os.write(master, reply + b"ok\r\n")

    worker = threading.Thread(target=firmware, daemon=True)
    worker.start()
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("serial_bringup_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    messages = []
    subscriber = node.create_subscription(JointState, "/joint_states", messages.append, 10)
    publisher = node.create_publisher(Float64MultiArray, "/joint_position_controller/commands", 10)
    client = node.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components")
    process = None
    log_path = tmp_path / "bringup.log"

    def start(*args):
        nonlocal process
        with log_path.open("w") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "dexarm_control", "dexarm.launch.py", f"port:={port}", *args],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

    def spin_until(condition, seconds=12):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and process.poll() is None:
            executor.spin_once(timeout_sec=0.05)
            if condition():
                return
        pytest.fail(log_path.read_text())

    try:
        yield start, spin_until, messages, queries, publisher, client, malformed, lose_move_feedback
    finally:
        if process and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
        executor.shutdown()
        node.destroy_subscription(subscriber)
        node.destroy_node()
        rclpy.shutdown(context=context)
        stop.set()
        worker.join(timeout=1)
        os.close(slave)
        os.close(master)


def joint_positions(message):
    positions = dict(zip(message.name, message.position))
    return [positions[name] for name in ("axis_a", "axis_b", "axis_c")]


def test_default_launch_streams_calibrated_encoders_without_motion(bench):
    start, spin_until, messages, queries, publisher, client, _, _ = bench
    start()
    spin_until(lambda: len(messages) >= 3)
    assert joint_positions(messages[-1]) == pytest.approx([ENCODER_STEP, 0, -ENCODER_STEP])
    assert queries[:3] == ["M2011", "M2010", "M503"]
    assert queries[3:] and set(queries[3:]) == {"M893"}
    assert publisher.get_subscription_count() == 0
    request = client.call_async(ListHardwareComponents.Request())
    spin_until(request.done)
    assert not request.result().component[0].command_interfaces


def test_armed_launch_commands_wrapped_target_once_and_stops_on_bad_encoder(bench):
    start, spin_until, messages, queries, publisher, client, malformed, _ = bench
    start("allow_motion:=true", "motion_center:=0 0 0")
    spin_until(lambda: messages and publisher.get_subscription_count() > 0)
    assert not any(command.startswith("M894 ") for command in queries)

    publisher.publish(Float64MultiArray(data=[0.05, 0.0, 0.0]))
    count = len(messages)
    spin_until(lambda: len(messages) >= count + 12)
    assert not any(command.startswith("M894 ") for command in queries)

    publisher.publish(Float64MultiArray(data=[3 * ENCODER_STEP, 2 * ENCODER_STEP, 0.0]))
    target = "M894 X2 Y102 Z200"
    spin_until(lambda: target in queries)
    spin_until(lambda: joint_positions(messages[-1]) == pytest.approx(
        [3 * ENCODER_STEP, 2 * ENCODER_STEP, 0]
    ))
    count = len(messages)
    spin_until(lambda: len(messages) >= count + 10)
    assert [command for command in queries if command.startswith("M894 ")] == [target]

    malformed.set()
    check_hardware_deactivates(spin_until, client)
    assert [command for command in queries if command.startswith("M894 ")] == [target]


def test_missing_post_move_feedback_faults_without_retry(bench):
    start, spin_until, messages, queries, publisher, client, _, lose_move_feedback = bench
    start("allow_motion:=true", "motion_center:=0 0 0")
    spin_until(lambda: messages and publisher.get_subscription_count() > 0)
    lose_move_feedback.set()
    command = Float64MultiArray(data=[3 * ENCODER_STEP, 2 * ENCODER_STEP, 0.0])
    target = "M894 X2 Y102 Z200"

    def received_target():
        if target in queries:
            return True
        publisher.publish(command)
        return False

    spin_until(received_target)
    check_hardware_deactivates(spin_until, client)
    assert queries[queries.index(target) + 1:] == ["M893"]


def check_hardware_deactivates(spin_until, client):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        request = client.call_async(ListHardwareComponents.Request())
        spin_until(request.done)
        if request.result().component[0].state.label != "active":
            break
        time.sleep(0.05)
    else:
        pytest.fail("missing or invalid encoder feedback did not fault the hardware")
