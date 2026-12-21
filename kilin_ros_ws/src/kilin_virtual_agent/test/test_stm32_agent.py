import math
import multiprocessing
import os
from pathlib import Path
import socket
import struct
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from kilin_msgs.msg import MotorCmdStamped, MotorStateStamped, PowerCmdStamped, PowerStateStamped
import pytest
import rclpy

from kilin_stm32_virtual_agent import Agent, serve


PEER = ('127.0.0.1', 50001)


def command(seq, mode=0, target=0.0, session=1):
    header = struct.pack('<4I', 0x46434c4b, session, seq, 0)
    return header + bytes(18) + struct.pack('<Bf', mode, target) + bytes(69)


def test_session_and_timeout():
    agent = Agent()
    agent.receive(command(1, 5, 1), PEER, 1)
    assert agent.feedback(1) is None
    agent.receive(command(1), PEER, 1)
    agent.receive(command(2), ('127.0.0.1', 50002), 1.01)
    agent.receive(command(1, session=2), PEER, 1.02)
    agent.receive(command(3)[:-1], PEER, 1.03)
    packet = agent.feedback(1.04)
    assert len(packet) == 312
    assert struct.unpack_from('<5I', packet) == (0x46464c4b, 1, 1, 1, 1)
    assert agent.feedback(1.11) is None
    agent.receive(command(1, session=2), PEER, 1.12)
    assert struct.unpack_from('<I', agent.feedback(1.12), 4)[0] == 2


def test_sequence_wrap_and_gap():
    agent = Agent()
    for seq in (0xffffffff, 0, 2, 2, 1):
        agent.receive(command(seq), PEER, 1)
    packet = agent.feedback(1)
    assert struct.unpack_from('<II', packet, 12) == (2, 2)
    assert struct.unpack_from('<I', packet, 32)[0] == 1


def test_clock_does_not_extend_lease():
    agent = Agent()
    agent.receive(command(1), PEER, 1)
    query = struct.pack('<4IQ', 0x31474c4b, 1, 8, 0, 1800000000000)
    reply = agent.receive(query, PEER, 1.09)
    assert struct.unpack('<11I', reply) == (0x31534c4b, 1, 8, 1, 0, 0, 0, 1, 0, 0, 0)
    assert agent.feedback(1.11) is None


def test_hub_motion_and_rest_handshake():
    agent = Agent()
    agent.receive(command(1), PEER, 1)
    agent.feedback(1)
    agent.receive(command(2, 5, -math.pi), PEER, 1)
    moving = agent.feedback(1.05)
    assert struct.unpack_from('<BBHi', moving, 140) == (5, 0x35, 0, -900)
    agent.receive(command(3), PEER, 1.06)
    assert agent.feedback(1.06)[141] == 0x36
    stopped = agent.feedback(1.07)
    assert struct.unpack_from('<BBHi2f', stopped, 140) == (0, 0x34, 0, -900, 0, 0)


def test_bridge_loopback(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    namespace = '/kilin_test_' + str(os.getpid())
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
        agent = multiprocessing.Process(target=serve, args=(sock,))
        agent.start()
    executable = Path(get_package_prefix('kilin_ros2_bridge')) / 'lib/kilin_ros2_bridge/kilin_stm32_bridge'
    try:
        bridge = subprocess.Popen([
            str(executable), '--ros-args', '-r', '__ns:=' + namespace,
            '-p', 'local_ip:=127.0.0.1', '-p', 'stm32_ip:=127.0.0.1',
            '-p', f'stm32_port:={port}'])
        try:
            rclpy.init(args=[])
            try:
                check_topics(namespace)
            finally:
                rclpy.shutdown()
        finally:
            bridge.terminate()
            bridge.wait(timeout=5)
    finally:
        agent.terminate()
        agent.join(timeout=5)


def check_topics(namespace):
    node = rclpy.create_node('probe', namespace=namespace)
    motors = node.create_publisher(MotorCmdStamped, 'motor/command', 1)
    rails = node.create_publisher(PowerCmdStamped, 'power/command', 1)
    states = {}
    node.create_subscription(MotorStateStamped, 'motor/state',
                             lambda msg: states.update(motor=msg), 1)
    node.create_subscription(PowerStateStamped, 'power/state',
                             lambda msg: states.update(power=msg), 1)
    cmd = MotorCmdStamped()
    cmd.module_a.hip.motor_mode = 4
    cmd.module_a.hip.position = -1.25
    cmd.module_a.hip.torque = 0.6
    cmd.module_b.steering.motor_mode = 4
    cmd.module_b.steering.position = -math.pi / 2
    cmd.module_c.hub.motor_mode = 5
    cmd.module_c.hub.velocity = 600.0
    cmd.module_d.hub.motor_mode = 4
    cmd.module_d.hub.position = -math.pi
    power = PowerCmdStamped(digital=True, signal=False, power=True)

    def wait_for_mode(mode):
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            motors.publish(cmd)
            rails.publish(power)
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.01)
            if 'motor' in states and 'power' in states and states['power'].power:
                if states['motor'].module_c.hub.motor_mode == mode:
                    return states['motor']
        pytest.fail(f'No loopback feedback for hub mode {mode}, received {list(states)}')

    try:
        state = wait_for_mode(5)
        assert state.module_a.hip.position == -1.25
        assert state.module_a.hip.torque == pytest.approx(0.6)
        assert state.module_b.steering.position == pytest.approx(1.5 * math.pi)
        assert state.module_c.hub.velocity == pytest.approx(2 * math.pi)
        assert state.module_d.hub.position == pytest.approx(-math.pi)
        assert states['power'].digital and not states['power'].signal
        assert states['power'].i_0 == 0.1 and states['power'].v_11 == 12.11
        cmd.module_c.hub.motor_mode = 6
        cmd.module_c.hub.torque = -2.0
        hub = wait_for_mode(6).module_c.hub
        assert hub.torque == -0.75 and hub.velocity == 0
    finally:
        node.destroy_node()
