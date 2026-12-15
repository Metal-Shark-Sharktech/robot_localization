#!/usr/bin/env python3
"""Check that a filter node given as argv[1] starts itself when its autostart parameter is set."""

import signal
import subprocess
import sys
import time

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
import rclpy
from rosgraph_msgs.msg import Clock

NAME = 'test_autostart'


def start(executable, *params):
    args = [arg for param in params for arg in ('-p', param)]
    return subprocess.Popen([executable, '--ros-args', '-r', f'__node:={NAME}', *args])


def stop(process):
    process.send_signal(signal.SIGINT)
    process.wait(timeout=10)


def wait_for_state(node, expected, timeout=15.0):
    client = node.create_client(GetState, f'/{NAME}/get_state')
    state = None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and state != expected:
        if client.wait_for_service(timeout_sec=1.0):
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            if future.done():
                state = future.result().current_state.id
    node.destroy_client(client)
    assert state == expected, f'state is {state}, expected {expected}'


def main(executable):
    rclpy.init()
    node = rclpy.create_node('test_autostart_client')

    # A second start stands for a respawn after a crash.
    for _ in range(2):
        process = start(executable, 'autostart:=true')
        try:
            wait_for_state(node, State.PRIMARY_STATE_ACTIVE)
        finally:
            process.kill()
            process.wait()

    process = start(executable)
    try:
        wait_for_state(node, State.PRIMARY_STATE_UNCONFIGURED)
    finally:
        stop(process)

    # On simulated time, activation waits for a clock that starts after the node does.
    process = start(executable, 'autostart:=true', 'use_sim_time:=true')
    try:
        time.sleep(1.0)
        assert process.poll() is None
        clock = node.create_publisher(Clock, '/clock', 10)
        sim_time = Clock()

        def tick():
            sim_time.clock.sec += 1
            clock.publish(sim_time)

        timer = node.create_timer(0.05, tick)
        wait_for_state(node, State.PRIMARY_STATE_ACTIVE)
        node.destroy_timer(timer)
    finally:
        stop(process)

    # A config of the wrong type makes configuring fail.
    process = start(executable, 'autostart:=true', 'imu0:=/imu', 'imu0_config:=wrong')
    try:
        assert process.wait(timeout=15) == 1
    finally:
        process.kill()

    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1])
