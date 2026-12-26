#!/usr/bin/env python3
# OTOS-controlled straight-line test. Press x to start/resume and x again to stop.
# Run this instead of the regular Jetson drive node; both publish /target_rpm.

import math
import os
import queue
import select
import sys
import threading
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray

# Adjust these test settings.
DISTANCE_M = 1.0
TEST_SPEED_RPM = 60.0
MIN_TEST_RPM = 18.0
DECEL_DISTANCE_M = 0.25
YAW_HOLD_KP = -0.015      # BNO055 heading-hold gain (negative because +wz rotates CW on this bot)
MAX_YAW_CORR = 0.25       # Cap rotational correction
MAX_RPM = 180.0
Y_DIRECTION = 1.0  # Target direction in the graph frame.
GRAPH_Y_IK_SIGN = -1.0  # Positive vy was observed to travel toward graph -Y.
DRIVE_LAYOUT = "PLUS"
WHEEL_SIGNS = [1.0, 1.0, 1.0, 1.0]

# Keep aligned with swastik_otos_jetson.py.
GRAPH_YAW_OFFSET_DEG = 90.0
GRAPH_CENTER_CORRECTION_FORWARD_M = 0.0
GRAPH_CENTER_CORRECTION_LEFT_M = 0.0

PUBLISH_HZ = 50.0
ODOM_TIMEOUT_S = 0.5
DEADLINE_S = 15.0


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def omni_ik(vx, vy, wz):
    # vx is robot-forward, vy is robot-left, and wz is CCW rotation.
    angles = (45.0, 315.0, 135.0, 225.0) if DRIVE_LAYOUT.upper() == "X" else (0.0, 90.0, 180.0, 270.0)
    raw = [
        -vx * math.sin(math.radians(a)) + vy * math.cos(math.radians(a)) + wz
        for a in angles
    ]
    peak = max(1.0, max(abs(v) for v in raw))
    return [raw[i] * WHEEL_SIGNS[i] * MAX_RPM / peak for i in range(4)]


class OTOSTest(Node):
    def __init__(self):
        super().__init__("otos_y_distance_test")
        self.rpm_pub = self.create_publisher(
            Float32MultiArray, "/target_rpm", qos_profile_sensor_data
        )
        self.create_subscription(
            Float32MultiArray, "/otos_bno_state", self.on_state,
            qos_profile_sensor_data
        )
        self.pose = None
        self.pose_time = 0.0

    def on_state(self, msg):
        if len(msg.data) < 6:
            return
        x, y, byaw, oyaw, otos_ok, bno_ok = (float(v) for v in msg.data[:6])
        if not all(math.isfinite(v) for v in (x, y, byaw, oyaw)):
            return
        if otos_ok < 0.5 or bno_ok < 0.5:
            return

        # Match the live graph: graph X=OTOS Y, graph Y=-OTOS X.
        graph_x, graph_y = y, -x
        graph_yaw = math.radians(wrap180(byaw + GRAPH_YAW_OFFSET_DEG))
        graph_x += (
            GRAPH_CENTER_CORRECTION_FORWARD_M * math.cos(graph_yaw)
            - GRAPH_CENTER_CORRECTION_LEFT_M * math.sin(graph_yaw)
        )
        graph_y += (
            GRAPH_CENTER_CORRECTION_FORWARD_M * math.sin(graph_yaw)
            + GRAPH_CENTER_CORRECTION_LEFT_M * math.cos(graph_yaw)
        )
        self.pose = (graph_x, graph_y, byaw)
        self.pose_time = time.monotonic()

    def publish_rpms(self, rpms):
        self.rpm_pub.publish(Float32MultiArray(data=[float(v) for v in rpms]))


def keyboard_reader(fd, key_queue):
    while True:
        readable, _, _ = select.select([fd], [], [], 0.1)
        if readable:
            key = os.read(fd, 1)
            if not key:
                return
            key_queue.put(key.decode("utf-8", errors="ignore").lower())


def main():
    rclpy.init()
    node = OTOSTest()
    fd = sys.stdin.fileno()
    old_terminal = termios.tcgetattr(fd)
    active = False
    key_queue = queue.SimpleQueue()
    start_y = 0.0
    start_yaw = 0.0
    started_at = 0.0
    last_status = 0.0
    period = 1.0 / PUBLISH_HZ
    next_publish = time.monotonic()

    print(f"Ready. x toggles a {DISTANCE_M:.2f} m move along graph +Y; Ctrl-C exits.")
    print("Keep the robot clear; it will also stop automatically at the target distance.")

    try:
        tty.setcbreak(fd)
        threading.Thread(
            target=keyboard_reader, args=(fd, key_queue), daemon=True
        ).start()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)

            while not key_queue.empty():
                key = key_queue.get()
                if key == "x":
                    print("x key received")
                    if active:
                        active = False
                        node.publish_rpms([0.0] * 4)
                        print("STOP: x pressed")
                    elif node.pose is None or time.monotonic() - node.pose_time > ODOM_TIMEOUT_S:
                        node.publish_rpms([0.0] * 4)
                        print("Cannot start: no fresh valid OTOS/BNO state")
                    else:
                        start_y = node.pose[1]
                        start_yaw = node.pose[2]
                        started_at = time.monotonic()
                        active = True
                        print("START: driving toward graph +Y")

            now = time.monotonic()
            if active:
                if node.pose is None or now - node.pose_time > ODOM_TIMEOUT_S:
                    active = False
                    node.publish_rpms([0.0] * 4)
                    print("STOP: OTOS state became stale")
                elif now - started_at > DEADLINE_S:
                    active = False
                    node.publish_rpms([0.0] * 4)
                    print("STOP: distance deadline reached")
                else:
                    graph_y = node.pose[1]
                    progress = Y_DIRECTION * (graph_y - start_y)
                    if progress >= DISTANCE_M:
                        active = False
                        node.publish_rpms([0.0] * 4)
                        print(f"DONE: travelled {progress:.3f} m along graph Y")
                    else:
                        # Smooth deceleration in the last DECEL_DISTANCE_M + BNO055 yaw hold.
                        remaining = DISTANCE_M - progress
                        scale = min(1.0, max(0.0, remaining / DECEL_DISTANCE_M)) if DECEL_DISTANCE_M > 0 else 1.0
                        rpm_cmd = MIN_TEST_RPM + (TEST_SPEED_RPM - MIN_TEST_RPM) * scale
                        speed = (rpm_cmd / MAX_RPM) * Y_DIRECTION

                        yaw_err = wrap180(start_yaw - node.pose[2])
                        wz = max(-MAX_YAW_CORR, min(MAX_YAW_CORR, YAW_HOLD_KP * yaw_err))
                        node.publish_rpms(omni_ik(0.0, speed * GRAPH_Y_IK_SIGN, wz))
                        if now - last_status >= 0.25:
                            last_status = now
                            print(f"Progress: {progress:.3f}/{DISTANCE_M:.3f} m | YawErr: {yaw_err:+.1f}°", end="\r", flush=True)
            elif now >= next_publish:
                node.publish_rpms([0.0] * 4)

            if now >= next_publish:
                next_publish = now + period
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_rpms([0.0] * 4)
        termios.tcsetattr(fd, termios.TCSADRAIN, old_terminal)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
