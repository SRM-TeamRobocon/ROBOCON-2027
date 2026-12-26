#!/usr/bin/env python3
"""
Swastik Omni Drive - Simple Jetson ROS 2 Node
  - Reads /joy (Bluetooth controller via joy_node) -> simple IK -> /target_rpm
  - Reads /otos_bno_state from Teensy -> live 2D Matplotlib map (OTOS X,Y + BNO055 yaw)

Run (3 terminals, or use ./run_swastik.sh in this folder):
  1. source ~/microros_ws/install/setup.bash && ros2 run micro_ros_agent micro_ros_agent udp4 --port 9999
  2. ros2 run joy joy_node --ros-args -p device_id:=0 -p deadzone:=0.0 -p autorepeat_rate:=20.0
  3. python3 ~/Documents/Robotics/ROBOCON_2027/Swastik_OTOS/swastik_otos_jetson.py

Note: Ensure ROS_DOMAIN_ID matches Teensy's ROS_DOMAIN_ID (default 0).

Keys in plot window:  r = reset (0,0,0)  |  c = clear trail  |  q = quit
Controller:           Left stick = move/strafe, Right stick X = rotate, Share(8) = reset
"""

import math
import os
import signal
import sys
import threading
import time
from collections import deque

import matplotlib

if not os.environ.get("DISPLAY") and os.name != "nt":
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32MultiArray

# ===================== CONFIG =====================
# "X"    -> 4 omni wheels at corners [FL, FR, RL, RR] (45 deg)
# "PLUS" -> orthogonal Swastik [F, L, B, R] (0, 90, 180, 270 deg)
DRIVE_LAYOUT = "PLUS"
WHEEL_SIGNS = [1.0, 1.0, 1.0, 1.0]

MAX_RPM = 150.0       # Capped ~60% speed (Teensy clamps at 250)
ROT_GAIN = 0.5
YAW_HOLD_KP = -0.05  # BNO055 heading-hold gain (negative because +wz rotates CW on this bot)
YAW_HOLD_MAX = 0.20   # Max heading-hold rotational correction

# Controller axes (change AXIS_RX to 3 if right stick X doesn't rotate)
AXIS_LX = 0           # Left stick X  (strafe)
AXIS_LY = 1           # Left stick Y  (forward/back)
AXIS_RX = 2           # Right stick X (rotate)
STRAFE_SIGN = 1.0
FORWARD_SIGN = 1.0
ROT_SIGN = -1.0
DEADZONE = 0.08
BTN_RESET = 8         # Share / Create button
BTN_CROSS = 0         # Cross button: toggle 1.0 m straight auto-drive

# Auto-drive settings (triggered by Cross button)
AUTO_DISTANCE_M = 4.0
AUTO_SPEED_RPM = 30.0
AUTO_MIN_RPM = 30.0
AUTO_DECEL_M = 0.25
AUTO_DEADLINE_S = 25.0

MAP_HALF_SPAN_M = 1.5
ROBOT_SIZE_M = 0.22
GRAPH_YAW_OFFSET_DEG = 90.0  # Visual alignment only; does not change OTOS pose or motor commands.
# Residual graph-center correction in body axes; these are extra corrections, not the Teensy mounting offset.
# Positive forward/left shifts the plotted center in that direction, rotated by current heading.
GRAPH_CENTER_CORRECTION_FORWARD_M = 0.0
GRAPH_CENTER_CORRECTION_LEFT_M = 0.0
# ==================================================


def deadzone(v: float, dz: float) -> float:
    return 0.0 if abs(v) < dz else v


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def omni_ik(vx: float, vy: float, wz: float):
    """Simple 4-wheel omni IK (vx forward+, vy left+, wz CCW+)."""
    angles = (0.0, 90.0, 180.0, 270.0) if DRIVE_LAYOUT.upper() == "PLUS" else (45.0, 315.0, 135.0, 225.0)
    raw = [-vx * math.sin(math.radians(a)) + vy * math.cos(math.radians(a)) + wz for a in angles]
    peak = max(1.0, max(abs(r) for r in raw))
    return [raw[i] * WHEEL_SIGNS[i] * MAX_RPM / peak for i in range(4)]


class SwastikNode(Node):
    def __init__(self):
        super().__init__("swastik_otos_jetson")
        self.lock = threading.Lock()

        self.last_joy = None
        self.last_joy_t = 0.0
        self.last_btn = 0
        self.last_cross = 0
        self.joy_printed = False
        self.locked_yaw = None

        self.auto_active = False
        self.auto_start_x = 0.0
        self.auto_start_y = 0.0
        self.auto_start_yaw = 0.0
        self.auto_started_at = 0.0

        self.x = 0.0
        self.y = 0.0
        self.bno_yaw = 0.0
        self.otos_yaw = 0.0
        self.otos_ok = False
        self.bno_ok = False
        self.last_state_t = 0.0

        self.trail_x = deque(maxlen=5000)
        self.trail_y = deque(maxlen=5000)

        self.rpm_pub = self.create_publisher(Float32MultiArray, "/target_rpm", qos_profile_sensor_data)
        self.reset_pub = self.create_publisher(Bool, "/reset_odom", 10)
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.create_subscription(Float32MultiArray, "/otos_bno_state", self.on_state, qos_profile_sensor_data)
        self.create_timer(0.02, self.tick)  # 50 Hz

        self.get_logger().info(f"Ready | layout={DRIVE_LAYOUT} | max_rpm={MAX_RPM} | axes=({AXIS_LX},{AXIS_LY},{AXIS_RX})")

    def on_joy(self, msg: Joy):
        if not self.joy_printed:
            self.joy_printed = True
            self.get_logger().info(f"Controller OK: {len(msg.axes)} axes, {len(msg.buttons)} buttons")

        btn = msg.buttons[BTN_RESET] if BTN_RESET < len(msg.buttons) else 0
        if btn == 1 and self.last_btn == 0:
            self.reset_origin()
        self.last_btn = btn

        cross = msg.buttons[BTN_CROSS] if BTN_CROSS < len(msg.buttons) else 0
        if cross == 1 and self.last_cross == 0:
            self.toggle_auto_drive()
        self.last_cross = cross

        self.last_joy = msg
        self.last_joy_t = time.monotonic()

    def on_state(self, msg: Float32MultiArray):
        if len(msg.data) < 6:
            return
        x, y, byaw, oyaw, o_ok, b_ok = (float(v) for v in msg.data[:6])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(byaw) and math.isfinite(oyaw)):
            return
        # Rotate OTOS pose into the graph frame: observed forward travel is -OTOS X,
        # while the graph marker faces +Y at the configured +90 degree heading.
        graph_x, graph_y = y, -x

        # Apply residual center correction in robot body axes, rotated into graph axes.
        graph_yaw = math.radians(wrap180(byaw + GRAPH_YAW_OFFSET_DEG))
        forward_correction = GRAPH_CENTER_CORRECTION_FORWARD_M
        left_correction = GRAPH_CENTER_CORRECTION_LEFT_M
        graph_x += forward_correction * math.cos(graph_yaw) - left_correction * math.sin(graph_yaw)
        graph_y += forward_correction * math.sin(graph_yaw) + left_correction * math.cos(graph_yaw)
        with self.lock:
            self.x = graph_x
            self.y = graph_y
            self.bno_yaw = byaw
            self.otos_yaw = oyaw
            self.otos_ok = o_ok > 0.5
            self.bno_ok = b_ok > 0.5
            self.last_state_t = time.monotonic()
            if not self.trail_x or math.hypot(graph_x - self.trail_x[-1], graph_y - self.trail_y[-1]) >= 0.003:
                self.trail_x.append(graph_x)
                self.trail_y.append(graph_y)

    def reset_origin(self):
        self.reset_pub.publish(Bool(data=True))
        with self.lock:
            self.x = self.y = self.bno_yaw = self.otos_yaw = 0.0
            self.locked_yaw = None
            self.auto_active = False
            self.trail_x.clear()
            self.trail_y.clear()
        self.get_logger().info("Origin reset to (0, 0, 0)")

    def toggle_auto_drive(self):
        if self.auto_active:
            self.auto_active = False
            self.publish_rpms([0.0, 0.0, 0.0, 0.0])
            self.get_logger().info("Auto-drive STOPPED (Cross pressed)")
            return
        with self.lock:
            fresh = self.otos_ok and self.bno_ok and self.last_state_t > 0.0 and (time.monotonic() - self.last_state_t) < 0.6
            sx, sy, syaw = self.x, self.y, self.bno_yaw
        if not fresh:
            self.get_logger().warn("Auto-drive blocked: no fresh OTOS/BNO state")
            return
        self.auto_start_x = sx
        self.auto_start_y = sy
        self.auto_start_yaw = syaw
        self.auto_started_at = time.monotonic()
        self.auto_active = True
        self.get_logger().info(f"Auto-drive START: {AUTO_DISTANCE_M:.2f} m forward")

    def clear_trail(self):
        with self.lock:
            self.trail_x.clear()
            self.trail_y.clear()

    def publish_rpms(self, rpms):
        self.rpm_pub.publish(Float32MultiArray(data=[float(v) for v in rpms]))

    def tick(self):
        now = time.monotonic()
        msg = self.last_joy
        if msg is None or (now - self.last_joy_t) > 0.5:
            self.locked_yaw = None
            self.auto_active = False
            self.publish_rpms([0.0, 0.0, 0.0, 0.0])
            return

        ax = lambda i: msg.axes[i] if 0 <= i < len(msg.axes) else 0.0
        vx = deadzone(ax(AXIS_LX), DEADZONE) * FORWARD_SIGN
        vy = deadzone(ax(AXIS_LY), DEADZONE) * STRAFE_SIGN
        wz = deadzone(ax(AXIS_RX), DEADZONE) * ROT_SIGN * ROT_GAIN

        # Any stick input cancels auto-drive and returns control to joystick
        if self.auto_active and (abs(vx) > 0.001 or abs(vy) > 0.001 or abs(wz) > 0.001):
            self.auto_active = False
            self.get_logger().info("Auto-drive cancelled by stick input")

        if self.auto_active:
            with self.lock:
                fresh = self.otos_ok and self.bno_ok and self.last_state_t > 0.0 and (now - self.last_state_t) < 0.6
                cx, cy, cyaw = self.x, self.y, self.bno_yaw
            if not fresh:
                self.auto_active = False
                self.publish_rpms([0.0, 0.0, 0.0, 0.0])
                self.get_logger().warn("Auto-drive STOPPED: stale OTOS/BNO state")
                return
            if (now - self.auto_started_at) > AUTO_DEADLINE_S:
                self.auto_active = False
                self.publish_rpms([0.0, 0.0, 0.0, 0.0])
                self.get_logger().warn("Auto-drive STOPPED: deadline reached")
                return
            dist = math.hypot(cx - self.auto_start_x, cy - self.auto_start_y)
            if dist >= AUTO_DISTANCE_M:
                self.auto_active = False
                self.publish_rpms([0.0, 0.0, 0.0, 0.0])
                self.get_logger().info(f"Auto-drive DONE: {dist:.3f} m")
                return
            remaining = AUTO_DISTANCE_M - dist
            scale = min(1.0, max(0.0, remaining / AUTO_DECEL_M)) if AUTO_DECEL_M > 0 else 1.0
            rpm_cmd = AUTO_MIN_RPM + (AUTO_SPEED_RPM - AUTO_MIN_RPM) * scale
            speed = rpm_cmd / MAX_RPM
            yaw_err = wrap180(self.auto_start_yaw - cyaw)
            auto_wz = max(-YAW_HOLD_MAX, min(YAW_HOLD_MAX, YAW_HOLD_KP * yaw_err))
            self.publish_rpms(omni_ik(0.0, speed, auto_wz))
            return

        # Hold BNO055 heading when translating without manual rotation
        if abs(wz) > 0.001 or (abs(vx) <= 0.001 and abs(vy) <= 0.001):
            self.locked_yaw = None
        else:
            with self.lock:
                bno_fresh = self.bno_ok and self.last_state_t > 0.0 and (now - self.last_state_t) < 0.6
                cur_yaw = self.bno_yaw
            if bno_fresh:
                if self.locked_yaw is None:
                    self.locked_yaw = cur_yaw
                yaw_err = wrap180(self.locked_yaw - cur_yaw)
                wz = max(-YAW_HOLD_MAX, min(YAW_HOLD_MAX, YAW_HOLD_KP * yaw_err))

        self.publish_rpms(omni_ik(vx, vy, wz))


def robot_triangle(x, y, yaw_deg, r):
    th = math.radians(yaw_deg)
    return [
        [x + r * math.cos(th), y + r * math.sin(th)],
        [x + 0.7 * r * math.cos(th + 2.356), y + 0.7 * r * math.sin(th + 2.356)],
        [x + 0.7 * r * math.cos(th - 2.356), y + 0.7 * r * math.sin(th - 2.356)],
    ]


def main():
    rclpy.init(args=sys.argv)
    node = SwastikNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    headless = matplotlib.get_backend().lower() == "agg"

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.axhline(0, color="gray", lw=0.8, ls="--")
    ax.axvline(0, color="gray", lw=0.8, ls="--")
    (trail_line,) = ax.plot([], [], "b-", lw=2, label="OTOS Path")
    bot = Polygon([[0, 0], [0, 0], [0, 0]], facecolor="red", edgecolor="darkred", zorder=5, label="Robot")
    ax.add_patch(bot)

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title("Swastik Omni Drive — OTOS 2D Map (BNO055 Yaw)")
    ax.grid(True, ls=":", alpha=0.6)
    ax.set_aspect("equal", adjustable="box")
    ax.legend(loc="upper right")

    hud = fig.text(0.5, 0.03, "", ha="center", va="center", fontsize=11,
                   family="monospace", bbox=dict(boxstyle="round", facecolor="white", alpha=0.9))
    fig.subplots_adjust(bottom=0.13)

    def on_key(e):
        if e.key == "r":
            node.reset_origin()
        elif e.key == "c":
            node.clear_trail()
        elif e.key == "q":
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)
    last_save = [0.0]
    headless_out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "otos_map_live.png")

    def update(_):
        with node.lock:
            x, y, byaw, oyaw = node.x, node.y, node.bno_yaw, node.otos_yaw
            tx, ty = list(node.trail_x), list(node.trail_y)
            o_ok, b_ok = node.otos_ok, node.bno_ok
            link_ok = (time.monotonic() - node.last_state_t) < 0.6 if node.last_state_t else False

        trail_line.set_data(tx if tx else [x], ty if ty else [y])
        bot.set_xy(robot_triangle(x, y, wrap180(byaw + GRAPH_YAW_OFFSET_DEG), ROBOT_SIZE_M))

        # Auto-expand around robot & path
        all_x = (tx or [0.0]) + [x, 0.0]
        all_y = (ty or [0.0]) + [y, 0.0]
        cx, cy = 0.5 * (max(all_x) + min(all_x)), 0.5 * (max(all_y) + min(all_y))
        span = max(MAP_HALF_SPAN_M, 0.6 * (max(all_x) - min(all_x)) + 0.3, 0.6 * (max(all_y) - min(all_y)) + 0.3)
        ax.set_xlim(cx - span, cx + span)
        ax.set_ylim(cy - span, cy + span)

        hud.set_text(
            f"X: {x:+.3f} m   Y: {y:+.3f} m   BNO Yaw: {wrap180(byaw):+6.1f}°\n"
            f"LINK:{'OK' if link_ok else 'WAIT'}  OTOS:{'OK' if o_ok else 'ERR'}  "
            f"BNO:{'OK' if b_ok else 'ERR'}  OTOS_H:{oyaw:+5.1f}°  |  [r]eset [c]lear [q]uit"
        )

        if headless and (time.monotonic() - last_save[0]) >= 1.0:
            fig.savefig(headless_out, dpi=100)
            last_save[0] = time.monotonic()
        return trail_line, bot, hud

    stop_event = threading.Event()

    def on_sigint(_sig, _frame):
        stop_event.set()
        if not headless:
            plt.close(fig)

    signal.signal(signal.SIGINT, on_sigint)
    try:
        if headless:
            while rclpy.ok() and not stop_event.is_set():
                update(0)
                time.sleep(0.1)
        else:
            ani = FuncAnimation(fig, update, interval=50, cache_frame_data=False, blit=False)
            plt.show()
            _ = ani
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_rpms([0.0, 0.0, 0.0, 0.0])
        except Exception:
            pass
        try:
            executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
