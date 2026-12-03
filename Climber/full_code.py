#!/usr/bin/env python3

import time
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, Float32MultiArray


# ============================================================
# TOPICS AND TIMING
# ============================================================

JOY_TOPIC = '/joy'
RPM_TOPIC = '/rpm_sp'
SENSOR_TOPIC = '/sensor_values'
LIMIT_SWITCH_TOPIC = '/limit_switch'
ENCODER_TOPIC = '/encoder_ticks'

RP1_TARGET_TOPIC = '/rp1_target_ticks'
RP2_TARGET_TOPIC = '/rp2_target_ticks'
RP1_THRESHOLD_TOPIC = '/rp1_threshold'
RP2_THRESHOLD_TOPIC = '/rp2_threshold'

PUBLISH_PERIOD = 0.02


# ============================================================
# SENSOR INDEXING
# [FRONT_RACK, BACK_RACK, FORWARD, BACKWARD,
#  FIFTH_LIDAR, YAW, ROLL]
# ============================================================

FRONT_RACK_INDEX = 0
BACK_RACK_INDEX = 1
FORWARD_LIDAR_INDEX = 2
BACKWARD_LIDAR_INDEX = 3
FIFTH_LIDAR_INDEX = 4
YAW_INDEX = 5
ROLL_INDEX = 6


# ============================================================
# CLIMB-UP SETTINGS
# ============================================================

FORWARD_LIDAR_STOP_DISTANCE = 500.0

FRONT_RACK_STOP_DISTANCE = 370.0
BACK_RACK_STOP_DISTANCE = 370.0

FINAL_FORWARD_LIDAR_STOP_DISTANCE = 300.0

CLIMB_FORWARD_SPEED = 70.0
FINAL_FORWARD_SPEED = 40.0

CLIMB_UP_FINAL_LIDAR_THRESHOLD = 140.0
CLIMB_UP_BACK_RACK_THRESHOLD = 140.0


# ============================================================
# CLIMB-DOWN SETTINGS
# ============================================================

DEFAULT_RP1_TARGET_TICKS = 3250.0
DEFAULT_RP2_TARGET_TICKS = 3250.0

DEFAULT_RP1_THRESHOLD_TICKS = 0.0
DEFAULT_RP2_THRESHOLD_TICKS = 0.0

PROCESS_REVERSE_VELOCITY = 30.0
PROCESS_LIDAR_THRESHOLD = 390.0

PROCESS_FINAL_REVERSE_SECONDS = 3.0


# ============================================================
# DRIVE AND RACK SETTINGS
# ============================================================

JOYSTICK_SCALE = 128.0

LEFT_X_DEADZONE = 5.0
LEFT_Y_DEADZONE = 5.0
RIGHT_X_DEADZONE = 5.0

TRACTION_MAX = 128.0

RACK_DIRECTION_1 = 1.0
RACK_DIRECTION_2 = -1.0

RACK_RELATIVE_DIRECTION_2 = -2.0
RACK_STOP = 0.0


# ============================================================
# CONTROLLER MAPPING
# ============================================================

AXIS_LEFT_X = 0
AXIS_LEFT_Y = 1
AXIS_RIGHT_X = 2

AXIS_L2 = 3
AXIS_R2 = 4

BTN_SQUARE = 0
BTN_CROSS = 1
BTN_CIRCLE = 2
BTN_TRIANGLE = 3
BTN_L1 = 4
BTN_R1 = 5

# Common PS5 joy_node D-pad UP mapping.
# Verify using: ros2 topic echo /joy
BTN_DPAD_UP = 13

# If your driver exposes D-pad UP as an axis, set its index here.
AXIS_DPAD_VERTICAL = None
DPAD_UP_AXIS_THRESHOLD = -0.5


# ============================================================
# NODE
# ============================================================

class JetsonRackController(Node):

    def __init__(self):

        super().__init__('jetson_rack_controller')

        # -------------------- PUBLISHER --------------------

        self.pub_cmd = self.create_publisher(
            Float32MultiArray,
            RPM_TOPIC,
            10
        )

        # -------------------- SUBSCRIBERS --------------------

        self.create_subscription(
            Joy, JOY_TOPIC, self.joy_cb, 10
        )

        self.create_subscription(
            Float32MultiArray,
            SENSOR_TOPIC,
            self.sensor_values,
            10
        )

        self.create_subscription(
            Float32MultiArray,
            LIMIT_SWITCH_TOPIC,
            self.limit_switch_values,
            10
        )

        self.create_subscription(
            Float32MultiArray,
            ENCODER_TOPIC,
            self.encoder_ticks_callback,
            10
        )

        self.create_subscription(
            Float32,
            RP1_TARGET_TOPIC,
            self.rp1_target_callback,
            10
        )

        self.create_subscription(
            Float32,
            RP2_TARGET_TOPIC,
            self.rp2_target_callback,
            10
        )

        self.create_subscription(
            Float32,
            RP1_THRESHOLD_TOPIC,
            self.rp1_threshold_callback,
            10
        )

        self.create_subscription(
            Float32,
            RP2_THRESHOLD_TOPIC,
            self.rp2_threshold_callback,
            10
        )

        self.create_timer(
            PUBLISH_PERIOD,
            self.tick
        )

        # -------------------- OPERATING MODE --------------------

        self.mode = 'MANUAL'

        self.mode_press_count = 0
        self.prev_dpad_up = False

        # -------------------- JOYSTICK STATE --------------------

        self.prev_buttons = [0] * 32

        self.prev_l2 = False
        self.prev_r2 = False

        # -------------------- RACK COMMANDS --------------------

        self.rp1_cmd = RACK_STOP
        self.rp2_cmd = RACK_STOP

        self.rp1_limit = False
        self.rp2_limit = False

        # -------------------- ENCODER TARGETS --------------------

        self.rp1_target_ticks = DEFAULT_RP1_TARGET_TICKS
        self.rp2_target_ticks = DEFAULT_RP2_TARGET_TICKS

        self.rp1_threshold_ticks = DEFAULT_RP1_THRESHOLD_TICKS
        self.rp2_threshold_ticks = DEFAULT_RP2_THRESHOLD_TICKS

        self.encoder_rp1 = 0.0
        self.encoder_rp2 = 0.0

        self.rp1_move_start = 0.0
        self.rp2_move_start = 0.0

        self.rp1_pending_relative = False
        self.rp2_pending_relative = False

        self.rp1_target_active = False
        self.rp2_target_active = False

        self.rp1_target_reached = False
        self.rp2_target_reached = False

        # -------------------- SENSOR VALUES --------------------

        self.front_rack_distance = 0.0
        self.back_rack_distance = 0.0

        self.forward_lidar = 0.0
        self.backward_lidar = 0.0
        self.fifth_lidar = 0.0

        self.yaw = 0.0
        self.roll = 0.0

        # -------------------- MECANUM JOYSTICK --------------------

        self.left_x = 0.0
        self.left_y = 0.0
        self.right_x = 0.0

        # Autonomous chassis commands are combined with joystick input.
        self.auto_vx = 0.0
        self.auto_vy = 0.0
        self.auto_omega = 0.0

        # -------------------- AUTONOMOUS PROCESS --------------------

        self.process_name = None
        self.process_stage = 0

        self.stage_reverse_start_time = None

        self.capture_climb_request = 0.0

        self.get_logger().info(
            'JETSON RACK + MECANUM CONTROLLER STARTED'
        )

        self.get_logger().info('Initial mode: MANUAL')

        self.get_logger().info(
            'D-pad UP: first press MANUAL, second press AUTONOMOUS'
        )

        self.get_logger().info(
            'Sensor layout: [front rack, back rack, forward, backward, '
            'fifth LiDAR, yaw, roll]'
        )

        self.get_logger().info('RPM message: 7 values')

    # ============================================================
    # SMALL HELPERS
    # ============================================================

    @staticmethod
    def button_pressed(buttons, index):

        return (
            len(buttons) > index
            and buttons[index] == 1
        )

    @staticmethod
    def axis_value(axes, index):

        return (
            float(axes[index])
            if len(axes) > index
            else 0.0
        )

    def process_running(self):

        return self.process_name in (
            'climb_up',
            'climb_down'
        )

    def reset_relative_movements(self):

        self.rp1_pending_relative = False
        self.rp2_pending_relative = False

        self.rp1_target_active = False
        self.rp2_target_active = False

        self.rp1_target_reached = False
        self.rp2_target_reached = False

    def stop_traction(self):

        self.auto_vx = 0.0
        self.auto_vy = 0.0
        self.auto_omega = 0.0

    def hold_racks(self):

        self.rp1_cmd = RACK_STOP
        self.rp2_cmd = RACK_STOP

        self.reset_relative_movements()

    def move_rp1(self, direction):

        if (
            direction == RACK_DIRECTION_1
            and self.rp1_limit
        ):
            self.rp1_cmd = RACK_STOP
        else:
            self.rp1_cmd = float(direction)

    def move_rp2(self, direction):

        if (
            direction == RACK_DIRECTION_1
            and self.rp2_limit
        ):
            self.rp2_cmd = RACK_STOP
        else:
            self.rp2_cmd = float(direction)

    def move_both_racks(self, direction):

        self.move_rp1(direction)
        self.move_rp2(direction)

    def move_forward(self, speed):

        self.auto_vx = float(speed)
        self.auto_vy = 0.0
        self.auto_omega = 0.0

    def move_reverse(self, speed):

        # Retains the original climb-down vx convention.
        self.auto_vx = float(speed)
        self.auto_vy = 0.0
        self.auto_omega = 0.0

    # ============================================================
    # MODE MANAGEMENT
    # ============================================================

    def switch_mode(self):

        if self.process_running():

            self.get_logger().warn(
                'MODE CHANGE IGNORED: autonomous process is running. '
                'Press Circle to cancel it first.'
            )

            return

        self.mode_press_count += 1

        self.mode = (
            'MANUAL'
            if self.mode_press_count % 2 == 1
            else 'AUTONOMOUS'
        )

        self.hold_racks()
        self.stop_traction()

        self.get_logger().info(
            f'OPERATING MODE: {self.mode}'
        )

    # ============================================================
    # TARGET PARAMETER CALLBACKS
    # ============================================================

    def rp1_target_callback(self, msg):

        value = float(msg.data)

        if value <= 0.0:

            self.get_logger().warn(
                f'Invalid RP1 target: {value}'
            )

            return

        self.rp1_target_ticks = value

        self.get_logger().info(
            f'RP1 TARGET UPDATED: {value:.0f}'
        )

    def rp2_target_callback(self, msg):

        value = float(msg.data)

        if value <= 0.0:

            self.get_logger().warn(
                f'Invalid RP2 target: {value}'
            )

            return

        self.rp2_target_ticks = value

        self.get_logger().info(
            f'RP2 TARGET UPDATED: {value:.0f}'
        )

    def rp1_threshold_callback(self, msg):

        value = float(msg.data)

        if value < 0.0:

            self.get_logger().warn(
                f'Invalid RP1 threshold: {value}'
            )

            return

        self.rp1_threshold_ticks = value

        self.get_logger().info(
            f'RP1 THRESHOLD UPDATED: {value:.0f}'
        )

    def rp2_threshold_callback(self, msg):

        value = float(msg.data)

        if value < 0.0:

            self.get_logger().warn(
                f'Invalid RP2 threshold: {value}'
            )

            return

        self.rp2_threshold_ticks = value

        self.get_logger().info(
            f'RP2 THRESHOLD UPDATED: {value:.0f}'
        )

    # ============================================================
    # SENSOR AND LIMIT-SWITCH CALLBACKS
    # ============================================================

    def sensor_values(self, msg):

        if len(msg.data) < 7:

            self.get_logger().warn(
                f'/sensor_values requires 7 values; '
                f'received {len(msg.data)}'
            )

            return

        self.front_rack_distance = float(
            msg.data[FRONT_RACK_INDEX]
        )

        self.back_rack_distance = float(
            msg.data[BACK_RACK_INDEX]
        )

        self.forward_lidar = float(
            msg.data[FORWARD_LIDAR_INDEX]
        )

        self.backward_lidar = float(
            msg.data[BACKWARD_LIDAR_INDEX]
        )

        self.fifth_lidar = float(
            msg.data[FIFTH_LIDAR_INDEX]
        )

        self.yaw = float(msg.data[YAW_INDEX])
        self.roll = float(msg.data[ROLL_INDEX])

    def limit_switch_values(self, msg):

        if len(msg.data) < 2:

            self.get_logger().warn(
                '/limit_switch requires 2 values'
            )

            return

        self.rp1_limit = float(msg.data[0]) > 0.5
        self.rp2_limit = float(msg.data[1]) > 0.5

        # Independent limit-switch protection.

        if (
            self.rp1_limit
            and self.rp1_cmd == RACK_DIRECTION_1
        ):

            self.rp1_cmd = RACK_STOP

            self.get_logger().info(
                'RP1 LIMIT: stopped + PID hold'
            )

        if (
            self.rp2_limit
            and self.rp2_cmd == RACK_DIRECTION_1
        ):

            self.rp2_cmd = RACK_STOP

            self.get_logger().info(
                'RP2 LIMIT: stopped + PID hold'
            )

    # ============================================================
    # ENCODER-BASED RELATIVE RACK MOVEMENT
    # ============================================================

    def request_rp1_relative(self):

        required = (
            self.rp1_target_ticks
            - self.rp1_threshold_ticks
        )

        if required <= 0.0:

            self.get_logger().warn(
                'RP1 target must be greater than RP1 threshold'
            )

            return

        self.rp2_cmd = RACK_STOP
        self.rp2_pending_relative = False
        self.rp2_target_active = False

        self.rp1_cmd = RACK_STOP
        self.rp1_pending_relative = True
        self.rp1_target_active = False
        self.rp1_target_reached = False

        self.get_logger().info(
            f'RP1 RELATIVE REQUEST: target={self.rp1_target_ticks:.0f}, '
            f'threshold={self.rp1_threshold_ticks:.0f}, '
            f'required={required:.0f} ticks'
        )

    def request_rp2_relative(self):

        required = (
            self.rp2_target_ticks
            - self.rp2_threshold_ticks
        )

        if required <= 0.0:

            self.get_logger().warn(
                'RP2 target must be greater than RP2 threshold'
            )

            return

        self.rp1_cmd = RACK_STOP
        self.rp1_pending_relative = False
        self.rp1_target_active = False

        self.rp2_cmd = RACK_STOP
        self.rp2_pending_relative = True
        self.rp2_target_active = False
        self.rp2_target_reached = False

        self.get_logger().info(
            f'RP2 RELATIVE REQUEST: target={self.rp2_target_ticks:.0f}, '
            f'threshold={self.rp2_threshold_ticks:.0f}, '
            f'required={required:.0f} ticks'
        )

    def start_pending_relative_movements(self):

        # Publish one neutral rack-command cycle before starting.

        if self.rp1_pending_relative:

            self.rp1_pending_relative = False

            self.rp1_move_start = self.encoder_rp1

            self.rp1_target_active = True
            self.rp1_target_reached = False

            self.rp1_cmd = RACK_RELATIVE_DIRECTION_2

            self.get_logger().info(
                f'RP1 RELATIVE MOVE STARTED at '
                f'{self.rp1_move_start:.0f} ticks'
            )

        if self.rp2_pending_relative:

            self.rp2_pending_relative = False

            self.rp2_move_start = self.encoder_rp2

            self.rp2_target_active = True
            self.rp2_target_reached = False

            self.rp2_cmd = RACK_RELATIVE_DIRECTION_2

            self.get_logger().info(
                f'RP2 RELATIVE MOVE STARTED at '
                f'{self.rp2_move_start:.0f} ticks'
            )

    def encoder_ticks_callback(self, msg):

        if len(msg.data) < 2:

            self.get_logger().warn(
                '/encoder_ticks requires 2 values'
            )

            return

        self.encoder_rp1 = float(msg.data[0])
        self.encoder_rp2 = float(msg.data[1])

        # -------------------- RP1 --------------------

        if (
            self.rp1_target_active
            and not self.rp1_target_reached
        ):

            travelled = abs(
                self.encoder_rp1 - self.rp1_move_start
            )

            required = (
                self.rp1_target_ticks
                - self.rp1_threshold_ticks
            )

            if required <= 0.0:

                self.rp1_target_active = False
                self.rp1_cmd = RACK_STOP

                self.get_logger().warn(
                    'RP1 required travel is not positive'
                )

            elif travelled >= required:

                self.rp1_target_active = False
                self.rp1_target_reached = True

                self.rp1_cmd = RACK_STOP

                self.get_logger().info(
                    f'RP1 TARGET REACHED: travelled={travelled:.0f}, '
                    f'required={required:.0f} ticks'
                )

                if (
                    self.process_name == 'climb_down'
                    and self.process_stage == 2
                ):

                    self.process_stage = 3

                    self.get_logger().info(
                        'CLIMB DOWN STAGE 2 COMPLETE: '
                        'RP1 held; stage 3 reverse started'
                    )

        # -------------------- RP2 --------------------

        if (
            self.rp2_target_active
            and not self.rp2_target_reached
        ):

            travelled = abs(
                self.encoder_rp2 - self.rp2_move_start
            )

            required = (
                self.rp2_target_ticks
                - self.rp2_threshold_ticks
            )

            if required <= 0.0:

                self.rp2_target_active = False
                self.rp2_cmd = RACK_STOP

                self.get_logger().warn(
                    'RP2 required travel is not positive'
                )

            elif travelled >= required:

                self.rp2_target_active = False
                self.rp2_target_reached = True

                self.rp2_cmd = RACK_STOP

                self.get_logger().info(
                    f'RP2 TARGET REACHED: travelled={travelled:.0f}, '
                    f'required={required:.0f} ticks'
                )

                if (
                    self.process_name == 'climb_down'
                    and self.process_stage == 4
                ):

                    self.process_stage = 5

                    self.stage_reverse_start_time = time.monotonic()

                    self.get_logger().info(
                        'CLIMB DOWN STAGE 4 COMPLETE: '
                        'RP2 held; final timed reverse started'
                    )

    # ============================================================
    # MECANUM INVERSE KINEMATICS
    # ============================================================

    def inverse_kinematics(self, vx, vy, omega):

        m1 = vx - vy - omega
        m2 = vx + vy + omega
        m3 = vx + vy - omega
        m4 = vx - vy + omega

        speeds = [m1, m2, m3, m4]

        max_speed = max(
            abs(value) for value in speeds
        )

        if max_speed > TRACTION_MAX:

            scale = TRACTION_MAX / max_speed

            speeds = [
                value * scale for value in speeds
            ]

        return speeds

    # ============================================================
    # COMMON PROCESS CONTROL
    # ============================================================

    def start_climb_up(self):

        if self.process_running():
            return

        self.reset_relative_movements()
        self.hold_racks()

        self.process_name = 'climb_up'
        self.process_stage = 1

        self.stage_reverse_start_time = None

        self.stop_traction()

        self.get_logger().info(
            'CLIMB UP STARTED: Triangle sequence'
        )

    def start_climb_down(self):

        if self.process_running():
            return

        rp1_required = (
            self.rp1_target_ticks
            - self.rp1_threshold_ticks
        )

        rp2_required = (
            self.rp2_target_ticks
            - self.rp2_threshold_ticks
        )

        if rp1_required <= 0.0 or rp2_required <= 0.0:

            self.get_logger().warn(
                'Both rack targets must be greater than their thresholds'
            )

            return

        self.reset_relative_movements()
        self.hold_racks()

        self.process_name = 'climb_down'
        self.process_stage = 1

        self.stage_reverse_start_time = None

        self.stop_traction()

        self.get_logger().info(
            'CLIMB DOWN STARTED: Square sequence. '
            f'RP1={rp1_required:.0f} ticks, '
            f'RP2={rp2_required:.0f} ticks'
        )

    def finish_automated_process(self):

        completed = self.process_name

        self.process_name = None
        self.process_stage = 0

        self.stage_reverse_start_time = None

        self.stop_traction()
        self.hold_racks()

        self.get_logger().info(
            f'{completed.upper() if completed else "AUTONOMOUS PROCESS"} '
            'COMPLETE: traction stopped; both racks held'
        )

    def cancel_automated_process(self):

        if self.process_running():

            self.get_logger().warn(
                f'CANCELLED: {self.process_name} '
                f'at stage {self.process_stage}'
            )

        self.process_name = None
        self.process_stage = 0

        self.stage_reverse_start_time = None

        self.stop_traction()
        self.hold_racks()

    # ============================================================
    # CLIMB-UP: INDIVIDUAL STAGE FUNCTIONS
    # ============================================================

    def climb_up_stage_1_move_forward_to_lidar(self):

        self.hold_racks()

        if self.forward_lidar <= FORWARD_LIDAR_STOP_DISTANCE:

            self.stop_traction()

            self.move_both_racks(RACK_DIRECTION_2)

            self.process_stage = 2

            self.get_logger().info(
                'CLIMB UP 1/7: forward threshold reached'
            )

        else:

            self.move_forward(CLIMB_FORWARD_SPEED)

    def climb_up_stage_2_lift_both_racks(self):

        self.stop_traction()

        front_reached = (
            self.front_rack_distance
            >= FRONT_RACK_STOP_DISTANCE
        )

        back_reached = (
            self.back_rack_distance
            >= BACK_RACK_STOP_DISTANCE
        )

        if front_reached:
            self.rp1_cmd = RACK_STOP
        else:
            self.move_rp1(RACK_DIRECTION_2)

        if back_reached:
            self.rp2_cmd = RACK_STOP
        else:
            self.move_rp2(RACK_DIRECTION_2)

        if front_reached and back_reached:

            self.hold_racks()

            self.process_stage = 3

            self.get_logger().info(
                'CLIMB UP 2/7: both rack thresholds reached'
            )

    def climb_up_stage_3_move_forward_to_front_distance(self):

        self.hold_racks()

        if (
            self.front_rack_distance
            <= FINAL_FORWARD_LIDAR_STOP_DISTANCE
        ):

            self.stop_traction()

            self.move_rp2(RACK_DIRECTION_1)

            self.process_stage = 4

            self.get_logger().info(
                'CLIMB UP 3/7: front distance reached'
            )

        else:

            self.move_forward(FINAL_FORWARD_SPEED)

    def climb_up_stage_4_lift_back_rack_to_limit(self):

        self.stop_traction()

        self.rp1_cmd = RACK_STOP

        if self.rp2_limit:

            self.rp2_cmd = RACK_STOP

            self.process_stage = 5

            self.get_logger().info(
                'CLIMB UP 4/7: RP2 limit reached'
            )

        else:

            self.move_rp2(RACK_DIRECTION_1)

    def climb_up_stage_5_move_forward_to_back_distance(self):

        self.hold_racks()

        if (
            self.back_rack_distance
            < CLIMB_UP_BACK_RACK_THRESHOLD
        ):

            self.stop_traction()

            self.move_rp1(RACK_DIRECTION_1)

            self.process_stage = 6

            self.get_logger().info(
                'CLIMB UP 5/7: back distance reached'
            )

        else:

            self.move_forward(CLIMB_FORWARD_SPEED)

    def climb_up_stage_6_lift_front_rack_to_limit(self):

        self.stop_traction()

        self.rp2_cmd = RACK_STOP

        if self.rp1_limit:

            self.rp1_cmd = RACK_STOP

            self.process_stage = 7

            self.get_logger().info(
                'CLIMB UP 6/7: RP1 limit reached'
            )

        else:

            self.move_rp1(RACK_DIRECTION_1)

    def climb_up_stage_7_final_forward(self):

        self.hold_racks()

        if (
            self.forward_lidar
            <= CLIMB_UP_FINAL_LIDAR_THRESHOLD
        ):

            self.stop_traction()

            self.finish_automated_process()

        else:

            self.move_forward(CLIMB_FORWARD_SPEED)

    def autonomous_climb_up(self):

        stages = {
            1: self.climb_up_stage_1_move_forward_to_lidar,
            2: self.climb_up_stage_2_lift_both_racks,
            3: self.climb_up_stage_3_move_forward_to_front_distance,
            4: self.climb_up_stage_4_lift_back_rack_to_limit,
            5: self.climb_up_stage_5_move_forward_to_back_distance,
            6: self.climb_up_stage_6_lift_front_rack_to_limit,
            7: self.climb_up_stage_7_final_forward,
        }

        stage_function = stages.get(self.process_stage)

        if stage_function is not None:
            stage_function()

    # ============================================================
    # CLIMB-DOWN: INDIVIDUAL STAGE FUNCTIONS
    # ============================================================

    def climb_down_stage_1_reverse_to_backward_lidar(self):

        self.hold_racks()

        if self.backward_lidar > PROCESS_LIDAR_THRESHOLD:

            self.stop_traction()

            self.process_stage = 2

            self.request_rp1_relative()

            self.get_logger().info(
                'CLIMB DOWN 1/6: backward LiDAR threshold reached'
            )

        else:

            self.move_reverse(PROCESS_REVERSE_VELOCITY)

    def climb_down_stage_2_rp1_relative(self):

        self.stop_traction()

        self.rp2_cmd = RACK_STOP

        # Encoder callback advances to stage 3.
        if (
            self.rp1_target_active
            or self.rp1_pending_relative
        ):
            return

        if not self.rp1_target_reached:
            self.request_rp1_relative()

    def climb_down_stage_3_reverse_to_fifth_lidar(self):

        self.hold_racks()

        if self.fifth_lidar > PROCESS_LIDAR_THRESHOLD:

            self.stop_traction()

            self.process_stage = 4

            self.request_rp2_relative()

            self.get_logger().info(
                'CLIMB DOWN 3/6: fifth LiDAR threshold reached'
            )

        else:

            self.move_reverse(PROCESS_REVERSE_VELOCITY)

    def climb_down_stage_4_rp2_relative(self):

        self.stop_traction()

        self.rp1_cmd = RACK_STOP

        # Encoder callback advances to stage 5.
        if (
            self.rp2_target_active
            or self.rp2_pending_relative
        ):
            return

        if not self.rp2_target_reached:
            self.request_rp2_relative()

    def climb_down_stage_5_final_timed_reverse(self):

        self.hold_racks()

        self.move_reverse(PROCESS_REVERSE_VELOCITY)

        if self.stage_reverse_start_time is None:

            self.stage_reverse_start_time = time.monotonic()

        elapsed = (
            time.monotonic()
            - self.stage_reverse_start_time
        )

        if elapsed >= PROCESS_FINAL_REVERSE_SECONDS:

            self.stop_traction()

            self.process_stage = 6

            self.move_both_racks(RACK_DIRECTION_1)

            self.get_logger().info(
                'CLIMB DOWN 5/6: timed reverse complete; '
                'lowering both racks'
            )

    def climb_down_stage_6_lower_both_racks_to_limits(self):

        self.stop_traction()

        if self.rp1_limit:
            self.rp1_cmd = RACK_STOP
        else:
            self.move_rp1(RACK_DIRECTION_1)

        if self.rp2_limit:
            self.rp2_cmd = RACK_STOP
        else:
            self.move_rp2(RACK_DIRECTION_1)

        if self.rp1_limit and self.rp2_limit:

            self.finish_automated_process()

    def autonomous_climb_down(self):

        stages = {
            1: self.climb_down_stage_1_reverse_to_backward_lidar,
            2: self.climb_down_stage_2_rp1_relative,
            3: self.climb_down_stage_3_reverse_to_fifth_lidar,
            4: self.climb_down_stage_4_rp2_relative,
            5: self.climb_down_stage_5_final_timed_reverse,
            6: self.climb_down_stage_6_lower_both_racks_to_limits,
        }

        stage_function = stages.get(self.process_stage)

        if stage_function is not None:
            stage_function()

    def autonomous_process_executor(self):

        self.stop_traction()

        if self.process_name == 'climb_up':

            self.autonomous_climb_up()

        elif self.process_name == 'climb_down':

            self.autonomous_climb_down()

    # ============================================================
    # MANUAL MODE CONTROLS
    # ============================================================

    def manual_mode(self, buttons, l2_pressed, r2_pressed, pressed):

        if pressed(BTN_TRIANGLE):

            self.reset_relative_movements()

            self.move_both_racks(RACK_DIRECTION_2)

            self.get_logger().info(
                'MANUAL TRIANGLE: both racks direction 2'
            )

        if pressed(BTN_CROSS):

            self.reset_relative_movements()

            self.move_both_racks(RACK_DIRECTION_1)

            self.get_logger().info(
                'MANUAL CROSS: both racks direction 1; '
                'each stops at its limit'
            )

        if pressed(BTN_L1):

            self.rp2_cmd = RACK_STOP

            self.rp2_pending_relative = False
            self.rp2_target_active = False

            self.rp1_pending_relative = False
            self.rp1_target_active = False

            self.move_rp1(RACK_DIRECTION_1)

            self.get_logger().info(
                'MANUAL L1: RP1 direction 1'
            )

        if l2_pressed and not self.prev_l2:

            self.request_rp1_relative()

        if pressed(BTN_R1):

            self.rp1_cmd = RACK_STOP

            self.rp1_pending_relative = False
            self.rp1_target_active = False

            self.rp2_pending_relative = False
            self.rp2_target_active = False

            self.move_rp2(RACK_DIRECTION_1)

            self.get_logger().info(
                'MANUAL R1: RP2 direction 1'
            )

        if r2_pressed and not self.prev_r2:

            self.request_rp2_relative()

    # ============================================================
    # JOYSTICK CALLBACK
    # ============================================================

    def joy_cb(self, msg):

        axes = msg.axes
        buttons = msg.buttons

        # -------------------- CIRCLE: UNIVERSAL STOP --------------------

        circle_pressed = self.button_pressed(
            buttons,
            BTN_CIRCLE
        )

        circle_rising = (
            circle_pressed
            and not self.prev_buttons[BTN_CIRCLE]
        )

        if circle_rising:

            self.cancel_automated_process()

            self.hold_racks()

            self.get_logger().info(
                'CIRCLE: process/racks stopped + PID hold'
            )

        # -------------------- D-PAD MODE SELECTION --------------------

        dpad_up = self.button_pressed(
            buttons,
            BTN_DPAD_UP
        )

        if AXIS_DPAD_VERTICAL is not None:

            dpad_up = dpad_up or (
                self.axis_value(
                    axes,
                    AXIS_DPAD_VERTICAL
                ) < DPAD_UP_AXIS_THRESHOLD
            )

        if dpad_up and not self.prev_dpad_up:

            self.switch_mode()

        self.prev_dpad_up = dpad_up

        # -------------------- MECANUM INPUTS --------------------

        self.left_x = (
            self.axis_value(axes, AXIS_LEFT_X)
            * JOYSTICK_SCALE
        )

        self.left_y = (
            self.axis_value(axes, AXIS_LEFT_Y)
            * JOYSTICK_SCALE
        )

        self.right_x = (
            self.axis_value(axes, AXIS_RIGHT_X)
            * JOYSTICK_SCALE
        )

        if abs(self.left_x) < LEFT_X_DEADZONE:
            self.left_x = 0.0

        if abs(self.left_y) < LEFT_Y_DEADZONE:
            self.left_y = 0.0

        if abs(self.right_x) < RIGHT_X_DEADZONE:
            self.right_x = 0.0

        # -------------------- L2/R2 TRIGGERS --------------------

        l2_pressed = (
            self.axis_value(axes, AXIS_L2) < 0.0
        )

        r2_pressed = (
            self.axis_value(axes, AXIS_R2) < 0.0
        )

        def pressed(index):

            return (
                self.button_pressed(buttons, index)
                and not self.prev_buttons[index]
            )

        # -------------------- MODE-SPECIFIC CONTROLS --------------------

        if not self.process_running():

            if self.mode == 'MANUAL':

                self.manual_mode(
                    buttons,
                    l2_pressed,
                    r2_pressed,
                    pressed
                )

            elif self.mode == 'AUTONOMOUS':

                if pressed(BTN_TRIANGLE):

                    self.start_climb_up()

                if pressed(BTN_SQUARE):

                    self.start_climb_down()

        # -------------------- UPDATE BUTTON STATES --------------------

        for index in range(
            min(len(buttons), len(self.prev_buttons))
        ):

            self.prev_buttons[index] = buttons[index]

        self.prev_l2 = l2_pressed
        self.prev_r2 = r2_pressed

    # ============================================================
    # PUBLISH LOOP
    # ============================================================

    def tick(self):

        # Execute one non-blocking process stage per timer cycle.

        if self.process_running():

            self.autonomous_process_executor()

        else:

            self.stop_traction()

        # -------------------- LIMIT SWITCH PROTECTION --------------------

        if (
            self.rp1_limit
            and self.rp1_cmd == RACK_DIRECTION_1
        ):

            self.rp1_cmd = RACK_STOP

        if (
            self.rp2_limit
            and self.rp2_cmd == RACK_DIRECTION_1
        ):

            self.rp2_cmd = RACK_STOP

        # -------------------- MECANUM + AUTONOMOUS DRIVE --------------------

        # Joystick remains active in both modes.
        # Autonomous velocity is combined with joystick velocity.

        vx = -self.left_y + self.auto_vx
        vy = self.left_x + self.auto_vy
        omega = self.right_x + self.auto_omega

        traction_speeds = self.inverse_kinematics(
            vx,
            vy,
            omega
        )

        # -------------------- PUBLISH SEVEN VALUES --------------------

        # [RP1, RP2, M1, M2, M3, M4, CAPTURE_REQUEST]

        msg = Float32MultiArray()

        msg.data = [
            float(self.rp1_cmd),
            float(self.rp2_cmd),

            float(traction_speeds[0]),
            float(traction_speeds[1]),
            float(traction_speeds[2]),
            float(traction_speeds[3]),

            float(self.capture_climb_request)
        ]

        self.pub_cmd.publish(msg)

        # Preserve one neutral cycle before relative movement starts.

        self.start_pending_relative_movements()


# ============================================================
# MAIN
# ============================================================

def main(args=None):

    rclpy.init(args=args)

    node = JetsonRackController()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()