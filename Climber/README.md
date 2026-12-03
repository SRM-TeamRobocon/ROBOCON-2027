# Stair Climber -- ROBOCON 2027

## Overview

The Stair Climber uses a mecanum drive and two rack mechanisms (RP1 and
RP2). The Jetson runs the ROS 2 controller and receives joystick, LiDAR,
limit-switch and encoder data. The controller publishes rack and mecanum
motor commands to `/rpm_sp`.

The robot has **Manual** and **Autonomous** modes. Mecanum drive is
active in both modes.

## Nodes and processes

### `jetson_rack_controller`

-   **Node name:** `jetson_rack_controller`
-   **File:** `full_mechanum_climb_process.py` or `full_code.py` in github
-   **Publish rate:** 50 Hz (0.02 seconds)

This node: - Reads PS4/PS5 controller input from `/joy`. - Reads sensor,
limit-switch and encoder values. - Controls RP1 and RP2. - Runs the
climb-up and climb-down sequences. - Calculates mecanum wheel commands
using inverse kinematics. - Publishes seven values to `/rpm_sp`.

### Other components used

-   `climber_sensor_values.py` --- located at
    `~/ros2_ws/src/r2_auto/r2_auto/`.
-   `mechanumclimber.ino` --- Teensy-side code in GitHub repository
    `ROBOCON 2027/mechanisms/Climber`.
-   micro-ROS agent --- run using the command below.
-   `joy_node` --- publishes controller input on `/joy`.

## ROS 2 topics

### Published by `jetson_rack_controller`

  ------------------------------------------------------------------------------------------------------
  Topic                   Message type                   Data
  ----------------------- ------------------------------ -----------------------------------------------
  `/rpm_sp`               `std_msgs/Float32MultiArray`   7 values:
                                                         `[RP1, RP2, M1, M2, M3, M4, CAPTURE_REQUEST]`

  ------------------------------------------------------------------------------------------------------

### Subscribed to by `jetson_rack_controller`

  -------------------------------------------------------------------------------------
  Topic                   Message type                   Data / purpose
  ----------------------- ------------------------------ ------------------------------
  `/joy`                  `sensor_msgs/Joy`              Controller axes and buttons

  `/sensor_values`        `std_msgs/Float32MultiArray`   7 values: five LiDAR readings,
                                                         yaw and roll

  `/limit_switch`         `std_msgs/Float32MultiArray`   2 values:
                                                         `[RP1_limit, RP2_limit]`

  `/encoder_ticks`        `std_msgs/Float32MultiArray`   2 values:
                                                         `[RP1_encoder, RP2_encoder]`

  `/rp1_target_ticks`     `std_msgs/Float32`             RP1 target encoder ticks

  `/rp2_target_ticks`     `std_msgs/Float32`             RP2 target encoder ticks

  `/rp1_threshold`        `std_msgs/Float32`             RP1 encoder threshold ticks

  `/rp2_threshold`        `std_msgs/Float32`             RP2 encoder threshold ticks
  -------------------------------------------------------------------------------------

### `/sensor_values` order

The controller expects at least seven values in this order:

    Index Value
  ------- ------------------------
        0 Front rack LiDAR
        1 Back rack LiDAR
        2 Forward-facing LiDAR
        3 Back climb-down LiDAR
        4 Front climb-down LiDAR
        5 Yaw
        6 Roll

### `/rpm_sp` order

The controller publishes these seven values:

    Index Value
  ------- -----------------
        0 RP1 command
        1 RP2 command
        2 M1
        3 M2
        4 M3
        5 M4
        6 Capture request

## Run instructions

1.  Run `full_mechanum_climb_process.py` from
    `~/Desktop/krish/Climber/`.

2.  Run `climber_sensor_values.py` from
    `~/ros2_ws/src/r2_auto/r2_auto/`.

3.  LiDAR value order: front rack climber, back rack climber (up),
    forward-facing, back climb-down, front climb-down.

4.  Check serial ports using:

    ``` bash
    ls /dev/ttyUSB*
    ```

    Assign the ports accordingly.

5.  Teensy-side code: `mechanumclimber.ino` in GitHub
    `ROBOCON 2027/mechanisms/Climber`.

6.  Run the micro-ROS agent:

    ``` bash
    ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
    ```

7.  Connect to the PS4/PS5 controller:

    ``` bash
    ros2 run joy joy_node
    ```

8.  If the controller does not connect, open `bluetoothctl`, run
    `paired-devices`, remove the device using its address, and pair it
    again.

## Controller operation

### Mode selection

-   **D-pad UP:** Switch between Manual and Autonomous mode.
-   Mode switching is not allowed while an autonomous process is
    running.
-   Mecanum drive remains active in both modes.

### Manual mode

  -----------------------------------------------------------------------
  Controller input                    Function
  ----------------------------------- -----------------------------------
  Triangle                            Lift the bot until the LiDAR values
                                      reach the threshold (370 currently)

  Circle                              Stop all rack movement

  X / Cross                           Bring the bot down until the limit
                                      switch is pressed

  L1 / L2                             Back rack (RP1) up / down

  R1 / R2                             Front rack (RP2) up / down
  -----------------------------------------------------------------------

### Autonomous mode

  Controller input   Function
  ------------------ -------------------------------------
  Triangle           Execute the full climb-up process
  Square             Execute the full climb-down process
  Circle             Stop all operations

## Climb-up process

1.  Move forward until forward-facing LiDAR `[2]` gives a value below
    its threshold.
2.  Lift the bot until both forward and backward rack-climb LiDAR
    readings reach the threshold (370 while running the bot at 14k PWM).
3.  Move forward until front rack LiDAR `[0]` gets below its threshold
    (approximately 100).
4.  Lift the front rack until the limit switch is pressed (R1
    mechanism).
5.  Move forward until back rack LiDAR `[1]` gets below its threshold
    (approximately 100).
6.  Lift the back rack until the limit switch is pressed (L2 mechanism).
7.  Move forward until forward-facing LiDAR `[2]` gets below its
    threshold.

## Climb-down process

1.  Move in reverse until back climb-down LiDAR `[3]` gets above its
    threshold (approximately 100).
2.  Bring the back rack (RP1) down using the L2 mechanism until the
    encoder target ticks are reached.
3.  Move in reverse until front climb-down LiDAR `[4]` gets above its
    threshold.
4.  Bring the front rack (RP2) down until the target encoder ticks are
    reached.
5.  Reverse for 3 seconds, then stop.

## Things to check

-   Encoder readings for both racks and pinions: check `/encoder_values`
    as in the run checklist. The supplied `jetson_rack_controller`
    subscribes to `/encoder_ticks`.
-   LiDAR readings and their order.
-   Controller values getting stuck sometimes.
-   Reverse direction: change velocity signs if required.
-   Limit-switch operation.
-   Target ticks for both rack encoders, according to encoder CPR.

Approximate encoder target values:

  Encoder type        Approximate ticks
  ----------------- -------------------
  Optical encoder                  3250
  Motor encoder                   25000

Target ticks can be edited by publishing to:

-   `/rp1_target_ticks`
-   `/rp2_target_ticks`

The supplied `jetson_rack_controller` code subscribes to encoder
readings on `/encoder_ticks`.


## Teensy node

### `teensy_rack_controller`

- **Node name:** `teensy_rack_controller`
- **Firmware:** `mechanumclimber.ino`
- **Transport:** micro-ROS over Ethernet UDP
- **Teensy IP:** `192.168.1.50`
- **micro-ROS agent IP:** `192.168.1.100`
- **Agent port:** `8888`

This node receives rack and mecanum commands from the Jetson, controls the rack motors using encoder feedback and PID holding, reads the limit switches, and publishes encoder and rack-position data.

### Published by `teensy_rack_controller`

| Topic | Message type | Data |
|---|---|---|
| `/encoder_ticks` | `std_msgs/Float32MultiArray` | 2 values: `[RP1_encoder_ticks, RP2_encoder_ticks]` |
| `/rack_positions` | `std_msgs/Float32MultiArray` | 5 values: `[START_RP1, START_RP2, CLIMB_RP1, CLIMB_RP2, VALID]` |
| `/limit_switch` | `std_msgs/Float32MultiArray` | 2 values: `[RP1_limit, RP2_limit]`; `0` = released, `1` = pressed |

### Subscribed to by `teensy_rack_controller`

| Topic | Message type | Data / purpose |
|---|---|---|
| `/rpm_sp` | `std_msgs/Float32MultiArray` | 7 values: `[RP1, RP2, M1, M2, M3, M4, CAPTURE_REQUEST]` |
| `/rp1_target_ticks` | `std_msgs/Float32` | RP1 relative travel target |
| `/rp2_target_ticks` | `std_msgs/Float32` | RP2 relative travel target |
| `/rp1_threshold` | `std_msgs/Float32` | RP1 stopping threshold |
| `/rp2_threshold` | `std_msgs/Float32` | RP2 stopping threshold |

### Teensy hardware pin mapping

| Component | Pins |
|---|---|
| RP1 motor | 8, 9 |
| RP2 motor | 10, 11 |
| RP1 encoder | 17, 16 |
| RP2 encoder | 35, 34 |
| RP1 limit switch | 36 |
| RP2 limit switch | 37 |
| M1 (Front Left) | 1, 0 |
| M2 (Front Right) | 2, 3 |
| M3 (Rear Left) | 5, 4 |
| M4 (Rear Right) | 7, 6 |

The rack motor command values received through `/rpm_sp` are:

| Command | Function |
|---:|---|
| `0.0` | Stop and hold current position |
| `+1.0` | Continuous direction 1 |
| `-1.0` | Continuous direction 2 |
| `+2.0` | Move to stored climb position |
| `-2.0` | Relative direction-2 movement |

The Teensy publishes `/limit_switch` and `/encoder_ticks` every 20 ms, and `/rack_positions` every 100 ms.