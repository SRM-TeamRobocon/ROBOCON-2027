
#include <Arduino.h>
#include <Encoder.h>
#include <IntervalTimer.h>

#include <micro_ros_arduino.h>
#include <NativeEthernet.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/float32_multi_array.h>

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

// ==================================================
// CONFIGURATION
// ==================================================

#define NUM_MOTORS 4
#define MAX_COMMAND 250
#define MAX_PWM 13000

#define ARM_PID_INTERVAL 75000

// ==================================================
// ETHERNET CONFIGURATION
// ==================================================

IPAddress teensy_ip(192, 168, 1, 15);
IPAddress agent_ip(192, 168, 1, 100);

const uint16_t agent_port = 6666;

byte arduino_mac[6];

// ==================================================
// DRIVE MOTOR PINS
// Order: FL, FR, RR, RL
// ==================================================

int drive_omni[4][2] = {
    {1, 0},
    {3,2},
    {5, 4},
    {7,6}
};

volatile float motor_command[4] = {
    0, 0, 0, 0
};

// ==================================================
// MICRO-ROS OBJECTS
// ==================================================

rcl_subscription_t drive_subscriber;
rcl_subscription_t gripper_subscriber;

std_msgs__msg__Float32MultiArray drive_msg;
std_msgs__msg__Float32MultiArray gripper_msg;

float drive_data_buffer[4];
float gripper_data_buffer[3];

rclc_executor_t executor;

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

// ==================================================
// BNO055
// ==================================================

Adafruit_BNO055 bno =
    Adafruit_BNO055(55, 0x28, &Wire1);

#define YAW_TOL 2.0
#define YAW_DEADBAND 0.5

float rotate_kp = 1.2;

volatile float currentYawDegrees = 0.0;

bool bnoReady = false;

// ==================================================
// SHOULDER + ELBOW CONFIGURATION
// ==================================================

float shoulder_ticks_per_deg = 1300.0 / 360.0;
float arm_ticks_per_deg = 3200.0 / 360.0;

// 0 = PID
// 1 = Manual PWM
// 2 = STOP

volatile int shoulderMode = 2;
volatile int armMode = 2;

volatile int shoulderManualPWM = 0;
volatile int armManualPWM = 0;

// Button toggle states

bool shoulderToggleState = false;
bool armToggleState = false;

// Button edge detection

bool prevTriangle = false;
bool prevSquare = false;
bool prevCross = false;

// ==================================================
// SHOULDER MOTOR
// ==================================================

Encoder shoulderEnc(12, 11);  //lower gripper

int shoulderRPWM = 9;
int shoulderLPWM = 8;

float shoulderKP = 15.0;
float shoulderKI = 0.0;
float shoulderKD = 0.0;

volatile float shoulderErr = 0;
float shoulderPrevErr = 0;
float shoulderInteg = 0;

volatile float shoulderPID = 0;

volatile long shoulderSP_ticks = 0;
volatile long shoulderPosition = 0;

IntervalTimer shoulderTimer;

// ==================================================
// ELBOW MOTOR
// ==================================================

Encoder armEnc(28, 14);   //upper gripper

int armRPWM = 25;
int armLPWM = 24;

float armKP = 5.0;
float armKI = 0.0;
float armKD = 0.0;

volatile float armErr = 0;
float armPrevErr = 0;
float armInteg = 0;

volatile float armPID = 0;

volatile long armSP_ticks = 0;
volatile long armPosition = 0;

IntervalTimer armTimer;

long shoulderHomeTicks = 0;
long armHomeTicks = 0;

// ==================================================
// MOTOR DRIVER
// ==================================================

void drive(int pwmL, int pwmR, int pwm)
{
    analogWrite(pwmL, pwm < 0 ? -pwm : 0);
    analogWrite(pwmR, pwm > 0 ? pwm : 0);
}

void runBTS(int RPWM, int LPWM, float val)
{
    int pwm = abs(val);

    pwm = constrain(pwm, 0, 10000);

    if (val > 0)
    {
        analogWrite(RPWM, pwm);
        analogWrite(LPWM, 0);
    }
    else if (val < 0)
    {
        analogWrite(RPWM, 0);
        analogWrite(LPWM, pwm);
    }
    else
    {
        analogWrite(RPWM, 0);
        analogWrite(LPWM, 0);
    }
}

// ==================================================
// STOP SHOULDER AND ELBOW
// ==================================================

void stopGripperMotors()
{
    noInterrupts();

    shoulderMode = 2;
    armMode = 2;

    shoulderManualPWM = 0;
    armManualPWM = 0;

    shoulderToggleState = false;
    armToggleState = false;

    shoulderInteg = 0;
    armInteg = 0;

    shoulderPrevErr = 0;
    armPrevErr = 0;

    interrupts();

    runBTS(shoulderRPWM, shoulderLPWM, 0);
    runBTS(armRPWM, armLPWM, 0);

    Serial.println("GRIPPER STOP: BOTH ARM MOTORS");
}

// ==================================================
// SHOULDER PID LOOP
// ==================================================

void shoulderPIDLoop()
{
    if (shoulderMode == 0)
    {
        long pos = shoulderEnc.read();

        shoulderPosition = pos;

        shoulderErr = shoulderSP_ticks - pos;

        shoulderInteg += shoulderErr * 0.075;

        float der1 =
            (shoulderErr - shoulderPrevErr) / 0.075;

        shoulderPID =
            (shoulderKP * shoulderErr) +
            (shoulderKI * shoulderInteg) +
            (shoulderKD * der1);

        shoulderPID = constrain(
            shoulderPID,
            -10000,
            10000
        );

        shoulderPrevErr = shoulderErr;

        runBTS(
            shoulderRPWM,
            shoulderLPWM,
            shoulderPID
        );
    }
}

// ==================================================
// ELBOW PID LOOP
// ==================================================

void armPIDLoop()
{
    if (armMode == 0)
    {
        long pos = armEnc.read();

        armPosition = pos;

        armErr = armSP_ticks - pos;

        armInteg += armErr * 0.075;

        float der1 =
            (armErr - armPrevErr) / 0.075;

        armPID =
            (armKP * armErr) +
            (armKI * armInteg) +
            (armKD * der1);

        armPID = constrain(
            armPID,
            -10000,
            10000
        );

        armPrevErr = armErr;

        runBTS(
            armRPWM,
            armLPWM,
            armPID
        );
    }
}

// ==================================================
// SHOULDER TOGGLE
// ==================================================

void toggleShoulder()
{
    if (!shoulderToggleState)
    {
        // FIRST PRESS: MANUAL PWM

        shoulderToggleState = true;

        shoulderMode = 1;

        shoulderManualPWM = -2000;

        runBTS(
            shoulderRPWM,
            shoulderLPWM,
            -2000
        );

        Serial.println("SHOULDER: PWM -2000");
    }
    else
    {
        // SECOND PRESS: PID AT -10 DEGREES

        shoulderToggleState = false;

        shoulderMode = 0;

        shoulderSP_ticks =
            (long)(0.0 * shoulder_ticks_per_deg);

        shoulderInteg = 0;
        shoulderPrevErr = 0;

        Serial.println("SHOULDER: PID TARGET -10 DEG");
    }
}

// ==================================================
// ELBOW TOGGLE
// ==================================================

void toggleArm()
{
    if (!armToggleState)
    {
        // FIRST PRESS: MANUAL PWM

        armToggleState = true;

        armMode = 1;

        armManualPWM = -2000;

        runBTS(
            armRPWM,
            armLPWM,
            -2000
        );

        Serial.println("ELBOW: PWM -2000");
    }
    else
    {
        // SECOND PRESS: PID AT -10 DEGREES

        armToggleState = false;

        armMode = 0;

        armSP_ticks =
            (long)(0.0 * arm_ticks_per_deg);

        armInteg = 0;
        armPrevErr = 0;

        Serial.println("ELBOW: PID TARGET -10 DEG");
    }
}

// ==================================================
// GRIPPER CONTROLS ROS CALLBACK
// ==================================================

void gripper_callback(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *incoming =
        (const std_msgs__msg__Float32MultiArray *)msgin;

    if (incoming->data.size < 3)
        return;

    // Array order:
    // [0] Triangle
    // [1] Square
    // [2] Cross

    bool triangle = incoming->data.data[0] > 0.5;
    bool square   = incoming->data.data[1] > 0.5;
    bool cross    = incoming->data.data[2] > 0.5;

    // ==========================================
    // CROSS: STOP BOTH ARM MOTORS
    // ==========================================

    if (cross)
    {
        if (!prevCross)
        {
            stopGripperMotors();
        }

        prevTriangle = triangle;
        prevSquare = square;
        prevCross = cross;

        return;
    }

    // ==========================================
    // SQUARE: SHOULDER
    // ==========================================

    if (square && !prevSquare)
    {
        toggleShoulder();
    }

    // ==========================================
    // TRIANGLE: ELBOW
    // ==========================================

    if (triangle && !prevTriangle)
    {
        toggleArm();
    }

    // Update previous states

    prevTriangle = triangle;
    prevSquare = square;
    prevCross = cross;
}

// ==================================================
// DRIVE MOTOR ROS CALLBACK
// ==================================================

void drive_callback(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *incoming =
        (const std_msgs__msg__Float32MultiArray *)msgin;

    if (incoming->data.size < NUM_MOTORS)
        return;

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        motor_command[i] = constrain(
            incoming->data.data[i],
            -MAX_COMMAND,
            MAX_COMMAND
        );
    }
}

// ==================================================
// BNO055 IMU
// ==================================================

void updateImu()
{
    if (!bnoReady)
        return;

    sensors_event_t event;

    bno.getEvent(
        &event,
        Adafruit_BNO055::VECTOR_EULER
    );

    currentYawDegrees = event.orientation.x;

    if (currentYawDegrees > 180.0)
    {
        currentYawDegrees -= 360.0;
    }
}

// ==================================================
// YAW CORRECTION
// ==================================================

float getYawCorrection()
{
    float yaw = currentYawDegrees;

    if (yaw > 180.0)
    {
        yaw -= 360.0;
    }

    if (fabsf(yaw) < YAW_DEADBAND)
    {
        yaw = 0;
    }

    float w = 0;

    if (fabsf(yaw) > YAW_TOL)
    {
        w = -rotate_kp * yaw;

        w = constrain(w, -80, 80);
    }
    else
    {
        w = 0;
    }

    return -w;
}

// ==================================================
// DRIVE MOTOR UPDATE
// ==================================================

void motor_update()
{
    float w = getYawCorrection();

    float fl = motor_command[0];
    float fr = motor_command[1];
    float rr = motor_command[2];
    float rl = motor_command[3];

    // Apply yaw correction

    fl -= w;
    fr += w;
    rl += w;
    rr -= w;

    // Limit commands

    fl = constrain(fl, -MAX_COMMAND, MAX_COMMAND);
    fr = constrain(fr, -MAX_COMMAND, MAX_COMMAND);
    rl = constrain(rl, -MAX_COMMAND, MAX_COMMAND);
    rr = constrain(rr, -MAX_COMMAND, MAX_COMMAND);

    float commands[4] = {
        fl, fr, rl, rr
    };

    // Convert commands to PWM

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        int pwm = map(
            (int)commands[i],
            -MAX_COMMAND,
            MAX_COMMAND,
            -MAX_PWM,
            MAX_PWM
        );

        drive(
            drive_omni[i][0],
            drive_omni[i][1],
            pwm
        );
    }
}

// ==================================================
// TEENSY MAC ADDRESS
// ==================================================

#if defined(ARDUINO_TEENSY41)

void get_teensy_mac(uint8_t *mac)
{
    for (uint8_t by = 0; by < 2; by++)
    {
        mac[by] =
            (HW_OCOTP_MAC1 >> ((1 - by) * 8)) & 0xFF;
    }

    for (uint8_t by = 0; by < 4; by++)
    {
        mac[by + 2] =
            (HW_OCOTP_MAC0 >> ((3 - by) * 8)) & 0xFF;
    }
}

#endif

// ==================================================
// ERROR CHECKING
// ==================================================

#define RCCHECK(fn) \
{ \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) \
    { \
        while (1) \
        { \
            stopGripperMotors(); \
            delay(1000); \
        } \
    } \
}

#define RCSOFTCHECK(fn) \
{ \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) {} \
}

// ==================================================
// SETUP
// ==================================================

void setup()
{
    Serial.begin(115200);

    delay(2000);

    analogWriteResolution(14);

    // ==========================================
    // DRIVE MOTOR INITIALIZATION
    // ==========================================

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        pinMode(drive_omni[i][0], OUTPUT);
        pinMode(drive_omni[i][1], OUTPUT);

        analogWrite(drive_omni[i][0], 0);
        analogWrite(drive_omni[i][1], 0);
    }

    // ==========================================
    // SHOULDER + ELBOW MOTOR INITIALIZATION
    // ==========================================

    analogWriteFrequency(shoulderRPWM, 9000);
    analogWriteFrequency(shoulderLPWM, 9000);

    analogWriteFrequency(armRPWM, 9000);
    analogWriteFrequency(armLPWM, 9000);

    pinMode(shoulderRPWM, OUTPUT);
    pinMode(shoulderLPWM, OUTPUT);

    pinMode(armRPWM, OUTPUT);
    pinMode(armLPWM, OUTPUT);

    runBTS(shoulderRPWM, shoulderLPWM, 0);
    runBTS(armRPWM, armLPWM, 0);

    // ==========================================
    // ENCODER INITIALIZATION
    // ==========================================
    shoulderHomeTicks = shoulderEnc.read();
    armHomeTicks = armEnc.read();

    shoulderPosition = shoulderHomeTicks;
    armPosition = armHomeTicks;

    // ==========================================
    // BNO055 INITIALIZATION
    // ==========================================

    Wire1.begin();

    if (!bno.begin())
    {
        Serial.println("BNO055 NOT DETECTED!");
        bnoReady = false;
    }
    else
    {
        bno.setExtCrystalUse(true);

        bnoReady = true;

        Serial.println("BNO055 initialized.");
    }

    // ==========================================
    // ETHERNET MAC
    // ==========================================

    byte default_mac[6] = {
        0xAA, 0xBB, 0xCC, 0xEE, 0xDD, 0xFF
    };

    memcpy(arduino_mac, default_mac, 6);

#if defined(ARDUINO_TEENSY41)
    get_teensy_mac(arduino_mac);
#endif

    // ==========================================
    // MICRO-ROS ETHERNET
    // ==========================================

    set_microros_native_ethernet_udp_transports(
        arduino_mac,
        teensy_ip,
        agent_ip,
        agent_port
    );

    delay(2000);

    allocator = rcl_get_default_allocator();

    // ==========================================
    // MICRO-ROS SUPPORT
    // ==========================================

    RCCHECK(
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        )
    );

    // ==========================================
    // NODE
    // ==========================================

    RCCHECK(
        rclc_node_init_default(
            &node,
            "teensy_combined_controller",
            "",
            &support
        )
    );

    // ==========================================
    // DRIVE SUBSCRIBER
    // Topic: /target_rpm
    // ==========================================

    RCCHECK(
        rclc_subscription_init_default(
            &drive_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32MultiArray
            ),
            "/target_rpm"
        )
    );

    // ==========================================
    // GRIPPER SUBSCRIBER
    // Topic: /gripper_controls
    // ==========================================

    RCCHECK(
        rclc_subscription_init_default(
            &gripper_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32MultiArray
            ),
            "/gripper_controls"
        )
    );

    // ==========================================
    // DRIVE MESSAGE BUFFER
    // ==========================================

    std_msgs__msg__Float32MultiArray__init(
        &drive_msg
    );

    drive_msg.data.data = drive_data_buffer;
    drive_msg.data.size = 0;
    drive_msg.data.capacity = NUM_MOTORS;

    // ==========================================
    // GRIPPER MESSAGE BUFFER
    // ==========================================

    std_msgs__msg__Float32MultiArray__init(
        &gripper_msg
    );

    gripper_msg.data.data = gripper_data_buffer;
    gripper_msg.data.size = 0;
    gripper_msg.data.capacity = 3;

    // ==========================================
    // EXECUTOR: TWO SUBSCRIBERS
    // ==========================================

    RCCHECK(
        rclc_executor_init(
            &executor,
            &support.context,
            2,
            &allocator
        )
    );

    // Add drive subscriber

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &drive_subscriber,
            &drive_msg,
            &drive_callback,
            ON_NEW_DATA
        )
    );

    // Add gripper subscriber

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &gripper_subscriber,
            &gripper_msg,
            &gripper_callback,
            ON_NEW_DATA
        )
    );

    // ==========================================
    // PID TIMERS
    // ==========================================

    shoulderTimer.begin(
        shoulderPIDLoop,
        ARM_PID_INTERVAL
    );

    armTimer.begin(
        armPIDLoop,
        ARM_PID_INTERVAL
    );

    // ==========================================
    // READY
    // ==========================================

    Serial.println("==============================");
    Serial.println("TEENSY COMBINED CONTROLLER");
    Serial.println("==============================");

    Serial.println("Drive: /target_rpm");
    Serial.println("Gripper: /gripper_controls");

    Serial.println("Agent: 192.168.1.100");
    Serial.println("UDP Port: 6666");

    Serial.println("------------------------------");
    Serial.println("SQUARE   = SHOULDER");
    Serial.println("TRIANGLE = ELBOW");
    Serial.println("CROSS    = STOP BOTH ARM MOTORS");
    Serial.println("==============================");
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop()
{
    // ==========================================
    // MICRO-ROS EXECUTOR
    // ==========================================

    RCSOFTCHECK(
        rclc_executor_spin_some(
            &executor,
            RCL_MS_TO_NS(10)
        )
    );

    // ==========================================
    // BNO055 UPDATE
    // ==========================================

    updateImu();

    // ==========================================
    // FOUR-WHEEL DRIVE UPDATE
    // ==========================================

    motor_update();

    // ==========================================
    // SHOULDER MANUAL PWM
    // ==========================================

    if (shoulderMode == 1)
    {
        runBTS(
            shoulderRPWM,
            shoulderLPWM,
            shoulderManualPWM
        );
    }

    // ==========================================
    // ELBOW MANUAL PWM
    // ==========================================

    if (armMode == 1)
    {
        runBTS(
            armRPWM,
            armLPWM,
            armManualPWM
        );
    }
}
