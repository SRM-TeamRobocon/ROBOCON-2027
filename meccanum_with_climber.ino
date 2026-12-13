
#include <micro_ros_arduino.h>
#include <rmw_microros/rmw_microros.h>
#include <CrashReport.h>
#include <NativeEthernet.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>

#include <Encoder.h>
#include <IntervalTimer.h>

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

#include <stdlib.h>

// ============================================================
// CONFIGURATION
// ============================================================

#define NUM_MOTORS 4
#define MAX_COMMAND 250
#define MAX_PWM 13000

// Ethernet configuration
IPAddress teensy_ip(192, 168, 1, 15);
IPAddress agent_ip(192, 168, 1, 100);

const uint16_t AGENT_PORT = 6666;

// ============================================================
// CLIMB PRESET ANGLES
// ============================================================

// CLIMB TRUE
const int SHOULDER_ANGLE_TRUE = -150;
const int ELBOW_ANGLE_TRUE = -160;

// CLIMB FALSE
const int SHOULDER_ANGLE_FALSE = 0;
const int ELBOW_ANGLE_FALSE = 0;

// ============================================================
// ARM PARAMETERS
// ============================================================

float ticks_per_deg = 17000.0 / 360.0;

const float ARM_DT = 0.075f;
const float MAX_ARM_PWM = 10000.0f;

// ============================================================
// DRIVE MOTOR PINS
// Order: FL, FR, RL, RR
// ============================================================

int drive_omni[4][2] = {
    {22, 23},
    {0, 1},
    {12, 13},
    {4, 5}
};

volatile float motor_command[4] = {0, 0, 0, 0};

// ============================================================
// SHOULDER MOTOR  //rear motor
// ============================================================

Encoder shoulderEnc(26, 27);

int shoulderRPWM = 3;
int shoulderLPWM = 2;

float shoulderKP = 5.0;
float shoulderKI = 0.0;
float shoulderKD = 0.0;

volatile float shoulderErr = 0;
volatile float shoulderPrevErr = 0;
volatile float shoulderInteg = 0;

volatile long shoulderSP_ticks = 0;

IntervalTimer shoulderTimer;

// ============================================================
// ELBOW MOTOR    //front motor
// ============================================================

Encoder armEnc(40, 41);

int armRPWM = 37;
int armLPWM = 36;

float armKP = 7.0;
float armKI = 0.0;
float armKD = 0.0;

volatile float armErr = 0;
volatile float armPrevErr = 0;
volatile float armInteg = 0;

volatile long armSP_ticks = 0;

IntervalTimer armTimer;

// ============================================================
// BNO055
// ============================================================

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire1);

#define YAW_TOL 2.0
#define YAW_DEADBAND 0.5

float rotate_kp = 1.2;

volatile float currentYawDegrees = 0.0;

bool bno_detected = false;

// ============================================================
// MICRO-ROS OBJECTS
// ============================================================

// Drive subscription
rcl_subscription_t sub_drive;
std_msgs__msg__Float32MultiArray msg_drive;

// Climb subscription
rcl_subscription_t sub_climb;
std_msgs__msg__Bool msg_climb;

rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

// Climb state
bool last_climb_state = false;
bool climb_state_received = false;

// ============================================================
// ERROR HANDLING
// ============================================================

#define RCCHECK(fn) \
{ \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) { \
        while (1); \
    } \
}

#define RCSOFTCHECK(fn) \
{ \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) {} \
}

// ============================================================
// MOTOR DRIVER
// ============================================================

void drive(int pwmL, int pwmR, int pwm)
{
    analogWrite(pwmL, pwm < 0 ? -pwm : 0);
    analogWrite(pwmR, pwm > 0 ? pwm : 0);
}

void runBTS(int RPWM, int LPWM, float val)
{
    int pwm = abs((int)val);

    pwm = constrain(pwm, 0, (int)MAX_ARM_PWM);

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

// ============================================================
// SHOULDER PID
// ============================================================

void shoulderPIDLoop()
{
    long pos = shoulderEnc.read();

    float error = (float)(shoulderSP_ticks - pos);

    float integral = shoulderInteg + (error * ARM_DT);

    float derivative =
        (error - shoulderPrevErr) / ARM_DT;

    float output =
        (shoulderKP * error) +
        (shoulderKI * integral) +
        (shoulderKD * derivative);

    output = constrain(
        output,
        -MAX_ARM_PWM,
        MAX_ARM_PWM
    );

    shoulderErr = error;
    shoulderInteg = integral;
    shoulderPrevErr = error;

    runBTS(
        shoulderRPWM,
        shoulderLPWM,
        output
    );
}

// ============================================================
// ELBOW PID
// ============================================================

void armPIDLoop()
{
    long pos = armEnc.read();

    float error = (float)(armSP_ticks - pos);

    float integral = armInteg + (error * ARM_DT);

    float derivative =
        (error - armPrevErr) / ARM_DT;

    float output =
        (armKP * error) +
        (armKI * integral) +
        (armKD * derivative);

    output = constrain(
        output,
        -MAX_ARM_PWM,
        MAX_ARM_PWM
    );

    armErr = error;
    armInteg = integral;
    armPrevErr = error;

    runBTS(
        armRPWM,
        armLPWM,
        output
    );
}

// ============================================================
// CLIMB CALLBACK
// ============================================================

void climbCallback(const void *msgin)
{
    const std_msgs__msg__Bool *incoming =
        (const std_msgs__msg__Bool *)msgin;

    bool climb_state = incoming->data;

    // Only update setpoints when the Boolean changes
    if (climb_state_received &&
        climb_state == last_climb_state)
    {
        return;
    }

    climb_state_received = true;
    last_climb_state = climb_state;

    int shoulderAngle;
    int elbowAngle;

    if (climb_state == true)
    {
        shoulderAngle = SHOULDER_ANGLE_TRUE;
        elbowAngle = ELBOW_ANGLE_TRUE;

        Serial.println("CLIMB POSITION 1");
    }
    else
    {
        shoulderAngle = SHOULDER_ANGLE_FALSE;
        elbowAngle = ELBOW_ANGLE_FALSE;

        Serial.println("CLIMB POSITION 2");
    }

    // Convert degrees to encoder ticks

    long newShoulderSP =
        (long)(shoulderAngle * ticks_per_deg);

    long newElbowSP =
        (long)(elbowAngle * ticks_per_deg);

    // Update both PID setpoints

    noInterrupts();

    shoulderSP_ticks = newShoulderSP;
    armSP_ticks = newElbowSP;

    // Reset PID states

    shoulderInteg = 0;
    shoulderPrevErr = 0;

    armInteg = 0;
    armPrevErr = 0;

    interrupts();

    Serial.print("Shoulder target: ");
    Serial.println(shoulderAngle);

    Serial.print("Elbow target: ");
    Serial.println(elbowAngle);
}

// ============================================================
// BNO055 UPDATE
// ============================================================

void updateImu()
{
    if (!bno_detected)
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

// ============================================================
// YAW CORRECTION
// ============================================================

float getYawCorrection()
{
    if (!bno_detected)
        return 0;

    float yaw = currentYawDegrees;

    if (yaw > 180.0)
    {
        yaw -= 360.0;
    }

    if (abs(yaw) < YAW_DEADBAND)
    {
        yaw = 0;
    }

    float w = 0;

    if (abs(yaw) > YAW_TOL)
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

// ============================================================
// DRIVE MOTOR UPDATE
// ============================================================

void motor_update()
{
    float w = getYawCorrection();

    // Received motor commands
    // Order: FL, FR, RL, RR

    float fl = motor_command[0];
    float fr = motor_command[1];
    float rl = motor_command[2];
    float rr = motor_command[3];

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

    // Convert commands directly to PWM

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

// ============================================================
// DRIVE ROS CALLBACK
// ============================================================

void driveCallback(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *incoming =
        (const std_msgs__msg__Float32MultiArray *)msgin;

    if (incoming->data.size < NUM_MOTORS)
    {
        return;
    }

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        motor_command[i] = constrain(
            incoming->data.data[i],
            -MAX_COMMAND,
            MAX_COMMAND
        );
    }
}

// ============================================================
// TEENSY MAC ADDRESS
// ============================================================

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

// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);

    delay(2000);

    if (CrashReport)
    {
        Serial.print(CrashReport);
    }

    // ========================================================
    // PWM CONFIGURATION
    // ========================================================

    analogWriteResolution(14);

    // Drive motor pins

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        pinMode(drive_omni[i][0], OUTPUT);
        pinMode(drive_omni[i][1], OUTPUT);

        analogWrite(drive_omni[i][0], 0);
        analogWrite(drive_omni[i][1], 0);
    }

    // Shoulder pins

    pinMode(shoulderRPWM, OUTPUT);
    pinMode(shoulderLPWM, OUTPUT);

    analogWriteFrequency(shoulderRPWM, 9000);
    analogWriteFrequency(shoulderLPWM, 9000);

    analogWrite(shoulderRPWM, 0);
    analogWrite(shoulderLPWM, 0);

    // Elbow pins

    pinMode(armRPWM, OUTPUT);
    pinMode(armLPWM, OUTPUT);

    analogWriteFrequency(armRPWM, 9000);
    analogWriteFrequency(armLPWM, 9000);

    analogWrite(armRPWM, 0);
    analogWrite(armLPWM, 0);

    // ========================================================
    // BNO055 INITIALIZATION
    // ========================================================

    Wire1.begin();

    if (!bno.begin())
    {
        Serial.println("BNO055 not detected!");
        bno_detected = false;
    }
    else
    {
        bno.setExtCrystalUse(true);

        bno_detected = true;

        Serial.println("BNO055 initialized.");
    }

    // ========================================================
    // ARM PID TIMERS
    // ========================================================

    armTimer.begin(
        armPIDLoop,
        75000
    );

    shoulderTimer.begin(
        shoulderPIDLoop,
        75000
    );

    // ========================================================
    // ETHERNET INITIALIZATION
    // ========================================================

    byte arduino_mac[] = {
        0xAA, 0xBB, 0xCC,
        0xEE, 0xDD, 0xFF
    };

#if defined(ARDUINO_TEENSY41)

    get_teensy_mac(arduino_mac);

#endif

    set_microros_native_ethernet_udp_transports(
        arduino_mac,
        teensy_ip,
        agent_ip,
        AGENT_PORT
    );

    // Wait for micro-ROS agent

    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK)
    {
        Serial.println("Waiting for micro-ROS agent...");

        delay(500);
    }

    Serial.println("Connected to micro-ROS agent!");

    // ========================================================
    // MICRO-ROS INITIALIZATION
    // ========================================================

    allocator = rcl_get_default_allocator();

    RCCHECK(
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        )
    );

    // Initialize node

    RCCHECK(
        rclc_node_init_default(
            &node,
            "teensy_combined_controller",
            "",
            &support
        )
    );

    // ========================================================
    // DRIVE SUBSCRIPTION
    // ========================================================

    RCCHECK(
        rclc_subscription_init_default(
            &sub_drive,
            &node,

            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32MultiArray
            ),

            "/target_rpm"
        )
    );

    std_msgs__msg__Float32MultiArray__init(
        &msg_drive
    );

    msg_drive.data.data =
        (float *)malloc(NUM_MOTORS * sizeof(float));

    if (msg_drive.data.data == NULL)
    {
        while (1);
    }

    msg_drive.data.size = NUM_MOTORS;
    msg_drive.data.capacity = NUM_MOTORS;

    // ========================================================
    // CLIMB SUBSCRIPTION
    // ========================================================

    RCCHECK(
        rclc_subscription_init_default(
            &sub_climb,
            &node,

            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Bool
            ),

            "/climb"
        )
    );

    std_msgs__msg__Bool__init(
        &msg_climb
    );

    // ========================================================
    // EXECUTOR - TWO SUBSCRIPTIONS
    // ========================================================

    RCCHECK(
        rclc_executor_init(
            &executor,
            &support.context,
            2,
            &allocator
        )
    );

    // Register drive callback

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &sub_drive,
            &msg_drive,
            &driveCallback,
            ON_NEW_DATA
        )
    );

    // Register climb callback

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &sub_climb,
            &msg_climb,
            &climbCallback,
            ON_NEW_DATA
        )
    );

    // ========================================================
    // SYSTEM READY
    // ========================================================

    Serial.println("------------------------------------");
    Serial.println("TEENSY COMBINED CONTROLLER STARTED");
    Serial.println("------------------------------------");

    Serial.println("Drive topic: /target_rpm");
    Serial.println("Drive type: Float32MultiArray");

    Serial.println("Climb topic: /climb");
    Serial.println("Climb type: Bool");

    Serial.println("Shoulder PID: ENABLED");
    Serial.println("Elbow PID: ENABLED");

    Serial.println("BNO055 yaw correction: ENABLED");

    Serial.println("------------------------------------");
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
    // Process both ROS subscriptions

    RCSOFTCHECK(
        rclc_executor_spin_some(
            &executor,
            RCL_MS_TO_NS(10)
        )
    );

    // Update IMU

    updateImu();

    // Update four drive motors

    motor_update();
}
