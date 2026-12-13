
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



#define NUM_MOTORS 4
#define MAX_COMMAND 250
#define MAX_PWM 13000



// Motor pins: FL, FR, RL, RR
int drive_omni[4][2] = {
  {22, 23},
  {0, 1},
  {12, 13},
  {4, 5}
};

// Motor commands received from ROS
volatile float motor_command[4] = {0, 0, 0, 0};

// ================= MICRO ROS =================

rcl_subscription_t subscriber;
std_msgs__msg__Float32MultiArray msg;

rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

// ================= BNO055 =================

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire1);

#define YAW_TOL 2.0
#define YAW_DEADBAND 0.5

float rotate_kp = 1.2;

volatile float currentYawDegrees = 0.0;

// ================= MOTOR DRIVE =================

void drive(int pwmL, int pwmR, int pwm) {

  analogWrite(pwmL, pwm < 0 ? -pwm : 0);
  analogWrite(pwmR, pwm > 0 ? pwm : 0);

}

// ================= IMU =================

void updateImu() {

  sensors_event_t event;
  bno.getEvent(&event, Adafruit_BNO055::VECTOR_EULER);

  currentYawDegrees = event.orientation.x;

  if (currentYawDegrees > 180.0) {
    currentYawDegrees -= 360.0;
  }

}

// ================= YAW CORRECTION =================

float getYawCorrection() {

  float yaw = currentYawDegrees;

  if (yaw > 180.0) {
    yaw -= 360.0;
  }

  if (abs(yaw) < YAW_DEADBAND) {
    yaw = 0;
  }

  float w = 0;

  if (abs(yaw) > YAW_TOL) {

    w = -rotate_kp * yaw;
    w = constrain(w, -80, 80);

  } else {

    w = 0;

  }

  return -w;

}

// ================= MOTOR CONTROL =================

void motor_update() {

  float w = getYawCorrection();

  // Received motor commands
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

  float commands[4] = {fl, fr, rl, rr};

  // Convert commands directly to PWM
  for (int i = 0; i < NUM_MOTORS; i++) {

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

// ================= ROS CALLBACK =================

void subscription_callback(const void *msgin) {

  const std_msgs__msg__Float32MultiArray *incoming =
    (const std_msgs__msg__Float32MultiArray *)msgin;

  if (incoming->data.size < NUM_MOTORS) {
    return;
  }

  for (int i = 0; i < NUM_MOTORS; i++) {

    motor_command[i] = constrain(
      incoming->data.data[i],
      -MAX_COMMAND,
      MAX_COMMAND
    );

  }

}

// ================= TEENSY MAC =================

#if defined(ARDUINO_TEENSY41)

void get_teensy_mac(uint8_t *mac) {

  for (uint8_t by = 0; by < 2; by++)
    mac[by] = (HW_OCOTP_MAC1 >> ((1 - by) * 8)) & 0xFF;

  for (uint8_t by = 0; by < 4; by++)
    mac[by + 2] = (HW_OCOTP_MAC0 >> ((3 - by) * 8)) & 0xFF;

}

#endif

// ================= ERROR CHECKING =================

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

// ================= SETUP =================

void setup() {

  Serial.begin(115200);
  delay(2000);

  analogWriteResolution(14);

  // Initialize BNO055
  Wire1.begin();

  if (!bno.begin()) {

    Serial.println("BNO055 not detected!");

  } else {

    bno.setExtCrystalUse(true);
    Serial.println("BNO055 initialized.");

  }

  // Ethernet configuration
  byte arduino_mac[] = {
    0xAA, 0xBB, 0xCC, 0xEE, 0xDD, 0xFF
  };

#if defined(ARDUINO_TEENSY41)
  get_teensy_mac(arduino_mac);
#endif

  IPAddress arduino_ip(192, 168, 1, 15);
  IPAddress agent_ip(192, 168, 1, 100);

  // Initialize motor pins
  for (int i = 0; i < NUM_MOTORS; i++) {

    pinMode(drive_omni[i][0], OUTPUT);
    pinMode(drive_omni[i][1], OUTPUT);

    analogWrite(drive_omni[i][0], 0);
    analogWrite(drive_omni[i][1], 0);

  }

  // micro-ROS Ethernet
  set_microros_native_ethernet_udp_transports(
    arduino_mac,
    arduino_ip,
    agent_ip,
    6666
  );

  allocator = rcl_get_default_allocator();

  RCCHECK(
    rclc_support_init(
      &support,
      0,
      NULL,
      &allocator
    )
  );

  RCCHECK(
    rclc_node_init_default(
      &node,
      "teensy_align",
      "",
      &support
    )
  );

  // Subscribe to motor commands
  RCCHECK(
    rclc_subscription_init_default(
      &subscriber,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        std_msgs,
        msg,
        Float32MultiArray
      ),
      "/target_rpm"
    )
  );

  // Initialize message
  std_msgs__msg__Float32MultiArray__init(&msg);

  msg.data.data = (float *)malloc(NUM_MOTORS * sizeof(float));
  msg.data.size = NUM_MOTORS;
  msg.data.capacity = NUM_MOTORS;

  RCCHECK(
    rclc_executor_init(
      &executor,
      &support.context,
      1,
      &allocator
    )
  );

  RCCHECK(
    rclc_executor_add_subscription(
      &executor,
      &subscriber,
      &msg,
      &subscription_callback,
      ON_NEW_DATA
    )
  );

  Serial.println("System Ready - Direct PWM Motor Control");

}

// ================= LOOP =================

void loop() {

  RCSOFTCHECK(
    rclc_executor_spin_some(
      &executor,
      RCL_MS_TO_NS(10)
    )
  );

  updateImu();

  motor_update();

}

// ros2 run micro_ros_agent micro_ros_agent udp4 --port 6666
