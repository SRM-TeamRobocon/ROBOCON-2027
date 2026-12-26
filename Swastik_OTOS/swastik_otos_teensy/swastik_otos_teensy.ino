/*
 * Swastik Omni Drive + SparkFun OTOS + BNO055 (Simple Version)
 * Teensy 4.1 micro-ROS Firmware (Ethernet UDP)
 *
 * Topics (all standard ROS 2 msgs):
 *   SUB  /target_rpm      Float32MultiArray  [w0, w1, w2, w3] (best_effort)
 *   SUB  /reset_odom      Bool               true -> zero OTOS & BNO yaw (reliable)
 *   PUB  /otos_bno_state  Float32MultiArray  40 Hz (best_effort):
 *        [0] otos_x_m
 *        [1] otos_y_m
 *        [2] bno_yaw_deg   (relative to boot/reset, -180..180, CCW+)
 *        [3] otos_yaw_deg  (OTOS internal heading, for quick comparison)
 *        [4] otos_ok       (1 = OK, 0 = error/missing)
 *        [5] bno_ok        (1 = OK, 0 = error/missing)
 *
 * Wiring (Teensy 4.1):
 *   SparkFun OTOS -> Wire  (SDA=18, SCL=19, 3.3V, GND, addr 0x17)
 *   BNO055        -> Wire  (SDA=18, SCL=19, 3.3V, GND, addr 0x28)
 *   Ethernet      -> Teensy 4.1 native Ethernet port
 *
 * Arduino libraries needed:
 *   - micro_ros_arduino, NativeEthernet
 *   - SparkFun Qwiic OTOS Arduino Library
 *   - Adafruit BNO055 + Adafruit Unified Sensor
 *
 * Jetson agent:
 *   ros2 run micro_ros_agent micro_ros_agent udp4 --port 9999
 *
 * Note: Keep robot still for ~2 s on boot while OTOS calibrates its IMU.
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <NativeEthernet.h>
#include <Encoder.h>

#include <SparkFun_Qwiic_OTOS_Arduino_Library.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/bool.h>

// ===================== CONFIG =====================
static IPAddress TEENSY_IP(192, 168, 1, 150);
static IPAddress AGENT_IP(192, 168, 1, 100);
constexpr uint16_t AGENT_PORT = 9999;
constexpr size_t   ROS_DOMAIN_ID = 0;  // Must match ROS_DOMAIN_ID on Jetson/laptop (your ~/.bashrc sets 10!)

// Motor pins {pinL, pinR} paired with encoders & CPR in [FL, FR, RR, RL] order
// (Index 0 & 2 = FL & RR pair; Index 1 & 3 = FR & RL pair for PLUS layout)
const uint8_t MOTOR_PINS[4][2] = {
  {5, 4},   // 0: FL (enc 40,41 | CPR 700)
  {6, 7},   // 1: FR (enc 26,27 | CPR 1310)
  {1, 0},   // 2: RR (enc 35,34 | CPR 1310)
  {3, 2}    // 3: RL (enc 16,17 | CPR 700)
};
const int8_t MOTOR_SIGN[4] = {1, 1, 1, 1};

Encoder enc[4] = {
  Encoder(40, 41),  // 0: FL
  Encoder(26, 27),  // 1: FR
  Encoder(35, 34),  // 2: RR
  Encoder(16, 17)   // 3: RL
};
const float CPR[4] = {700.0f, 1310.0f, 1310.0f, 700.0f};
const int8_t ENC_SIGN[4] = {-1, -1, -1, -1};

constexpr float    MAX_RPM        = 250.0f;   // Max target RPM accepted from Jetson
constexpr float    MAX_FF_RPM     = 350.0f;   // Approx no-load top RPM for gentle feedforward
constexpr float    RAMP_RATE      = 120.0f;   // Target slew rate (RPM/s) for smooth acceleration
constexpr int      PWM_MAX        = 13000;    // 14-bit (max 16383)
constexpr uint32_t PID_LOOP_US    = 20000;    // 50 Hz wheel PI+FF loop
constexpr uint32_t CMD_TIMEOUT_MS = 400;      // stop motors if Jetson stops sending
constexpr bool SENSOR_IO_TEST_BYPASS = false; // Re-enable runtime sensor reads and pose publishing.

// Gentle wheel PI gains (open-loop smoothness + steady-state correction)
float kp = 0.50f;
float ki = 0.40f;

// Sign flips to match robot frame (X forward+, Y left+, Yaw CCW+)
constexpr float OTOS_X_SIGN = 1.0f;
constexpr float OTOS_Y_SIGN = 1.0f;
constexpr float OTOS_H_SIGN = 1.0f;
constexpr float BNO_SIGN    = 1.0f;

// OTOS mounting offset from robot center (meters, degrees): (-50 mm, +283 mm)
constexpr float OTOS_OFFSET_X_M   = -0.050f;
constexpr float OTOS_OFFSET_Y_M   = 0.283f;
constexpr float OTOS_OFFSET_H_DEG = 0.0f;

// OTOS scale calibration (valid range: 0.872 .. 1.127)
// linear_scalar = actual_tape_distance / otos_reported_distance
constexpr float OTOS_LINEAR_SCALAR  = 0.979f;
constexpr float OTOS_ANGULAR_SCALAR = 0.991f;
// ==================================================

QwiicOTOS myOtos;
Adafruit_BNO055 bno(55, 0x28, &Wire);

bool otosOk = false;
bool bnoOk  = false;
uint8_t otosErrStreak = 0;

float otosX = 0.0f, otosY = 0.0f, otosYaw = 0.0f;
float bnoYaw = 0.0f, bnoOffset = 0.0f;
bool bnoZeroed = false;

float targetRpm[4] = {0, 0, 0, 0};
float rampedTarget[4] = {0, 0, 0, 0};
float measuredRpm[4] = {0, 0, 0, 0};
float integral[4] = {0, 0, 0, 0};
long  lastCount[4] = {0, 0, 0, 0};
uint32_t lastCmdMs = 0;
uint32_t lastPidUs = 0;

enum State { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
State state = WAITING_AGENT;
uint8_t pingFails = 0;
volatile bool resetReq = false;

rcl_subscription_t rpmSub, resetSub;
rcl_publisher_t statePub;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

std_msgs__msg__Float32MultiArray rpmMsg, stateMsg;
std_msgs__msg__Bool resetMsg;
static float rpmBuf[4];
static float stateBuf[6];

elapsedMicros sensorTick;
uint32_t lastPingMs = 0, lastPrintMs = 0;

// ---------------- Helpers ----------------
static inline float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

#if defined(ARDUINO_TEENSY41)
static void getTeensyMac(uint8_t *mac) {
  for (uint8_t i = 0; i < 2; i++) mac[i] = (HW_OCOTP_MAC1 >> ((1 - i) * 8)) & 0xFF;
  for (uint8_t i = 0; i < 4; i++) mac[i + 2] = (HW_OCOTP_MAC0 >> ((3 - i) * 8)) & 0xFF;
}
#endif

static void scanI2C(TwoWire &bus, const char *label) {
  Serial.print("[I2C] ");
  Serial.print(label);
  Serial.print(": ");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() == 0) {
      Serial.printf("0x%02X ", a);
      n++;
    }
  }
  if (!n) Serial.print("(none)");
  Serial.println();
}

// ---------------- Motors & Wheel PI+FF ----------------
static void setMotorPwm(uint8_t i, int32_t pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX) * MOTOR_SIGN[i];
  if (pwm > 0) {
    analogWrite(MOTOR_PINS[i][0], 0);
    analogWrite(MOTOR_PINS[i][1], pwm);
  } else if (pwm < 0) {
    analogWrite(MOTOR_PINS[i][0], -pwm);
    analogWrite(MOTOR_PINS[i][1], 0);
  } else {
    analogWrite(MOTOR_PINS[i][0], 0);
    analogWrite(MOTOR_PINS[i][1], 0);
  }
}

static void stopMotors() {
  for (uint8_t i = 0; i < 4; i++) {
    targetRpm[i] = 0.0f;
    rampedTarget[i] = 0.0f;
    integral[i] = 0.0f;
    setMotorPwm(i, 0);
  }
}

static void updateWheelPid(bool enabled) {
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastPidUs) < PID_LOOP_US) return;
  float dt = (nowUs - lastPidUs) / 1000000.0f;
  lastPidUs = nowUs;
  if (dt <= 0.0f) return;

  for (uint8_t i = 0; i < 4; i++) {
    long count = enc[i].read();
    long delta = count - lastCount[i];
    lastCount[i] = count;

    float rawRpm = ((delta / CPR[i]) * (60.0f / dt)) * ENC_SIGN[i];
    measuredRpm[i] = 0.6f * measuredRpm[i] + 0.4f * rawRpm;

    if (!enabled || fabsf(targetRpm[i]) < 0.5f) {
      rampedTarget[i] = 0.0f;
      integral[i] = 0.0f;
      setMotorPwm(i, 0);
      continue;
    }

    // Smooth target ramp to prevent startup overshoot
    float maxStep = RAMP_RATE * dt;
    float diff = targetRpm[i] - rampedTarget[i];
    if (fabsf(diff) <= maxStep) {
      rampedTarget[i] = targetRpm[i];
    } else {
      rampedTarget[i] += (diff > 0.0f ? maxStep : -maxStep);
    }

    // Gentle feedforward + PI correction
    float ff = (rampedTarget[i] / MAX_FF_RPM) * 255.0f;
    float error = rampedTarget[i] - measuredRpm[i];
    float newIntegral = integral[i];
    if (fabsf(error) < 30.0f) {
      newIntegral = constrain(integral[i] + error * dt, -50.0f, 50.0f);
    }
    float out255 = ff + kp * error + ki * newIntegral;

    if (out255 <= 255.0f && out255 >= -255.0f) {
      integral[i] = newIntegral;
    } else {
      out255 = constrain(out255, -255.0f, 255.0f);
    }

    int32_t pwm = (int32_t)(out255 * ((float)PWM_MAX / 255.0f));
    setMotorPwm(i, pwm);
  }
}

// ---------------- Sensors ----------------
static bool initOtos() {
  delay(100);

  for (int i = 0; i < 5; i++) {
    if (myOtos.begin()) {
      myOtos.setLinearUnit(kSfeOtosLinearUnitMeters);
      myOtos.setAngularUnit(kSfeOtosAngularUnitDegrees);
      myOtos.setLinearScalar(OTOS_LINEAR_SCALAR);
      myOtos.setAngularScalar(OTOS_ANGULAR_SCALAR);
      sfe_otos_pose2d_t off = {OTOS_OFFSET_X_M, OTOS_OFFSET_Y_M, OTOS_OFFSET_H_DEG};
      myOtos.setOffset(off);
      Serial.println("[OTOS] Calibrating IMU (keep still)...");
      myOtos.calibrateImu();
      myOtos.resetTracking();
      Serial.println("[OTOS] Ready!");
      return true;
    }
    delay(200);
  }
  Serial.println("[OTOS] NOT FOUND on Wire (SDA=18, SCL=19, addr 0x17)");
  scanI2C(Wire, "Wire");
  return false;
}

static bool initBno() {
  delay(50);

  // IMUPLUS = accel + gyro only (no magnetometer interference from motors)
  for (int i = 0; i < 5; i++) {
    if (bno.begin(OPERATION_MODE_IMUPLUS)) {
      bno.setExtCrystalUse(true);
      delay(200);
      Serial.println("[BNO055] Ready!");
      return true;
    }
    delay(200);
  }
  Serial.println("[BNO055] NOT FOUND on Wire1 (SDA1=17, SCL1=16, addr 0x28)");
  scanI2C(Wire, "Wire1");
  return false;
}

static void readSensors() {
  if (otosOk) {
    sfe_otos_pose2d_t p;
    if (myOtos.getPosition(p) >= 0 && isfinite(p.x) && isfinite(p.y) && isfinite(p.h)) {
      otosX = p.x * OTOS_X_SIGN;
      otosY = p.y * OTOS_Y_SIGN;
      otosYaw = wrap180(p.h * OTOS_H_SIGN);
      otosErrStreak = 0;
    } else if (otosErrStreak < 255) {
      otosErrStreak++;
    }
  }

  if (bnoOk) {
    imu::Quaternion q = bno.getQuat();
    float rawYaw = (float)(atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z())) * 180.0 / PI);
    if (!bnoZeroed) {
      bnoOffset = rawYaw;
      bnoZeroed = true;
    }
    bnoYaw = wrap180((rawYaw - bnoOffset) * BNO_SIGN);
  }
}

static void resetOrigin() {
  if (otosOk) {
    myOtos.resetTracking();
    otosX = otosY = otosYaw = 0.0f;
    otosErrStreak = 0;
  }
  bnoZeroed = false;
  Serial.println("[ODOM] Reset to (0, 0, 0)");
}

// ---------------- micro-ROS ----------------
static void rpmCallback(const void *msgin) {
  const auto *m = (const std_msgs__msg__Float32MultiArray *)msgin;
  if (!m || m->data.size < 4) return;
  for (uint8_t i = 0; i < 4; i++) {
    if (!isfinite(m->data.data[i])) return;
  }
  for (uint8_t i = 0; i < 4; i++) {
    targetRpm[i] = constrain(m->data.data[i], -MAX_RPM, MAX_RPM);
  }
  lastCmdMs = millis();
}

static void resetCallback(const void *msgin) {
  const auto *m = (const std_msgs__msg__Bool *)msgin;
  if (m && m->data) resetReq = true;
}

static bool initSupportOk = false, initNodeOk = false, initRpmSubOk = false;
static bool initResetSubOk = false, initStatePubOk = false, initExecOk = false;

static void destroyEntities() {
  if (initSupportOk) {
    rmw_context_t *rmw = rcl_context_get_rmw_context(&support.context);
    if (rmw) (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw, 0);
  }
  if (initStatePubOk) (void)rcl_publisher_fini(&statePub, &node);
  if (initRpmSubOk)   (void)rcl_subscription_fini(&rpmSub, &node);
  if (initResetSubOk) (void)rcl_subscription_fini(&resetSub, &node);
  if (initExecOk)     (void)rclc_executor_fini(&executor);
  if (initNodeOk)     (void)rcl_node_fini(&node);
  if (initSupportOk)  (void)rclc_support_fini(&support);
  initSupportOk = initNodeOk = initRpmSubOk = initResetSubOk = initStatePubOk = initExecOk = false;
}

static bool createEntities() {
  initSupportOk = initNodeOk = initRpmSubOk = initResetSubOk = initStatePubOk = initExecOk = false;
  allocator = rcl_get_default_allocator();

  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) return false;
  if (rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID) != RCL_RET_OK) {
    (void)rcl_init_options_fini(&init_options);
    return false;
  }
  rcl_ret_t rc = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
  (void)rcl_init_options_fini(&init_options);
  if (rc != RCL_RET_OK) return false;
  initSupportOk = true;

  if (rclc_node_init_default(&node, "teensy_swastik_otos", "", &support) != RCL_RET_OK) return false;
  initNodeOk = true;

  if (rclc_subscription_init_best_effort(&rpmSub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/target_rpm") != RCL_RET_OK) return false;
  initRpmSubOk = true;

  if (rclc_subscription_init_default(&resetSub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/reset_odom") != RCL_RET_OK) return false;
  initResetSubOk = true;

  if (rclc_publisher_init_best_effort(&statePub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "/otos_bno_state") != RCL_RET_OK) return false;
  initStatePubOk = true;

  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
  initExecOk = true;

  if (rclc_executor_add_subscription(&executor, &rpmSub, &rpmMsg, &rpmCallback, ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &resetSub, &resetMsg, &resetCallback, ON_NEW_DATA) != RCL_RET_OK) return false;

  pingFails = 0;
  lastCmdMs = millis();
  sensorTick = 0;
  Serial.printf("[micro-ROS] Connected! (domain_id=%u)\n", (unsigned)ROS_DOMAIN_ID);
  return true;
}

// ---------------- Arduino ----------------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 1500) {}

  analogWriteResolution(14);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i][0], OUTPUT);
    pinMode(MOTOR_PINS[i][1], OUTPUT);
    analogWriteFrequency(MOTOR_PINS[i][0], 9000);
    analogWriteFrequency(MOTOR_PINS[i][1], 9000);
    setMotorPwm(i, 0);
  }
  lastPidUs = micros();

  Wire.begin();
  Wire.setClock(400000);  // 400 kHz Fast Mode (supported by OTOS + BNO055) for lower loop latency.
  otosOk = initOtos();
  bnoOk  = initBno();
  readSensors();

  rpmMsg.data = {rpmBuf, 0, 4};
  rpmMsg.layout = {{NULL, 0, 0}, 0};
  stateMsg.data = {stateBuf, 6, 6};
  stateMsg.layout = {{NULL, 0, 0}, 0};
  resetMsg.data = false;

  byte mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
#if defined(ARDUINO_TEENSY41)
  getTeensyMac(mac);
#endif
  set_microros_native_ethernet_udp_transports(mac, TEENSY_IP, AGENT_IP, AGENT_PORT);
  Serial.println("[micro-ROS] Waiting for Jetson agent...");
}

void loop() {
  uint32_t now = millis();

  // micro-ROS connection loop (reconnects automatically)
  switch (state) {
    case WAITING_AGENT:
      if (now - lastPingMs >= 500) {
        lastPingMs = now;
        if (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) state = AGENT_AVAILABLE;
      }
      break;
    case AGENT_AVAILABLE:
      state = createEntities() ? AGENT_CONNECTED : WAITING_AGENT;
      if (state == WAITING_AGENT) { destroyEntities(); lastPingMs = now; }
      break;
    case AGENT_CONNECTED:
      (void)rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      if (now - lastPingMs >= 1000) {
        lastPingMs = now;
        if (rmw_uros_ping_agent(40, 2) == RMW_RET_OK) pingFails = 0;
        else if (++pingFails >= 3) state = AGENT_DISCONNECTED;
      }
      break;
    case AGENT_DISCONNECTED:
      stopMotors();
      destroyEntities();
      state = WAITING_AGENT;
      lastPingMs = now;
      break;
  }

  if (resetReq) {
    resetReq = false;
    resetOrigin();
  }

  // Run 50 Hz wheel PI+FF controller (stops cleanly on disconnect or cmd timeout)
  bool driveEnabled = (state == AGENT_CONNECTED) && ((millis() - lastCmdMs) <= CMD_TIMEOUT_MS);
  if (!driveEnabled) {
    for (uint8_t i = 0; i < 4; i++) targetRpm[i] = 0.0f;
  }
  updateWheelPid(driveEnabled);

  // Runtime sensor I/O is bypassed for the drive-latency A/B test.
  if (!SENSOR_IO_TEST_BYPASS && sensorTick >= 25000) {
    sensorTick = 0;
    readSensors();
    if (state == AGENT_CONNECTED) {
      stateBuf[0] = otosX;
      stateBuf[1] = otosY;
      stateBuf[2] = bnoYaw;
      stateBuf[3] = otosYaw;
      stateBuf[4] = (otosOk && otosErrStreak < 5) ? 1.0f : 0.0f;
      stateBuf[5] = bnoOk ? 1.0f : 0.0f;
      (void)rcl_publish(&statePub, &stateMsg, NULL);
    }
  }

  // Serial monitor debug (2 Hz)
  if (now - lastPrintMs >= 500) {
    lastPrintMs = now;
    Serial.printf("Link:%s | RPM T:(%.0f,%.0f,%.0f,%.0f) M:(%.0f,%.0f,%.0f,%.0f) | OTOS:%s X=%+.3f Y=%+.3f | BNO:%s Yaw=%+.1f\n",
      (state == AGENT_CONNECTED) ? "OK" : "WAIT",
      targetRpm[0], targetRpm[1], targetRpm[2], targetRpm[3],
      measuredRpm[0], measuredRpm[1], measuredRpm[2], measuredRpm[3],
      (otosOk && otosErrStreak < 5) ? "OK" : "ERR", otosX, otosY,
      bnoOk ? "OK" : "ERR", bnoYaw);
  }
}