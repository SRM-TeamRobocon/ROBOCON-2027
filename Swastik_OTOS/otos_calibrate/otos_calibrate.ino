// Standalone SparkFun Qwiic OTOS Calibration Sketch (Teensy 4.1, NO ROS)
// Prints X, Y, Dist in cm and unwrapped TotalYaw in degrees.
//
// Wiring: SparkFun OTOS -> Wire (SDA=18, SCL=19, 3.3V, GND, addr 0x17)
//
// Serial Monitor (115200 baud) commands:
//   r            -> reset position & unwrapped yaw to 0
//   a,<deg>      -> compute & apply angularScalar from actual degrees (e.g. a,-3600 for 10 CW turns)
//   l,<cm>       -> compute & apply linearScalar from actual cm moved (e.g. l,200 for 2 m)
//   s,<lin>,<ang>-> manually set linear & angular scalars (valid: 0.872 .. 1.127)
//   c            -> re-run IMU calibration (keep robot completely still)

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <SparkFun_Qwiic_OTOS_Arduino_Library.h>

// OTOS mounting offset from robot center: (-50 mm, +283 mm)
constexpr float OTOS_OFFSET_X_M   = 0.00f;
constexpr float OTOS_OFFSET_Y_M   = 0.00f;
constexpr float OTOS_OFFSET_H_DEG = 0.0f;

QwiicOTOS myOtos;

float linearScalar  = 1.000f;
float angularScalar = 1.000f;

float prevWrappedH = 0.0f;
float totalYawDeg  = 0.0f;
float posX_cm = 0.0f, posY_cm = 0.0f, wrappedH_deg = 0.0f;

uint32_t lastReadMs = 0;
uint32_t lastPrintMs = 0;
String inputLine;

static float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

static void resetZero() {
  myOtos.resetTracking();
  prevWrappedH = 0.0f;
  totalYawDeg  = 0.0f;
  posX_cm = posY_cm = wrappedH_deg = 0.0f;
  Serial.println("\n[RESET] X=0.0 cm, Y=0.0 cm, TotalYaw=0.0 deg");
}

static void calibrateImuNow() {
  Serial.println("\n[OTOS] Keep robot STILL and FLAT. Calibrating IMU...");
  myOtos.calibrateImu();
  myOtos.setLinearScalar(linearScalar);
  myOtos.setAngularScalar(angularScalar);
  resetZero();
  Serial.println("[OTOS] IMU calibration complete.");
}

static void printHelp() {
  Serial.println("\n--- OTOS Calibration Commands ---");
  Serial.println("  r             : Reset X, Y, TotalYaw to 0");
  Serial.println("  a,<actualDeg> : Calc angularScalar (e.g. a,-3600 after 10 CW turns)");
  Serial.println("  l,<actualCm>  : Calc linearScalar  (e.g. l,200 after pushing 2 m)");
  Serial.println("  s,<lin>,<ang> : Manually set scalars (0.872 .. 1.127)");
  Serial.println("  c             : Re-calibrate IMU (keep still)");
  Serial.println("---------------------------------\n");
}

static void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      inputLine.trim();
      if (inputLine.equalsIgnoreCase("r")) {
        resetZero();
      } else if (inputLine.equalsIgnoreCase("c")) {
        calibrateImuNow();
      } else if (inputLine.equalsIgnoreCase("h") || inputLine.equalsIgnoreCase("?")) {
        printHelp();
      } else if (inputLine.startsWith("a,") || inputLine.startsWith("A,")) {
        float actualDeg = strtof(inputLine.c_str() + 2, nullptr);
        if (fabsf(totalYawDeg) < 10.0f) {
          Serial.println("[ERR] Spin the robot first so TotalYaw != 0.");
        } else {
          float newAng = constrain(angularScalar * (actualDeg / totalYawDeg), 0.872f, 1.127f);
          angularScalar = newAng;
          myOtos.setAngularScalar(angularScalar);
          Serial.printf("\n[ANGULAR] Actual=%.1f deg, Measured=%.1f deg -> NEW OTOS_ANGULAR_SCALAR = %.4ff\n",
                        actualDeg, totalYawDeg, angularScalar);
          resetZero();
        }
      } else if (inputLine.startsWith("l,") || inputLine.startsWith("L,")) {
        float actualCm = strtof(inputLine.c_str() + 2, nullptr);
        float distCm = hypotf(posX_cm, posY_cm);
        if (distCm < 5.0f) {
          Serial.println("[ERR] Move the robot first so Dist >= 5 cm.");
        } else {
          float newLin = constrain(linearScalar * (actualCm / distCm), 0.872f, 1.127f);
          linearScalar = newLin;
          myOtos.setLinearScalar(linearScalar);
          Serial.printf("\n[LINEAR] Actual=%.1f cm, Measured=%.1f cm -> NEW OTOS_LINEAR_SCALAR = %.4ff\n",
                        actualCm, distCm, linearScalar);
          resetZero();
        }
      } else if (inputLine.startsWith("s,") || inputLine.startsWith("S,")) {
        float lin = 1.0f, ang = 1.0f;
        if (sscanf(inputLine.c_str() + 2, "%f,%f", &lin, &ang) == 2) {
          linearScalar = constrain(lin, 0.872f, 1.127f);
          angularScalar = constrain(ang, 0.872f, 1.127f);
          myOtos.setLinearScalar(linearScalar);
          myOtos.setAngularScalar(angularScalar);
          Serial.printf("\n[SET] Linear=%.4f, Angular=%.4f\n", linearScalar, angularScalar);
          resetZero();
        } else {
          Serial.println("[ERR] Use: s,linear,angular (e.g. s,1.025,1.004)");
        }
      } else if (inputLine.length() > 0) {
        printHelp();
      }
      inputLine = "";
    } else if (c != '\r' && inputLine.length() < 64) {
      inputLine += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  Wire.begin();
  Wire.setClock(400000);

  while (!myOtos.begin()) {
    Serial.println("[OTOS] Not found on Wire (SDA=18, SCL=19, addr 0x17). Retrying...");
    delay(1000);
  }

  myOtos.setLinearUnit(kSfeOtosLinearUnitMeters);
  myOtos.setAngularUnit(kSfeOtosAngularUnitDegrees);
  sfe_otos_pose2d_t off = {OTOS_OFFSET_X_M, OTOS_OFFSET_Y_M, OTOS_OFFSET_H_DEG};
  myOtos.setOffset(off);

  calibrateImuNow();
  printHelp();
}

void loop() {
  handleSerial();

  uint32_t now = millis();
  if (now - lastReadMs >= 20) {
    lastReadMs = now;
    sfe_otos_pose2d_t p;
    if (myOtos.getPosition(p) >= 0 && isfinite(p.x) && isfinite(p.y) && isfinite(p.h)) {
      posX_cm = p.x * 100.0f;
      posY_cm = p.y * 100.0f;
      wrappedH_deg = p.h;
      float deltaH = wrap180(p.h - prevWrappedH);
      totalYawDeg += deltaH;
      prevWrappedH = p.h;
    }
  }

  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    float distCm = hypotf(posX_cm, posY_cm);
    Serial.printf("X:%+7.2f cm | Y:%+7.2f cm | Dist:%7.2f cm | TotalYaw:%+8.2f deg | Scalars(L:%.3f A:%.3f)\n",
                  posX_cm, posY_cm, distCm, totalYawDeg, linearScalar, angularScalar);
  }
}
