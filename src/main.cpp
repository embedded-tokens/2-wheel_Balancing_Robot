#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_LSM6DSO32.h>
#include <math.h>

#include "config.h"
#include "kalman_filter.h"
#include "quad_encoders.h"

Adafruit_LSM6DSO32 imu;
KalmanPitchFilter pitchFilter(0.001f, 0.003f, 0.03f);

// Inner balance PD/PID gains
float kpAngle            = 18.0f;
float kiAngle            = 0.0f;
float kdGyro             = 1.1f;
float pitchIntegral      = 0.0f;
float pitchIntegralLimit = 25.0f;

// Outer wheel-velocity PI loop gains
float targetWheelRadPerSec = 0.0f;
float kpVel                = 0.08f;
float kiVel                = 0.02f;
float velIntegral          = 0.0f;
float velIntegralLimit     = 8.0f;
float maxTargetPitchDeg    = 6.0f;

float filteredWheelVelRadPerSec = 0.0f;
int32_t prevAvgTicks            = 0;
bool wasFaulted                 = false;
uint32_t lastExecTimeUs         = 0;

static float clampFloat(float val, float minVal, float maxVal) {
  if (val < minVal) return minVal;
  if (val > maxVal) return maxVal;
  return val;
}

static void sendMotorCommandI2C(float leftCmd, float rightCmd, bool enabled) {
  if (!enabled) {
    leftCmd = 0.0f;
    rightCmd = 0.0f;
  }
  // Replace with your I2C motor controller protocol/library call.
  (void)leftCmd;
  (void)rightCmd;
}

void setup() {
  Serial.begin(115200);
  delay(250);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  QuadEncoders::begin();

  if (!imu.begin_SPI(PIN_IMU_CS, PIN_IMU_SCK, PIN_IMU_MISO, PIN_IMU_MOSI)) {
    Serial.println("Failed to initialize LSM6DSO32 over SPI");
    while (true) {
      delay(100);
    }
  }

  imu.setAccelRange(LSM6DSO32_ACCEL_RANGE_4_G);
  imu.setGyroRange(LSM6DS_GYRO_RANGE_500_DPS);
  imu.setAccelDataRate(LSM6DS_RATE_416_HZ);
  imu.setGyroDataRate(LSM6DS_RATE_416_HZ);

  sensors_event_t accel, gyro, temp;
  imu.getEvent(&accel, &gyro, &temp);
  float initialPitchDeg = atan2f(accel.acceleration.y, accel.acceleration.z) * 180.0f / PI;
  pitchFilter.setAngle(initialPitchDeg);

  int32_t lTicks = 0, rTicks = 0;
  QuadEncoders::readCounts(lTicks, rTicks);
  prevAvgTicks = (lTicks + rTicks) / 2;
}

void loop() {
  static uint32_t lastMicros = micros();
  uint32_t now = micros();
  uint32_t elapsedCycle = now - lastMicros;
  if (elapsedCycle < LOOP_PERIOD_US) {
    return;
  }

  uint32_t iterStart = now;
  float dt = elapsedCycle * 1e-6f;
  lastMicros = now;

  sensors_event_t accel, gyro, temp;
  imu.getEvent(&accel, &gyro, &temp);

  // Adjust axis signs to match your IMU mounting orientation on the chassis
  float accelPitchDeg     = atan2f(accel.acceleration.y, accel.acceleration.z) * 180.0f / PI;
  float gyroRateDegPerSec = gyro.gyro.x * 180.0f / PI;
  float pitchDeg          = pitchFilter.update(accelPitchDeg, gyroRateDegPerSec, dt);

  int32_t leftTicks = 0, rightTicks = 0;
  QuadEncoders::readCounts(leftTicks, rightTicks);
  int32_t avgTicks = (leftTicks + rightTicks) / 2;

  if (fabsf(pitchDeg) > MAX_SAFE_TILT_DEG) {
    wasFaulted = true;
    pitchIntegral = 0.0f;
    velIntegral = 0.0f;
    filteredWheelVelRadPerSec = 0.0f;
    prevAvgTicks = avgTicks;
    sendMotorCommandI2C(0.0f, 0.0f, false);
    lastExecTimeUs = micros() - iterStart;
    return;
  }

  if (wasFaulted) {
    prevAvgTicks = avgTicks;
    wasFaulted = false;
  }

  int32_t deltaTicks = avgTicks - prevAvgTicks;
  prevAvgTicks = avgTicks;

  float rawWheelRadPerSec = ((float)deltaTicks / TICKS_PER_WHEEL_REV) * TWO_PI_F / dt;
  constexpr float velAlpha = 0.20f;
  filteredWheelVelRadPerSec = (1.0f - velAlpha) * filteredWheelVelRadPerSec + velAlpha * rawWheelRadPerSec;

  float velError = targetWheelRadPerSec - filteredWheelVelRadPerSec;
  velIntegral = clampFloat(velIntegral + velError * dt, -velIntegralLimit, velIntegralLimit);
  float targetPitchDeg = clampFloat(
      kpVel * velError + kiVel * velIntegral,
      -maxTargetPitchDeg,
      maxTargetPitchDeg
  );

  float pitchError = targetPitchDeg - pitchDeg;
  pitchIntegral = clampFloat(pitchIntegral + pitchError * dt, -pitchIntegralLimit, pitchIntegralLimit);

  float balanceCmd = kpAngle * pitchError + kiAngle * pitchIntegral - kdGyro * gyroRateDegPerSec;
  balanceCmd = clampFloat(balanceCmd, -100.0f, 100.0f);

  float steeringCmd = 0.0f;
  float leftCmd  = clampFloat(balanceCmd + steeringCmd, -100.0f, 100.0f);
  float rightCmd = clampFloat(balanceCmd - steeringCmd, -100.0f, 100.0f);

  sendMotorCommandI2C(leftCmd, rightCmd, true);
  lastExecTimeUs = micros() - iterStart;

  static uint32_t lastPrintMs = 0;
  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();
    Serial.print("Pitch:");
    Serial.print(pitchDeg, 2);
    Serial.print(" Vel:");
    Serial.print(filteredWheelVelRadPerSec, 2);
    Serial.print(" Cmd:");
    Serial.print(balanceCmd, 1);
    Serial.print(" LoopUs:");
    Serial.println(lastExecTimeUs);
  }
}