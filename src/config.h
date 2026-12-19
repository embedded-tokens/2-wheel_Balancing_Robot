#pragma once
#include <Arduino.h>

// SPI pins for LSM6DSO32 IMU on Seeed XIAO ESP32-S3 Plus (through-hole D3, D8-D10)
constexpr uint8_t PIN_IMU_SCK  = D8;   // GPIO7
constexpr uint8_t PIN_IMU_MISO = D9;   // GPIO8
constexpr uint8_t PIN_IMU_MOSI = D10;  // GPIO9
constexpr uint8_t PIN_IMU_CS   = D3;   // GPIO4

// I2C pins for motor controller (through-hole D4, D5)
constexpr uint8_t PIN_I2C_SDA = D4;    // GPIO5
constexpr uint8_t PIN_I2C_SCL = D5;    // GPIO6

// Quadrature encoder pins using through-hole D0, D1, D6, D7 (leaves D2 strapping pin free)
constexpr uint8_t PIN_ENC_L_A = D0;    // GPIO1
constexpr uint8_t PIN_ENC_L_B = D1;    // GPIO2
constexpr uint8_t PIN_ENC_R_A = D6;    // GPIO43 (UART0 TX; avoid external UART adapter on D6/D7)
constexpr uint8_t PIN_ENC_R_B = D7;    // GPIO44 (UART0 RX)

// Control loop period: 200 Hz (5000 us)
constexpr uint32_t LOOP_PERIOD_US = 5000;

// Encoder & wheel constants (4x quadrature edges per wheel rev)
constexpr float TICKS_PER_WHEEL_REV = 2800.0f;
constexpr float TWO_PI_F            = 6.2831853f;

// Safety cutoff tilt angle (degrees)
constexpr float MAX_SAFE_TILT_DEG = 35.0f;
