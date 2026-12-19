#include "quad_encoders.h"
#include <driver/gpio.h>

const int8_t DRAM_ATTR QuadEncoders::QUAD_TABLE_[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

volatile int32_t QuadEncoders::leftCount_  = 0;
volatile int32_t QuadEncoders::rightCount_ = 0;
volatile uint8_t QuadEncoders::prevLeftAB_  = 0;
volatile uint8_t QuadEncoders::prevRightAB_ = 0;

inline uint8_t QuadEncoders::readPinFast(uint8_t pin) {
  return static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(pin)) & 0x1);
}

inline uint8_t QuadEncoders::readLeftAB() {
  uint8_t a = readPinFast(PIN_ENC_L_A);
  uint8_t b = readPinFast(PIN_ENC_L_B);
  return (a << 1) | b;
}

inline uint8_t QuadEncoders::readRightAB() {
  uint8_t a = readPinFast(PIN_ENC_R_A);
  uint8_t b = readPinFast(PIN_ENC_R_B);
  return (a << 1) | b;
}

void IRAM_ATTR QuadEncoders::isrLeft() {
  uint8_t curr = readLeftAB();
  leftCount_ += QUAD_TABLE_[(prevLeftAB_ << 2) | curr];
  prevLeftAB_ = curr;
}

void IRAM_ATTR QuadEncoders::isrRight() {
  uint8_t curr = readRightAB();
  // Flip sign here (-QUAD_TABLE_[...]) if right encoder is mirrored
  rightCount_ += QUAD_TABLE_[(prevRightAB_ << 2) | curr];
  prevRightAB_ = curr;
}

void QuadEncoders::begin() {
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  prevLeftAB_  = readLeftAB();
  prevRightAB_ = readRightAB();

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);
}

void QuadEncoders::readCounts(int32_t &leftTicks, int32_t &rightTicks) {
  noInterrupts();
  leftTicks  = leftCount_;
  rightTicks = rightCount_;
  interrupts();
}