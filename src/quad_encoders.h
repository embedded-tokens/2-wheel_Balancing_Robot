#pragma once
#include <Arduino.h>
#include "config.h"

class QuadEncoders {
public:
  static void begin();
  static void readCounts(int32_t &leftTicks, int32_t &rightTicks);

private:
  static inline uint8_t readLeftAB();
  static inline uint8_t readRightAB();
  static void IRAM_ATTR isrLeft();
  static void IRAM_ATTR isrRight();

  static const int8_t QUAD_TABLE_[16];
  static volatile int32_t leftCount_;
  static volatile int32_t rightCount_;
  static volatile uint8_t prevLeftAB_;
  static volatile uint8_t prevRightAB_;
};