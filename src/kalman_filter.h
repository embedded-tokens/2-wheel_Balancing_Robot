#pragma once

class KalmanPitchFilter {
public:
  KalmanPitchFilter(float qAngle = 0.001f, float qBias = 0.003f, float rMeasure = 0.03f)
      : qAngle_(qAngle), qBias_(qBias), rMeasure_(rMeasure) {
    p_[0][0] = 1.0f;
    p_[0][1] = 0.0f;
    p_[1][0] = 0.0f;
    p_[1][1] = 1.0f;
  }

  void setAngle(float angleDeg) { angleDeg_ = angleDeg; }
  float getAngle() const { return angleDeg_; }
  float getBias() const { return biasDegPerSec_; }

  float update(float newAngleDeg, float newRateDegPerSec, float dt) {
    float rate = newRateDegPerSec - biasDegPerSec_;
    angleDeg_ += dt * rate;

    p_[0][0] += dt * (dt * p_[1][1] - p_[0][1] - p_[1][0] + qAngle_);
    p_[0][1] -= dt * p_[1][1];
    p_[1][0] -= dt * p_[1][1];
    p_[1][1] += qBias_ * dt;

    float s  = p_[0][0] + rMeasure_;
    float k0 = p_[0][0] / s;
    float k1 = p_[1][0] / s;

    float y = newAngleDeg - angleDeg_;
    angleDeg_    += k0 * y;
    biasDegPerSec_ += k1 * y;

    float p00Temp = p_[0][0];
    float p01Temp = p_[0][1];

    p_[0][0] -= k0 * p00Temp;
    p_[0][1] -= k0 * p01Temp;
    p_[1][0] -= k1 * p00Temp;
    p_[1][1] -= k1 * p01Temp;

    return angleDeg_;
  }

private:
  float qAngle_;
  float qBias_;
  float rMeasure_;
  float angleDeg_      = 0.0f;
  float biasDegPerSec_ = 0.0f;
  float p_[2][2];
};