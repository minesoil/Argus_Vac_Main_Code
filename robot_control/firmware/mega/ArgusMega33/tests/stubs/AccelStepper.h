#pragma once

class AccelStepper {
 public:
  static constexpr int DRIVER = 1;

  AccelStepper(int, int, int) {}
  void setMaxSpeed(float) {}
  void setPinsInverted(bool, bool, bool) {}
  void setMinPulseWidth(unsigned) {}
  void setSpeed(float speed) { speed_ = speed; }
  float speed() const { return speed_; }
  bool runSpeed() {
    if (onRunSpeed) onRunSpeed();
    lastRunSpeed = speed_;
    ++runs;
    return speed_ != 0;
  }

  inline static void (*onRunSpeed)() = nullptr;
  float lastRunSpeed = 0;
  unsigned runs = 0;

 private:
  float speed_ = 0;
};
