#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include "CoreTypes.h"
#include <math.h>

class MotionController : public HardwareModule {
  private:
    const uint8_t _enA, _in1, _in2, _in3, _in4, _enB;

  public:
    static const uint8_t CRUISE_SPD  = 200;
    static const uint8_t CAUTION_SPD = 180;
    static const uint8_t TURN_SPD    = 255;

    MotionController(uint8_t enA, uint8_t in1, uint8_t in2,
                     uint8_t in3, uint8_t in4, uint8_t enB)
      : _enA(enA), _in1(in1), _in2(in2), _in3(in3), _in4(in4), _enB(enB) {}

    void begin() override {
      pinMode(_enA, OUTPUT); pinMode(_in1, OUTPUT); pinMode(_in2, OUTPUT);
      pinMode(_enB, OUTPUT); pinMode(_in3, OUTPUT); pinMode(_in4, OUTPUT);
      stop();
    }

    void drive(int16_t leftVel, int16_t rightVel) {
      leftVel  = constrain(leftVel,  -255, 255);
      rightVel = constrain(rightVel, -255, 255);

      digitalWrite(_in1, (leftVel  < 0) ? HIGH : LOW);
      digitalWrite(_in2, (leftVel  > 0) ? HIGH : LOW);
      digitalWrite(_in3, (rightVel > 0) ? HIGH : LOW);
      digitalWrite(_in4, (rightVel < 0) ? HIGH : LOW);

      analogWrite(_enA, (uint8_t)abs(leftVel));
      analogWrite(_enB, (uint8_t)abs(rightVel));
    }

    void stop() {
      drive(0, 0);
    }

    void alignToAngle(uint8_t targetAngle) {
      int16_t offsetDeg = (int16_t)targetAngle - 90;
      if (abs(offsetDeg) <= 10) return;

      uint16_t turnMs = (uint16_t)round(45.0 + fabs((double)offsetDeg) * 4.3);
      int16_t  dir    = (offsetDeg > 0) ? 1 : -1;

      drive(-dir * TURN_SPD, dir * TURN_SPD);
      delay(turnMs);
      stop();
      delay(100);
    }

    void pivotTimed(bool turnLeft, uint16_t durationMs) {
      int16_t dir = turnLeft ? 1 : -1;
      drive(-dir * TURN_SPD, dir * TURN_SPD);
      delay(durationMs);
      stop();
      delay(100);
    }

    void backAndPivot(bool pivotLeft, uint16_t backMs, uint16_t turnMs) {
      drive(-TURN_SPD, -TURN_SPD);
      delay(backMs);
      stop();
      delay(90);
      pivotTimed(pivotLeft, turnMs);
    }
};

#endif