#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include "CoreTypes.h"
#include <Servo.h>

class SensorFusion : public HardwareModule {
  private:
    const uint8_t _trigPin, _echoPin, _servoPin, _irTurretAO;
    const uint8_t _scanAngles[5] = { 35, 60, 90, 120, 145 };

    int16_t _ambientBase;
    uint8_t _currentAngle;
    Servo   _servo;

    ReadingQueue<3> _irQueue;
    ReadingQueue<3> _distQueue;

  public:
    static const uint8_t STOP_DIST_CM = 26;
    static const int16_t DISTANT_DROP = 35;
    static const int16_t CLOSE_DROP   = 95;
    static const int16_t INTENSE_DROP = 350;

    SensorFusion(uint8_t trig, uint8_t echo, uint8_t servoPin, uint8_t irAO)
      : _trigPin(trig), _echoPin(echo), _servoPin(servoPin), _irTurretAO(irAO),
        _ambientBase(1022), _currentAngle(90) {}

    void begin() override {
      pinMode(_trigPin, OUTPUT);
      pinMode(_echoPin, INPUT);
      pinMode(_irTurretAO, INPUT);

      attachServoSafe();
      _servo.write(90);
      _currentAngle = 90;
      delay(800);

      int32_t sum = 0;
      for (uint8_t i = 0; i < 10; i++) {
        sum += analogRead(_irTurretAO);
        delay(20);
      }
      _ambientBase = (int16_t)(sum / 10);
      if (_ambientBase < 650) _ambientBase = 1022;

      detachServoSafe();
      clearQueues();
    }

    void attachServoSafe() {
      if (!_servo.attached()) _servo.attach(_servoPin, 800, 2200);
    }

    void detachServoSafe() {
      if (_servo.attached()) _servo.detach();
      digitalWrite(_servoPin, LOW);
    }

    void moveServoSmooth(uint8_t targetAngle) {
      targetAngle = constrain(targetAngle, 35, 145);
      while (_currentAngle != targetAngle) {
        _currentAngle = (_currentAngle < targetAngle)
                        ? min((uint8_t)(_currentAngle + 5), targetAngle)
                        : max((uint8_t)(_currentAngle - 5), targetAngle);
        _servo.write(_currentAngle);
        delay(15);
      }
      delay(150);
    }

    void centerAndDetach() {
      moveServoSmooth(90);
      delay(180);
      detachServoSafe();
    }

    int16_t sampleDistanceRaw() {
      digitalWrite(_trigPin, LOW);
      delayMicroseconds(2);
      digitalWrite(_trigPin, HIGH);
      delayMicroseconds(10);
      digitalWrite(_trigPin, LOW);

      uint32_t dur = pulseIn(_echoPin, HIGH, 35000UL);
      return (dur == 0) ? 200 : (int16_t)(dur / 58UL);
    }

    int16_t sampleFilteredDistance() {
      _distQueue.push(sampleDistanceRaw());
      return _distQueue.average();
    }

    int16_t sampleIrDropRaw() {
      int16_t drop = _ambientBase - analogRead(_irTurretAO);
      return (drop > 0) ? drop : 0;
    }

    int16_t sampleFilteredIrDrop() {
      _irQueue.push(sampleIrDropRaw());
      delayMicroseconds(400);
      _irQueue.push(sampleIrDropRaw());
      return _irQueue.average();
    }

    void clearQueues() {
      _irQueue.clear();
      _distQueue.clear();
    }

    uint8_t getScanAngle(uint8_t idx) const {
      return _scanAngles[constrain(idx, 0, 4)];
    }

    FireReading checkCurrentAngle() {
      _irQueue.clear();
      int16_t drop = sampleFilteredIrDrop();
      return { drop >= DISTANT_DROP, drop, _currentAngle };
    }

    FireReading sweepForPeakFire() {
      FireReading best = { false, 0, 90 };
      attachServoSafe();
      for (uint8_t i = 0; i < 5; i++) {
        moveServoSmooth(_scanAngles[i]);
        _irQueue.clear();
        int16_t val = sampleFilteredIrDrop();
        if (val > best.strength) {
          best.strength = val;
          best.angle    = _scanAngles[i];
        }
      }
      centerAndDetach();
      best.detected = (best.strength >= (DISTANT_DROP - 10));
      return best;
    }

    bool scanLeftClearer() {
      int16_t d[5];
      attachServoSafe();
      for (uint8_t i = 0; i < 5; i++) {
        moveServoSmooth(_scanAngles[i]);
        d[i] = sampleDistanceRaw();
      }
      centerAndDetach();
      return (d[3] + d[4]) >= (d[0] + d[1]);
    }
};

#endif