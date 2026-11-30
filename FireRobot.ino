#include "MotionController.h"
#include "SensorFusion.h"
#include "AlarmSystem.h"

enum RobotState : uint8_t {
  STATE_SENTRY_SCAN,
  STATE_HOMING_GLIDE,
  STATE_OBSTACLE_BYPASS,
  STATE_VERIFY_AND_ALARM
};

MotionController motors(6, 9, 8, 7, 10, 5);
SensorFusion     sensors(12, 13, 4, A3);
AlarmSystem      alarm(2, 11, 3, A4);

HardwareModule* modules[3] = { &motors, &sensors, &alarm };

RobotState currentState       = STATE_SENTRY_SCAN;
uint8_t    sweepIndex         = 2;
int8_t     sweepDir           = 1;
uint8_t    idleSweeps         = 0;
uint8_t    consecutiveRejects = 0;
uint32_t   homingStartMs      = 0;
uint32_t   lastSignalSeenMs   = 0;
uint32_t   lastSampleMs       = 0;

void runSentryScan();
void runHomingGlide();
void runObstacleBypass();
void runVerifyAndAlarm();

void setup() {
  Serial.begin(9600);
  for (uint8_t i = 0; i < 3; i++) {
    modules[i]->begin();
  }
  alarm.startupReady();
  delay(1000);
}

void loop() {
  switch (currentState) {
    case STATE_SENTRY_SCAN:      runSentryScan();      break;
    case STATE_HOMING_GLIDE:     runHomingGlide();     break;
    case STATE_OBSTACLE_BYPASS:  runObstacleBypass();  break;
    case STATE_VERIFY_AND_ALARM: runVerifyAndAlarm();  break;
  }
}

void runSentryScan() {
  motors.stop();
  sensors.attachServoSafe();
  sensors.moveServoSmooth(sensors.getScanAngle(sweepIndex));

  FireReading reading = sensors.checkCurrentAngle();
  if (reading.detected) {
    sensors.centerAndDetach();
    alarm.yellowAlertChirp();
    motors.alignToAngle(reading.angle);

    sensors.clearQueues();
    homingStartMs    = millis();
    lastSignalSeenMs = millis();
    lastSampleMs     = 0;
    sweepIndex       = 2;
    idleSweeps       = 0;
    currentState     = STATE_HOMING_GLIDE;
    return;
  }

  sweepIndex += sweepDir;
  if (sweepIndex >= 4)      { sweepIndex = 4; sweepDir = -1; idleSweeps++; }
  else if (sweepIndex <= 0) { sweepIndex = 0; sweepDir =  1; idleSweeps++; }

  if (idleSweeps >= 2) {
    idleSweeps         = 0;
    consecutiveRejects = 0;
    sensors.centerAndDetach();
    motors.pivotTimed(false, 260);
    delay(150);
  }
}

void runHomingGlide() {
  alarm.updateYellowStrobe();

  uint32_t now = millis();
  if (now - lastSampleMs < 35) return;
  lastSampleMs = now;

  int16_t d  = sensors.sampleFilteredDistance();
  int16_t dI = sensors.sampleFilteredIrDrop();

  if (d <= (SensorFusion::STOP_DIST_CM + 4) && dI < SensorFusion::DISTANT_DROP) {
    motors.stop();
    alarm.silence();
    currentState = STATE_OBSTACLE_BYPASS;
    return;
  }

  if (dI >= SensorFusion::INTENSE_DROP ||
     (d <= SensorFusion::STOP_DIST_CM && dI >= SensorFusion::DISTANT_DROP) ||
     (now - homingStartMs >= 2800UL)) {
    motors.stop();
    alarm.silence();
    delay(100);
    currentState = STATE_VERIFY_AND_ALARM;
    return;
  }

  if (dI >= (SensorFusion::DISTANT_DROP - 10)) {
    lastSignalSeenMs = now;
    motors.drive(MotionController::CAUTION_SPD, MotionController::CAUTION_SPD);
  } else if (now - lastSignalSeenMs > 320UL) {
    motors.stop();
    FireReading peak = sensors.sweepForPeakFire();
    if (peak.detected) {
      motors.alignToAngle(peak.angle);
      lastSignalSeenMs = millis();
      sensors.clearQueues();
    } else {
      alarm.silence();
      currentState = STATE_VERIFY_AND_ALARM;
    }
  }
}

void runObstacleBypass() {
  motors.stop();
  motors.drive(-MotionController::TURN_SPD, -MotionController::TURN_SPD);
  delay(300);
  motors.stop();
  delay(100);

  bool goLeft = sensors.scanLeftClearer();
  motors.pivotTimed(goLeft, 340);
  motors.drive(MotionController::CRUISE_SPD, MotionController::CRUISE_SPD);
  delay(340);
  motors.stop();

  currentState = STATE_SENTRY_SCAN;
}

void runVerifyAndAlarm() {
  motors.stop();
  sensors.clearQueues();

  int16_t maxCloseDrop = sensors.sampleFilteredIrDrop();
  if (maxCloseDrop < SensorFusion::CLOSE_DROP) {
    FireReading peak = sensors.sweepForPeakFire();
    if (peak.strength > maxCloseDrop) maxCloseDrop = peak.strength;
  }

  if (maxCloseDrop >= SensorFusion::CLOSE_DROP) {
    consecutiveRejects = 0;
    alarm.redAlertSiren();
  } else {
    alarm.rejectTone();
    if (++consecutiveRejects >= 2) {
      consecutiveRejects = 0;
      motors.backAndPivot(false, 280, 320);
    }
  }

  currentState = STATE_SENTRY_SCAN;
}