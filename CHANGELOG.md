# Software Changelog

All code updates follow Conventional Commits (`feat:`, `fix:`, `refactor:`, `docs:`).

## [v6.0-OOP-AO] - 2026-11-30
### Added
- Refactored monolithic firmware into 5 modular C++ OOP tabs (`CoreTypes.h`, `MotionController.h`, `SensorFusion.h`, `AlarmSystem.h`, `FireRobot.ino`).
- Implemented `HardwareModule` abstract base class (Inheritance/Polymorphism) and `O(1)` `ReadingQueue<3>` circular FIFO queue for sensor noise filtering.
- Replaced 5 repetitive motor functions with unified signed differential `drive(leftVel, rightVel)` and `<math.h>` proportional turn kinematics (`round()`, `fabs()`).
- Implemented non-blocking Finite State Machine (`STATE_SENTRY_SCAN`, `STATE_HOMING_GLIDE`, `STATE_OBSTACLE_BYPASS`, `STATE_VERIFY_AND_ALARM`).
- Added 2-tier severity alerts (`yellowAlertChirp` + `updateYellowStrobe` during homing; `redAlertSiren` upon confirmation).
- Switched ultrasonic math from software float (`dur * 0.034 / 2.0`) to fast integer division (`dur / 58`).

### Removed
- Removed all 3 faulty/bent 3-pin binary `DO` bumper sensors (`A0–A2`) from Mode 1 sensing to eliminate false positives; relies strictly on continuous 4-pin `AO` (`A3`).
- Removed inactive Mode 2 AI placeholders from the `main` (Mode 1) branch per validator feedback.

### Fixed
- Lowered startup baseline clamp from `< 980` to `< 650` and moved calibration prior to servo detach to prevent false IR drops under battery load.
- Updated `ReadingQueue::clear()` to true empty reset (`_count = 0`) to eliminate startup averaging lag.

## [v5.0-Baseline] - 2026-11-23
- Implemented Idle Fire-Radar Sentry sweep (`35°–145°`) with zero-heat servo `detach()`.
- Calibrated empirical candle thresholds (`Ambient ≈ 1022`, `45 cm → ΔI 51–105`, `15–25 cm → ΔI 146–793`).
- Resolved `<Servo.h>` Timer1 PWM conflict by relocating `enA` to Pin 6 and `in4` to Pin 10.
- Fixed cold-obstacle bypass order and added `consecutiveRejects >= 2` anti-loop escape.
