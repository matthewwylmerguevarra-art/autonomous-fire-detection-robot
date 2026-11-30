# Autonomous Mobile Indoor Fire Alarm Robot

**Research Title:** *Reducing False Alarms in Mobile Fire Detection: A Comparative Study of Flame Sensors With and Without AI Vision in Indoor Micro-Environments*  
**Institution:** Tondo High School – Senior High School Department (Grade 12 STEM)

---

## 1. Software Architecture (Modular Embedded C++ OOP)
To eliminate monolithic code and improve determinism on the 8-bit ATmega328P microcontroller (`2 KB` SRAM), the Mode 1 firmware is separated into 5 decoupled files using **Encapsulation**, **Inheritance**, **Polymorphism**, **Templates**, and a **Non-Blocking Finite State Machine (FSM)**:

| File | Role & CS Concepts Used |
| :--- | :--- |
| `CoreTypes.h` | Abstract base class `HardwareModule` (`virtual void begin() = 0`), `FireReading` struct, and an `O(1)` template Circular FIFO Queue (`ReadingQueue<CAPACITY>`) for software noise filtering. |
| `MotionController.h` | Inherits `HardwareModule`. Unified signed differential `drive(leftVel, rightVel)` (`[-255, +255]`) and `<math.h>` proportional turn kinematics (`round()`, `fabs()`). |
| `SensorFusion.h` | Inherits `HardwareModule`. Encapsulates HC-SR04 integer rangefinding (`dur / 58`), zero-heat Servo power gating (`800–2200 µs` + `detach()`), and ambient-zeroed continuous `AO` IR drop fusion (`ΔI = Baseline − Raw_AO`). |
| `AlarmSystem.h` | Inherits `HardwareModule`. Implements 2-tier severity alerts (**Yellow Alert** homing chirp + non-blocking strobe; **Red Alert** dual-buzzer Wail + Yelp siren) via Direct AVR Port Registers (`PORTD` / `PORTB`). |
| `FireRobot.ino` | Main controller running a continuous 4-state Finite State Machine (`STATE_SENTRY_SCAN`, `STATE_HOMING_GLIDE`, `STATE_OBSTACLE_BYPASS`, `STATE_VERIFY_AND_ALARM`). |

---

## 2. Hardware Pinout (ATmega328P Timer-Safe)
| Arduino Pin | Connected Hardware | Notes |
| :--- | :--- | :--- |
| `Pin 6` (`enA`), `Pin 5` (`enB`) | L298N Left & Right PWM Speed | Kept on Timer0 so `<Servo.h>` (Timer1) never breaks wheel PWM |
| `Pins 9, 8, 7, 10` | L298N Direction (`in1`–`in4`) | Digital `HIGH`/`LOW` only |
| `Pin 4` | Turret Servo (Backup) | Sweeps `35°–145°`; detached (`0 mA`) whenever wheels drive |
| `Pin 12` / `Pin 13` | HC-SR04 Ultrasonic `Trig` / `Echo` | `35 ms` timeout; `26 cm` stand-off safety stop |
| `Pin A3` | Turret 4-Pin `AO` Flame Sensor | Continuous 10-bit IR radiance (`0–1023`), replaces noisy binary `DO` |
| `Pin 2` / `Pin 11` | Dual Passive Piezo Buzzers | Direct port writes (`PD2` & `PB3`) for simultaneous unison output |
| `Pin 3` / `Pin A4` | Dual Red Strobe LEDs | Alternating emergency lightbar |
| `Pin A5` | ESP32-CAM (`IO13`) | Reserved for Mode 2 on-device AI Vision Gatekeeper (`mode-2-ai-vision` branch) |

---

## 3. Technical Glossary (For Documentation & Defense Team)
- **Encapsulation:** Hiding raw pin variables (`private`) inside C++ classes and exposing safe action methods (`public`) so changes in one module cannot break another.
- **Inheritance & Polymorphism:** `MotionController`, `SensorFusion`, and `AlarmSystem` all inherit from `HardwareModule`, allowing `setup()` to initialize every subsystem uniformly via a base-class pointer array (`modules[i]->begin()`).
- **Circular FIFO Queue (`ReadingQueue<3>`):** A fixed-size First-In-First-Out buffer maintaining a running sum in `O(1)` time to filter out single-frame sensor spikes without wasting SRAM.
- **Direct Port Manipulation (`PORTD` / `PORTB`):** Toggling ATmega328P hardware pin registers directly in 2 CPU clock cycles (`0.125 µs`) to drive two buzzers simultaneously without `tone()`'s single-pin limit.
- **Finite State Machine (FSM):** Organizes the robot into 4 clean modes (`switch (currentState)`) rather than deeply nested `if-else` chains.
- **Inverse-Square IR Fusion:** Combines continuous analog IR drop (`ΔI`) with ultrasonic distance (`cm`)—requiring weak IR (`ΔI ≥ 35`) to home from `45–55 cm`, and strong IR (`ΔI ≥ 95`) to confirm at `≤ 26 cm`.
