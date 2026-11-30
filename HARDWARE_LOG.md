# Hardware & Calibration Log

## 1. Empirical Turret `AO` Sensor Calibration (Candle Flame, Ambient Base = 1022)
| Tape-Measure Distance | Measured `Raw_AO` | Measured IR Drop (`ΔI`) | Code Threshold Role |
| :--- | :---: | :---: | :--- |
| Ambient (No Flame) | `1021 – 1022` | `0 – 2` | Noise floor |
| `50 – 55 cm` | `983 – 1012` | `10 – 39` | Max scent edge |
| `45 cm` | `917 – 971` | `51 – 105` | `DISTANT_DROP = 35` (Triggers homing) |
| `35 cm` | `853 – 978` | `44 – 169` | Mid-range glide |
| `15 – 25 cm` | `229 – 610` | `146 – 793` | `CLOSE_DROP = 95` (Stand-off confirm) |
| `5 – 12 cm` | `21 – 51` | `971 – 1001` | `INTENSE_DROP = 350` (Emergency stop) |

## 2. Hardware Revisions & Notes
- **2026-11-20:** Swapped `L298N enA` (`O1`) to Pin 6 and `in4` (`P1`) to Pin 10 for Timer0 PWM safety.
- **2026-11-20:** Replaced damaged micro servo (`MG90S`, stripped end-stop) with larger backup servo + software pulse clamp (`800–2200 µs`) and `detach()`.
- **2026-11-20:** Installed dual passive piezo buzzers (`Pin 2`, `Pin 11`) and alternating red strobe LEDs (`Pin 3`, `Pin A4`) on breadboard.
- **2026-11-23:** Verified `ESP32-CAM` (`OV3660`) live JPEG capture and standalone AP stream (`192.168.4.1`) via Arduino Uno CH340 programmer (`RES → GND`).
- **2026-11-30:** Confirmed brownout reboot symptom (`startupReady()` repeating every 4 s) occurs when 2x 18650 cells drain below `~7.0V`; recharge cells to `8.4V` before formal trials.
- **Pending:** Swap 3-pin `DO` bumper sensors for 4-pin `AO` modules (optional), tidy wires with zip ties, add front protective bumper + fire-truck outer shell (keeping all sensors unobstructed).
