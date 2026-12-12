# JOYCON TESTER 3000

A comprehensive, hardware-accelerated Nintendo Switch homebrew diagnostic utility for testing Joy-Con controllers, Pro Controllers, analog sticks, HD Rumble, 6-axis motion sensors, NFC/Amiibo readers, and touchscreen digitizers.

<p align="center">
  <img src="screenshots/preview.png" alt="JOYCON TESTER 3000 Main Preview" width="100%">
</p>

<table>
  <tr>
    <td align="center"><img src="screenshots/preview1.png" alt="Preview 1"></td>
    <td align="center"><img src="screenshots/preview2.png" alt="Preview 2"></td>
    <td align="center"><img src="screenshots/preview3.png" alt="Preview 3"></td>
  </tr>
</table>

## Features

- **Controller & SPI Telemetry:** Automatically detects Handheld mode, Wireless Dual Joy-Con (single slot or split pair), Single Joy-Con (L/R), and Pro Controllers. Reads factory SPI shell colors (with hex display), battery percentage, charging status, and live HID polling rate (`Hz`).
- **Button & Chattering Diagnostics:** Visual button press feedback with dynamic glow effects and an input history log that flags switch bounce / double-triggers (`< 40ms`) as `CHATTER`.
- **Analog Stick Analysis:**
  - **36-Sector Circularity Test:** Measures outer gate circularity error (`< 12%` = Good) with a live radial trace.
  - **Resting Drift & Jitter Detection:** Detects static resting offset and phantom micro-jitter after `0.85s` motionless rest, recommending an optimal deadzone percentage.
  - **Snap-Back & Return Timing:** Measures spring return speed (`ms`) from edge to center (`< 85ms` healthy), tracks spread consistency across flicks, and detects stuck/stalled sticks (`> 500ms`).
- **HD Rumble Testing:** Includes 5 test modes (`OFF`, `Manual ZL/ZR`, `Auto Left 160Hz`, `Auto Right 320Hz`, and `Auto Dual Sweep 90Hz–370Hz`) with real-time amplitude bars.
- **NFC / Amiibo Reader:** Scan NFC tags directly on Joy-Con (R) or Pro Controller and inspect tag UIDs.
- **6-Axis Motion (Gyro & Accelerometer):** Real-time tilt horizon and angular velocity visualizer, supporting independent dual-sensor readouts in Wireless Dual Joy-Con mode.
- **Touchscreen Digitizer:** Multi-touch screen accuracy overlay across the `1280x720` display.
- **Custom Asset Hot-Swapping:** Override built-in PNG sprites or `font.ttf` by placing custom files in `sdmc:/switch/JoyConTester3000/assets/` without recompiling.

## Installation

1. Download `JoyConTester3000-v1.0.0.zip` from the [Releases](../../releases) page.
2. Extract the archive to the root of your Nintendo Switch SD card so the file is located at:
   ```text
   sdmc:/switch/JoyConTester3000/JoyConTester3000.nro
   ```
3. Launch **JOYCON TESTER 3000** from the Homebrew Menu (Album or Title Override).

## Controls & Shortcuts

All shortcuts require a brief hold to prevent accidental triggers during button testing:

| Shortcut | Action |
| :--- | :--- |
| **Hold `-` (0.8s)** | Reset analog stick & chattering statistics |
| **Hold `+` (0.8s)** | Cycle HD Rumble test modes |
| **Hold `L3 + R3` (0.8s)** | Toggle NFC / Amiibo scan (or tap the on-screen `[NFC]` box) |
| **Hold `L + R` (0.8s)** | Open / close the in-app User & Diagnostic Guide (`SL + SR` in Single Joy-Con mode) |
| **Hold `+` & `-` (1.2s)** | Exit to Homebrew Menu |
| **Hold `SL + SR + Stick` (1.2s)** | Exit to Homebrew Menu (Single Joy-Con mode) |

## Building from Source

Requires [devkitPro](https://devkitpro.org/) with `switch-dev`, `switch-sdl2`, `switch-sdl2_image`, and `switch-sdl2_ttf` installed:

```bash
make
```

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
