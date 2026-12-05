# ABSR — Autonomous Border Surveillance Rover (`Team IRONCLAD`)

**An unmanned 4WD ground rover combining onboard AI vision, multi-sensor threat verification, a 6-DOF robotic arm, and offline `433 MHz` LoRa radio telemetry.**

> **Team IRONCLAD:** Deepanjan Mallick (Team Lead), Akshat Kumar, Muzammil Ahmed  
> **Project Guide:** Dr. Pavithra G | **Institution:** Dayananda Sagar College of Engineering (DSCE), Bengaluru

<p align="center">
  <img src="docs/rover_prototype.jpg" alt="ABSR Hardware Prototype" width="48%" />
  <img src="docs/dashboard_gps_map.png" alt="Live Autonomous GPS Waypoint Map UI" width="48%" />
</p>

---

## Why We Built ABSR

Monitoring remote borders, industrial perimeters, and hazardous zones comes with three major challenges:
1. **High False Alarms:** Standard security cameras frequently misfire on stray animals, shadows, wind-blown foliage, or flat decoys.
2. **No Internet in Remote Terrain:** Most robots stop working once they leave Wi-Fi or cellular coverage.
3. **Human Safety Risk:** Sending operators to inspect potential fires or unknown metallic objects puts personnel directly in harm's way.

**Our Solution:** Instead of relying on a single camera or internet access, ABSR verifies visual detections with **six onboard physical sensors** before raising an alarm, secures all alerts cryptographically, and streams status + compressed alert images directly to an **offline Ground Station over `433 MHz` LoRa radio**.

---

## How It Works

```text
  [1. PATROL]                 [2. DETECT & TRACK]          [3. VERIFY]                  [4. RESPOND OFF-GRID]
  Manual RC or       ───►     YOLOv8n Vision (Pi 4)  ───►  Ultrasonic, Sound,     ───►  Encrypt Snapshot Locally
  Autonomous GPS              + Auto Camera Gimbal         Flame & Metal Sensors        + Send Signed LoRa Alert
  Waypoints                   Tracks Moving Target         Filter Out False Alarms      & Photo to Ground Station
```

### Three Operating Modes
| Mode | How It Works | Ideal Use Case |
|---|---|---|
| **Manual RC + Robotic Arm** | Driven directly from a handheld FlySky transmitter with instant `<700 ms` signal-loss cutoff. | Close inspection, obstacle pickup, and gripper manipulation via the 6-DOF robotic arm. |
| **Autonomous GPS Patrol** | Operator clicks waypoints on the web map; rover steers by GPS + calibrated compass and avoids obstacles using ultrasonic sonar. | Unattended perimeter patrols, with automatic Return-to-Base (`RTB`) backtracking. |
| **Offline LoRa Command** | Controlled over `433 MHz` radio via a laptop + NodeMCU bridge with zero Wi-Fi or cellular connectivity. | Long-range remote missions receiving telemetry, GPS location, compressed threat photos, and remote commands (`PATROL`, `HOLD`, `STOP`, `RTB`, `SNAPSHOT`). |

---

## System Architecture

<p align="center">
  <img src="docs/circuit_diagram.jpg" alt="ABSR Complete System Circuit Diagram" width="95%" />
</p>

### Separating Real-Time Control from AI Compute

Running motor PWM loops and microsecond sonar timing directly on Linux causes timing jitter and unsafe delays. ABSR cleanly splits responsibilities across two onboard computers and a ground station:

| Subsystem | Hardware | Role |
|---|---|---|
| **Real-Time Controller** | `ESP32-WROOM-32` (`UNIFIED_ESP32/`) | Handles 4WD motor drive, RC signal capture & failsafe, ultrasonic sonar, GPS, compass heading, 6-DOF arm & camera gimbal control, environmental/threat sensors, status LCD, and `433 MHz` LoRa radio. |
| **Edge AI & Navigation** | `Raspberry Pi 4` (`absr_pi/`) | Runs lightweight `YOLOv8n` object detection (`320×320`), auto-aims the camera gimbal, performs multi-sensor threat scoring, computes GPS routes, encrypts captured evidence, and hosts the live tactical map UI (`:5000`). |
| **Offline Ground Station** | `NodeMCU ESP8266` + Laptop (`ground_station/`) | Receives authenticated `433 MHz` telemetry, reassembles compressed threat images, and sends signed override commands back to the rover (`:5001`). |

---

## Key Capabilities

### 1. Multi-Sensor Threat Escalation (Reducing False Alarms)
Vision is treated strictly as an early cue rather than final proof:
- **Clear (`Level 0`):** Routine patrol; stray animals without human/vehicle context are suppressed.
- **Watch (`Level 1`):** Persistent human/vehicle detections (`5+` frames) automatically pan/tilt the camera gimbal to keep the target centered while filtering out brief glare or background clutter.
- **Alert (`Level 2`):** Escalates only when camera detections are backed by close-range ultrasonic distance (`15–400 cm`) plus sound or movement (`< 45 cm`), rejecting flat decoys. Automatically stops autonomous wheels, saves an encrypted photo, and transmits a compressed alert image (`≤ 1.35 KB`) over LoRa.
- **Emergency (`Level 3`):** Immediate override on sustained flame detection or close-range metallic probe trigger, even in smoke or zero visibility.

### 2. Protected Autonomous Navigation
- **GPS + Compass Waypoint Steering:** Computes real-time bearing and distance between operator-defined waypoints and pivots around obstacles within `40 cm`.
- **GPS Spoof Protection:** Requires at least `3` satellites and rejects physically impossible teleport jumps (`> 12 m` at `> 6 m/s`), safely pausing patrol instead of following false coordinates.
- **Breadcrumb Return-to-Base:** Continuously records verified safe coordinates (`up to 200 points`) to backtrack autonomously on command.

### 3. Secure Communications & Tamper-Resistant Storage
- **Authenticated Radio Link:** Every LoRa command, telemetry update, and image packet is signed with `HMAC-SHA256` and tracked with strictly increasing sequence numbers to block spoofing and replay attacks.
- **Encrypted Evidence Vault:** Alert photos saved on the Raspberry Pi are encrypted with unique random nonces and linked through a tamper-evident `SHA-256` log chain.
- **Resilient Delivery & Key Safety:** Unsent alerts buffer in an offline outbox (`up to 100 entries`) during radio dropouts, and encryption keys can be wiped from memory in an emergency.

---

## Engineering Challenges Solved in Hardware Testing

1. **Stopping Radio Lockups from Motor Noise:** Electrical noise from high-current drive motors caused standard synchronous LoRa library calls to hang indefinitely. Replaced blocking calls with non-blocking radio transmission, automatic `450 ms` error recovery, and a `3 s` hardware watchdog timer.
2. **Preventing Power Brownouts & Memory Crashes:** High-torque robotic arm servos initially dipped system voltage during boot and Flash writes. Split the `14.8 V` battery into **three isolated DC rails** (`6 V` servos, `5 V` Pi 4, `5 V / 3.3 V` logic), staggered servo startup, and deferred non-volatile memory saves until wheels are stationary.
3. **Self-Healing Serial Link:** Added automatic `2.0 s` USB port re-detection on the Raspberry Pi so brief electrical transients never permanently disconnect the microcontroller link.
4. **Reliable Outdoor Compass Headings:** Built onboard magnetic hard/soft-iron calibration with persistent Flash storage and alignment offsets to counter frame interference.

---

## Repository Structure

```text
├── UNIFIED_ESP32/       # ESP32 real-time rover control firmware (Arduino / C++)
├── ground_station/      # ESP8266 433 MHz LoRa Ground Station transceiver firmware
├── absr_pi/             # Raspberry Pi 4 AI, fusion, navigation, encryption & Ground Station UI (Python)
│   ├── app.py           # Main dashboard server & system coordinator (:5000)
│   ├── vision.py        # YOLOv8n ONNX detector, tracking & thumbnail compression
│   ├── fusion.py        # Multi-sensor L0–L3 threat scoring & decoy filtering
│   ├── nav.py           # Waypoint patrol, obstacle avoidance, spoof guard & RTB
│   ├── security.py      # HMAC radio auth, anti-replay, encrypted vault & outbox
│   ├── ssdv.py          # Chunked alert photo streaming over 433 MHz LoRa
│   ├── ground_station.py# Offline laptop Ground Station web server (:5001)
│   └── web/             # React + Leaflet tactical map dashboard & HUD
└── docs/                # Prototype visuals, live map capture, wiring schematic & poster
```

---

## Quick Start & Technical Reference

<details>
<summary><b>Click to expand Setup Commands, Pin Mapping & 30-Trial Sensor Accuracy</b></summary>

### Flashing Firmware
- **Rover ESP32:** Open `UNIFIED_ESP32/UNIFIED_ESP32.ino` → Board **`ESP32 Dev Module`** → Upload.
- **Ground Station ESP8266:** Open `ground_station/ground_station.ino` → Board **`NodeMCU 1.0 (ESP-12E Module)`** → Upload (`115200` baud prints `READY`).

### Raspberry Pi 4 Setup
Copy `yolov8n.onnx` (`320×320`) to `~/absr/models/yolov8n.onnx`, then run:
```bash
cd ~/absr_pi
bash setup_pi.sh
sudo reboot
```
Start the dashboard (`http://<pi-ip>:5000`):
```bash
cd ~/absr_pi && python3 app.py
```

### Offline Laptop Ground Station
```bash
cd absr_pi
pip install flask pyserial
python ground_station.py    # open http://localhost:5001
```

### ESP32 Pinout Summary (`UNIFIED_ESP32.ino`)
| Subsystem | ESP32 Pins | Notes |
|---|---|---|
| Left & Right `BTS7960` Motor Drivers | `GPIO 25, 32` / `33, 15` | `5 kHz` PWM, `10 ms` slew ramp |
| FlySky `i-BUS` RC Receiver (`UART2`) | `GPIO 16 (RX)` | `115200` baud via `1 kΩ` resistor |
| `NEO-7M/6M` GPS (`UART1`) | `GPIO 17 (RX)` | `9600` baud NMEA |
| I2C (`PCA9685`, `QMC5883P`, `LCD`) | `GPIO 21 (SDA)`, `GPIO 22 (SCL)` | `100 kHz` with bus recovery |
| `SX1278` `433 MHz` LoRa (`VSPI`) | `18, 19, 23, NSS 5, RST 27, DIO0 26` | `3.3 V` supply, `SF 9`, `BW 125 kHz` |
| `DHT22` / Flame / Sound / Metal | `GPIO 4 / 34 / 35 / 39` | Digital + ADC1 sensor inputs |
| `HC-SR04` Ultrasonic | `TRIG 13`, `ECHO 14` | `3.3 V` resistor divider on `ECHO` |

### Ground Station NodeMCU (`ground_station.ino`)
| `SX1278` Pin | `VCC (3.3 V)` | `GND` | `SCK` | `MISO` | `MOSI` | `NSS` | `RST` | `DIO0` |
|---|---|---|---|---|---|---|---|---|
| **NodeMCU Pin** | `3V3` | `GND` | `D5` | `D6` | `D7` | `D8` | `D1` | `D2` |

### Verified 30-Trial Bench Sensor Accuracy
| Sensor | Accuracy |
|---|---|
| `NEO-6M/7M` GPS | **98%** |
| `DHT22` Temp/Humidity | **97%** |
| Flame IR | **96%** |
| `HC-SR04` Ultrasonic | **94%** |
| Inductive Metal Probe | **91%** |
| Peak Acoustic Sensor | **89%** |

</details>

---

## Future Roadmap
- **3D LiDAR SLAM:** GPS-denied indoor/tunnel mapping and dynamic path planning.
- **SO-101 Precision Robotic Arm + Thermal/IR:** Compliant manipulation and night-vision capability.
- **Custom KiCad PCB & STM32 / FreeRTOS Port:** Replacing jumper harnesses with a 4-layer carrier board and bare-metal RTOS task/DMA drivers.

<details>
<summary>PROTATVA’26 Final Exhibition A3 Poster Preview</summary>
<br/>
<p align="center">
  <img src="docs/poster_preview.jpg" alt="PROTATVA-26 ABSR A3 Poster" width="90%" />
</p>
</details>
