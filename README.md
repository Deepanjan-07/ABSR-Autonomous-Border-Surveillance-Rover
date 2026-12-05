# ABSR — Autonomous Border Surveillance Rover (`Team IRONCLAD`)

**Dual-Compute Embedded Surveillance, Multi-Sensor Threat Verification, Offline `433 MHz` LoRa Telemetry & 6-DOF Robotic Intervention**

> **Team IRONCLAD:** Deepanjan Mallick (Team Lead), Akshat Kumar, Muzammil Ahmed  
> **Project Guide:** Dr. Pavithra G | **Department / Institution:** Dayananda Sagar College of Engineering (DSCE), Bengaluru

<p align="center">
  <img src="docs/rover_prototype.jpg" alt="ABSR Hardware Prototype" width="48%" />
  <img src="docs/dashboard_gps_map.png" alt="Live Autonomous GPS Waypoint Map UI" width="48%" />
</p>

---

## What is ABSR?

### The Problem
Border perimeters, industrial depots, and remote sites are difficult to monitor reliably:
- **Camera-only systems** trigger frequent false alarms on stray animals, shadows, swaying foliage, and flat decoys.
- **Wi-Fi / cellular-dependent robots** lose telemetry and control outside network coverage or during RF disruption.
- **Manual inspection** exposes human personnel to unknown hazards such as fire, metallic devices/IEDs, or low-visibility blind spots.

### The Solution
**ABSR (Autonomous Border Surveillance Rover)** is an unmanned 4-wheel-drive ground surveillance rover equipped with **on-device AI vision**, **multi-sensor threat verification**, a **6-DOF robotic manipulator arm**, and an **infrastructure-free `433 MHz` LoRa command link**.

Rather than trusting a single camera feed, ABSR uses vision as an early cue and **physically verifies targets** using ultrasonic ranging, acoustic spikes, flame IR, and inductive metal sensing before raising an alert, locking encrypted evidence, and streaming telemetry + compressed snapshots to an offline ground station.

---

## How the Whole System Works

```text
  [1. PATROL]                    [2. DETECT & TRACK]              [3. VERIFY (FUSION)]           [4. RESPOND OFF-GRID]
  Manual RC (FlySky)    ───►     YOLOv8n ONNX (Pi 4)     ───►     6-Sensor Check (ESP32)  ───►   Encrypt Snapshot (.enc Vault)
  or Autonomous GPS              + Auto Pan-Tilt Camera           Ultrasonic + Sound +           + HMAC Signed 433 MHz LoRa
  Waypoints + Compass            (CH 7/8 Slew-to-Cue)             Flame + Inductive Metal        + SSDV Photo → Ground Station
```

### Three Ways to Operate ABSR
| Mode | How It Is Used | What Happens on the Rover |
|---|---|---|
| **1. Manual RC + Arm** | Driven live via `FlySky FS-i6 / FS-iA6B` handheld transmitter | Operator controls 4WD motors (`Ch1–Ch4`), `6-DOF` robotic arm + gripper (`PCA9685`), and emergency cutoff (`<700 ms` signal-loss failsafe) |
| **2. Autonomous GPS Patrol** | Click waypoints (`WP-01..WP-05`) on the Pi dashboard map (`:5000`) | Rover navigates compass + GPS routes autonomously, avoids obstacles (`< 40 cm` sonar), tracks visual cues, and can backtrack along breadcrumbs (`RTB`) |
| **3. Offline LoRa Ground Station** | Controlled over `433 MHz` radio (`NodeMCU ESP8266` + Laptop `:5001`) | Works with **zero Wi-Fi or cellular towers**; receives authenticated telemetry, GPS coordinates, compressed threat photos (`SSDV`), and sends signed `PATROL` / `HOLD` / `STOP` / `RTB` / `SNAPSHOT` commands |

---

## Repository Structure

```text
├── UNIFIED_ESP32/
│   └── UNIFIED_ESP32.ino        # Real-time ESP32-WROOM-32 firmware (motors, i-BUS RC, sonar, GPS, compass, PCA9685, SX1278 LoRa, WDT)
├── ground_station/
│   └── ground_station.ino       # NodeMCU ESP8266 433 MHz LoRa USB bridge for offline laptop command center
├── absr_pi/                     # Raspberry Pi 4 edge-AI & Laptop Ground Station Python stack
│   ├── app.py                   # Main Pi orchestrator, Flask API & MJPEG/telemetry server (:5000)
│   ├── vision.py                # OpenCV DNN YOLOv8n ONNX detector + target tracking + SSDV JPEG cropper
│   ├── fusion.py                # Range-gated L1 WATCH / L2 ALERT / L3 FIRE & METAL multi-sensor threat fusion
│   ├── nav.py                   # Haversine GPS waypoint navigation, spoof/jump velocity gate & breadcrumb RTB
│   ├── arm.py                   # Smooth PCA9685 6-DOF arm & pan-tilt servo controller (I2C / ESP32 serial)
│   ├── link.py                  # Auto-reconnecting USB serial bridge to ESP32 (2.0 s hotplug recovery)
│   ├── security.py              # HMAC-SHA256 frame auth, anti-replay, Encrypt-then-MAC vault, outbox & zeroization
│   ├── ssdv.py                  # Base64 chunked threat photo streaming & integrity reassembly over 433 MHz LoRa
│   ├── ground_station.py        # Offline laptop Ground Station server (:5001) & signed command dispatcher
│   ├── config.py                # Tunable pins, fusion weights, GPS sanity thresholds, LoRa & vault settings
│   ├── setup_pi.sh              # One-command Raspberry Pi dependency & systemd service setup
│   └── web/                     # Prebuilt React + Leaflet tactical UI & HUD overlay
└── docs/                        # Hardware prototype photo, live GPS map crop, full wiring diagram & A3 poster preview
```

---

## System Circuit & Dual-Compute Architecture

**ABSR** separates **deterministic real-time motor/safety control** on an **ESP32-WROOM-32** from **edge AI vision and navigation** on a **Raspberry Pi 4**. Running OpenCV neural inference directly alongside microsecond ultrasonic echoes and PWM motor loops on Linux risks jitter, brownouts, and delayed emergency stops — splitting those roles keeps locomotion and failsafes strictly real-time while dedicating the Pi 4 to vision, fusion, cryptography, and mapping.

<p align="center">
  <img src="docs/circuit_diagram.jpg" alt="ABSR Complete System Circuit Diagram" width="95%" />
</p>

### Dual-Compute Responsibility Split

| Node | Hardware | Core Responsibilities |
|---|---|---|
| **Real-Time Controller** | `ESP32-WROOM-32` (`UNIFIED_ESP32/`) | Dual `BTS7960` (`43 A`) 4WD slew-ramped locomotion (`5 kHz` LEDC PWM), FlySky `i-BUS` decode (`115200` baud UART2, `<700 ms` failsafe), `PCA9685` 16-ch 6-DOF arm + pan-tilt + sonar sweep (`I2C`), `QMC5883P` calibrated compass (`25 Hz`), non-blocking `HC-SR04` ISR sonar, `NEO-7M/6M` GPS (`UART1`), `DHT22`, Flame/Sound/Metal ADCs, `16×2` I2C LCD, non-blocking `SX1278` LoRa TX/RX, Flash `NVS` pose & compass calibration persistence, `3 s` Task Watchdog |
| **Edge AI Companion** | `Raspberry Pi 4` (`absr_pi/`) | OpenCV DNN `YOLOv8n ONNX` (`320×320`), range-gated `L1 WATCH / L2 ALERT / L3 FIRE` fusion (`fusion.py`), `CH 7/8` camera slew-to-cue tracking, Haversine GPS waypoint navigation & spoof-jump gate (`nav.py`), SSDV compressed alert photo chunking (`ssdv.py`), encrypted at-rest evidence vault (`security.py`), React + Leaflet tactical dashboard (`:5000`) |
| **Offline Ground Station** | `NodeMCU ESP8266` + Laptop (`ground_station/`) | `433 MHz` `SX1278` wireless transceiver (`ground_station.ino`), HMAC verification, SSDV JPEG reassembly, signed remote command dispatch (`PATROL` / `HOLD` / `STOP` / `RTB` / `SNAPSHOT`), offline dashboard (`:5001`) |

### Isolated 3-Rail Power Distribution (`14.8 V` 4S Li-ion PDU)
- **`XL4016` Buck (`6.0 V, ≥8 A`):** Dedicated strictly to `PCA9685` V+ and the 6-DOF robotic arm / turret servos (`40 ms` staggered boot soft-start).
- **`5 V` Pi Buck (`≥5 A`):** Isolated Raspberry Pi 4 edge-AI rail.
- **`5 V` Logic Buck (`≥3 A`):** Clean logic rail for ESP32, `FS-iA6B` RC receiver, `HC-SR04`, LCD, and sensors (`3.3 V` fed strictly to `SX1278` LoRa, `QMC5883P`, `DHT22`).

---

## Multi-Sensor Threat Escalation & Autonomous GPS Patrol

### 1. Range-Gated Threat Fusion (`fusion.py`)
- **Level 0 (`CLEAR`):** Nominal sector patrol; stray animal detections without person/vehicle presence are suppressed (`ANIMAL_PENALTY`).
- **Level 1 (`WATCH`):** `5+` consecutive frames (`PERSIST_FRAMES = 5`) of a `person` or `vehicle` slews the `CH 7/8` camera gimbal onto the target (`cx, cy`) while filtering flat decoys/out-of-range noise.
- **Level 2 (`ALERT`):** Visual target corroborated by `HC-SR04` (`15–400 cm`) + acoustic peak / motion / close proximity (`< 45 cm`). Immediately halts autonomous wheel drive, encrypts a full-res snapshot into the Pi vault, and streams a tightly cropped **SSDV alert photo (`≤ 1.35 KB`)** + GPS coordinates over `433 MHz` LoRa.
- **Level 3 (`CRITICAL / FIRE`):** Hardware flame trigger (`FLAME_HITS_REQUIRED = 3`) or inductive metallic detection override.

### 2. Autonomous GPS Waypoint Navigation (`nav.py` + Dashboard GIS Map)
In `AUTO` mode (`SwC` middle + `Start Patrol`), the rover navigates operator-saved waypoints (`WP-01..WP-05`) on the dashboard OpenStreetMap/Offline Grid interface:
- Computes great-circle **Haversine distance** and true **target bearing** (`0–360°`).
- Steers using the hard/soft-iron calibrated **`QMC5883P` compass** (`KP` proportional heading controller) and avoids obstacles `< 40 cm` using the scanning `HC-SR04` sonar.
- **GPS Spoof & Jump Sanity Gate:** Requires `≥ 3` satellites and rejects impossible coordinate jumps (`> 12.0 m` at `> 6.0 m/s` within `< 4.0 s`), holding the rover safely rather than accepting spoofed GPS injection.
- **Breadcrumb Return-to-Base (`RTB`):** Logs verified coordinates (`≤ 200` breadcrumbs) to autonomously backtrack on command.

---

## Data & RF Security Architecture (`security.py` & `ssdv.py`)

- **Authenticated LoRa Frames (`HMAC-SHA256`):** Shared `LORA_PSK` signs every telemetry frame (`A,<seq>,...|hmac8`), command (`C,<seq>,<CMD>|hmac8`), and SSDV image chunk (`I,...|tag6`), verified with `hmac.compare_digest()`. `STRICT_LORA_AUTH = True` blocks unsigned/spoofed packets.
- **Anti-Replay Protection (`_ReplayTracker`):** Enforces strictly monotonic command sequence counters (`seq > last_cmd_seq`) to reject recorded RF replays.
- **At-Rest Encrypted Photo Vault (`SecureVault`):** Alert JPEGs are encrypted as `.enc` blobs using **SHA-256-CTR** (`12-byte` `os.urandom` nonce per file) + **16-byte HMAC-SHA256 (`Encrypt-then-MAC`)** with domain-separated keys held strictly in RAM.
- **Tamper-Evident Evidence Chain:** `evidence_chain.jsonl` links every saved snapshot hash to the previous entry (`GENESIS → sha256(prev | file | img_sha256 | ts)`).
- **Emergency Key Zeroization & Black-Box Outbox:** `tamper_zeroize` wipes encryption keys from RAM on capture risk; `OutboxQueue` (`blackbox_outbox.json`) persists up to `100` signed alerts when LoRa is degraded and burst-syncs once connectivity returns.

---

## Hardware Wiring Quick Reference

### Unified Rover ESP32 (`UNIFIED_ESP32/UNIFIED_ESP32.ino`)

| Subsystem | ESP32 GPIO | Protocol / Notes |
|---|---|---|
| Left `BTS7960` (`RPWM` / `LPWM`) | `GPIO 25` / `GPIO 32` | `5 kHz` 8-bit LEDC PWM (`10 ms` slew ramp, `R_EN/L_EN → 5 V`) |
| Right `BTS7960` (`RPWM` / `LPWM`) | `GPIO 33` / `GPIO 15` | `5 kHz` 8-bit LEDC PWM (`10 ms` slew ramp, `R_EN/L_EN → 5 V`) |
| FlySky `FS-iA6B` (`i-BUS`) | `GPIO 16` (`UART2 RX`) | `115200` baud via `1 kΩ` series resistor (`512 B` RX buffer) |
| `NEO-7M/6M` GPS (`TX`) | `GPIO 17` (`UART1 RX`) | `9600` baud NMEA (`TinyGPSPlus`, `512 B` RX buffer) |
| I2C Bus (`PCA9685`, `QMC5883P`, `LCD`) | `GPIO 21` (`SDA`) / `GPIO 22` (`SCL`) | `100 kHz`, `12 ms` timeout, 9-clock bus recovery |
| `SX1278` LoRa (`433 MHz` `3.3 V`) | `SCK 18`, `MISO 19`, `MOSI 23`, `NSS 5`, `RST 27`, `DIO0 26` | `VSPI`, `SF 9`, `BW 125 kHz`, `SyncWord 0xA5` |
| `DHT22` / `Flame` / `Sound` / `Metal` | `GPIO 4` / `34` / `35` / `39` | `DHT22` + ADC1 threat channels |
| `HC-SR04` Ultrasonic (`TRIG` / `ECHO`) | `GPIO 13` / `GPIO 14` | `ECHO` stepped down to `3.3 V` via `1 kΩ / 2 kΩ` divider |

### Ground Station NodeMCU ESP8266 (`ground_station/ground_station.ino`)

| `SX1278 / Ra-02` Pin | `VCC (3.3 V)` | `GND` | `SCK` | `MISO` | `MOSI` | `NSS (CS)` | `RST` | `DIO0` |
|---|---|---|---|---|---|---|---|---|
| **NodeMCU Pin** | `3V3` *(never `5V`!)* | `GND` | `D5` | `D6` | `D7` | `D8` | `D1` | `D2` |

---

## Real-World Embedded Challenges Solved

1. **Eliminated Infinite LoRa TX Lockups Under Motor EMI:** Synchronous `LoRa.endPacket()` inside `LoRa.cpp` loops forever on SPI EMI glitches. Replaced with **non-blocking async `LoRa.endPacket(true)`**, direct SX1278 register polling (`0x42` / `0x12`), a **`450 ms` abort/re-init timeout**, and a **`3 s` Loop Task Watchdog** (`enableLoopWDT()`).
2. **USB Serial Hotplug Self-Healing (`link.py`):** Continuous `2.0 s` port scanning automatically re-attaches `/dev/ttyUSB*` if USB re-enumerates during motor transients.
3. **Brownout & Flash Cache Protection:** Added `40 ms` staggered servo boot initialization (`SAFE_REST` / NVS Flash angles), deferred NVS writes (`saveArmPose()`) until drive motors are stationary (`curL == 0 && curR == 0`), and implemented non-blocking peripheral auto-recovery (`servicePeripherals()`).
4. **360° Compass Tilt/Iron & Direction Calibration:** Built NVS-persisted hard/soft-iron calibration (`CAL`), phone heading alignment (`MAG_ALIGN,<deg>`), and clockwise inversion correction (`COMPASS_REVERSE_CW = 1`).

---

## Quick Setup & Run

### 1. Firmware Flashing (Arduino IDE / `arduino-cli`)
- **Rover ESP32:** Open `UNIFIED_ESP32/UNIFIED_ESP32.ino` → Board **`ESP32 Dev Module`** → Upload.
- **Ground Station ESP8266:** Open `ground_station/ground_station.ino` → Board **`NodeMCU 1.0 (ESP-12E Module)`** → Upload (`115200` baud shows `READY`).

### 2. Raspberry Pi 4 Setup
Place your exported `yolov8n.onnx` (`320×320`) at `~/absr/models/yolov8n.onnx`, then on the Pi:
```bash
cd ~/absr_pi
bash setup_pi.sh        # installs python3-opencv, numpy, flask, pyserial, smbus2, i2c-tools
sudo reboot
```
Launch dashboard (`http://<pi-ip>:5000` or enable auto-start `bash setup_pi.sh service`):
```bash
cd ~/absr_pi && python3 app.py
```

### 3. Laptop LoRa Ground Station UI (Optional Offline Link)
```bash
cd absr_pi
pip install flask pyserial
python ground_station.py    # open http://localhost:5001
```

---

## Verified 30-Trial Bench Accuracy

| Sensor Channel | Verified Accuracy |
|---|---|
| `NEO-6M/7M GPS` | **98%** |
| `DHT22` Temp/Humidity | **97%** |
| Flame IR Sensor | **96%** |
| `HC-SR04` Ultrasonic Sonar | **94%** |
| Inductive Metal Probe | **91%** |
| Peak Acoustic Sensor | **89%** |

---

## Future Roadmap
- **3D LiDAR SLAM Integration:** GPS-denied indoor/tunnel mapping and dynamic obstacle avoidance.
- **SO-101 Precision Robotic Arm:** Higher-torque compliant manipulator upgrade alongside Thermal/IR night vision.
- **Custom KiCad Carrier PCB + STM32 / ESP-IDF Port:** Replace dupont harnesses with a 4-layer carrier PCB and pure FreeRTOS task/DMA drivers.

---

<details>
<summary>PROTATVA’26 Final Exhibition A3 Poster Preview</summary>
<br/>
<p align="center">
  <img src="docs/poster_preview.jpg" alt="PROTATVA-26 ABSR A3 Poster" width="90%" />
</p>
</details>
