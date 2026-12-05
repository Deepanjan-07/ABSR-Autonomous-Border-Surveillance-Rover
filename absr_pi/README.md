# ABSR - Autonomous Border Sentry Rover: wiring and setup guide

## 0. What is in this package

| File | Runs on | Job |
|---|---|---|
| `sensor_node/sensor_node.ino` | ESP32 #1 | GPS, DHT22, flame, sound, metal, ultrasonic, compass, LCD, LoRa |
| `drive_node/drive_node.ino` | ESP32 #2 | 4 motors via 2x L298N, FlySky RC, failsafes |
| `ground_station/ground_station.ino` | ESP32 #3 (optional) | LoRa receiver plugged into your laptop |
| `absr_pi/` (folder) | Raspberry Pi 4 | camera + detection, threat fusion, patrol, arm, web dashboard |
| `absr_pi/ground_station.py` | Laptop (optional) | dashboard for the LoRa link |

How it fits together: the Pi runs the camera and the fusion brain, and shows a dashboard at `http://<pi-ip>:5000`.
The two ESP32s plug into the Pi by USB (they are found automatically, no port names to set).
The arm is driven by a PCA9685 board from the Pi.

## 1. Things you must still buy or check

1. **PCA9685 servo board** (16 channel, I2C). Required for the arm and pan-tilt.
2. **QMC5883L compass module** (GY-271). Required for GPS patrol. Everything else works without it.
3. **Multimeter**, **12.6 V charger for 3S Li-ion**, fuses, a main switch, 2 capacitors (1000-2200 uF, 16 V), 1 kohm and 2 kohm resistors.
4. **ESP32 DevKit boards must be the 30/38-pin WROOM type.** (WROVER boards use GPIO16/17 for memory.)
5. Check your **motors' voltage**. 6 V motors: set `MAX_PWM` to 150 in `drive_node.ino`.
6. Your LoRa module must be an **SX127x** type (Ra-02, RFM95, SX1278...). Tell me if yours is a UART type (E32, E22 with M0/M1 pins), because the code is different.
7. A third ESP32 + second LoRa module if you want the laptop ground station. Skip it at first; the Wi-Fi dashboard works without it.

## 2. Power wiring

```
Pack M (3x18650 + 3S BMS) -> fuse 5A -> main switch -> both L298N "12V" terminals -> motors
Pack E (3x18650 + 3S BMS) -> fuse 3A -> LM2596 #1 (5.1 V) -> Pi 5V pins, RC receiver
Pack S (3x18650 + 3S BMS) -> fuse 5A -> LM2596 #2 (6.0 V) -> PCA9685 V+ terminal (servos)
Both ESP32 boards and the webcam get their power from the Pi's USB ports.
ALL grounds (packs, L298Ns, bucks, Pi, PCA9685, receiver) are joined.
```

**Building each pack** (do this carefully, wrong wiring ruins cells):
1. Use 3-cell holders or spot-welded nickel strip. Never solder directly on a cell.
2. Match the three cells' voltage before joining them.
3. BMS: `B-` = cell 1 negative, `B1` = junction cell 1/2, `B2` = junction cell 2/3, `B+` = cell 3 positive. Output is `B+` and `P-`.
4. With the multimeter: B1 should read one cell above B-, B2 two cells, B+ three cells.
5. Charge each pack through its BMS (`B+` and `P-`) from the 12.6 V charger, one pack at a time.

**Setting the bucks (before connecting anything to them):**
1. Connect the pack to the buck input with nothing on the output.
2. Turn the small screw until the multimeter shows **5.1 V** (buck #1) or **6.0 V** (buck #2).
3. Only then connect the Pi / the servo board. Putting a wrong voltage on the Pi destroys it.
4. Put a heatsink on each LM2596. Put a 1000-2200 uF capacitor across the PCA9685 V+ and GND.

Power the Pi from buck #1: `+` to Pi header pin 2 (5V), `-` to pin 9 (GND). Until the buck is proven, keep using the Pi's normal charger.

## 3. Wiring tables

### 3.1 Drive node (ESP32 #2) and the L298N drivers

**On each L298N: remove the jumpers on ENA and ENB**, leave the 12V-regulator jumper in place, connect `12V` to the motor pack plus, `GND` to common ground, and do not use its 5V pin.

| L298N pin | L298N-A (front) | L298N-B (rear) |
|---|---|---|
| ENA | GPIO 25 | GPIO 13 |
| IN1 | GPIO 26 | GPIO 21 |
| IN2 | GPIO 27 | GPIO 22 |
| ENB | GPIO 14 | GPIO 23 |
| IN3 | GPIO 18 | GPIO 32 |
| IN4 | GPIO 19 | GPIO 33 |
| OUT1/OUT2 | front-left motor | rear-left motor |
| OUT3/OUT4 | front-right motor | rear-right motor |

Wire both left motors with the same polarity and both right motors with the same polarity. If a side runs backwards, set `INVERT_LEFT` or `INVERT_RIGHT` to 1 in the sketch.

**FlySky receiver (FS-iA6B)** - use its iBUS "SERVO" port:

| Receiver | Connects to |
|---|---|
| `+` (5V) | 5.1 V rail from buck #1 |
| `-` | common ground (also an ESP32 #2 GND pin) |
| signal | **1 kohm resistor**, then ESP32 #2 GPIO 16 |

(Correction to my earlier tip: use a 1 kohm series resistor, not a divider. A divider could pull a 3.3 V signal too low.)

**Transmitter setup (FS-i6):**
1. System > RX Setup > set the output mode to **iBUS**.
2. System > Aux. channels > Channel 5 > choose **SwC** (the 3-position switch).
3. System > Aux. channels > Channel 6 > choose **SwB** (a 3-position switch on the standard FS-i6; if yours has only two positions, tell me and I will change the layout).
4. Switch SwC: up = MANUAL, middle = AUTO, down = STOP.

**Driving and arm from the transmitter (no internet, no Wi-Fi):**

| SwC | SwB | What the sticks do |
|---|---|---|
| up (MANUAL) | up | Right stick drives: up/down = speed, left/right = turn |
| up (MANUAL) | middle | **Arm set 1** (rover held still): left stick left/right = base, right stick up/down = shoulder, right stick left/right = elbow, left stick **height** = gripper |
| up (MANUAL) | down | **Arm set 2**: left stick left/right = wrist roll, right stick up/down = wrist pitch, right stick left/right = camera pan, left stick **height** = camera tilt |
| middle (AUTO) | any | Pi patrols, arm is frozen |
| down (STOP) | any | Everything stops |

* Sticks that spring back to centre move the joint while you hold them (up to 60 degrees per second). Let go and it stays.
* The left stick (throttle) does not spring back, so it sets the angle directly. After you change set, that joint ignores the stick until the stick height matches its current angle, so nothing jumps.
* If a joint moves the wrong way, add its name to `RC_ARM_INVERT` in `config.py`, for example `{"shoulder"}`.
* After arm use, centre the sticks once before the rover will drive again.

### 3.2 Sensor node (ESP32 #1)

| Part | Part pin | ESP32 #1 pin |
|---|---|---|
| GPS NEO-6M | VCC / GND | 3V3 / GND |
| | TX | GPIO 16 |
| | RX | GPIO 17 |
| DHT22 | VCC / GND / DATA | 3V3 / GND / GPIO 4 |
| Flame sensor | VCC / GND / AO | 3V3 / GND / GPIO 34 |
| Sound sensor | VCC / GND / AO | 3V3 / GND / GPIO 35 |
| Metal detector | VCC / GND | per the module (5 V usually) / GND |
| | OUT | GPIO 33 (through 1k + 2k divider if the module outputs 5 V) |
| Ultrasonic HC-SR04 | VCC / GND | VIN (5 V) / GND |
| | TRIG | GPIO 13 |
| | ECHO | **divider**: ECHO - 1 kohm - GPIO 14, and GPIO 14 - 2 kohm - GND |
| LCD 16x2 (I2C) | VCC / GND / SDA / SCL | VIN (5 V) / GND / GPIO 21 / GPIO 22 |
| Compass QMC5883L | VCC / GND / SDA / SCL | 3V3 / GND / GPIO 21 / GPIO 22 |
| LoRa (SX127x) | 3.3V / GND | 3V3 / GND (**never 5 V**) |
| | SCK / MISO / MOSI | GPIO 18 / 19 / 23 |
| | NSS (CS) / RESET / DIO0 | GPIO 5 / 27 / 26 |
| | antenna | **always attach before powering** |

The LCD and compass share the same two I2C wires. The divider: the metal-detector output voltage can be checked with the multimeter; if it reads 3.3 V or less, connect directly.

### 3.3 Raspberry Pi

| Connection | Where |
|---|---|
| Webcam, ESP32 #1, ESP32 #2 | the three USB ports (blue ones preferred) |
| PCA9685 VCC | header pin 1 (3.3 V) |
| PCA9685 GND | header pin 6 |
| PCA9685 SDA / SCL | header pin 3 / pin 5 |
| 5.1 V from buck #1 | pin 2 (+) and pin 9 (-) |

### 3.4 Servo board (PCA9685)

Servo power from buck #2 (6.0 V) goes to the green **V+ / GND terminal**, not to the Pi.
Plug servos in with the signal (yellow/orange) wire towards the pin labelled `PWM`.

| Channel | Servo | Channel | Servo |
|---|---|---|---|
| 0 | base (MG996) | 4 | wrist roll (MG90) |
| 1 | shoulder (MG996) | 5 | gripper / hand (MG90) |
| 2 | elbow (MG996) | 6 | camera pan (MG90) |
| 3 | wrist pitch (MG90) | 7 | camera tilt (MG90) |

**Before attaching the horns, power the board and send every servo to 90 degrees** (dashboard sliders), then fit each horn so the arm is in its straight/home pose.

### 3.5 Ground station (optional)

Third ESP32 + second LoRa module, wired exactly like the LoRa rows above, antenna attached, USB to the laptop.

## 4. Upload the ESP32 firmware (on your laptop)

1. Arduino IDE 2 > Tools > Board > esp32 > **ESP32 Dev Module** (the ESP32 board package you installed earlier).
2. Library Manager, install: **LoRa** (Sandeep Mistry), **TinyGPSPlus** (Mikal Hart), **DHT sensor library** (Adafruit, accept "install all" for Adafruit Unified Sensor), **LiquidCrystal I2C** (Frank de Brabander).
3. Open `sensor_node.ino`, check the settings at the top (especially `LORA_FREQ`, which must match the label on your module and be legal for license-free use where you are), pick the port, Upload. Hold the BOOT button if it says "Connecting....".
4. Do the same with `drive_node.ino` on the second board (no extra libraries).
5. If you made the ground station, upload `ground_station.ino` with the same `LORA_FREQ` and `LORA_SF`.
6. Check each board in the Serial Monitor at 115200 baud: you should see JSON lines starting with `{"n":"sensor"` or `{"n":"drive"`.

## 5. Install and run the Pi software

1. Copy the folder to the Pi from your laptop: `scp absr_pi.zip ironclad@ironclad.local:~` then on the Pi `unzip absr_pi.zip`.
2. `cd ~/absr_pi && bash setup_pi.sh`, then log out and back in once.
3. Make sure `~/absr/models/yolov8n.onnx` exists (the model you converted in Colab).
4. Run: `python3 app.py`, then open `http://ironclad.local:5000` (or the Pi's IP).
5. To start automatically at boot: `bash setup_pi.sh service`.

Ground station on the laptop: `pip install flask pyserial`, put `ground_station.py` and the `web` folder together, run `python ground_station.py`, open `http://localhost:5001`.

## 6. First-run test order (wheels off the ground!)

1. **Pi only** (ESP32s unplugged): dashboard opens, camera shows, a person gets a box. The banner shows Watch when you stand still in view.
2. **Drive node:** plug it in; the "Drive node" chip lights. Flip SwC: the dashboard shows the rover mode. In MANUAL, centre the stick, then push it: wheels turn the right way. SwC down or switching the transmitter off stops everything.
3. **Sensor node:** plug it in. Check each tile: clap (sound), hold metal near the detector, hand in front of the ultrasonic, lighter near the flame sensor (value drops), breathe on the DHT22.
4. **Compass:** press "Calibrate compass", turn the rover slowly through a full circle in 15 s. Face north (use a phone compass): the heading tile should read about 0. If it is off by a constant, set `HEADING_OFFSET` in `sensor_node.ino`; if it decreases when you turn clockwise, set `HEADING_REVERSE` to 1.
5. **GPS:** take it outside, antenna facing the sky. The first fix can take 5-10 minutes. The map shows the rover.
6. **Fusion:** stand in front of the camera (Watch). Clap or step close to the ultrasonic while visible: Alert. The first Alert saves a photo in `logs/`.
7. **LoRa:** with the ground station on, alerts and 10-second heartbeats appear on the laptop. Press "Stop" or "Start patrol" there: the rover dashboard logs the command.
8. **Arm:** tick "Unlock arm", test one servo at a time with the sliders and note each joint's safe limits.
9. **Patrol:** drive the rover by RC to each corner of the route and press "Save waypoint here". Then set SwC to AUTO and press "Start patrol".

## 7. Things to calibrate (all in `config.py` unless stated)

| Setting | What to do |
|---|---|
| `FLAME_LEVEL` | read the flame tile in clean air and next to a flame; set the value in between. If you did not wire the flame sensor, set `FLAME_ENABLED = False` |
| `SND_SPAN` | lower it if a clap does not raise the score enough |
| `DETECT_CONF` | raise for fewer false detections |
| `JOINTS` limits, `GRIPPER_OPEN/CLOSED`, `PRESETS` | measure on your real arm |
| `BASE_SPEED`, `KP`, `WP_RADIUS_M` | tune after the first patrol runs |
| `MAX_PWM` in `drive_node.ino` | motor voltage limit |
| `METAL_ACTIVE_LOW` in `sensor_node.ino` | flip it if "Metal" shows Detected all the time |

`logs/log_YYYYMMDD.csv` records every second (score, each signal, GPS). Use it for your false-alarm numbers: compare how often "vision only" would have fired against how often Alert fired.

## 8. Troubleshooting

| Problem | Check |
|---|---|
| A node chip stays off | the data cable, `ls /dev/ttyUSB* /dev/ttyACM*`, and that you logged out/in after setup |
| Camera offline | `ls /dev/video*`; only one program can use the camera |
| Pi reboots when motors or servos move | separate bucks, capacitors, common ground, `vcgencmd get_throttled` |
| Servos jitter | 6 V rail too weak, move fewer servos, check the capacitor |
| LoRa shows 0 | antenna attached, 3.3 V, frequency/SF identical on both sides |
| Heading jumps | keep the compass away from motors and power wires; recalibrate |
| LCD blank | change `LCD_ADDR` to 0x3F, turn the blue contrast screw on the back |

## 9. Safety and limits

* This was written without access to your hardware, so expect a few small fixes at first run. Send me the exact error or a photo of the wiring.
* Fuse every pack and keep an easy way to cut motor power. The firmware stops the motors on RC loss, but never rely on software alone.
* The arm moves from the dashboard (after you tick Unlock arm) or from the transmitter (SwC up and SwB in an arm position). Keep hands clear and keep payloads light. It is a demonstration manipulator, not for handling anything dangerous.
* A cheap metal-detector module only sees a few centimetres, so it matters only when the rover is next to an object.
* The dashboard has no password. Use it only on a network you trust.
* Radio: choose the LoRa frequency allowed for license-free use in your country and keep the power within the legal limit.

## 10. Base station 2 km away, fully offline (LoRa)

**What works over LoRa:** threat level and score, what was seen, which sensors agree, GPS position with a track and the waypoint route (drawn on an offline plot, no internet needed), heading, temperature, patrol state, signal strength, and the commands Start patrol / Pause patrol / Stop.
**What does not:** live video, the arm (use the transmitter within its range), saving waypoints. Those need the Wi-Fi dashboard when you are near the rover. Photos of every Alert are saved on the Pi (`logs/`) for later.

**Base station kit:** laptop + ground-station ESP32 (`ground_station.ino`) + a second LoRa module with antenna. No internet or Wi-Fi is needed at the base.

**Prepare at home, while you still have internet:**
1. Laptop: `pip install flask pyserial`.
2. Copy `ground_station.py` and the `web` folder to the laptop (keep them together).
3. Upload `ground_station.ino` with the same `LORA_FREQ` and `LORA_SF` as `sensor_node.ino`.

**At the field:** plug the ground ESP32 into the laptop, run `python ground_station.py`, open `http://localhost:5001`.
The banner turns grey and shows "Link lost" when no report has arrived for 35 s, so you never mistake old data for live data.

**Getting 2 km:**
* Line of sight matters most. Trees, buildings and hills cut range a lot. Put the base antenna as high as you can (a pole or a roof).
* Use a proper antenna tuned to your module's frequency (a 3-5 dBi whip or a small Yagi at the base). Mount the rover's antenna vertically on top, away from the arm and metal.
* For more range use `LORA_SF 10` in both sketches (slower, about 0.8 s per report). If your country has a duty-cycle limit, also raise `LORA_PERIOD_S` in `config.py` to 20-30.
* Walk-test first: at 200 m, 500 m, 1 km and 2 km check the signal value on the dashboard. Around -115 dBm or better is comfortable; -125 dBm is the edge.
* The rover keeps working on its own if the link drops: patrol and alert logging do not depend on the base.
