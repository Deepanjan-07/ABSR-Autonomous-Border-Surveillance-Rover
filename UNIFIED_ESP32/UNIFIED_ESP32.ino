/*
  ====================================================================================
  ABSR - Autonomous Border Surveillance Rover (IRONCLAD v2 Unified Architecture)
  Target Microcontroller: ESP32 Dev Module (WROOM-32 30-Pin / 38-Pin)
  
  Integrates ALL systems into a single high-performance dual-core ESP32 controller:
    1. Dual BTS7960 43A Motor Drivers (4WD Skid-Steer Differential Drive)
    2. FlySky iBUS 2.4GHz Serial Receiver (Hardware Serial2 on GPIO 16)
    3. PCA9685 16-Channel 12-bit PWM Servo Driver (I2C on GPIO 21 SDA, GPIO 22 SCL)
       - Powered by dedicated XL4016 Buck Converter set to 6.0V
       - Center Positional Rotating Base Plate (CH 0): Left Stick X crane-jogs smoothly
         in MANUAL DRIVE mode with NVS Position Memory (same smooth setting as 180°)
       - 5-DOF Robotic Arm (CH 1..6) controlled in ARM MODE with NVS Position Memory
       - Webcam Pan & Tilt (CH 7..8) for AUTO Slew-to-Cue tracking
       - Staggered Soft-Start prevents inrush current and eliminates power-up "ghost attacks"
    4. New QMC5883P Digital Compass (I2C address 0x2C with auto-fallback to 0x0D/0x1E)
    5. NEO-7M GPS Module (Hardware Serial1 on GPIO 17 RX at 9600 baud)
    6. SX1278 433MHz LoRa Transceiver (Hardware VSPI: SCK 18, MISO 19, MOSI 23, NSS 5)
    7. Multi-threat sensor suite (Sound ADC, Flame ADC, Inductive Metal, HC-SR04, DHT22)
    8. High-speed USB Serial Bridge (115200 baud) to Raspberry Pi 4 running YOLOv8 + Web Dashboard

  Operating Modes (Controlled by FlySky SwC - Channel 5):
    - Mode 1: MANUAL DRIVE (SwC UP, < 1300 us)
              Right stick (Ch1/Ch2) drives 4 wheels.
              Left stick X (Ch4) rotates center base plate with Position Hold (Never snaps back!).
              Arm joints remain frozen in position memory.
    - Mode 2: AUTONOMOUS PATROL (SwC MID, 1300 - 1700 us)
              Wheels driven by Raspberry Pi AI & Nav brain via "D,left,right" serial commands.
              Sensors stream telemetry at 5 Hz; LoRa relays alerts.
    - Mode 3: ROBOTIC ARM MODE (SwC DOWN, > 1700 us)
              4WD Wheels are completely locked (0 PWM).
              Sticks jog the robotic arm joints with Position Memory & Direction Invert!
              Releasing sticks freezes arm at exact position.
              Switching between modes preserves joint angles without resetting.
  ====================================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <TinyGPSPlus.h>
#include <DHT.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_system.h>

// ====================================================================================
//                                PIN ASSIGNMENTS
// ====================================================================================

// --- BTS7960 43A Motor Drivers (ESP32 LEDC PWM) ---
// Left BTS7960 Driver:
#define PIN_L_RPWM         25    // Left Forward PWM (LEDC Ch 0)
#define PIN_L_LPWM         32    // Left Reverse PWM (LEDC Ch 1)
// Right BTS7960 Driver:
#define PIN_R_RPWM         33    // Right Forward PWM (LEDC Ch 2)
#define PIN_R_LPWM         15    // Right Reverse PWM (LEDC Ch 3)
// Note: BTS7960 R_EN and L_EN pins on both drivers are tied directly to +5V rail.

// --- FlySky iBUS Serial Receiver (UART2) ---
#define PIN_IBUS_RX        16    // Hardware Serial2 RX (connect through 1k resistor to iBUS)

// --- NEO-7M GPS Module (UART1) ---
#define PIN_GPS_RX         17    // Hardware Serial1 RX (connect to GPS module TX)
#define PIN_GPS_TX         -1    // GPS TX not strictly needed (receive-only)

// --- I2C Bus (QMC5883P Compass, PCA9685 Servo Driver, LCD) ---
#define PIN_I2C_SDA        21
#define PIN_I2C_SCL        22

// --- SX1278 433MHz LoRa Module (Ra-02 on VSPI) ---
#define PIN_LORA_SCK       18
#define PIN_LORA_MISO      19
#define PIN_LORA_MOSI      23
#define PIN_LORA_NSS        5
#define PIN_LORA_RST       27
#define PIN_LORA_DIO0      26

// --- Environmental & Threat Sensors ---
#define PIN_DHT             4    // DHT22 Data (3-pin PCB module has built-in pull-up; VCC -> 3.3V)
#define PIN_FLAME          34    // 4-pin Flame Sensor A0 Analog Out (ADC1_CH6; leave D0 disconnected)
#define PIN_SOUND          35    // Sound Sensor Analog Out (ADC1_CH7, peak-to-peak measurement)
#define PIN_METAL          39    // Inductive Metal Detector (VN / GPI39, tested & calibrated!)
#define PIN_TRIG           13    // HC-SR04 Ultrasonic Trigger (Output)
#define PIN_ECHO           14    // HC-SR04 Ultrasonic Echo (Input through 1k/2k voltage divider!)

// ====================================================================================
//                             TUNING & CONFIGURATION
// ====================================================================================

// --- Drive Motor Parameters ---
#define MAX_PWM            255   // Top speed (100% of 255 PWM for 30 RPM motors)
#define MIN_PWM             75   // Minimum duty to break motor static friction
#define SLEW_STEP           12   // Maximum PWM step change every 10 ms (Soft acceleration)
#define INVERT_LEFT          0   // Set 1 if left wheels spin backwards
#define INVERT_RIGHT         0   // Set 1 if right wheels spin backwards
#define RC_TIMEOUT_MS      700   // Failsafe: stop motors if RC signal lost for > 700ms
#define PI_TIMEOUT_MS      700   // Failsafe: stop motors if Pi stops sending commands in AUTO

// --- LoRa Settings (Must match Bharat Pi Ground Station) ---
#define LORA_FREQ          433E6
#define LORA_SF            9
#define LORA_BW            125E3
#define LORA_CR            5
#define LORA_SYNC_WORD     0xA5
#define LORA_TX_POWER      17

// --- Compass & Sensor Parameters ---
#define QMC5883P_ADDR       0x2C   // Primary address for new QMC5883P module
#define QMC5883L_ADDR       0x0D   // Fallback address for older QMC5883L
#define HMC5883L_ADDR       0x1E   // Fallback address for HMC5883L
#define COMPASS_REVERSE_CW  1      // 1 = reverse raw atan2 so turning clockwise increases heading (0->90->180->270)
#define COMPASS_DEFAULT_OFF 202.0f // Mounting yaw offset (calibrated permanently via MAG_ALIGN,<deg> in Serial)
#define LCD_ADDR            0x27   // Standard I2C LCD address (or 0x3F)
#define METAL_ACTIVE_LOW    1      // 1 = output pulls LOW when metallic target detected

// --- PCA9685 & Robotic Arm / Turret Parameters ---
#define PCA_I2C_ADDR       0x40
#define SERVO_FREQ_HZ      50
#define PULSE_MIN_US       500   // 0 degrees pulse width
#define PULSE_MAX_US       2500  // 180 degrees pulse width

// PCA9685 Channel Mapping (10 Servos total):
#define CH_PLATE_ROT       0     // Center Chassis Rotating Plate (Positional MG996R/MG995, Manual Left Stick X only)
#define CH_ARM_BASE        1     // Robotic Arm Base / Waist (MG995)
#define CH_ARM_SHOULDER    2     // Robotic Arm Shoulder (MG995)
#define CH_ARM_ELBOW       3     // Robotic Arm Elbow (MG995)
#define CH_ARM_WRIST_P     4     // Robotic Arm Wrist Pitch (MG996R/MG90S)
#define CH_ARM_WRIST_R     5     // Robotic Arm Wrist Roll (MG90S)
#define CH_ARM_GRIPPER     6     // Robotic Arm Gripper Claws (MG90S/MG995)
#define CH_CAM_PAN         7     // Webcam Pan Servo (180° MG90S - Slew-to-Cue X)
#define CH_CAM_TILT        8     // Webcam Tilt Servo (180° MG90S - Slew-to-Cue Y)
#define CH_SONAR_SWEEP     9     // HC-SR04 Ultrasonic Radar Sweep Servo (SG90 continuous slow scan)

// Direction Invert Flags (Set true to reverse any physical joint/servo movement):
const bool INVERT_PLATE     = false;
const bool INVERT_ARM_BASE  = false;
const bool INVERT_SHOULDER  = true;   // Inverted: fixes backward shoulder movement!
const bool INVERT_ELBOW     = false;
const bool INVERT_WRIST_P   = false;
const bool INVERT_WRIST_R   = false;
const bool INVERT_GRIPPER   = false;
const bool INVERT_CAM_PAN   = false;  // Flip true if camera pans opposite to intruder
const bool INVERT_CAM_TILT  = false;  // Flip true if camera tilts opposite to intruder

// Joint Safety Angle Limits (CH 0..6 Arm & Plate NVS; CH 7..8 Cam Pan-Tilt):
const float LIMIT_MIN[9] = {   0.0,   0.0,  15.0,  15.0,  10.0,  10.0,  20.0,  15.0,  40.0 };
const float LIMIT_MAX[9] = { 180.0, 180.0, 165.0, 165.0, 170.0, 170.0, 140.0, 165.0, 140.0 };

// Staggered Safe Power-On Rest Positions (CH 0..6 Flash fallback; CH 7..8 center at 90°):
const float SAFE_REST[9] = {  90.0,  90.0,  90.0,  90.0,  90.0,  90.0,  40.0,  90.0,  90.0 };

// Crane Jogging Speeds (Degrees per second at full joystick deflection - fast & smooth!):
#define TURRET_JOG_DPS     45.0  // Base plate gentle speed (protects wires underneath CH 0)
#define ARM_BASE_DPS      125.0  // Arm waist/base rotation speed
#define ARM_SHOULDER_DPS  110.0  // Arm shoulder lift speed
#define ARM_ELBOW_DPS     125.0  // Arm elbow bend speed
#define ARM_WRIST_DPS     140.0  // Arm wrist pitch speed
#define ARM_JOG_DPS       125.0  // Default arm joints rotation speed
#define SERVO_ACCEL_RATE   6.5f  // Velocity ramp rate (stops jerk & arm bounce on start/stop)
#define KNOB_HYSTERESIS_DEG 2.0f // Ignore minor VrA/VrB pot noise (< 2 deg)

// --- Ultrasonic HC-SR04 SG90 Radar Sweep (PCA9685 CH 9) ---
#define SONAR_SWEEP_ENABLED    1      // 1 = slow continuous sweep on CH 9, 0 = park forward at 90 deg
#define SONAR_SWEEP_MIN       35.0f   // Sweep lower angle limit (safe from SG90 physical end-stop)
#define SONAR_SWEEP_MAX      145.0f   // Sweep upper angle limit (110 deg forward scan arc)
#define SONAR_SWEEP_CENTER    90.0f   // Forward center start position
#define SONAR_SWEEP_DPS       24.0f   // Slow smooth sweep speed (deg/s -> ~4.6s per pass)
#define SONAR_SWEEP_DWELL_MS 180      // Brief pause at corners for clean gear reversal & sonar ping

// ====================================================================================
//                               GLOBAL OBJECTS & STATE
// ====================================================================================

HardwareSerial SerialGPS(1);      // UART1 for GPS
HardwareSerial SerialIBUS(2);     // UART2 for FlySky iBUS
TinyGPSPlus gps;
DHT dht(PIN_DHT, DHT22);
LiquidCrystal_I2C lcd27(0x27, 16, 2);
LiquidCrystal_I2C lcd3F(0x3F, 16, 2);
uint8_t lcdAddr = 0;
String lastLcdLine1 = "ABSR IRONCLAD";
String lastLcdLine2 = "Starting up...";
String prevDrawnLcd1 = "";
String prevDrawnLcd2 = "";
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_I2C_ADDR);

// Hardware presence flags
bool hasPca  = false;
bool hasMag  = false;
uint8_t magAddr = 0;
bool hasLcd  = false;
bool hasLora = false;
bool loraTxActive = false;
unsigned long loraTxStartMs = 0;
unsigned long lastSweepStepMs = 0;

// Joint angles (Persistent position memory - NEVER resets when switching modes):
float currentAngles[7] = { 90.0, 90.0, 90.0, 90.0, 90.0, 90.0, 40.0 };
float jogVel[7]        = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
float knobUsFilt[2]    = { 1500.0f, 1500.0f };
bool  knobInit[2]      = { false, false };
float pcaUsPerBit      = 4.8828f;
int   lastServoTicks[16];
float sonarSweepAngle         = SONAR_SWEEP_CENTER;
int   sonarSweepDir           = 1;
unsigned long sonarDwellUntil = 0;

// ESP32 Flash Memory (NVS) for Zero-Jump Power-On:
Preferences armPrefs;
bool armPoseLoaded = false;
bool armPoseChanged = false;
unsigned long lastArmMoveTime = 0;

// FlySky iBUS variables
uint16_t rcChannel[14];
uint8_t  ibusBuf[32];
int      ibusIdx = 0;
unsigned long lastIbusByteMs = 0;
bool     rcSeen = false;
unsigned long lastRcTime = 0;

// Automatic Stick Neutral Auto-Calibration (Locks true transmitter rest position):
bool rcCalibrated   = false;
int centerThrottle  = 1500;
int centerSteering  = 1500;
int centerTurret    = 1500;
int calSamples      = 0;
long calSumThr      = 0;
long calSumStr      = 0;
long calSumTur      = 0;

// Compass variables & calibration (persisted to ESP32 Flash NVS)
float heading   = NAN;
float magOffX   = 0.0f, magOffY = 0.0f;
float magScaleX = 1.0f, magScaleY = 1.0f;
float magYawOff = COMPASS_DEFAULT_OFF;
int16_t minX = 32767, maxX = -32768, minY = 32767, maxY = -32768;
unsigned long calUntil = 0;
uint8_t magFailStreak = 0;

// Environmental sensor readings & non-blocking ultrasonic state
float tempC = NAN, humPct = NAN;
unsigned long lastDhtRead = 0;
uint8_t dhtFailStreak = 0;
unsigned long lastMagRead = 0;
volatile unsigned long echoRiseUs  = 0;
volatile unsigned long echoPulseUs = 0;
volatile bool echoDone             = false;
volatile bool echoArmed            = false;
unsigned long echoTrigMs           = 0;
unsigned long lastEchoTrig         = 0;
bool echoWaiting                   = false;
int  lastDistCm                    = -1;
int  sonarBuf[5]                   = { 0, 0, 0, 0, 0 };
uint8_t sonarBufIdx                = 0;
uint8_t sonarBufCount              = 0;
uint8_t sonarMissCount             = 0;

// Drive control variables
int cmdL = 0, cmdR = 0;       // Commanded speeds from Pi in AUTO mode (-255..255)
int curL = 0, curR = 0;       // Current slew-smoothed wheel speeds
unsigned long lastPiCmd = 0;
unsigned long lastSlewTick = 0;
unsigned long lastDriveSend = 0;
unsigned long lastSensorSend = 0;
unsigned long lastServoTick = 0;
unsigned long lastI2cRetry    = 0;
unsigned long lastLoraRetry   = 0;
unsigned long lastHealthCheck = 0;
bool          i2cSettling     = false;
unsigned long i2cSettleAt     = 0;

// Pi Serial command buffer
String piCmdLine = "";

// ====================================================================================
//                               I2C & COMPASS ROUTINES
// ====================================================================================

void ensureI2cClock() {
  Wire.setPins(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(12);
}

uint8_t i2cProbeErr(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission();
}

bool i2cProbe(uint8_t addr) {
  return (i2cProbeErr(addr) == 0);
}

// Clocks out stuck slaves if unpowered 5V modules held SDA/SCL low or browned out mid-transfer
void recoverI2CBus() {
  Wire.end();
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9; i++) {
    if (digitalRead(PIN_I2C_SDA) == HIGH) break;
    digitalWrite(PIN_I2C_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(10);
  }
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_I2C_SDA, HIGH);
  delayMicroseconds(10);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  ensureI2cClock();
}

void scanAndReportI2C() {
  Serial.println("\n[I2C] Scanning I2C Bus on SDA (GPIO 21) & SCL (GPIO 22)...");
  int count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      count++;
      Serial.printf("  -> [I2C FOUND] 0x%02X : ", addr);
      if (addr == 0x2C) Serial.println("QMC5883P Digital Compass (Primary)");
      else if (addr == 0x0D) Serial.println("QMC5883L Digital Compass (Legacy)");
      else if (addr == 0x1E) Serial.println("HMC5883L Digital Compass (Legacy)");
      else if (addr == 0x40) Serial.println("PCA9685 16-Channel Servo Driver (Arm & Turret)");
      else if (addr == 0x27) Serial.println("16x2 I2C LCD Display (PCF8574 Backpack)");
      else if (addr == 0x3F) Serial.println("16x2 I2C LCD Display (PCF8574A Backpack)");
      else Serial.println("Other I2C Device");
    }
  }
  if (count == 0) {
    Serial.println("  [!] WARNING: No I2C devices detected! Verify 3.3V, GND, GPIO 21 (SDA), GPIO 22 (SCL).");
  } else {
    Serial.printf("  -> Total %d I2C device(s) successfully detected!\n\n", count);
  }
}

void initCompass() {
  if (i2cProbe(QMC5883P_ADDR)) {
    magAddr = QMC5883P_ADDR;
    hasMag = true;
    // QMC5883P Configuration:
    // Register 0x0A (Control 1): Mode 01 (Continuous), ODR 50Hz/100Hz
    Wire.beginTransmission(magAddr);
    Wire.write(0x0A);
    Wire.write(0x01); // Continuous measurement mode
    Wire.endTransmission();
    // Register 0x0B (Control 2): Full scale 12 Gauss
    Wire.beginTransmission(magAddr);
    Wire.write(0x0B);
    Wire.write(0x00);
    Wire.endTransmission();
  } else if (i2cProbe(QMC5883L_ADDR)) {
    magAddr = QMC5883L_ADDR;
    hasMag = true;
    // QMC5883L Configuration:
    Wire.beginTransmission(magAddr);
    Wire.write(0x0B); Wire.write(0x01);
    Wire.endTransmission();
    Wire.beginTransmission(magAddr);
    Wire.write(0x09); Wire.write(0x1D);
    Wire.endTransmission();
  } else if (i2cProbe(HMC5883L_ADDR)) {
    magAddr = HMC5883L_ADDR;
    hasMag = true;
    Wire.beginTransmission(magAddr);
    Wire.write(0x02); Wire.write(0x00); // Continuous mode
    Wire.endTransmission();
  } else {
    hasMag = false;
    magAddr = 0;
    heading = NAN;
    return;
  }
  magFailStreak = 0;
}

bool readMagRaw(int16_t &x, int16_t &y) {
  if (!hasMag) return false;
  if (magAddr == QMC5883P_ADDR) {
    Wire.beginTransmission(magAddr);
    Wire.write(0x01); // Output registers start at 0x01 (X LSB)
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)magAddr, 6) != 6) return false;
    uint8_t b[6];
    for (int i = 0; i < 6; i++) b[i] = Wire.read();
    x = (int16_t)(b[0] | (b[1] << 8));
    y = (int16_t)(b[2] | (b[3] << 8));
    return true;
  } else if (magAddr == QMC5883L_ADDR) {
    Wire.beginTransmission(magAddr);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)magAddr, 6) != 6) return false;
    uint8_t b[6];
    for (int i = 0; i < 6; i++) b[i] = Wire.read();
    x = (int16_t)(b[0] | (b[1] << 8));
    y = (int16_t)(b[2] | (b[3] << 8));
    return true;
  }
  return false;
}

float wrap360(float deg) {
  while (deg < 0.0f)    deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

float computeCompassDeg(int16_t x, int16_t y, bool applyYawOff) {
  float nx = ((float)x - magOffX) / magScaleX;
  float ny = ((float)y - magOffY) / magScaleY;
  float h = atan2(ny, nx) * 180.0f / PI;
  if (COMPASS_REVERSE_CW) h = -h;
  if (applyYawOff) h += magYawOff;
  return wrap360(h);
}

void saveMagCal() {
  armPrefs.begin("absr_mag", false);
  armPrefs.putFloat("ox", magOffX);
  armPrefs.putFloat("oy", magOffY);
  armPrefs.putFloat("sx", magScaleX);
  armPrefs.putFloat("sy", magScaleY);
  armPrefs.putFloat("yo", magYawOff);
  armPrefs.end();
  Serial.printf("[MAG] Saved NVS cal: off=(%.1f,%.1f) scale=(%.1f,%.1f) yaw=%.1f deg\n",
                magOffX, magOffY, magScaleX, magScaleY, magYawOff);
}

void loadMagCal() {
  armPrefs.begin("absr_mag", false);
  magOffX   = armPrefs.getFloat("ox", 0.0f);
  magOffY   = armPrefs.getFloat("oy", 0.0f);
  magScaleX = armPrefs.getFloat("sx", 1.0f);
  magScaleY = armPrefs.getFloat("sy", 1.0f);
  magYawOff = armPrefs.getFloat("yo", COMPASS_DEFAULT_OFF);
  armPrefs.end();
  if (magScaleX < 0.5f) magScaleX = 1.0f;
  if (magScaleY < 0.5f) magScaleY = 1.0f;
  magYawOff = wrap360(magYawOff);
}

void alignCompassTo(float trueDeg) {
  int16_t x, y;
  if (!hasMag || !readMagRaw(x, y)) {
    Serial.println(F("[MAG] Align failed: compass not ready."));
    return;
  }
  float baseDeg = computeCompassDeg(x, y, false);
  magYawOff = wrap360(trueDeg - baseDeg);
  heading = wrap360(trueDeg);
  saveMagCal();
  Serial.printf("[MAG] Aligned heading to %.1f deg (new yawOff=%.1f deg)\n", heading, magYawOff);
}

void updateCompass() {
  if (!hasMag) return;
  int16_t x, y;
  if (!readMagRaw(x, y)) {
    if (++magFailStreak >= 10) {
      hasMag = false;
      heading = NAN;
      magFailStreak = 0;
    }
    return;
  }
  magFailStreak = 0;

  if (calUntil > 0) { // Active 15-second hard+soft-iron calibration window
    if (x < minX) minX = x;  if (x > maxX) maxX = x;
    if (y < minY) minY = y;  if (y > maxY) maxY = y;
    if (millis() > calUntil) {
      calUntil = 0;
      float halfX = (maxX - minX) * 0.5f;
      float halfY = (maxY - minY) * 0.5f;
      if (halfX >= 25.0f && halfY >= 25.0f) {
        magOffX   = (maxX + minX) * 0.5f;
        magOffY   = (maxY + minY) * 0.5f;
        magScaleX = halfX;
        magScaleY = halfY;
        saveMagCal();
      } else {
        Serial.println(F("[MAG] Spin aborted: rotate a full 360 flat circle & retry CAL."));
      }
    }
    return;
  }

  heading = computeCompassDeg(x, y, true);
}

// ====================================================================================
//                             FLASH MEMORY (NVS) & SERVO CONTROL
// ====================================================================================

void saveArmPose() {
  if (!armPoseChanged) return;
  armPrefs.begin("absr_arm", false);
  for (int i = 0; i < 7; i++) {
    char key[8];
    snprintf(key, sizeof(key), "p%d", i);
    armPrefs.putFloat(key, currentAngles[i]);
  }
  armPrefs.end();
  armPoseChanged = false;
  Serial.println(F("[NVS] Base plate & robotic arm pose (CH0..6) saved to ESP32 Flash memory."));
}

void loadArmPose() {
  if (armPoseLoaded) return;
  armPoseLoaded = true;
  armPrefs.begin("absr_arm", false); // read-write mode
  for (int i = 0; i < 7; i++) {
    char key[8];
    snprintf(key, sizeof(key), "p%d", i);
    currentAngles[i] = armPrefs.getFloat(key, SAFE_REST[i]);
    currentAngles[i] = constrain(currentAngles[i], LIMIT_MIN[i], LIMIT_MAX[i]);
  }
  armPrefs.end();
  Serial.printf("[NVS] Loaded saved angles from Flash (CH0..6): [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]\n",
                currentAngles[0], currentAngles[1], currentAngles[2], currentAngles[3],
                currentAngles[4], currentAngles[5], currentAngles[6]);
}

void setServoAngle(uint8_t channel, float angle) {
  if (!hasPca || channel > 15) return;
  angle = constrain(angle, 0.0f, 180.0f);
  float pulseUs = (float)PULSE_MIN_US + (angle / 180.0f) * (float)(PULSE_MAX_US - PULSE_MIN_US);
  int ticks = (int)(pulseUs / pcaUsPerBit + 0.5f);
  ticks = constrain(ticks, 1, 4094);
  if (ticks != lastServoTicks[channel]) {
    pca.setPWM(channel, 0, (uint16_t)ticks);
    lastServoTicks[channel] = ticks;
  }
}

// Zero-Jump Power-On Initialization: Loads exact physical angles from Flash memory (CH0..6)
void initServosSafely() {
  if (!i2cProbe(PCA_I2C_ADDR)) {
    hasPca = false;
    return;
  }
  for (int i = 0; i < 16; i++) lastServoTicks[i] = -1;
  Wire.setPins(PIN_I2C_SDA, PIN_I2C_SCL);
  pca.begin();
  ensureI2cClock();
  pca.setPWMFreq(SERVO_FREQ_HZ);
  uint32_t oscHz = pca.getOscillatorFrequency();
  if (oscHz == 0) oscHz = 25000000UL;
  uint8_t prescale = pca.readPrescale();
  pcaUsPerBit = (1000000.0f * (float)(prescale + 1)) / (float)oscHz;
  if (pcaUsPerBit < 2.0f || pcaUsPerBit > 10.0f) pcaUsPerBit = 4.8828f;
  hasPca = true;

  // 1. Load exact last saved angles for plate & arm joints CH 0..6 from ESP32 Flash memory
  loadArmPose();

  // 2. Initialize CH 0..6 at exact saved angles (ZERO sudden movement!)
  for (int i = 0; i < 7; i++) {
    float writeAngle = currentAngles[i];
    // Apply inversion if configured
    if ((i == CH_PLATE_ROT    && INVERT_PLATE)    ||
        (i == CH_ARM_BASE     && INVERT_ARM_BASE) ||
        (i == CH_ARM_SHOULDER && INVERT_SHOULDER) ||
        (i == CH_ARM_ELBOW    && INVERT_ELBOW)    ||
        (i == CH_ARM_WRIST_P  && INVERT_WRIST_P)  ||
        (i == CH_ARM_WRIST_R  && INVERT_WRIST_R)  ||
        (i == CH_ARM_GRIPPER  && INVERT_GRIPPER)) {
      writeAngle = 180.0 - writeAngle;
    }
    setServoAngle(i, writeAngle);
    delay(40); // 40ms stagger keeps 6V power rail completely stable
  }

  // 3. Center Webcam Pan & Tilt servos (CH 7 & CH 8) and Ultrasonic Sweep (CH 9) at 90°
  setServoAngle(CH_CAM_PAN,  90.0);
  delay(40);
  setServoAngle(CH_CAM_TILT, 90.0);
  delay(40);
  sonarSweepAngle = SONAR_SWEEP_CENTER;
  setServoAngle(CH_SONAR_SWEEP, sonarSweepAngle);
}

// Smooth slow continuous sweep for HC-SR04 SG90 radar on PCA9685 CH 9
void updateSonarSweep(float dt) {
  if (!hasPca) return;
#if SONAR_SWEEP_ENABLED
  unsigned long now = millis();
  if (now < sonarDwellUntil) return;
  sonarSweepAngle += (float)sonarSweepDir * SONAR_SWEEP_DPS * dt;
  if (sonarSweepAngle >= SONAR_SWEEP_MAX) {
    sonarSweepAngle = SONAR_SWEEP_MAX;
    sonarSweepDir = -1;
    sonarDwellUntil = now + SONAR_SWEEP_DWELL_MS;
  } else if (sonarSweepAngle <= SONAR_SWEEP_MIN) {
    sonarSweepAngle = SONAR_SWEEP_MIN;
    sonarSweepDir = 1;
    sonarDwellUntil = now + SONAR_SWEEP_DWELL_MS;
  }
  setServoAngle(CH_SONAR_SWEEP, sonarSweepAngle);
#else
  setServoAngle(CH_SONAR_SWEEP, SONAR_SWEEP_CENTER);
#endif
}

void applyJointAngle(uint8_t ch, float angle) {
  if (ch > 8) return;
  angle = constrain(angle, LIMIT_MIN[ch], LIMIT_MAX[ch]);

  if (ch <= 6) {
    if (fabs(currentAngles[ch] - angle) > 0.05) {
      currentAngles[ch] = angle;
      armPoseChanged = true;
      lastArmMoveTime = millis();
    }
  }

  float writeAngle = angle;
  if ((ch == CH_PLATE_ROT    && INVERT_PLATE)    ||
      (ch == CH_ARM_BASE     && INVERT_ARM_BASE) ||
      (ch == CH_ARM_SHOULDER && INVERT_SHOULDER) ||
      (ch == CH_ARM_ELBOW    && INVERT_ELBOW)    ||
      (ch == CH_ARM_WRIST_P  && INVERT_WRIST_P)  ||
      (ch == CH_ARM_WRIST_R  && INVERT_WRIST_R)  ||
      (ch == CH_ARM_GRIPPER  && INVERT_GRIPPER)  ||
      (ch == CH_CAM_PAN      && INVERT_CAM_PAN)  ||
      (ch == CH_CAM_TILT     && INVERT_CAM_TILT)) {
    writeAngle = 180.0 - writeAngle;
  }
  setServoAngle(ch, writeAngle);
}

// Expo + slew-smoothed stick jogging: fine precision near center, fast full throw, zero bounce
void jogJointSmooth(uint8_t ch, float rawStick, float maxDps, float dt) {
  if (ch >= 7) return;
  float mag = fabsf(rawStick);
  float shaped = (mag > 0.02f) ? (0.40f * rawStick + 0.60f * rawStick * mag) : 0.0f;
  float maxStep = SERVO_ACCEL_RATE * dt;
  jogVel[ch] += constrain(shaped - jogVel[ch], -maxStep, maxStep);
  if (fabsf(shaped) < 0.01f && fabsf(jogVel[ch]) < 0.04f) {
    jogVel[ch] = 0.0f;
  }
  if (fabsf(jogVel[ch]) > 0.005f) {
    applyJointAngle(ch, currentAngles[ch] + jogVel[ch] * maxDps * dt);
  }
}

// Low-pass filtered knob control with hysteresis so pot jitter never buzzes Gripper / Wrist Roll
void applyKnobJoint(uint8_t ch, uint16_t rawUs, int idx) {
  if (ch >= 7 || rawUs < 950 || rawUs > 2050) return;
  float clamped = (float)constrain((int)rawUs, 1000, 2000);
  if (!knobInit[idx]) {
    knobUsFilt[idx] = clamped;
    knobInit[idx] = true;
  } else {
    knobUsFilt[idx] += 0.25f * (clamped - knobUsFilt[idx]);
  }
  float target = LIMIT_MIN[ch] + ((knobUsFilt[idx] - 1000.0f) / 1000.0f) * (LIMIT_MAX[ch] - LIMIT_MIN[ch]);
  target = constrain(target, LIMIT_MIN[ch], LIMIT_MAX[ch]);
  if (fabsf(target - currentAngles[ch]) >= KNOB_HYSTERESIS_DEG) {
    applyJointAngle(ch, target);
  }
}

// ====================================================================================
//                             BTS7960 MOTOR DRIVE
// ====================================================================================

// Universal LEDC PWM driver (Compatible with both ESP32 Core 2.x and Core 3.x)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define USE_LEDC_CORE3 1
#else
  #define USE_LEDC_CORE3 0
#endif

void writeMotorPWM(int pin, int ch, int duty) {
#if USE_LEDC_CORE3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void setLeftMotor(int speed) { // -255 .. 255
  if (INVERT_LEFT) speed = -speed;
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    writeMotorPWM(PIN_L_RPWM, 0, speed);
    writeMotorPWM(PIN_L_LPWM, 1, 0);
  } else if (speed < 0) {
    writeMotorPWM(PIN_L_RPWM, 0, 0);
    writeMotorPWM(PIN_L_LPWM, 1, -speed);
  } else {
    writeMotorPWM(PIN_L_RPWM, 0, 0);
    writeMotorPWM(PIN_L_LPWM, 1, 0);
  }
}

void setRightMotor(int speed) { // -255 .. 255
  if (INVERT_RIGHT) speed = -speed;
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    writeMotorPWM(PIN_R_RPWM, 2, speed);
    writeMotorPWM(PIN_R_LPWM, 3, 0);
  } else if (speed < 0) {
    writeMotorPWM(PIN_R_RPWM, 2, 0);
    writeMotorPWM(PIN_R_LPWM, 3, -speed);
  } else {
    writeMotorPWM(PIN_R_RPWM, 2, 0);
    writeMotorPWM(PIN_R_LPWM, 3, 0);
  }
}

void initMotorPWM() {
#if USE_LEDC_CORE3
  ledcAttach(PIN_L_RPWM, 5000, 8);
  ledcAttach(PIN_L_LPWM, 5000, 8);
  ledcAttach(PIN_R_RPWM, 5000, 8);
  ledcAttach(PIN_R_LPWM, 5000, 8);
#else
  ledcSetup(0, 5000, 8); ledcAttachPin(PIN_L_RPWM, 0);
  ledcSetup(1, 5000, 8); ledcAttachPin(PIN_L_LPWM, 1);
  ledcSetup(2, 5000, 8); ledcAttachPin(PIN_R_RPWM, 2);
  ledcSetup(3, 5000, 8); ledcAttachPin(PIN_R_LPWM, 3);
#endif
  setLeftMotor(0);
  setRightMotor(0);
}

int shapePwm(float x) {
  x = constrain(x, -1.0, 1.0);
  if (fabs(x) < 0.02) return 0;
  int p = MIN_PWM + (int)(fabs(x) * (MAX_PWM - MIN_PWM));
  return (x > 0) ? p : -p;
}

// ====================================================================================
//                             FLYSKY iBUS PROTOCOL
// ====================================================================================

void readIbus() {
  while (SerialIBUS.available()) {
    unsigned long nowMs = millis();
    if (ibusIdx > 0 && (nowMs - lastIbusByteMs) > 4) ibusIdx = 0; // Resync cleanly after late RX power-on
    lastIbusByteMs = nowMs;
    uint8_t b = SerialIBUS.read();
    if (ibusIdx == 0 && b != 0x20) continue;
    if (ibusIdx == 1 && b != 0x40) { ibusIdx = 0; continue; }
    ibusBuf[ibusIdx++] = b;
    if (ibusIdx == 32) {
      ibusIdx = 0;
      uint16_t sum = 0xFFFF;
      for (int i = 0; i < 30; i++) sum -= ibusBuf[i];
      uint16_t chk = ibusBuf[30] | (ibusBuf[31] << 8);
      if (sum == chk) {
        for (int c = 0; c < 14; c++) {
          rcChannel[c] = ibusBuf[2 + c * 2] | (ibusBuf[3 + c * 2] << 8);
        }
        lastRcTime = millis();
        rcSeen = true;

        // Auto-lock transmitter neutral resting center on startup (20 packets ~140ms)
        if (!rcCalibrated && rcChannel[0] >= 1250 && rcChannel[0] <= 1750 &&
                             rcChannel[1] >= 1250 && rcChannel[1] <= 1750 &&
                             rcChannel[3] >= 1250 && rcChannel[3] <= 1750) {
          calSumStr += rcChannel[0];
          calSumThr += rcChannel[1];
          calSumTur += rcChannel[3];
          calSamples++;
          if (calSamples >= 20) {
            centerSteering = calSumStr / 20;
            centerThrottle = calSumThr / 20;
            centerTurret   = calSumTur / 20;
            rcCalibrated   = true;
            Serial.printf("[RC AUTO-CENTER] Locked: Str=%d, Thr=%d, Tur=%d\n",
                          centerSteering, centerThrottle, centerTurret);
          }
        }
      }
    }
  }
}

// Convert stick pulse to normalized deflection (-1.0..1.0) relative to auto-calibrated center
float stickDeflection(int pulseUs, int centerVal = 1500, int deadzone = 45) {
  if (pulseUs < 800 || pulseUs > 2200) return 0.0f;
  int d = pulseUs - centerVal;
  if (abs(d) <= deadzone) return 0.0f; // Neutral zone: strictly 0.000
  float span = (d > 0) ? (2000.0f - centerVal - deadzone) : (centerVal - 1000.0f - deadzone);
  if (span < 100.0f) span = 455.0f;
  float val = (d > 0) ? (float)(d - deadzone) / span
                      : (float)(d + deadzone) / span;
  return constrain(val, -1.0f, 1.0f);
}

// ====================================================================================
//                             SENSORS SAMPLING
// ====================================================================================

int readSoundPeak() {
  int mn = 4095, mx = 0;
  for (int i = 0; i < 64; i++) {
    int v = analogRead(PIN_SOUND);
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  return mx - mn;
}

int readFlameAvg() {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_FLAME);
  return (int)(sum / 8);
}

void IRAM_ATTR onUltrasonicEcho() {
  if (!echoArmed) return;
  if (digitalRead(PIN_ECHO) == HIGH) {
    echoRiseUs = micros();
  } else if (echoRiseUs > 0) {
    echoPulseUs = micros() - echoRiseUs;
    echoDone = true;
    echoRiseUs = 0;
    echoArmed = false;
  }
}

void updateSonarFilter(int cm) {
  sonarBuf[sonarBufIdx] = cm;
  sonarBufIdx = (sonarBufIdx + 1) % 5;
  if (sonarBufCount < 5) sonarBufCount++;

  int tmp[5];
  for (uint8_t i = 0; i < sonarBufCount; i++) tmp[i] = sonarBuf[i];
  for (uint8_t i = 0; i < sonarBufCount; i++) {
    for (uint8_t j = i + 1; j < sonarBufCount; j++) {
      if (tmp[j] < tmp[i]) {
        int t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t;
      }
    }
  }
  lastDistCm = tmp[sonarBufCount / 2];
}

void serviceUltrasonic() {
  unsigned long now = millis();
  if (echoWaiting) {
    if (echoDone) {
      noInterrupts();
      unsigned long us = echoPulseUs;
      echoDone = false;
      echoArmed = false;
      interrupts();
      echoWaiting = false;
      int rawCm = (us >= 120 && us <= 25000) ? (int)(us * 0.0343f / 2.0f) : -1;
      if (rawCm >= 2 && rawCm <= 400) {
        sonarMissCount = 0;
        updateSonarFilter(rawCm);
      } else if (++sonarMissCount >= 3) {
        sonarBufCount = 0;
        lastDistCm = -1;
      }
    } else if (now - echoTrigMs >= 30) {
      noInterrupts();
      echoRiseUs = 0;
      echoDone = false;
      echoArmed = false;
      interrupts();
      echoWaiting = false;
      if (++sonarMissCount >= 3) {
        sonarBufCount = 0;
        lastDistCm = -1;
      }
    }
  }
  if (!echoWaiting && (now - lastEchoTrig >= 60)) {
    lastEchoTrig = now;
    echoTrigMs = now;
    noInterrupts();
    echoRiseUs = 0;
    echoDone = false;
    echoArmed = true;
    interrupts();
    echoWaiting = true;
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
  }
}

int readUltrasonicCm() {
  return lastDistCm;
}

void lcdPrint2(String a, String b) {
  lastLcdLine1 = a;
  lastLcdLine2 = b;
  if (!hasLcd) return;
  while (a.length() < 16) a += ' ';
  while (b.length() < 16) b += ' ';
  String s1 = a.substring(0, 16);
  String s2 = b.substring(0, 16);
  if (s1 == prevDrawnLcd1 && s2 == prevDrawnLcd2) return;
  if (!i2cProbe(lcdAddr)) {
    hasLcd = false;
    return;
  }
  if (lcdAddr == 0x27) {
    lcd27.setCursor(0, 0); lcd27.print(s1);
    lcd27.setCursor(0, 1); lcd27.print(s2);
  } else if (lcdAddr == 0x3F) {
    lcd3F.setCursor(0, 0); lcd3F.print(s1);
    lcd3F.setCursor(0, 1); lcd3F.print(s2);
  }
  prevDrawnLcd1 = s1;
  prevDrawnLcd2 = s2;
}

bool initLcdAtAddr(uint8_t addr, LiquidCrystal_I2C &lcd) {
  if (!i2cProbe(addr)) return false;
  lcdAddr = addr;
  hasLcd = true;
  prevDrawnLcd1 = "";
  prevDrawnLcd2 = "";
  Wire.setPins(PIN_I2C_SDA, PIN_I2C_SCL);
  lcd.init();
  ensureI2cClock();
  lcd.backlight();
  lcdPrint2(lastLcdLine1, lastLcdLine2);
  return true;
}

bool initLcdIfFound() {
  if (hasLcd) return true;
  return initLcdAtAddr(0x27, lcd27) || initLcdAtAddr(0x3F, lcd3F);
}

bool pcaRegRead(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(PCA_I2C_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((int)PCA_I2C_ADDR, 1) != 1) return false;
  val = Wire.read();
  return true;
}

uint8_t sx1278ReadReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_LORA_NSS, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(PIN_LORA_NSS, HIGH);
  SPI.endTransaction();
  return val;
}

void sx1278WriteReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_LORA_NSS, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(val);
  digitalWrite(PIN_LORA_NSS, HIGH);
  SPI.endTransaction();
}

bool initLora() {
  loraTxActive = false;
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  LoRa.setSPI(SPI);
  hasLora = LoRa.begin(LORA_FREQ);
  if (hasLora) {
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setPreambleLength(12);
    LoRa.setSyncWord(LORA_SYNC_WORD);
    LoRa.enableCrc();
    LoRa.setTxPower(LORA_TX_POWER);
  }
  return hasLora;
}

void emitUnifiedStatus(bool isBoot) {
  Serial.println("{\"n\":\"unified\",\"boot\":" + String(isBoot ? 1 : 0) +
                 ",\"rst\":" + String((int)esp_reset_reason()) +
                 ",\"mag\":" + String(hasMag ? 1 : 0) +
                 ",\"pca\":" + String(hasPca ? 1 : 0) +
                 ",\"lora\":" + String(hasLora ? 1 : 0) + "}");
}

bool probeMissingI2C(bool &busFault) {
  busFault = false;
  const uint8_t addrs[] = { 0x27, 0x3F, QMC5883P_ADDR, QMC5883L_ADDR, HMC5883L_ADDR, PCA_I2C_ADDR };
  const bool    need[]  = { !hasLcd, !hasLcd, !hasMag, !hasMag, !hasMag, !hasPca };
  for (int i = 0; i < 6; i++) {
    if (!need[i]) continue;
    uint8_t err = i2cProbeErr(addrs[i]);
    if (err == 0) return true;
    if (err == 4 || err == 5) {
      busFault = true;
      return false;
    }
  }
  return false;
}

// Self-heals & auto-initializes LCD, Compass, PCA9685, and LoRa whenever external switches power ON late
void servicePeripherals() {
  unsigned long now = millis();

  // A. Active peripheral brownout / power-cycle watch (every 2000 ms)
  if (now - lastHealthCheck >= 2000) {
    lastHealthCheck = now;
    if (hasLcd && !i2cProbe(lcdAddr)) {
      hasLcd = false;
    }
    if (hasPca) {
      uint8_t mode1 = 0;
      if (!pcaRegRead(PCA9685_MODE1, mode1) || (mode1 & MODE1_SLEEP)) {
        hasPca = false;
      }
    }
    if (hasLora && !loraTxActive) {
      if (sx1278ReadReg(0x42) != 0x12 || (sx1278ReadReg(0x01) & 0x80) == 0) {
        hasLora = false;
      }
    }
  }

  // B. Non-blocking 350 ms buck-converter settle before initializing newly powered I2C chips
  if (i2cSettling && (now - i2cSettleAt >= 350)) {
    i2cSettling = false;
    bool pLcd = hasLcd, pMag = hasMag, pPca = hasPca;
    if (!hasLcd) initLcdIfFound();
    if (!hasMag) initCompass();
    if (!hasPca) initServosSafely();
    ensureI2cClock();
    if (hasLcd != pLcd || hasMag != pMag || hasPca != pPca) {
      Serial.printf("[I2C AUTO-INIT] lcd=%d(0x%02X) mag=%d(0x%02X) pca=%d\n",
                    hasLcd ? 1 : 0, lcdAddr, hasMag ? 1 : 0, magAddr, hasPca ? 1 : 0);
      emitUnifiedStatus(false);
    }
  }

  // C. Poll missing I2C peripherals every 500 ms (non-blocking)
  if (!i2cSettling && (!hasLcd || !hasMag || !hasPca) && (now - lastI2cRetry >= 500)) {
    lastI2cRetry = now;
    bool busFault = false;
    if (probeMissingI2C(busFault)) {
      i2cSettling = true;
      i2cSettleAt = now;
    } else if (busFault) {
      recoverI2CBus();
    }
  }

  // D. Auto-initialize / recover SX1278 LoRa whenever 3.3V power switch turns ON
  if (!hasLora) {
    bool chipAwake = (sx1278ReadReg(0x42) == 0x12);
    if (chipAwake || (now - lastLoraRetry >= 2000)) {
      bool ok = initLora();
      lastLoraRetry = millis();
      if (ok) {
        Serial.println(F("[LORA AUTO-INIT] SX1278 433MHz Online!"));
        emitUnifiedStatus(false);
      }
    }
  }
}

// ====================================================================================
//                             SERIAL JSON TELEMETRY
// ====================================================================================

void sendDrivePacket(const char* modeStr, bool rcOk, bool armed) {
  char buf[200];
  snprintf(buf, sizeof(buf),
    "{\"n\":\"drive\",\"mode\":\"%s\",\"rc\":%d,\"l\":%d,\"r\":%d,\"armed\":%d,\"arm\":%d,\"c\":[%d,%d,%d,%d,%d,%d]}",
    modeStr, rcOk ? 1 : 0, curL, curR, armed ? 1 : 0, (strcmp(modeStr, "ARM") == 0) ? 1 : 0,
    rcChannel[0], rcChannel[1], rcChannel[2], rcChannel[3], rcChannel[4], rcChannel[5]);
  Serial.println(buf);
}

void sendSensorPacket() {
  bool gpsFix = gps.location.isValid() && (gps.location.age() < 3000);
  // Metal detector: analog threshold calibrated (ADC > 1500 = 1 Metal, < 500 = 0 Clear)
  int metalVal = (analogRead(PIN_METAL) > 1500) ? 1 : 0;

  String s;
  s.reserve(320);
  s = "{\"n\":\"sensor\",\"t\":" + String(millis());
  s += ",\"snd\":" + String(readSoundPeak());
  s += ",\"flame\":" + String(readFlameAvg());
  s += ",\"metal\":" + String(metalVal ? 1 : 0);
  s += ",\"dist\":" + String(readUltrasonicCm());
  s += ",\"temp\":" + (isnan(tempC) ? "null" : String(tempC, 1));
  s += ",\"hum\":" + (isnan(humPct) ? "null" : String(humPct, 0));
  s += ",\"hdg\":" + (isnan(heading) ? "null" : String(heading, 0));
  s += ",\"lat\":" + (gpsFix ? String(gps.location.lat(), 6) : "null");
  s += ",\"lon\":" + (gpsFix ? String(gps.location.lng(), 6) : "null");
  s += ",\"sats\":" + String(gps.satellites.isValid() ? gps.satellites.value() : 0);
  s += ",\"lora\":" + String(hasLora ? 1 : 0);
  s += ",\"cal\":" + String(calUntil > 0 ? 1 : 0);
  s += ",\"arm_pos\":[" + String((int)currentAngles[0]) + "," + String((int)currentAngles[1]) + "," +
                          String((int)currentAngles[2]) + "," + String((int)currentAngles[3]) + "," +
                          String((int)currentAngles[4]) + "," + String((int)currentAngles[5]) + "," +
                          String((int)currentAngles[6]) + "]";
  s += "}";
  Serial.println(s);
}

// ====================================================================================
//                             PI COMMAND PARSER
// ====================================================================================

void processPiLine(String cmd) {
  cmd.trim();
  if (cmd.startsWith("D,")) { // Motor command from Pi in AUTO mode: "D,<left>,<right>"
    int l, r;
    if (sscanf(cmd.c_str(), "D,%d,%d", &l, &r) == 2) {
      cmdL = constrain(l, -255, 255);
      cmdR = constrain(r, -255, 255);
      lastPiCmd = millis();
    }
  } else if (cmd.startsWith("TX,")) { // Non-blocking async LoRa transmission (never freezes loop()!)
    if (hasLora && !loraTxActive) {
      if (sx1278ReadReg(0x42) != 0x12) {
        hasLora = false;
      } else {
        LoRa.beginPacket();
        LoRa.print(cmd.substring(3));
        LoRa.endPacket(true); // async=true returns immediately without infinite while() hang!
        loraTxActive = true;
        loraTxStartMs = millis();
      }
    }
  } else if (cmd.startsWith("A,")) { // Servo move from Pi: CH 1..6 Arm, CH 7..8 Cam Pan-Tilt
    int ch;
    float ang;
    if (sscanf(cmd.c_str(), "A,%d,%f", &ch, &ang) == 2) {
      if (ch >= 1 && ch <= 8) applyJointAngle(ch, ang);
    }
  } else if (cmd.startsWith("ARM,")) { // Batch preset move: "ARM,p,b,s,e,wp,wr,g" (applies CH 1..6)
    float p, b, s, e, wp, wr, g;
    if (sscanf(cmd.c_str(), "ARM,%f,%f,%f,%f,%f,%f,%f", &p, &b, &s, &e, &wp, &wr, &g) == 7) {
      applyJointAngle(1, b);
      applyJointAngle(2, s);
      applyJointAngle(3, e);
      applyJointAngle(4, wp);
      applyJointAngle(5, wr);
      applyJointAngle(6, g);
    }
  } else if (cmd == "CAL") { // Compass calibration request (Pi dashboard or Serial Monitor)
    minX = minY = 32767;
    maxX = maxY = -32768;
    calUntil = millis() + 15000; // 15-second calibration window
    Serial.println(F("[MAG] Calibration started (15s): rotate rover slowly 360 deg flat on floor..."));
  } else if (cmd.startsWith("MAG_ALIGN,")) { // Align compass true heading to phone: "MAG_ALIGN,205"
    float deg = cmd.substring(10).toFloat();
    alignCompassTo(deg);
  } else if (cmd == "MAG_RESET") { // Reset Flash compass calibration back to defaults
    magOffX = 0.0f; magOffY = 0.0f;
    magScaleX = 1.0f; magScaleY = 1.0f;
    magYawOff = COMPASS_DEFAULT_OFF;
    saveMagCal();
  } else if (cmd.startsWith("LCD,")) { // LCD message: "LCD,line1|line2"
    String text = cmd.substring(4);
    int p = text.indexOf('|');
    lcdPrint2(p < 0 ? text : text.substring(0, p), p < 0 ? "" : text.substring(p + 1));
  }
}

// ====================================================================================
//                                     SETUP
// ====================================================================================

void setup() {
  Serial.begin(115200);
  delay(100);

  // Initialize Hardware UARTs with generous RX buffers (prevents iBUS drops under EMI/flash bursts)
  SerialGPS.setRxBufferSize(512);
  SerialIBUS.setRxBufferSize(512);
  SerialGPS.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  SerialIBUS.begin(115200, SERIAL_8N1, PIN_IBUS_RX, -1);

  // Initialize GPIO Pins
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), onUltrasonicEcho, CHANGE);
  pinMode(PIN_METAL, (PIN_METAL < 34 && METAL_ACTIVE_LOW) ? INPUT_PULLUP : INPUT);
  analogReadResolution(12);

  // Initialize I2C Bus
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  ensureI2cClock();

  // Scan and report all I2C devices to Serial Monitor
  scanAndReportI2C();

  // Initialize LCD if fitted (auto-detects 0x27 or 0x3F; retried automatically in loop if unpowered at boot)
  initLcdIfFound();

  // Initialize QMC5883P Compass
  initCompass();

  // Initialize BTS7960 Motor PWM Channels
  initMotorPWM();

  // Load saved compass calibration & CH0..6 NVS angles upfront
  loadMagCal();
  loadArmPose();

  // Initialize PCA9685 & Servos with Anti-Ghost Soft-Start
  initServosSafely();

  // Initialize DHT22
  dht.begin();

  // Initialize LoRa SX1278 (Explicit VSPI pins; retried automatically if 3.3V switch turns ON late)
  initLora();

  // Set default RC channel values
  for (int i = 0; i < 14; i++) rcChannel[i] = 1500;
  rcChannel[4] = 1000; // SwC default UP (Drive Mode)

  // Announce startup to Raspberry Pi link.py
  emitUnifiedStatus(true);
  Serial.println("{\"n\":\"drive\",\"boot\":1}");
  Serial.println("{\"n\":\"sensor\",\"boot\":1}");

  // Enable 3s Hardware Task Watchdog on loopTask so any library/EMI hang self-recovers instead of freezing
  esp_task_wdt_config_t twdtCfg = { .timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&twdtCfg);
  enableLoopWDT();
}

// ====================================================================================
//                                     MAIN LOOP
// ====================================================================================

void loop() {
  unsigned long now = millis();

  // 1. Ingest GPS NMEA sentences (non-blocking)
  while (SerialGPS.available()) {
    gps.encode(SerialGPS.read());
  }

  // 2. Read FlySky iBUS serial frames
  readIbus();

  // 3. Read Raspberry Pi serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      processPiLine(piCmdLine);
      piCmdLine = "";
    } else if (c != '\r' && piCmdLine.length() < 200) {
      piCmdLine += c;
    }
  }

  // 4. Service non-blocking async LoRa TX & check incoming LoRa packets from Ground Station
  if (hasLora && loraTxActive) {
    uint8_t ver = sx1278ReadReg(0x42);
    uint8_t irq = sx1278ReadReg(0x12);
    if (ver != 0x12) {
      loraTxActive = false;
      hasLora = false;
    } else if (irq & 0x08) {
      sx1278WriteReg(0x12, 0x08);
      loraTxActive = false;
    } else if (now - loraTxStartMs >= 450) {
      // SX1278 stalled during TX (e.g. SPI EMI glitch) - abort & mark for clean recovery without freezing loop()!
      loraTxActive = false;
      hasLora = false;
      LoRa.idle();
    }
  }
  if (hasLora && !loraTxActive) {
    int packetSize = LoRa.parsePacket();
    if (packetSize) {
      String rxMsg = "";
      while (LoRa.available()) rxMsg += (char)LoRa.read();
      rxMsg.replace("\"", "'");
      rxMsg.replace("\n", " ");
      rxMsg.replace("\r", " ");
      Serial.println("{\"n\":\"sensor\",\"rx\":\"" + rxMsg + "\",\"rssi\":" + String(LoRa.packetRssi()) + "}");
    }
  }

  // 5. Update QMC5883P compass heading (25 Hz keeps I2C bus free for glitch-free PCA9685 servos)
  if (now - lastMagRead >= 40) {
    lastMagRead = now;
    updateCompass();
  }

  // 5B. Non-blocking HC-SR04 Ultrasonic trigger/echo capture (0 ms loop stall!)
  serviceUltrasonic();

  // 5C. Self-heal & auto-init LCD, Compass, PCA9685, and LoRa whenever external switches turn ON/cycle
  servicePeripherals();

  // 6. Read DHT22 every 2.5 seconds (only query humidity if temp read succeeded to avoid double 20ms lock)
  if (now - lastDhtRead >= 2500) {
    lastDhtRead = now;
    float t = dht.readTemperature();
    if (!isnan(t)) {
      dhtFailStreak = 0;
      tempC = t;
      float h = dht.readHumidity();
      if (!isnan(h)) humPct = h;
    } else if (++dhtFailStreak >= 3) {
      tempC = NAN;
      humPct = NAN;
      dhtFailStreak = 0;
      dht.begin();
    }
  }

  // 7. Check RC connectivity and switch positions
  bool rcOk = rcSeen && ((now - lastRcTime) < RC_TIMEOUT_MS);

  // FlySky Channel 5 (SwC):
  // < 1300 us: Mode 0 = MANUAL DRIVE
  // 1300..1700 us: Mode 1 = AUTONOMOUS PATROL (Pi drives)
  // > 1700 us: Mode 2 = ROBOTIC ARM MODE
  int swMode = 0;
  if (!rcOk) {
    swMode = 0; // Default safe
  } else {
    if (rcChannel[4] < 1300)      swMode = 0; // MANUAL DRIVE
    else if (rcChannel[4] < 1700) swMode = 1; // AUTO PATROL
    else                          swMode = 2; // ROBOTIC ARM
  }

  const char* modeName = "STOP";
  if (!rcOk)              modeName = "FAILSAFE";
  else if (swMode == 0)   modeName = "MANUAL";
  else if (swMode == 1)   modeName = "AUTO";
  else if (swMode == 2)   modeName = "ARM";

  // 8. SERVO & ARM CONTROL with EXPO + SLEW SMOOTHING & POSITION MEMORY (50 Hz)
  if (now - lastServoTick >= 20) {
    float dt = (now - lastServoTick) / 1000.0f;
    lastServoTick = now;
    if (dt > 0.05f) dt = 0.02f;

    if (hasPca && (now - lastSweepStepMs >= 50)) {
      float sweepDt = (now - lastSweepStepMs) / 1000.0f;
      if (sweepDt > 0.15f) sweepDt = 0.05f;
      lastSweepStepMs = now;
      updateSonarSweep(sweepDt); // Smooth 20 Hz HC-SR04 sweep on CH 9 reduces I2C/EMI load
    }

    if (rcOk && hasPca) {
      // IN MANUAL DRIVE MODE (swMode == 0):
      // Left Stick X (Ch 4) smoothly crane-jogs Center Base Plate (CH 0); center freezes position!
      if (swMode == 0) {
        jogJointSmooth(CH_PLATE_ROT, stickDeflection(rcChannel[3], centerTurret, 45), TURRET_JOG_DPS, dt);
      } else {
        jogVel[CH_PLATE_ROT] = 0.0f;
      }

      // IN ROBOTIC ARM MODE (swMode == 2):
      // Wheels & chassis base are locked stopped. Sticks smoothly jog CH 1..4, knobs control CH 5..6!
      if (swMode == 2) {
        jogJointSmooth(CH_ARM_BASE,     stickDeflection(rcChannel[3], centerTurret,   45), ARM_BASE_DPS,     dt);
        jogJointSmooth(CH_ARM_SHOULDER, stickDeflection(rcChannel[2], 1500,           45), ARM_SHOULDER_DPS, dt);
        jogJointSmooth(CH_ARM_ELBOW,    stickDeflection(rcChannel[1], centerThrottle, 45), ARM_ELBOW_DPS,    dt);
        jogJointSmooth(CH_ARM_WRIST_P,  stickDeflection(rcChannel[0], centerSteering, 45), ARM_WRIST_DPS,    dt);
        applyKnobJoint(CH_ARM_GRIPPER,  rcChannel[5], 0);
        applyKnobJoint(CH_ARM_WRIST_R,  rcChannel[6], 1);
      } else {
        for (int i = 1; i <= 6; i++) jogVel[i] = 0.0f;
      }
    } else {
      for (int i = 0; i < 7; i++) jogVel[i] = 0.0f;
    }
  }

  // 8B. FLASH MEMORY AUTO-SAVE: Write NVS only when wheels are idle (prevents Flash cache stall during motor surge)
  if (armPoseChanged && curL == 0 && curR == 0 && (now - lastArmMoveTime > 1500)) {
    saveArmPose();
  }

  // 9. WHEEL MOTOR DRIVE & SLEW RATE CONTROL
  int targetL = 0, targetR = 0;

  if (rcOk && swMode == 0) {
    // MANUAL DRIVE: Right stick controls 4 wheels (Ch 2 = Throttle, Ch 1 = Steering)
    // Uses auto-calibrated neutral center: resting position is guaranteed TRUE ZERO!
    float throttle = stickDeflection(rcChannel[1], centerThrottle, 40); // Right Stick Y
    float steering = stickDeflection(rcChannel[0], centerSteering, 40); // Right Stick X

    targetL = shapePwm(throttle + steering);
    targetR = shapePwm(throttle - steering);
  } else if (rcOk && swMode == 1) {
    // AUTO PATROL: Pi controls wheels over Serial via "D,left,right"
    if ((now - lastPiCmd) < PI_TIMEOUT_MS) {
      targetL = cmdL;
      targetR = cmdR;
    } else {
      targetL = 0;
      targetR = 0; // Pi communication timeout: stop wheels
    }
  } else {
    // ARM MODE or FAILSAFE: Wheels are strictly stopped & locked
    targetL = 0;
    targetR = 0;
  }

  // Slew-rate acceleration limiter (Smooth 10ms ramp prevents battery sag and gear damage)
  if (now - lastSlewTick >= 10) {
    lastSlewTick = now;
    if (targetL == 0 && abs(curL) <= SLEW_STEP) curL = 0;
    else curL += constrain(targetL - curL, -SLEW_STEP, SLEW_STEP);

    if (targetR == 0 && abs(curR) <= SLEW_STEP) curR = 0;
    else curR += constrain(targetR - curR, -SLEW_STEP, SLEW_STEP);

    setLeftMotor(curL);
    setRightMotor(curR);
  }

  // 10. TELEMETRY OUTPUT TO PI
  // Drive packet every 50 ms (20 Hz)
  if (now - lastDriveSend >= 50) {
    lastDriveSend = now;
    sendDrivePacket(modeName, rcOk, (swMode == 0 || swMode == 1));
  }

  // Sensor telemetry packet every 200 ms (5 Hz)
  if (now - lastSensorSend >= 200) {
    lastSensorSend = now;
    sendSensorPacket();
  }
}