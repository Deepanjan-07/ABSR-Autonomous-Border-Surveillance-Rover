"""ABSR - settings. Everything you may want to tune is in this file."""
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(BASE_DIR, "logs")
VAULT_DIR = os.path.join(LOG_DIR, "vault")
WEB_DIR = os.path.join(BASE_DIR, "web")
WAYPOINT_FILE = os.path.join(BASE_DIR, "waypoints.json")

# ---------------- camera / detector ----------------
MODEL_PATH = os.path.expanduser("~/absr/models/yolov8n.onnx")
CAMERA_INDEX = 0          # /dev/video0
FRAME_W, FRAME_H = 640, 480
DETECT_SIZE = 320         # must match imgsz used when exporting ONNX model
DETECT_CONF = 0.45        # raise (0.5-0.6) for fewer false detections

PERSON_CLASSES = {"person"}
VEHICLE_CLASSES = {"bicycle", "car", "motorcycle", "bus", "truck", "boat"}
ANIMAL_CLASSES = {"bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear"}
OBJECT_CLASSES = {"backpack", "suitcase", "handbag", "knife"}   # drawn on video, tracked as context

# ---------------- web dashboard ----------------
WEB_PORT = 5000
GS_PORT = 5001

# ---------------- serial ----------------
BAUD = 115200

# ---------------- Range-Gated Level 1-3 Escalation ----------------
PERSIST_FRAMES = 5        # L1 requires 5+ persistent frames to reject bird/glare flicker
PROX_CM = 150             # distance below which proximity score saturates linearly
PROX_MIN_CM = 15          # valid close 3D minimum (filters sensor ringing)
PROX_MAX_CM = 400         # L2 ultrasonic max range (4.0 m) — masked beyond this!
CRITICAL_RANGE_CM = 100   # L3 close-quarter standoff (< 1.0 m)

SND_SPAN = 500            # sound ADC rise above ambient baseline for strong spike
SND_CORROBORATE = 0.25    # normalized acoustic activity threshold for L2 intruder check

BIAS = -3.0
W_VISION = 3.5
W_MOTION = 1.0
W_SOUND = 1.5
W_METAL = 2.0
W_PROX = 1.5
ANIMAL_PENALTY = 2.0      # suppressed when animal only (no person/vehicle)
WATCH_T = 0.40
ALERT_T = 0.70
WINDOW_S = 3.0
HOLD_S = 10.0

FLAME_ENABLED = True
FLAME_ACTIVE_BELOW = True
FLAME_LEVEL = 1500
FLAME_HITS_REQUIRED = 3

# ---------------- Camera Pan-Tilt Slew-to-Cue (CH 7 Pan, CH 8 Tilt) ----------------
SLEW_ENABLED = True
CAM_PAN_CH = 7
CAM_TILT_CH = 8
CAM_PAN_LIMITS = (15.0, 165.0, 90.0)    # (min, max, forward center)
CAM_TILT_LIMITS = (40.0, 140.0, 90.0)   # (min, max, level center)
SLEW_DEADBAND = 0.14                    # +/-14% center deadband prevents jitter
SLEW_STEP_PAN = 3.5                     # smooth degrees/tick horizontal tracking
SLEW_STEP_TILT = 2.5                    # smooth degrees/tick vertical tracking

# ---------------- patrol & GPS Anti-Spoofing ----------------
WP_RADIUS_M = 3.0
BASE_SPEED = 240
TURN_SPEED = 200
KP = 2.0
OBSTACLE_CM = 40
LOOP_PATROL = True

GPS_MIN_SATS = 3
GPS_MAX_JUMP_M = 12.0     # single-step coordinate jump above this flags spoofing
GPS_MAX_MPS = 6.0         # > 6 m/s is physically impossible for 30 RPM motors

# ---------------- LoRa Telemetry, Anti-Spoofing & SSDV Photo ----------------
LORA_PERIOD_S = 10
LORA_PSK = "ABSR-IRONCLAD-2026-KEY"   # shared symmetric PSK between Pi 4 and Ground Station
STRICT_LORA_AUTH = True               # reject unauthenticated/spoofed LoRa commands

SSDV_ENABLED = True
SSDV_MAX_BYTES = 1350                 # ~12-14 chunks @ 110 b64 chars (~8-10s over SF9 LoRa)
SSDV_CHUNK_B64_CHARS = 110
SSDV_INTERVAL_S = 0.70                # safe spacing > SF9 airtime & preserves ESP32 watchdog
SSDV_COOLDOWN_S = 20.0                # minimum seconds between auto-sent alert photos

# ---------------- Pi 4 At-Rest Data Security ----------------
ENCRYPT_AT_REST = True
VAULT_KEY_HEX = ""                    # optional hex override; derives from LORA_PSK if blank

# ---------------- robotic arm (PCA9685 on I2C; CH0 is continuous 360° turret) ----------------
PCA_ADDR = 0x40
PULSE_MIN_US = 500
PULSE_MAX_US = 2400
JOINTS = {
    "plate":       (0, 0, 180, 90),
    "base":        (1, 0, 180, 90),
    "shoulder":    (2, 15, 165, 90),
    "elbow":       (3, 15, 165, 90),
    "wrist_pitch": (4, 10, 170, 90),
    "wrist_roll":  (5, 10, 170, 90),
    "gripper":     (6, 20, 140, 40),
}
RC_ARM_ENABLED = True
RC_ARM_DPS = 60
RC_ARM_MAP = {}
RC_ARM_INVERT = {"shoulder"}
GRIPPER_OPEN = 130
GRIPPER_CLOSED = 40
PRESETS = {
    "home":    {"base": 90, "shoulder": 90, "elbow": 90, "wrist_pitch": 90, "wrist_roll": 90},
    "reach":   {"shoulder": 70, "elbow": 110, "wrist_pitch": 90},
    "open":    {"gripper": GRIPPER_OPEN},
    "close":   {"gripper": GRIPPER_CLOSED},
}
