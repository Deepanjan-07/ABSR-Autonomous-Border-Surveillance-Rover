"""Arm + pan/tilt control through PCA9685 (either direct I2C or via unified ESP32 serial link).
Joints move with smooth rates, position hold, and safe limits."""
import threading
import time

import config as C

try:
    from smbus2 import SMBus
except Exception:
    SMBus = None


class Arm:
    def __init__(self, link=None):
        self.link = link
        self.enabled = False            # must be switched on from the dashboard
        self.err = ""
        self.bus = None
        self.angles = {n: j[3] for n, j in C.JOINTS.items()}
        self.cam_pan = C.CAM_PAN_LIMITS[2]
        self.cam_tilt = C.CAM_TILT_LIMITS[2]
        self._gen = 0
        self.busy = False
        self._rc_sel = 0
        self._caught = False

        if SMBus is not None:
            try:
                self.bus = SMBus(1)
                self._init_pca()
            except Exception as e:
                self.bus = None
                self.err = "PCA9685 local bus not found (using unified ESP32 link): %s" % e
        else:
            self.err = "smbus2 not installed (using unified ESP32 link)"

    def available(self):
        """Available either via local Pi I2C bus or via ESP32 serial link."""
        if self.bus is not None:
            return True
        if self.link is not None and (self.link.online("drive") or self.link.online("sensor")):
            return True
        return False

    def sync_telemetry(self, arm_pos):
        """Update joint angles from the ESP32 telemetry packet [plate, base, shoulder, elbow, wrist_p, wrist_r, grip]."""
        if not arm_pos or len(arm_pos) < 7:
            return
        idx_to_joint = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist_pitch", 5: "wrist_roll", 6: "gripper"}
        for i, val in enumerate(arm_pos[:7]):
            name = idx_to_joint.get(i)
            if name in self.angles and not self.busy:
                self.angles[name] = float(val)

    # ---- PCA9685 Local Hardware ----
    def _init_pca(self):
        if not self.bus:
            return
        a = C.PCA_ADDR
        self.bus.write_byte_data(a, 0x00, 0x10)      # sleep
        self.bus.write_byte_data(a, 0xFE, 121)       # 50 Hz
        self.bus.write_byte_data(a, 0x01, 0x04)      # totem-pole outputs
        self.bus.write_byte_data(a, 0x00, 0x20)      # wake, auto-increment
        time.sleep(0.01)

    def _write_us(self, ch, us):
        counts = int(us / 20000.0 * 4096)
        if self.bus:
            self.bus.write_i2c_block_data(C.PCA_ADDR, 0x06 + 4 * ch,
                                          [0, 0, counts & 0xFF, counts >> 8])

    def _write_angle(self, name, angle):
        if name not in C.JOINTS or name == "plate":
            return
        ch = C.JOINTS[name][0]
        # 1. Local I2C if connected to Pi
        if self.bus:
            us = C.PULSE_MIN_US + (angle / 180.0) * (C.PULSE_MAX_US - C.PULSE_MIN_US)
            try:
                self._write_us(ch, us)
            except Exception as e:
                self.err = "I2C error: %s" % e
        # 2. ESP32 serial bridge (Unified architecture)
        if self.link:
            self.link.send("drive", "A,%d,%.1f" % (ch, angle))

    def _send_cam_ch(self, ch, angle):
        if self.bus:
            us = C.PULSE_MIN_US + (angle / 180.0) * (C.PULSE_MAX_US - C.PULSE_MIN_US)
            try:
                self._write_us(ch, us)
            except Exception as e:
                self.err = "I2C error: %s" % e
        if self.link:
            self.link.send("drive", "A,%d,%.1f" % (ch, angle))

    def slew_camera(self, cx, cy=0.0):
        """2-axis Camera Pan-Tilt Slew-to-Cue (CH 7 Pan, CH 8 Tilt); leaves CH 0 base untouched."""
        db = getattr(C, "SLEW_DEADBAND", 0.14)
        p_min, p_max, _ = C.CAM_PAN_LIMITS
        t_min, t_max, _ = C.CAM_TILT_LIMITS
        moved = False
        if abs(cx) > db:
            step_p = max(-C.SLEW_STEP_PAN, min(C.SLEW_STEP_PAN, -cx * C.SLEW_STEP_PAN * 1.8))
            new_pan = max(p_min, min(p_max, self.cam_pan + step_p))
            if abs(new_pan - self.cam_pan) >= 0.3:
                self.cam_pan = round(new_pan, 1)
                self._send_cam_ch(C.CAM_PAN_CH, self.cam_pan)
                moved = True
        if abs(cy) > db:
            step_t = max(-C.SLEW_STEP_TILT, min(C.SLEW_STEP_TILT, -cy * C.SLEW_STEP_TILT * 1.6))
            new_tilt = max(t_min, min(t_max, self.cam_tilt + step_t))
            if abs(new_tilt - self.cam_tilt) >= 0.3:
                self.cam_tilt = round(new_tilt, 1)
                self._send_cam_ch(C.CAM_TILT_CH, self.cam_tilt)
                moved = True
        return moved

    def center_camera(self):
        """Return webcam Pan & Tilt gimbal (CH 7 & CH 8) straight ahead to (90°, 90°)."""
        self.cam_pan = C.CAM_PAN_LIMITS[2]
        self.cam_tilt = C.CAM_TILT_LIMITS[2]
        self._send_cam_ch(C.CAM_PAN_CH, self.cam_pan)
        self._send_cam_ch(C.CAM_TILT_CH, self.cam_tilt)

    # ---- public ----
    def clamp(self, name, angle):
        _, lo, hi, _ = C.JOINTS[name]
        return max(lo, min(hi, angle))

    def set_joint(self, name, angle, force=False):
        if name not in C.JOINTS or not (self.enabled or force):
            return False
        self._gen += 1                               # cancels any running move
        angle = self.clamp(name, float(angle))
        self.angles[name] = angle
        self._write_angle(name, angle)
        return True

    def goto(self, pose):
        """pose: {joint: angle}. Moves joints smoothly."""
        if not self.enabled:
            return False
        self._gen += 1
        gen = self._gen
        threading.Thread(target=self._move, args=(dict(pose), gen), daemon=True).start()
        return True

    def _move(self, pose, gen):
        self.busy = True
        try:
            for name, target in pose.items():
                if name not in C.JOINTS:
                    continue
                target = self.clamp(name, float(target))
                cur = self.angles[name]
                while abs(target - cur) > 0.5:
                    if gen != self._gen:
                        return
                    cur += max(-3.0, min(3.0, target - cur))
                    self.angles[name] = cur
                    self._write_angle(name, cur)
                    time.sleep(0.02)
        finally:
            if gen == self._gen:
                self.busy = False

    def preset(self, name):
        if name in C.PRESETS:
            return self.goto(C.PRESETS[name])
        return False

    def rc_update(self, drv, dt):
        """Move arm from RC if controlled on Pi. Note: Unified ESP32 firmware handles RC natively!"""
        return False

    def release(self):
        """Park/relax command."""
        self._gen += 1
        if self.bus:
            for _, j in C.JOINTS.items():
                try:
                    self.bus.write_i2c_block_data(C.PCA_ADDR, 0x06 + 4 * j[0], [0, 0, 0, 0])
                except Exception:
                    pass
        if self.link:
            self.link.send("drive", "ARM,90,90,90,90,90,90,40")

    def state(self):
        return {
            "available": self.available(),
            "enabled": self.enabled,
            "busy": self.busy,
            "rc": self._rc_sel,
            "err": self.err if not self.available() else "",
            "joints": {n: {"angle": round(self.angles[n]), "min": j[1], "max": j[2]}
                       for n, j in C.JOINTS.items()},
            "presets": list(C.PRESETS.keys())
        }
