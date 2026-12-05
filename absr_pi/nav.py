"""GPS waypoint patrol with Spoofing/Jump Sanity Gate & Breadcrumb Return-to-Base."""
import json
import math
import time

import config as C


def haversine(lat1, lon1, lat2, lon2):
    """Distance in metres between two GPS points."""
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def bearing(lat1, lon1, lat2, lon2):
    """Compass bearing (0-360, 0 = north) from point 1 to point 2."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360) % 360


def wrap180(a):
    return (a + 180) % 360 - 180


def clamp(v, lo=-255, hi=255):
    return int(max(lo, min(hi, v)))


class Nav:
    def __init__(self):
        self.wps = []
        self.idx = 0
        self.status = "idle"
        self.spoof_alert = False
        self.spoof_reason = ""
        self.last_valid_fix = None   # (lat, lon, t)
        self.breadcrumbs = []        # verified safe coordinates for RTB fallback
        self.rtb_active = False
        self.load()

    def load(self):
        try:
            with open(C.WAYPOINT_FILE) as f:
                self.wps = [list(map(float, p)) for p in json.load(f)]
        except Exception:
            self.wps = []

    def save(self):
        try:
            with open(C.WAYPOINT_FILE, "w") as f:
                json.dump(self.wps, f)
        except Exception:
            pass

    def add(self, lat, lon):
        self.wps.append([round(lat, 6), round(lon, 6)])
        self.save()

    def clear(self):
        self.wps = []
        self.idx = 0
        self.rtb_active = False
        self.save()

    def check_gps(self, lat, lon, sats=None):
        """Validate GPS fix against physical rover speed & satellite health (blocks spoof jumps)."""
        if lat is None or lon is None or (lat == 0.0 and lon == 0.0):
            return False, "NO_FIX"
        min_sats = getattr(C, "GPS_MIN_SATS", 3)
        if sats is not None and sats < min_sats:
            return False, "LOW_SATS(%d)" % sats

        now = time.time()
        if self.last_valid_fix is not None:
            plat, plon, pt = self.last_valid_fix
            dt = max(0.05, now - pt)
            jump_m = haversine(plat, plon, lat, lon)
            implied_mps = jump_m / dt
            max_jump = getattr(C, "GPS_MAX_JUMP_M", 12.0)
            max_mps = getattr(C, "GPS_MAX_MPS", 6.0)
            # Reject abrupt teleport jumps when dt is short (< 3 s)
            if jump_m > max_jump and implied_mps > max_mps and dt < 4.0:
                self.spoof_alert = True
                self.spoof_reason = "GPS JUMP %.1fm IN %.1fs (%.1fm/s)" % (jump_m, dt, implied_mps)
                return False, self.spoof_reason

        self.spoof_alert = False
        self.spoof_reason = ""
        self.last_valid_fix = (lat, lon, now)
        if not self.breadcrumbs or haversine(self.breadcrumbs[-1][0], self.breadcrumbs[-1][1], lat, lon) >= 2.5:
            self.breadcrumbs.append([round(lat, 6), round(lon, 6)])
            if len(self.breadcrumbs) > 200:
                self.breadcrumbs.pop(0)
        return True, "OK"

    def trigger_rtb(self):
        """Reverse verified safe breadcrumbs back toward launch origin."""
        if self.breadcrumbs:
            self.wps = list(reversed(self.breadcrumbs))
            self.idx = 0
            self.rtb_active = True
            self.status = "RTB active (%d breadcrumbs)" % len(self.wps)
            return True
        return False

    def step(self, lat, lon, hdg, dist_cm, sats=None):
        """Returns (left, right) wheel commands in -255..255."""
        if not self.wps:
            self.status = "no waypoints saved"
            return 0, 0
        if hdg is None:
            self.status = "waiting for compass heading"
            return 0, 0
        gps_ok, reason = self.check_gps(lat, lon, sats=sats)
        if not gps_ok:
            if self.spoof_alert:
                self.status = "SPOOF BLOCKED (%s) - HOLD" % reason
            else:
                self.status = "waiting for GPS fix (%s)" % reason
            return 0, 0

        self.idx %= len(self.wps)
        d = haversine(lat, lon, *self.wps[self.idx])
        if d < C.WP_RADIUS_M:
            if self.idx + 1 >= len(self.wps) and (self.rtb_active or not C.LOOP_PATROL):
                self.status = "RTB origin reached" if self.rtb_active else "route finished"
                self.rtb_active = False
                return 0, 0
            self.idx = (self.idx + 1) % len(self.wps)
            d = haversine(lat, lon, *self.wps[self.idx])

        err = wrap180(bearing(lat, lon, *self.wps[self.idx]) - hdg)
        prefix = "RTB" if self.rtb_active else "to wp"
        self.status = "%s %d/%d: %.0f m, turn %.0f deg" % (prefix, self.idx + 1, len(self.wps), d, err)

        if dist_cm is not None and 0 < dist_cm < C.OBSTACLE_CM:
            self.status = "obstacle ahead (<%dcm), pivoting" % C.OBSTACLE_CM
            return clamp(C.TURN_SPEED), clamp(-C.TURN_SPEED)
        if abs(err) > 50:
            t = C.TURN_SPEED if err > 0 else -C.TURN_SPEED
            return clamp(t), clamp(-t)
        fwd = C.BASE_SPEED * (1 - abs(err) / 90.0)
        steer = C.KP * err
        return clamp(fwd + steer), clamp(fwd - steer)
