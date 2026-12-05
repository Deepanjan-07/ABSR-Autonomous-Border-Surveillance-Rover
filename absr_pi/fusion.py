"""Range-Gated Tiered Multi-Sensor Threat Fusion (Level 1 -> Level 2 -> Level 3).

Solves out-of-range close sensor suppression:
  - Beyond HC-SR04 range (> 400 cm / no echo), short-range probes are masked so persistent
    visual threats (5+ frames) raise Level 1 Early Warning + Cam Pan-Tilt Slew-to-Cue.
  - Inside 15..400 cm, HC-SR04 3D corroboration + acoustic cues escalate to Level 2
    CONFIRMED PHYSICAL INTRUDER while filtering flat posters, shadows, and reflections.
  - Flame (< 1 m, 3 hits) or Inductive Metal (hidden weapon/IED) triggers Level 3
    CRITICAL THREAT override even in zero visibility / smoke.
"""
import math
import time
from collections import deque

import config as C


def clamp(x, lo=0.0, hi=1.0):
    return max(lo, min(hi, x))


def sigmoid(z):
    return 1.0 / (1.0 + math.exp(-z))


class Fusion:
    def __init__(self):
        self.hist = deque()
        self.snd_base = None
        self.level = "CLEAR"
        self.tier = 0
        self.hold_until = 0.0
        self.flame_hits = 0
        self._internal_streak = 0

    def update(self, dets, motion, s, vis_frames=None):
        """Evaluate range-gated L1->L2->L3 severity & decoy filtering."""
        now = time.time()
        s = s or {}

        person = max([c for n, c in dets if n in C.PERSON_CLASSES], default=0.0)
        vehicle = max([c for n, c in dets if n in C.VEHICLE_CLASSES], default=0.0)
        animal = max([c for n, c in dets if n in C.ANIMAL_CLASSES], default=0.0)
        s_vis = max(person, 0.85 * vehicle)

        if vis_frames is None:
            self._internal_streak = (self._internal_streak + 1) if s_vis >= 0.45 else 0
            frames = self._internal_streak
        else:
            frames = int(vis_frames)

        persist_req = getattr(C, "PERSIST_FRAMES", 5)
        vis_persist = (s_vis >= 0.45 and frames >= persist_req)

        snd = s.get("snd")
        s_snd = 0.0
        if snd is not None:
            if self.snd_base is None:
                self.snd_base = float(snd)
            s_snd = clamp((snd - self.snd_base) / C.SND_SPAN)
            # Slow adaptation during quiet background so sudden speech/footsteps stand out
            if s_snd < 0.35:
                self.snd_base = 0.98 * self.snd_base + 0.02 * snd

        s_metal = 1.0 if s.get("metal") else 0.0
        dist = s.get("dist", -1)
        prox_min = getattr(C, "PROX_MIN_CM", 15)
        prox_max = getattr(C, "PROX_MAX_CM", 400)
        in_range_l2 = (dist is not None and prox_min <= dist <= prox_max)
        close_1m = (dist is not None and 0 < dist <= getattr(C, "CRITICAL_RANGE_CM", 100))

        s_prox = 0.0
        if dist is not None and 0 < dist <= prox_max:
            s_prox = clamp((prox_max - dist) / (prox_max - prox_min))

        # Dynamic range-gating: record probes currently masked at far range
        masked_probes = []
        if not in_range_l2:
            masked_probes.append("HC-SR04 (far/no-3D)")
        if not close_1m and s_metal == 0.0:
            masked_probes.append("Metal (>5cm)")

        # Compute base logistic reference score (for dashboard meter continuity)
        z = (C.BIAS + C.W_VISION * s_vis + C.W_MOTION * motion + C.W_SOUND * s_snd
             + C.W_METAL * s_metal + C.W_PROX * s_prox)
        if s_vis < 0.4:
            z -= C.ANIMAL_PENALTY * animal
        inst = sigmoid(z)
        self.hist.append((now, inst))
        while self.hist and now - self.hist[0][0] > C.WINDOW_S:
            self.hist.popleft()
        hist_score = sum(v for _, v in self.hist) / len(self.hist)

        mods = []
        if s_vis >= 0.45 or motion >= 0.4:
            mods.append("camera")
        if in_range_l2:
            mods.append("proximity")
        if s_snd >= getattr(C, "SND_CORROBORATE", 0.25):
            mods.append("sound")
        if s_metal:
            mods.append("metal")

        flame = s.get("flame")
        fire_now = False
        if flame is not None and C.FLAME_ENABLED:
            fire_now = flame < C.FLAME_LEVEL if C.FLAME_ACTIVE_BELOW else flame > C.FLAME_LEVEL
        self.flame_hits = self.flame_hits + 1 if fire_now else 0
        if self.flame_hits >= getattr(C, "FLAME_HITS_REQUIRED", 3):
            mods.append("flame")

        decoy_filtered = False
        tier = 0
        tier_label = "CLEAR"

        # -------- Level 3: Critical Threat (< 1 m Metal / Fire Override) --------
        if self.flame_hits >= getattr(C, "FLAME_HITS_REQUIRED", 3):
            level = "FIRE"
            tier = 3
            tier_label = "L3: CRITICAL FIRE OVERRIDE"
            score = max(hist_score, 0.96)
        elif s_metal == 1.0:
            # Inductive metal triggers only within ~5 cm (hidden weapon / metallic IED)
            level = "ALERT"
            tier = 3
            tier_label = "L3: CRITICAL THREAT (METAL / ARM PROBE)"
            score = max(hist_score, 0.94)
            self.hold_until = now + C.HOLD_S

        # -------- Level 2: Corroborated Physical Intruder (1-4 m + Sound or Moving 3D Target) --------
        elif vis_persist and in_range_l2 and (
            s_snd >= getattr(C, "SND_CORROBORATE", 0.25)
            or motion >= 0.35
            or dist < 45
        ):
            level = "ALERT"
            tier = 2
            tier_label = "L2: CONFIRMED PHYSICAL INTRUDER"
            score = max(hist_score, 0.80)
            self.hold_until = now + C.HOLD_S

        # Hold active ALERT briefly across sensor jitter
        elif self.level == "ALERT" and now < self.hold_until:
            level = "ALERT"
            tier = max(2, self.tier)
            tier_label = "L%d: ACTIVE THREAT HOLD" % tier
            score = max(hist_score, 0.72)

        # -------- Level 1: Early Warning (Far Range) / Decoy Filtered --------
        elif vis_persist:
            level = "WATCH"
            tier = 1
            if not in_range_l2 and (dist is None or dist <= 0 or dist > prox_max):
                tier_label = "L1: EARLY WARNING (FAR / MASKED PROBES)"
            else:
                decoy_filtered = True
                tier_label = "L1: DECOY FILTERED (FLAT/NO SOUND)"
            score = max(hist_score, 0.48)
        elif animal > 0.45 and s_vis < 0.45:
            decoy_filtered = True
            level = "CLEAR"
            tier = 0
            tier_label = "CLEAR: ANIMAL NOISE SUPPRESSED"
            score = min(hist_score, 0.25)
        elif hist_score >= C.WATCH_T or (s_vis >= 0.45 and frames > 0):
            level = "WATCH"
            tier = 1
            tier_label = "L1: TRACKING CUE (%d/%d FRAMES)" % (frames, persist_req)
            score = max(hist_score, 0.42)
        else:
            level = "CLEAR"
            tier = 0
            tier_label = "CLEAR"
            score = hist_score

        self.level = level
        self.tier = tier
        top = max(dets, key=lambda d: d[1])[0] if dets else ""
        return {
            "level": level,
            "tier": tier,
            "tier_label": tier_label,
            "decoy_filtered": decoy_filtered,
            "masked_probes": masked_probes,
            "vis_frames": frames,
            "score": round(score, 3),
            "inst": round(inst, 3),
            "cls": top,
            "mods": mods,
            "parts": {
                "vision": round(s_vis, 2),
                "motion": round(motion, 2),
                "sound": round(s_snd, 2),
                "metal": s_metal,
                "prox": round(s_prox, 2),
                "animal": round(animal, 2),
            },
        }
