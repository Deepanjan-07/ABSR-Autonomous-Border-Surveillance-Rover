"""ABSR main program (Raspberry Pi 4).

Integrates:
  - Range-Gated Level 1->2->3 Severity Escalation & Decoy Filtering (fusion.py)
  - 2-Axis Camera Pan-Tilt Slew-to-Cue on PCA9685 CH 7/8 (leaves CH 0 base manual-only!)
  - GPS Spoof/Jump Sanity Gate & Breadcrumb Return-to-Base (nav.py)
  - LoRa HMAC-SHA256 Anti-Spoofing + SSDV Threat Photo Streaming (security.py + ssdv.py)
  - Encrypted At-Rest Pi Vault + Black-Box Outbox Auto-Sync

Run:  python3 app.py        then open  http://<pi-ip>:5000
"""
import csv
import json
import os
import threading
import time
import traceback
from datetime import datetime

from flask import Flask, Response, jsonify, request, send_from_directory

import config as C
from arm import Arm
from fusion import Fusion
from link import Link
from nav import Nav
from security import OutboxQueue, SecureVault, _ReplayTracker, sign_telemetry
from ssdv import SsdvSender
from vision import Vision

os.makedirs(C.LOG_DIR, exist_ok=True)
os.makedirs(C.VAULT_DIR, exist_ok=True)

link = Link()
arm = Arm(link=link)
vision, fusion, nav = Vision(), Fusion(), Nav()
vault = SecureVault(C.VAULT_DIR, secret=getattr(C, "LORA_PSK", "ABSR-IRONCLAD-2026-KEY"))
outbox = OutboxQueue(os.path.join(C.VAULT_DIR, "blackbox_outbox.json"))
ssdv_tx = SsdvSender(
    chunk_chars=getattr(C, "SSDV_CHUNK_B64_CHARS", 110),
    interval_s=getattr(C, "SSDV_INTERVAL_S", 0.70),
    psk=getattr(C, "LORA_PSK", None),
)
replay_guard = _ReplayTracker()

ctl = {"patrol": False}
events = []
threats_log = []
last_tx = {"payload": "", "t": 0.0}
last_rx = {"text": "", "rssi": None}
sec_stats = {"hmac_ok": 0, "hmac_bad": 0}
latest_local_thumb = {"jpg": None, "at": 0.0}
last_ssdv_auto = 0.0
STATE = {"local": True, "level": "CLEAR", "tier": 0, "tier_label": "CLEAR", "score": 0, "events": []}


def add_event(text):
    events.insert(0, [datetime.now().strftime("%H:%M:%S"), text])
    del events[40:]


def _trigger_ssdv_capture(reason="alert"):
    thumb = vision.capture_ssdv_jpg(max_bytes=getattr(C, "SSDV_MAX_BYTES", 1350))
    if not thumb:
        return 0
    latest_local_thumb["jpg"] = thumb
    latest_local_thumb["at"] = time.time()
    n = ssdv_tx.enqueue(thumb)
    if n > 0:
        add_event("SSDV LoRa photo queued (%s): %d B in %d pkts" % (reason, len(thumb), n))
    return n


# ---------------------------------------------------------------- commands
def handle_cmd(d):
    global last_ssdv_auto
    c = d.get("cmd")
    sens = link.get("sensor") or {}
    if c == "patrol":
        ctl["patrol"] = bool(d.get("on"))
        add_event("Patrol " + ("started" if ctl["patrol"] else "stopped"))
    elif c == "stop":
        ctl["patrol"] = False
        nav.rtb_active = False
        add_event("Stop requested")
    elif c == "rtb":
        if nav.trigger_rtb():
            ctl["patrol"] = True
            add_event("Breadcrumb Return-to-Base activated")
        else:
            return {"ok": False, "msg": "No verified GPS breadcrumbs recorded yet"}
    elif c == "ssdv_send" or c == "snapshot":
        n = _trigger_ssdv_capture("manual")
        if n == 0:
            return {"ok": False, "msg": "Camera frame unavailable for SSDV"}
        last_ssdv_auto = time.time()
    elif c == "cam_center":
        arm.center_camera()
        add_event("Camera Pan-Tilt centered (90°, 90°)")
    elif c == "tamper_zeroize":
        vault.zeroize()
        add_event("EMERGENCY: Vault RAM keys zeroized!")
    elif c == "wp_add":
        if sens.get("lat") is None:
            return {"ok": False, "msg": "No GPS fix yet"}
        nav.add(sens["lat"], sens["lon"])
        add_event("Waypoint %d saved" % len(nav.wps))
    elif c == "wp_clear":
        nav.clear()
        add_event("Waypoints cleared")
    elif c == "cal_compass":
        link.send("sensor", "CAL")
        add_event("Compass calibration: turn the rover slowly through a full circle (15 s)")
    elif c == "arm_enable":
        arm.enabled = bool(d.get("on"))
        add_event("Arm " + ("unlocked" if arm.enabled else "locked"))
    elif c in ("arm_preset", "joint", "arm_relax"):
        if not arm.enabled:
            return {"ok": False, "msg": "Arm is locked. Tick 'Unlock arm' first."}
        if c == "arm_preset":
            arm.preset(d.get("name"))
        elif c == "joint":
            arm.set_joint(d.get("name"), d.get("angle", 90))
        else:
            arm.release()
    elif c in ("shutdown_pi", "shutdown"):
        add_event("Safe shutdown requested from dashboard")
        def _do_shutdown():
            time.sleep(1.0)
            os.system("sync; sudo /sbin/poweroff -f || sudo systemctl --force poweroff || sudo /sbin/poweroff || /sbin/poweroff -f || poweroff")
        threading.Thread(target=_do_shutdown, daemon=True).start()
        return {"ok": True, "msg": "Raspberry Pi is shutting down."}
    elif c in ("reboot_pi", "reboot"):
        add_event("Reboot requested from dashboard")
        def _do_reboot():
            time.sleep(1.0)
            os.system("sync; sudo /sbin/reboot -f || sudo systemctl --force reboot || sudo /sbin/reboot || /sbin/reboot -f || reboot")
        threading.Thread(target=_do_reboot, daemon=True).start()
        return {"ok": True, "msg": "Raspberry Pi is rebooting..."}
    else:
        return {"ok": False, "msg": "unknown command"}
    return {"ok": True}


def handle_lora_text(text):
    t = text.strip()
    if "|" in t and t.startswith("C,"):
        ok, cmd_word, reason = replay_guard.check_cmd(t, psk=getattr(C, "LORA_PSK", None))
        if not ok:
            sec_stats["hmac_bad"] += 1
            add_event("SPOOF BLOCKED (%s): %s" % (reason, t[:32]))
            return False
        sec_stats["hmac_ok"] += 1
        t_upper = cmd_word.strip().upper()
    else:
        if getattr(C, "STRICT_LORA_AUTH", True):
            sec_stats["hmac_bad"] += 1
            add_event("SPOOF BLOCKED (UNSIGNED): %s" % t[:32])
            return False
        t_upper = t.upper()

    if t_upper == "PATROL":
        ctl["patrol"] = True
        add_event("LoRa AUTH CMD: PATROL")
    elif t_upper in ("HOLD", "STOP"):
        ctl["patrol"] = False
        nav.rtb_active = False
        add_event("LoRa AUTH CMD: %s" % t_upper)
    elif t_upper == "RTB":
        if nav.trigger_rtb():
            ctl["patrol"] = True
            add_event("LoRa AUTH CMD: RTB")
    elif t_upper == "SNAPSHOT":
        _trigger_ssdv_capture("lora_req")
    return True


# ---------------------------------------------------------------- brain
def open_log():
    path = os.path.join(C.LOG_DIR, "log_%s.csv" % datetime.now().strftime("%Y%m%d"))
    new = not os.path.exists(path)
    f = open(path, "a", newline="")
    w = csv.writer(f)
    if new:
        w.writerow(["time", "level", "tier", "score", "class", "modalities", "vision", "motion", "sound",
                    "metal", "prox", "snd_raw", "dist_cm", "flame_raw", "lat", "lon", "mode"])
    return f, w


def brain():
    global STATE, last_ssdv_auto
    seq = 0
    prev = "CLEAR"
    prev_patrol = False
    last_log = last_lcd = 0.0
    logf, logw = open_log()
    log_day = datetime.now().day

    while True:
        t0 = time.time()
        try:
            sens, drv = link.get("sensor"), link.get("drive")
            s = sens or {}
            if s.get("arm_pos"):
                arm.sync_telemetry(s["arm_pos"])
            vs = vision.snapshot()
            vision.moving = bool(drv and (abs(drv.get("l", 0)) + abs(drv.get("r", 0)) > 5))

            res = fusion.update(vs["dets"], vs["motion"], sens, vis_frames=vs.get("vis_frames"))
            level = res["level"]
            vision.overlay = "L%d %s %d%%" % (res["tier"], level, int(res["score"] * 100))

            for m in link.pop_rx():
                text = str(m.get("rx", ""))
                last_rx.update(text=text, rssi=m.get("rssi"))
                handle_lora_text(text)

            # ---- driving & Camera Pan-Tilt Slew-to-Cue (CH 7/8 only; CH 0 stays manual!) ----
            mode = drv.get("mode", "?") if drv else "OFFLINE"
            if mode == "AUTO":
                l = r = 0
                if ctl["patrol"] and level not in ("ALERT", "FIRE"):
                    l, r = nav.step(s.get("lat"), s.get("lon"), s.get("hdg"), s.get("dist"), sats=s.get("sats"))
                else:
                    nav.status = "holding (%s)" % level if ctl["patrol"] else "patrol is off"
                link.send("drive", "D,%d,%d" % (l, r))

                tgt = vs.get("target")
                if getattr(C, "SLEW_ENABLED", True) and tgt and res["tier"] >= 1:
                    arm.slew_camera(float(tgt.get("cx", 0.0)), float(tgt.get("cy", 0.0)))
            else:
                nav.status = "RC switch is not in AUTO (%s)" % mode

            # ---- events, encrypted vault snapshot, SSDV LoRa queue ----
            now = time.time()
            if level != prev:
                msg_ev = "%s -> L%d %s (%d%%, %s)" % (prev, res["tier"], level, int(res["score"] * 100), res["cls"] or "probe")
                add_event(msg_ev)
                threats_log.insert(0, {"t": datetime.now().strftime("%H:%M:%S"), "level": level, "tier": res["tier"],
                                       "label": res["tier_label"], "cls": res["cls"], "score": res["score"],
                                       "mods": res["mods"], "decoy": res["decoy_filtered"]})
                del threats_log[50:]

                if level in ("ALERT", "FIRE"):
                    raw_jpg = vision.jpg
                    if raw_jpg and getattr(C, "ENCRYPT_AT_REST", True):
                        name = "alert_%s_%s.jpg" % (datetime.now().strftime("%Y%m%d_%H%M%S"), level)
                        try:
                            vault.save_alert_photo(name, raw_jpg, meta={"tier": res["tier"], "cls": res["cls"], "lat": s.get("lat"), "lon": s.get("lon")})
                        except Exception:
                            pass
                    if getattr(C, "SSDV_ENABLED", True) and (now - last_ssdv_auto) >= getattr(C, "SSDV_COOLDOWN_S", 20.0):
                        if _trigger_ssdv_capture("auto_" + level.lower()):
                            last_ssdv_auto = now

            # ---- Authenticated LoRa telemetry + SSDV chunk emission ----
            lora_ready = bool(sens and s.get("lora"))
            sent_telem = False
            if sens and (level != prev or ctl["patrol"] != prev_patrol or now - last_tx["t"] >= C.LORA_PERIOD_S):
                seq = (seq + 1) % 1000
                temp = "%.1f" % s["temp"] if s.get("temp") is not None else "-"
                codes = {"camera": "c", "sound": "s", "metal": "m", "proximity": "p", "flame": "f"}
                mods = "".join(codes.get(m, "") for m in res["mods"]) or "-"
                hdg = "%d" % s["hdg"] if s.get("hdg") is not None else "-"
                body = "A,%d,%s,%d,%s,%.5f,%.5f,%d,%d,%s,%s,%s" % (
                    seq, level, int(res["score"] * 100), res["cls"] or "-",
                    s.get("lat") or 0, s.get("lon") or 0, s.get("sats") or 0,
                    int(ctl["patrol"]), temp, mods, hdg)
                signed_payload = sign_telemetry(body, psk=getattr(C, "LORA_PSK", None))
                if lora_ready:
                    link.send("sensor", "TX," + signed_payload)
                    last_tx.update(payload=signed_payload, t=now)
                    sent_telem = True
                elif level in ("ALERT", "FIRE"):
                    outbox.push(signed_payload)
            elif lora_ready:
                # Stream one paced SSDV image chunk or recover one buffered black-box alert
                chunk = ssdv_tx.step(now=now)
                if chunk:
                    link.send("sensor", "TX," + chunk)
                else:
                    cached = outbox.pop_one()
                    if cached:
                        link.send("sensor", "TX," + cached)
                        add_event("Black-Box burst synced offline alert!")

            prev = level
            prev_patrol = ctl["patrol"]

            if sens and now - last_lcd >= 2.0:
                last_lcd = now
                link.send("sensor", "LCD,L%d%-4s%3d%% %-4s|SAT%-2d %-8s" % (
                    res["tier"], level[:4], int(res["score"] * 100), mode[:4], s.get("sats") or 0, (res["cls"] or "")[:8]))

            if now - last_log >= 1.0:
                last_log = now
                if datetime.now().day != log_day:
                    logf.close()
                    logf, logw = open_log()
                    log_day = datetime.now().day
                p = res["parts"]
                logw.writerow([datetime.now().isoformat(timespec="seconds"), level, res["tier"], res["score"],
                               res["cls"], "+".join(res["mods"]), p["vision"], p["motion"], p["sound"],
                               p["metal"], p["prox"], s.get("snd"), s.get("dist"), s.get("flame"),
                               s.get("lat"), s.get("lon"), mode])
                logf.flush()

            gps_fix_ok = bool(s.get("lat") is not None and (s.get("sats") or 0) >= getattr(C, "GPS_MIN_SATS", 3) and not nav.spoof_alert)
            STATE = {
                "local": True, "t": now, "level": level, "tier": res["tier"], "tier_label": res["tier_label"],
                "decoy_filtered": res["decoy_filtered"], "masked_probes": res["masked_probes"],
                "score": res["score"], "cls": res["cls"], "mods": res["mods"], "parts": res["parts"],
                "mode": mode, "patrol": ctl["patrol"], "nav": nav.status, "wp_idx": nav.idx, "wps": nav.wps,
                "sensors": {k: s.get(k) for k in ("snd", "flame", "metal", "dist", "temp", "hum")},
                "gps": {"lat": s.get("lat"), "lon": s.get("lon"), "sats": s.get("sats"), "hdg": s.get("hdg")},
                "vision": {"fps": round(vs["fps"], 1), "ok": vs["ok"], "msg": vs["msg"], "frames": res["vis_frames"],
                           "motion": round(vs["motion"], 2), "dets": [[n, round(c, 2)] for n, c in vs["dets"]]},
                "nodes": {"master": bool(sens or drv), "unified": bool(sens or drv),
                          "sensor": bool(sens or drv), "drive": bool(sens or drv), "lora": bool(s.get("lora"))},
                "arm": arm.state(),
                "cam": {"pan": arm.cam_pan, "tilt": arm.cam_tilt},
                "lora": {"last_tx": last_tx["payload"], "last_rx": last_rx["text"], "rssi": last_rx["rssi"]},
                "ssdv": ssdv_tx.status(),
                "security": {
                    "hmac_ok": sec_stats["hmac_ok"],
                    "hmac_bad": sec_stats["hmac_bad"],
                    "gps_spoof": nav.spoof_alert,
                    "gps_ok": gps_fix_ok,
                    "vault_count": vault.saved_count,
                    "vault_zeroized": vault.zeroized,
                    "outbox": len(outbox.items),
                    "has_local_photo": latest_local_thumb["jpg"] is not None,
                },
                "events": list(events),
            }
        except Exception:
            traceback.print_exc()
        time.sleep(max(0.0, 0.2 - (time.time() - t0)))


def rc_arm_loop():
    last = time.time()
    while True:
        now = time.time()
        try:
            if C.RC_ARM_ENABLED:
                arm.rc_update(link.get("drive", max_age=0.4), min(now - last, 0.2))
        except Exception:
            traceback.print_exc()
        last = now
        time.sleep(0.04)


# ---------------------------------------------------------------- web
app = Flask(__name__)


def _serve_with_hud():
    with open(os.path.join(C.WEB_DIR, "dashboard.html"), "r", encoding="utf-8", errors="replace") as f:
        html = f.read()
    hud_path = os.path.join(C.WEB_DIR, "hud_overlay.html")
    if os.path.exists(hud_path):
        with open(hud_path, "r", encoding="utf-8") as hf:
            snippet = hf.read()
        html = html.replace("</body>", snippet + "\n</body>")
    return Response(html, mimetype="text/html")


@app.route("/")
def index():
    return _serve_with_hud()


@app.route("/api/state")
def api_state():
    return jsonify(STATE)


@app.route("/api/threats")
def api_threats():
    return jsonify({"threats": list(threats_log), "total": len(threats_log)})


@app.route("/api/threats/stats")
def api_threat_stats():
    counts = {"CLEAR": 0, "WATCH": 0, "ALERT": 0, "FIRE": 0}
    for item in threats_log:
        counts[item["level"]] = counts.get(item["level"], 0) + 1
    return jsonify(counts)


@app.route("/api/ssdv/latest.jpg")
def api_ssdv_latest():
    jpg = latest_local_thumb["jpg"]
    if not jpg:
        return Response(status=204)
    return Response(jpg, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


@app.route("/api/cmd", methods=["POST"])
def api_cmd():
    return jsonify(handle_cmd(request.get_json(force=True, silent=True) or {}))


@app.route("/api/shutdown", methods=["POST", "GET"])
def api_shutdown():
    return jsonify(handle_cmd({"cmd": "shutdown_pi"}))


@app.route("/api/reboot", methods=["POST", "GET"])
def api_reboot():
    return jsonify(handle_cmd({"cmd": "reboot_pi"}))


@app.route("/video")
def video():
    def gen():
        while True:
            jpg = vision.jpg
            if jpg:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
            time.sleep(0.12)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    link.start()
    vision.start()
    threading.Thread(target=brain, daemon=True).start()
    threading.Thread(target=rc_arm_loop, daemon=True).start()
    print("ABSR running. Open  http://<pi-ip>:%d  in a browser." % C.WEB_PORT)
    app.run(host="0.0.0.0", port=C.WEB_PORT, threaded=True)
