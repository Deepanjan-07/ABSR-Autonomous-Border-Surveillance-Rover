"""ABSR Ground Station (runs on Operator Laptop, offline over 433 MHz LoRa).

Features:
  - Receives authenticated LoRa telemetry ('A,...|<hmac8>') & blocks tampered/unverified spoofs
  - Reassembles live SSDV compressed Threat Photos sent over 433 MHz LoRa ('I,...|<tag6>')
  - Sends HMAC-SHA256 signed commands ('C,<seq>,<CMD>|<hmac8>') over serial -> LoRa -> Rover

Usage:
    python ground_station.py            (auto-finds ESP32 COM port)
    python ground_station.py COM5       (explicit port)
Open http://localhost:5001
"""
import os
import sys
import threading
import time
from datetime import datetime

import serial
import serial.tools.list_ports
from flask import Flask, Response, jsonify, request

import config as C
from security import sign_command, verify_signed
from ssdv import SsdvReceiver

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
ser = None
tx_seq = 1
ssdv_rx = SsdvReceiver(psk=getattr(C, "LORA_PSK", None))
sec_stats = {"hmac_ok": 0, "hmac_bad": 0}
threats_log = []

state = {
    "local": False, "level": "CLEAR", "tier": 0, "tier_label": "CLEAR",
    "score": 0, "cls": "", "mods": [], "mode": "LoRa",
    "patrol": False, "nav": "remote - data arrives by LoRa", "wps": [], "wp_idx": 0,
    "sensors": {}, "gps": {}, "nodes": {}, "lora": {}, "events": [],
    "vision": {}, "arm": None, "ssdv": ssdv_rx.status(),
    "security": {"hmac_ok": 0, "hmac_bad": 0, "gps_spoof": False, "gps_ok": False},
}
last_level = "CLEAR"


def add_event(text):
    state["events"].insert(0, [datetime.now().strftime("%H:%M:%S"), text])
    del state["events"][40:]


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    for p in serial.tools.list_ports.comports():
        d = (p.description or "").lower()
        if any(k in d for k in ("cp210", "ch340", "usb serial", "usb-serial", "uart")):
            return p.device
    ports = list(serial.tools.list_ports.comports())
    return ports[0].device if ports else None


def parse_telemetry(payload):
    """A,seq,LEVEL,score,class,lat,lon,sats,patrol,temp[,mods,heading][|hmac8]"""
    global last_level
    raw = payload
    if "|" in payload:
        ok, body, _seq, reason = verify_signed(payload, last_seq=None, psk=getattr(C, "LORA_PSK", None), tag_len=8)
        if not ok:
            sec_stats["hmac_bad"] += 1
            add_event("SPOOFED LoRa Telemetry Blocked (%s)" % reason)
            return
        sec_stats["hmac_ok"] += 1
        raw = body
    else:
        if getattr(C, "STRICT_LORA_AUTH", True):
            sec_stats["hmac_bad"] += 1
            add_event("UNSIGNED LoRa Telemetry Blocked")
            return

    f = raw.split(",")
    if len(f) < 10 or f[0] != "A":
        return
    level = f[2]
    tier = 3 if level == "FIRE" else (2 if level == "ALERT" else (1 if level == "WATCH" else 0))
    state.update(
        level=level, tier=tier,
        tier_label=("L%d: %s (LoRa)" % (tier, level)) if tier else "CLEAR",
        score=int(f[3]) / 100.0,
        cls="" if f[4] == "-" else f[4],
        patrol=(f[8] == "1"),
    )
    lat, lon = float(f[5]), float(f[6])
    sats = int(f[7])
    hdg = float(f[11]) if len(f) > 11 and f[11] != "-" else None
    state["gps"] = {"lat": lat if lat else None, "lon": lon if lon else None, "sats": sats, "hdg": hdg}
    names = {"c": "camera", "s": "sound", "m": "metal", "p": "proximity", "f": "flame"}
    state["mods"] = [names[ch] for ch in (f[10] if len(f) > 10 else "") if ch in names]
    if "metal" in state["mods"] and level == "ALERT":
        state["tier"] = 3
        state["tier_label"] = "L3: CRITICAL THREAT (METAL)"
    state["sensors"] = {"temp": None if f[9] == "-" else float(f[9])}
    state["nodes"] = {"sensor": True, "drive": True, "lora": True}
    state["security"].update({
        "hmac_ok": sec_stats["hmac_ok"],
        "hmac_bad": sec_stats["hmac_bad"],
        "gps_ok": bool(lat and sats >= getattr(C, "GPS_MIN_SATS", 3)),
    })

    if level != last_level:
        add_event("%s -> %s (%s)" % (last_level, level, state["cls"] or "probe"))
        threats_log.insert(0, {"t": datetime.now().strftime("%H:%M:%S"), "level": level, "tier": state["tier"],
                               "label": state["tier_label"], "cls": state["cls"], "score": state["score"],
                               "mods": state["mods"]})
        del threats_log[50:]
        last_level = level


def process_rx_line(line):
    """Process one 'RX,<rssi>,<snr>,<payload>' line from ground_station.ino."""
    if not line.startswith("RX,"):
        return
    parts = line.split(",", 3)
    if len(parts) < 4:
        return
    _, rssi_s, snr, payload = parts
    try:
        rssi = float(rssi_s)
    except ValueError:
        rssi = None

    state["lora"] = {"last_rx": payload[:48], "rssi": rssi, "snr": snr, "last_tx": state["lora"].get("last_tx", "")}
    state["t"] = time.time()

    if payload.startswith("I,"):
        res = ssdv_rx.feed(payload, rssi=rssi)
        state["ssdv"] = ssdv_rx.status()
        if res == "COMPLETE":
            add_event("LoRa Threat Photo #%d received (%d B, RSSI %s dBm)" % (
                ssdv_rx.latest_id, ssdv_rx.latest_bytes, rssi))
        elif res == "REJECTED":
            sec_stats["hmac_bad"] += 1
            add_event("SSDV chunk failed HMAC / JPEG check")
        return

    try:
        parse_telemetry(payload)
        state["ssdv"] = ssdv_rx.status()
    except Exception:
        pass


def reader():
    global ser
    while True:
        port = find_port()
        try:
            ser = serial.Serial(port, 115200, timeout=1)
            add_event("Connected to %s" % port)
            while True:
                line = ser.readline().decode(errors="ignore").strip()
                if line:
                    process_rx_line(line)
        except Exception as e:
            add_event("Serial problem: %s" % e)
            time.sleep(3)


app = Flask(__name__)


@app.route("/")
def index():
    with open(os.path.join(WEB_DIR, "dashboard.html"), "r", encoding="utf-8", errors="replace") as f:
        html = f.read()
    hud_path = os.path.join(WEB_DIR, "hud_overlay.html")
    if os.path.exists(hud_path):
        with open(hud_path, "r", encoding="utf-8") as hf:
            snippet = hf.read()
        html = html.replace("</body>", snippet + "\n</body>")
    return Response(html, mimetype="text/html")


@app.route("/api/state")
def api_state():
    state["age"] = round(time.time() - state["t"]) if state.get("t") else None
    state["ssdv"] = ssdv_rx.status()
    state["security"]["hmac_ok"] = sec_stats["hmac_ok"]
    state["security"]["hmac_bad"] = sec_stats["hmac_bad"]
    return jsonify(state)


@app.route("/api/ssdv/latest.jpg")
def api_ssdv_latest():
    if not ssdv_rx.latest_jpg:
        return Response(status=204)
    return Response(ssdv_rx.latest_jpg, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


@app.route("/api/threats")
def api_threats():
    return jsonify({"threats": list(threats_log), "total": len(threats_log)})


@app.route("/api/threats/stats")
def api_threat_stats():
    counts = {"CLEAR": 0, "WATCH": 0, "ALERT": 0, "FIRE": 0}
    for item in threats_log:
        counts[item["level"]] = counts.get(item["level"], 0) + 1
    return jsonify(counts)


@app.route("/api/cmd", methods=["POST"])
def api_cmd():
    global tx_seq
    d = request.get_json(force=True, silent=True) or {}
    c = d.get("cmd")
    cmd_map = {
        "stop": "STOP",
        "patrol": "PATROL" if d.get("on") else "HOLD",
        "rtb": "RTB",
        "snapshot": "SNAPSHOT",
        "ssdv_send": "SNAPSHOT",
    }
    text = cmd_map.get(c)
    if not text:
        return jsonify({"ok": False, "msg": "Command not supported over remote LoRa"})
    if ser and ser.is_open:
        tx_seq += 1
        signed = sign_command(text, tx_seq, psk=getattr(C, "LORA_PSK", None))
        ser.write(("TX,%s\n" % signed).encode("utf-8"))
        state["lora"]["last_tx"] = signed
        add_event("Sent Signed LoRa: %s (#%d)" % (text, tx_seq))
        return jsonify({"ok": True, "signed": signed})
    return jsonify({"ok": False, "msg": "Ground-station ESP32 is not connected"})


if __name__ == "__main__":
    threading.Thread(target=reader, daemon=True).start()
    print("Ground station running on http://localhost:%d" % getattr(C, "GS_PORT", 5001))
    app.run(host="0.0.0.0", port=getattr(C, "GS_PORT", 5001), threaded=True)
