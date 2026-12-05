"""Serial link to the unified ESP32 (or dual nodes).
Each node prints JSON lines that start with {"n":"sensor",...} or {"n":"drive",...}.
With the unified single ESP32 architecture, both streams arrive on the same port!"""
import glob
import json
import threading
import time

import serial

import config as C


class Link:
    def __init__(self):
        self.nodes = {}        # "drive" / "sensor" -> open serial port
        self.data = {}         # "drive" / "sensor" -> latest JSON message
        self.stamp = {}        # "drive" / "sensor" -> timestamp
        self.rx = []           # LoRa messages received by the sensor node
        self.lock = threading.Lock()
        self.wlock = threading.Lock()
        self._watched = set()

    def start(self):
        # Continuously watch for USB serial hotplug / re-enumeration (/dev/ttyUSB0 -> /dev/ttyUSB1)
        threading.Thread(target=self._watch_ports, daemon=True).start()

    def _watch_ports(self):
        import sys
        while True:
            ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
            if not ports and sys.platform.startswith("win") and not self._watched:
                ports = [f"COM{i}" for i in range(1, 20)]
            for port in ports:
                if port not in self._watched:
                    self._watched.add(port)
                    threading.Thread(target=self._reader, args=(port,), daemon=True).start()
            time.sleep(2.0)

    def _reader(self, port):
        while True:
            ser = None
            assigned_names = set()
            try:
                ser = serial.Serial(port, C.BAUD, timeout=0.5)
                while True:
                    line = ser.readline().decode(errors="ignore").strip()
                    if not line.startswith("{"):
                        continue
                    try:
                        msg = json.loads(line)
                    except ValueError:
                        continue
                    n = msg.get("n")
                    if n not in ("sensor", "drive", "unified"):
                        continue

                    # If unified message, populate both or individual
                    if n == "unified":
                        with self.lock:
                            self.nodes["drive"] = ser
                            self.nodes["sensor"] = ser
                            assigned_names.add("drive")
                            assigned_names.add("sensor")
                            if "drive" in msg:
                                self.data["drive"] = msg["drive"]
                                self.stamp["drive"] = time.time()
                            if "sensor" in msg:
                                self.data["sensor"] = msg["sensor"]
                                self.stamp["sensor"] = time.time()
                        continue

                    # Register serial port for this node name
                    with self.lock:
                        self.nodes[n] = ser
                        assigned_names.add(n)

                    if "boot" in msg:
                        continue

                    with self.lock:
                        if "rx" in msg:
                            self.rx.append(msg)
                        else:
                            self.data[n] = msg
                            self.stamp[n] = time.time()
            except Exception:
                pass
            finally:
                with self.lock:
                    for name in assigned_names:
                        if self.nodes.get(name) is ser:
                            self.nodes.pop(name, None)
                try:
                    if ser:
                        ser.close()
                except Exception:
                    pass
            time.sleep(2)

    def get(self, name, max_age=1.5):
        """Latest message from a node, or None if it is silent / unplugged."""
        with self.lock:
            if time.time() - self.stamp.get(name, 0) > max_age:
                return None
            return dict(self.data[name])

    def online(self, name):
        return self.get(name) is not None

    def send(self, name, text):
        ser = self.nodes.get(name)
        if not ser:
            return False
        try:
            with self.wlock:
                ser.write((text + "\n").encode())
            return True
        except Exception:
            return False

    def pop_rx(self):
        with self.lock:
            out, self.rx = self.rx, []
        return out
