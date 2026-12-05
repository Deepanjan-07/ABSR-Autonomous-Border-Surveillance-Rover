"""SSDV-style compressed threat photo transmission over 433 MHz LoRa.

Splits small alert JPEGs (~1.0-1.4 KB) into paced ASCII chunks compatible with
UNIFIED_ESP32.ino ('TX,I,<id>,<idx>,<total>,<b64>|<tag6>') under its 200-char limit,
and reassembles them with integrity verification on ground_station.py.
"""
import base64
import time

from security import compute_tag


class SsdvSender:
    """Queues an alert JPEG into LoRa-sized chunks and emits one per interval."""

    def __init__(self, chunk_chars=110, interval_s=0.70, psk=None):
        self.chunk_chars = chunk_chars
        self.interval_s = interval_s
        self.psk = psk
        self.img_id = 0
        self.queue = []        # list of full LoRa payload strings ("I,...")
        self.last_send = 0.0
        self.total_chunks = 0
        self.sent_chunks = 0

    def enqueue(self, jpg_bytes):
        if not jpg_bytes:
            return 0
        b64 = base64.b64encode(jpg_bytes).decode("ascii")
        parts = [b64[i:i + self.chunk_chars] for i in range(0, len(b64), self.chunk_chars)]
        total = len(parts)
        if total == 0 or total > 60:
            return 0
        self.img_id = (self.img_id + 1) % 100
        pkts = []
        for idx, chunk in enumerate(parts):
            body = "I,%d,%d,%d,%s" % (self.img_id, idx, total, chunk)
            tag = compute_tag(body, psk=self.psk, length=6)
            pkts.append("%s|%s" % (body, tag))
        # New critical alert supersedes incomplete older frame
        self.queue = pkts
        self.total_chunks = total
        self.sent_chunks = 0
        return total

    def active(self):
        return bool(self.queue)

    def step(self, now=None):
        """Return next wire payload string if ready to transmit, else None."""
        now = time.time() if now is None else now
        if not self.queue:
            return None
        if (now - self.last_send) < self.interval_s:
            return None
        self.last_send = now
        self.sent_chunks += 1
        return self.queue.pop(0)

    def status(self):
        return {
            "active": bool(self.queue),
            "img_id": self.img_id,
            "sent": self.sent_chunks,
            "total": self.total_chunks,
        }


class SsdvReceiver:
    """Reassembles authenticated 'I,<id>,<idx>,<total>,<b64>|<tag6>' frames into JPEG bytes."""

    def __init__(self, psk=None):
        self.psk = psk
        self.cur_id = None
        self.cur_total = 0
        self.chunks = {}
        self.started_at = 0.0
        self.last_rssi = None
        self.latest_jpg = None
        self.latest_at = None
        self.latest_id = None
        self.latest_bytes = 0
        self.completed_count = 0
        self.rejected_count = 0

    def feed(self, payload, rssi=None):
        """Process incoming 'I,...' LoRa payload. Returns 'CHUNK' | 'COMPLETE' | 'REJECTED' | 'IGNORE'."""
        if not payload.startswith("I,"):
            return "IGNORE"

        body = payload
        if "|" in payload:
            body, tag = payload.rsplit("|", 1)
            expected = compute_tag(body, psk=self.psk, length=6)
            if tag.lower() != expected.lower():
                self.rejected_count += 1
                return "REJECTED"

        parts = body.split(",", 4)
        if len(parts) != 5:
            return "IGNORE"
        try:
            img_id = int(parts[1])
            idx = int(parts[2])
            total = int(parts[3])
        except ValueError:
            return "IGNORE"
        b64_chunk = parts[4]
        if total <= 0 or idx < 0 or idx >= total:
            return "IGNORE"

        now = time.time()
        if self.cur_id != img_id or self.cur_total != total:
            self.cur_id = img_id
            self.cur_total = total
            self.chunks = {}
            self.started_at = now

        self.chunks[idx] = b64_chunk
        self.last_rssi = rssi

        if len(self.chunks) == total:
            joined = "".join(self.chunks[i] for i in range(total))
            try:
                raw = base64.b64decode(joined)
            except Exception:
                self.rejected_count += 1
                self.chunks = {}
                return "REJECTED"
            # Verify valid JPEG SOI marker before committing
            if not raw.startswith(b"\xff\xd8"):
                self.rejected_count += 1
                self.chunks = {}
                return "REJECTED"
            self.latest_jpg = raw
            self.latest_at = now
            self.latest_id = img_id
            self.latest_bytes = len(raw)
            self.completed_count += 1
            return "COMPLETE"

        return "CHUNK"

    def status(self):
        pct = int(100 * len(self.chunks) / self.cur_total) if self.cur_total else 0
        return {
            "receiving": bool(self.cur_total and len(self.chunks) < self.cur_total),
            "cur_id": self.cur_id,
            "got": len(self.chunks),
            "total": self.cur_total,
            "pct": pct,
            "has_photo": self.latest_jpg is not None,
            "latest_id": self.latest_id,
            "latest_at": self.latest_at,
            "latest_bytes": self.latest_bytes,
            "completed": self.completed_count,
            "rejected": self.rejected_count,
            "rssi": self.last_rssi,
        }
