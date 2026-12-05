"""ABSR Security Module: LoRa HMAC Anti-Spoofing, Anti-Replay & At-Rest Vault Encryption.

Uses Python standard library primitives (HMAC-SHA256 + SHA-256-CTR Encrypt-then-MAC) so it
works identically on Raspberry Pi 4 and Windows Base Station with zero external pip installs.
"""
import hashlib
import hmac
import json
import os
import time
from datetime import datetime

try:
    import config as C
    _DEFAULT_PSK = getattr(C, "LORA_PSK", "ABSR-IRONCLAD-2026-KEY")
except Exception:
    _DEFAULT_PSK = "ABSR-IRONCLAD-2026-KEY"


def _psk_bytes(psk=None):
    val = _DEFAULT_PSK if psk is None else psk
    return val.encode("utf-8") if isinstance(val, str) else bytes(val)


def compute_tag(msg, psk=None, length=8):
    """Return truncated hex HMAC-SHA256 tag over an ASCII payload string."""
    mac = hmac.new(_psk_bytes(psk), msg.encode("utf-8"), hashlib.sha256).hexdigest()
    return mac[:length]


def sign_command(cmd_text, seq, psk=None):
    """Build authenticated LoRa command frame: C,<seq>,<CMD>|<hmac8>."""
    body = "C,%d,%s" % (int(seq), str(cmd_text).strip())
    return "%s|%s" % (body, compute_tag(body, psk=psk, length=8))


def sign_telemetry(body, psk=None):
    """Attach compact 8-char HMAC authentication tag to telemetry: <body>|<hmac8>."""
    return "%s|%s" % (body, compute_tag(body, psk=psk, length=8))


def verify_signed(frame, last_seq=None, psk=None, tag_len=8):
    """Verify '<body_with_seq>|<tag>' or command frame; enforces HMAC and monotonic sequence.

    Returns (ok: bool, body_or_cmd: str, seq: int|None, reason: str).
    """
    if "|" not in frame:
        return False, "", None, "UNSIGNED_PACKET"
    body, tag = frame.rsplit("|", 1)
    expected = compute_tag(body, psk=psk, length=tag_len)
    if not hmac.compare_digest(tag.lower(), expected.lower()):
        return False, "", None, "HMAC_MISMATCH"

    # Extract sequence number for replay protection if formatted as C,<seq>,<cmd> or A,<seq>,...
    parts = body.split(",")
    seq = None
    if len(parts) >= 2 and parts[0] in ("C", "A"):
        try:
            seq = int(parts[1])
        except ValueError:
            return False, "", None, "BAD_SEQ"
        if last_seq is not None and seq <= last_seq:
            return False, "", seq, "REPLAY_REJECTED"

    if parts[0] == "C" and len(parts) >= 3:
        return True, ",".join(parts[2:]), seq, "OK"
    return True, body, seq, "OK"


class _ReplayTracker:
    """Tracks monotonic sequence counters while allowing clean sender restarts (seq=0..2)."""

    def __init__(self):
        self.last_cmd_seq = None
        self.last_telem_seq = None

    def check_cmd(self, frame, psk=None):
        last = None
        if "|" in frame:
            parts = frame.rsplit("|", 1)[0].split(",")
            if len(parts) >= 2 and parts[0] == "C":
                try:
                    incoming = int(parts[1])
                    # Allow explicit sequence wrap/reboot reset only if sender restarted low
                    if self.last_cmd_seq is not None and self.last_cmd_seq > 50 and incoming <= 2:
                        last = None
                    else:
                        last = self.last_cmd_seq
                except ValueError:
                    pass
        ok, cmd, seq, reason = verify_signed(frame, last_seq=last, psk=psk, tag_len=8)
        if ok and seq is not None:
            self.last_cmd_seq = seq
        return ok, cmd, reason


def _keystream(enc_key, nonce, length):
    out = bytearray()
    counter = 0
    while len(out) < length:
        block = hashlib.sha256(enc_key + nonce + counter.to_bytes(4, "big")).digest()
        out.extend(block)
        counter += 1
    return bytes(out[:length])


class SecureVault:
    """Volatile RAM-keyed Encrypt-then-MAC (SHA-256-CTR + HMAC-SHA256) storage for Pi logs/photos."""

    MAGIC = b"ABSR1"

    def __init__(self, vault_dir, secret=None):
        self.vault_dir = vault_dir
        os.makedirs(self.vault_dir, exist_ok=True)
        root = _psk_bytes(secret)
        self._enc_key = hashlib.sha256(b"ENC:" + root).digest()
        self._mac_key = hashlib.sha256(b"MAC:" + root).digest()
        self.zeroized = False
        self.saved_count = 0
        self.chain_path = os.path.join(self.vault_dir, "evidence_chain.jsonl")
        self._prev_hash = self._load_last_hash()

    def _load_last_hash(self):
        if not os.path.exists(self.chain_path):
            return "GENESIS"
        try:
            with open(self.chain_path, "rb") as f:
                lines = f.read().splitlines()
            if lines:
                return json.loads(lines[-1].decode("utf-8")).get("sha256", "GENESIS")
        except Exception:
            pass
        return "GENESIS"

    def encrypt_bytes(self, plaintext):
        if self.zeroized or not self._enc_key:
            raise RuntimeError("Vault key zeroized")
        nonce = os.urandom(12)
        ks = _keystream(self._enc_key, nonce, len(plaintext))
        ct = bytes(a ^ b for a, b in zip(plaintext, ks))
        body = self.MAGIC + nonce + ct
        tag = hmac.new(self._mac_key, body, hashlib.sha256).digest()[:16]
        return body + tag

    def decrypt_bytes(self, blob):
        if self.zeroized or not self._enc_key:
            raise RuntimeError("Vault key zeroized")
        if len(blob) < len(self.MAGIC) + 12 + 16 or not blob.startswith(self.MAGIC):
            raise ValueError("Invalid vault blob")
        body, tag = blob[:-16], blob[-16:]
        expected = hmac.new(self._mac_key, body, hashlib.sha256).digest()[:16]
        if not hmac.compare_digest(tag, expected):
            raise ValueError("Tampered vault blob (HMAC mismatch)")
        nonce = body[len(self.MAGIC):len(self.MAGIC) + 12]
        ct = body[len(self.MAGIC) + 12:]
        ks = _keystream(self._enc_key, nonce, len(ct))
        return bytes(a ^ b for a, b in zip(ct, ks))

    def save_alert_photo(self, name, jpg_bytes, meta=None):
        """Encrypt snapshot as .enc and append SHA-256 hash-chain record."""
        if self.zeroized:
            return None
        enc_name = name + ".enc"
        enc_path = os.path.join(self.vault_dir, enc_name)
        with open(enc_path, "wb") as f:
            f.write(self.encrypt_bytes(jpg_bytes))
        self.saved_count += 1
        img_hash = hashlib.sha256(jpg_bytes).hexdigest()
        link_input = f"{self._prev_hash}|{name}|{img_hash}|{int(time.time())}".encode("utf-8")
        chain_hash = hashlib.sha256(link_input).hexdigest()
        entry = {
            "t": datetime.now().isoformat(timespec="seconds"),
            "file": enc_name,
            "bytes": len(jpg_bytes),
            "img_sha256": img_hash,
            "prev": self._prev_hash,
            "sha256": chain_hash,
            "meta": meta or {},
        }
        with open(self.chain_path, "a", encoding="utf-8") as cf:
            cf.write(json.dumps(entry) + "\n")
        self._prev_hash = chain_hash
        return enc_path

    def zeroize(self):
        """Emergency RAM key wipe on physical tamper / capture detection."""
        self._enc_key = b""
        self._mac_key = b""
        self.zeroized = True


class OutboxQueue:
    """Black-box persistent cache for alerts produced when RF/LoRa link is offline or degraded."""

    def __init__(self, path, max_items=100):
        self.path = path
        self.max_items = max_items
        self.items = []
        self._load()

    def _load(self):
        if os.path.exists(self.path):
            try:
                with open(self.path, "r", encoding="utf-8") as f:
                    self.items = json.load(f)
            except Exception:
                self.items = []

    def _save(self):
        try:
            with open(self.path, "w", encoding="utf-8") as f:
                json.dump(self.items[-self.max_items:], f)
        except Exception:
            pass

    def push(self, payload):
        self.items.append({"t": round(time.time(), 1), "payload": payload})
        if len(self.items) > self.max_items:
            self.items = self.items[-self.max_items:]
        self._save()

    def pop_one(self):
        if not self.items:
            return None
        item = self.items.pop(0)
        self._save()
        return item["payload"]
