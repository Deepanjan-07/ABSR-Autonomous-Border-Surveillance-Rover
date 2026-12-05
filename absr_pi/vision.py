"""Camera + YOLOv8n ONNX detector + target streak/offset tracking + SSDV JPEG cropping."""
import os
import threading
import time

import cv2
import numpy as np

import config as C

NAMES = ["person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
         "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog",
         "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella",
         "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
         "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle",
         "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich",
         "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
         "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
         "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book",
         "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"]

WATCH = (C.PERSON_CLASSES | C.VEHICLE_CLASSES | C.ANIMAL_CLASSES | C.OBJECT_CLASSES)
WATCH_IDS = {i for i, n in enumerate(NAMES) if n in WATCH}


class Vision:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpg = None
        self.raw_frame = None
        self.dets = []          # [(name, confidence), ...]
        self.target = None      # {"cls": str, "conf": float, "cx": float (-1..1), "bbox": [x,y,w,h], "frames": int}
        self.vis_frames = 0     # consecutive persistent threat frames (person/vehicle)
        self._miss_grace = 0
        self.motion = 0.0       # 0..1
        self.fps = 0.0
        self.ok = False
        self.msg = "starting"
        self.moving = False
        self.overlay = ""
        self._prev = None
        self.net = None
        if os.path.exists(C.MODEL_PATH):
            try:
                self.net = cv2.dnn.readNetFromONNX(C.MODEL_PATH)
            except Exception as e:
                self.msg = "model error: %s" % e
        else:
            self.msg = "model not found: %s" % C.MODEL_PATH

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def snapshot(self):
        with self.lock:
            return {
                "dets": list(self.dets),
                "target": dict(self.target) if self.target else None,
                "vis_frames": self.vis_frames,
                "motion": self.motion,
                "fps": self.fps,
                "ok": self.ok,
                "msg": self.msg,
            }

    def capture_ssdv_jpg(self, max_bytes=None):
        """Crop tightly around primary threat target (or center) and compress under max_bytes for LoRa SSDV."""
        limit = max_bytes or getattr(C, "SSDV_MAX_BYTES", 1350)
        with self.lock:
            frame = None if self.raw_frame is None else self.raw_frame.copy()
            tgt = dict(self.target) if self.target else None

        if frame is None:
            return None
        fh, fw = frame.shape[:2]

        # Focus crop on primary detection bbox (+35% margin) so low-res LoRa image stays sharp on the target
        if tgt and tgt.get("bbox"):
            x, y, bw, bh = tgt["bbox"]
            pad_x, pad_y = int(bw * 0.35), int(bh * 0.35)
            x1 = max(0, x - pad_x)
            y1 = max(0, y - pad_y)
            x2 = min(fw, x + bw + pad_x)
            y2 = min(fh, y + bh + pad_y)
            if (x2 - x1) >= 48 and (y2 - y1) >= 48:
                crop = frame[y1:y2, x1:x2]
            else:
                crop = frame
        else:
            crop = frame

        for dims in ((128, 96), (112, 84), (96, 72)):
            thumb = cv2.resize(crop, dims, interpolation=cv2.INTER_AREA)
            for q in (36, 30, 24, 18, 14):
                ok, buf = cv2.imencode(".jpg", thumb, [cv2.IMWRITE_JPEG_QUALITY, q])
                if ok and len(buf) <= limit:
                    return buf.tobytes()
        ok, buf = cv2.imencode(".jpg", cv2.resize(crop, (96, 72)), [cv2.IMWRITE_JPEG_QUALITY, 10])
        return buf.tobytes() if ok else None

    # ------------------------------------------------------------------
    def _open(self):
        for idx in (C.CAMERA_INDEX, 0, 1, 2):
            if not os.path.exists("/dev/video%d" % idx):
                continue
            cap = cv2.VideoCapture(idx)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, C.FRAME_W)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, C.FRAME_H)
                ok, _ = cap.read()
                if ok:
                    return cap
            cap.release()
        return None

    def _detect(self, frame):
        h, w = frame.shape[:2]
        size = C.DETECT_SIZE
        blob = cv2.dnn.blobFromImage(frame, 1 / 255.0, (size, size), swapRB=True, crop=False)
        self.net.setInput(blob)
        out = self.net.forward()[0].T
        scores = out[:, 4:]
        ids = scores.argmax(axis=1)
        confs = scores.max(axis=1)
        keep = confs > C.DETECT_CONF
        boxes, cs, cls = [], [], []
        for b, c, i in zip(out[keep, :4], confs[keep], ids[keep]):
            if int(i) not in WATCH_IDS:
                continue
            cx, cy, bw, bh = b
            boxes.append([int((cx - bw / 2) * w / size), int((cy - bh / 2) * h / size),
                          int(bw * w / size), int(bh * h / size)])
            cs.append(float(c))
            cls.append(int(i))
        result = []
        if boxes:
            for k in cv2.dnn.NMSBoxes(boxes, cs, C.DETECT_CONF, 0.5):
                k = int(k)
                result.append((NAMES[cls[k]], cs[k], boxes[k]))
        return result

    def _motion(self, frame):
        g = cv2.GaussianBlur(cv2.cvtColor(cv2.resize(frame, (160, 120)), cv2.COLOR_BGR2GRAY), (9, 9), 0)
        m = 0.0
        if self._prev is not None and not self.moving:
            ratio = float((cv2.absdiff(g, self._prev) > 25).mean())
            m = min(1.0, ratio / 0.02)
        self._prev = g
        return m

    def _run(self):
        cap = None
        while True:
            if cap is None:
                cap = self._open()
                if cap is None:
                    self.ok = False
                    self.msg = "camera not found (check USB cable / ls /dev/video*)"
                    time.sleep(2)
                    continue
            t0 = time.time()
            ok, frame = cap.read()
            if not ok:
                cap.release()
                cap = None
                self.ok = False
                continue

            raw_copy = frame.copy()
            dets = []
            if self.net is not None:
                try:
                    dets = self._detect(frame)
                    self.msg = "running"
                except Exception as e:
                    self.msg = "detect error: %s" % e
            motion = self._motion(frame)

            # Update multi-frame threat persistence & primary target normalized offset (cx, cy)
            fh = max(1, frame.shape[0])
            fw = max(1, frame.shape[1])
            threat_dets = [(n, c, b) for n, c, b in dets if (n in C.PERSON_CLASSES or n in C.VEHICLE_CLASSES)]
            if threat_dets:
                # Prefer person over vehicle, then highest confidence
                threat_dets.sort(key=lambda item: (1 if item[0] in C.PERSON_CLASSES else 0, item[1]), reverse=True)
                tn, tc, tb = threat_dets[0]
                bx, by, bw, bh = tb
                cx_norm = ((bx + bw * 0.5) / fw - 0.5) * 2.0
                cy_norm = ((by + bh * 0.5) / fh - 0.5) * 2.0
                self.vis_frames += 1
                self._miss_grace = 2
                tgt = {"cls": tn, "conf": round(tc, 2), "cx": round(cx_norm, 3), "cy": round(cy_norm, 3),
                       "bbox": [bx, by, bw, bh], "frames": self.vis_frames}
            else:
                if self._miss_grace > 0:
                    self._miss_grace -= 1
                else:
                    self.vis_frames = 0
                tgt = None

            for name, conf, (x, y, bw, bh) in dets:
                col = (0, 0, 220) if name in C.PERSON_CLASSES else (0, 170, 255)
                cv2.rectangle(frame, (x, y), (x + bw, y + bh), col, 2)
                cv2.putText(frame, "%s %.2f" % (name, conf), (x, max(y - 6, 14)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
            if self.overlay:
                cv2.putText(frame, self.overlay, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            ok2, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            dt = time.time() - t0
            with self.lock:
                self.ok = True
                self.raw_frame = raw_copy
                self.dets = [(n, c) for n, c, _ in dets]
                self.target = tgt
                self.motion = motion
                self.fps = 0.8 * self.fps + 0.2 * (1.0 / dt if dt > 0 else 0)
                if ok2:
                    self.jpg = jpg.tobytes()
            if self.net is None:
                time.sleep(0.05)
