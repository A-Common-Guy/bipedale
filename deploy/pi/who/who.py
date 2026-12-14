#!/usr/bin/env python3
"""The Pi camera on the robot's host: the panel's preview, and who in view is "me".

One process owns the camera (libcamera is on the host, not in the robot's
container, and gives the sensor to one process):

- the preview the panel shows, as sandro-camera.service's rpicam-vid gave it:
  JPEGs one after the other to whoever connects to 127.0.0.1:8554 (the panel's
  sandro_gui/camera.py). The sensor is on only while someone watches or the
  recognition runs.
- the recognition, while it is switched on: every person in the picture is
  found (NanoDet-Plus), described (an OSNet embedding and the torso's colours)
  and scored against the person enrolled (identity.py). The boxes and scores
  are drawn into the preview, so what it would decide is seen on the phone.
- a small HTTP control on 127.0.0.1:8555 for the panel: GET /status, POST
  /enable (kept on for `ttl` s: the panel asks again while it is wanted),
  /disable, /enrol (the next seconds of the largest person in view are "me"),
  /forget.
- a line of JSON per picture to UDP 127.0.0.1:8557, {"me": true|false, ...}:
  joy_teleop's `assist.follow_me_only` follows only while "me" is in view.

Kept away from the control loop as the streamer was: run it niced on cores
0-2, one inference thread. About 5 pictures a second with one person in view.

    who.py --models <dir> [--gallery me.npz] [--threads 1]
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from identity import Gallery, Settings, bearing, pick

WIDTH, HEIGHT = 640, 480
DETECT_W, DETECT_H = 320, 256           # the detector's input
ENROL_S = 4.0
MAX_PEOPLE = 3                          # described per picture; the largest ones


class Models:
    """The detector and the embedding network, loaded when first wanted."""

    def __init__(self, directory: Path, threads: int) -> None:
        import cv2
        import ncnn
        import onnxruntime as ort
        self.cv2, self.ncnn = cv2, ncnn
        cv2.setNumThreads(threads)
        self.net = ncnn.Net()
        self.net.opt.num_threads = threads
        self.net.load_param(str(directory / "ndp" / "nanodet-plus-m_416.param"))
        self.net.load_model(str(directory / "ndp" / "nanodet-plus-m_416.bin"))
        self.input, self.output = self.net.input_names()[0], self.net.output_names()[0]
        options = ort.SessionOptions()
        options.intra_op_num_threads, options.inter_op_num_threads = threads, 1
        options.log_severity_level = 3
        # Idle threads that spin cost a core while nothing is computed.
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.reid = ort.InferenceSession(str(directory / "osnet_x0_25_msmt17_b1.onnx"), options,
                                         providers=["CPUExecutionProvider"])
        self.reid_input = self.reid.get_inputs()[0].name
        points = []
        for stride in (8, 16, 32, 64):
            gw, gh = int(np.ceil(DETECT_W / stride)), int(np.ceil(DETECT_H / stride))
            xs, ys = np.meshgrid(np.arange(gw), np.arange(gh))
            points.append(np.stack([xs.ravel() * stride, ys.ravel() * stride, np.full(gw * gh, stride)], 1))
        self.grid = np.concatenate(points).astype(np.float32)
        self.bins = np.arange(8, dtype=np.float32)
        self.mean = np.array([0.485, 0.456, 0.406], np.float32) * 255
        self.std = np.array([0.229, 0.224, 0.225], np.float32) * 255

    def people(self, frame, threshold: float = 0.4) -> list[tuple[list[int], float]]:
        """The people in a BGR picture: ([x0, y0, x1, y1] in its pixels, confidence)."""
        cv2, ncnn = self.cv2, self.ncnn
        h, w = frame.shape[:2]
        mat = ncnn.Mat.from_pixels_resize(frame, ncnn.Mat.PixelType.PIXEL_BGR, w, h, DETECT_W, DETECT_H)
        mat.substract_mean_normalize([103.53, 116.28, 123.675], [0.017429, 0.017507, 0.017125])
        extractor = self.net.create_extractor()
        extractor.input(self.input, mat)
        out = np.array(extractor.extract(self.output)[1])
        score = out[:, 0]                                   # COCO class 0: person
        index = np.nonzero(score > threshold)[0]
        if not len(index):
            return []
        r = out[index, 80:112].reshape(-1, 4, 8)
        r = np.exp(r - r.max(2, keepdims=True))
        r /= r.sum(2, keepdims=True)
        d = (r * self.bins).sum(2) * self.grid[index, 2:3]
        sx, sy = w / DETECT_W, h / DETECT_H
        x0, y0 = (self.grid[index, 0] - d[:, 0]) * sx, (self.grid[index, 1] - d[:, 1]) * sy
        x1, y1 = (self.grid[index, 0] + d[:, 2]) * sx, (self.grid[index, 1] + d[:, 3]) * sy
        boxes = np.stack([x0, y0, x1 - x0, y1 - y0], 1)
        keep = cv2.dnn.NMSBoxes(boxes.tolist(), score[index].tolist(), threshold, 0.5)
        found = []
        for i in np.array(keep).ravel():
            box = [int(max(0, x0[i])), int(max(0, y0[i])), int(min(w - 1, x1[i])), int(min(h - 1, y1[i]))]
            if box[2] - box[0] >= 16 and box[3] - box[1] >= 32:
                found.append((box, float(score[index][i])))
        return found

    def describe(self, frame, box) -> tuple[np.ndarray, np.ndarray]:
        """(embedding, torso colour histogram) of the person in `box`."""
        cv2 = self.cv2
        crop = cv2.resize(frame[box[1]:box[3] + 1, box[0]:box[2] + 1], (128, 256))
        x = ((crop[:, :, ::-1].astype(np.float32) - self.mean) / self.std).transpose(2, 0, 1)[None]
        embedding = self.reid.run(None, {self.reid_input: np.ascontiguousarray(x)})[0][0]
        hsv = cv2.cvtColor(crop[40:168, 24:104], cv2.COLOR_BGR2HSV)
        hist = cv2.calcHist([hsv], [0, 1], None, [16, 16], [0, 180, 0, 256])
        return embedding, hist / (float(hist.sum()) + 1e-9)


class Who:
    def __init__(self, args) -> None:
        self.args = args
        self.settings = Settings(accept=args.accept, margin=args.margin, mirror=args.mirror)
        self.gallery_path = Path(args.gallery)
        self.gallery = Gallery.load(self.gallery_path)
        self.lock = threading.Lock()
        self.frame = None                   # the latest picture, BGR
        self.frame_seq = 0
        self.viewers: list[socket.socket] = []
        self.enabled_until = 0.0
        self.enrol_until = 0.0
        self.enrolling: Gallery | None = None
        self.people: list[dict] = []        # the last picture's people, for the preview and /status
        self.people_time = 0.0
        self.me: dict | None = None         # the last time "me" was seen
        self.rate = 0.0
        self.error: str | None = None
        self.models: Models | None = None
        self.teller = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.camera_on = False

    # State ------------------------------------------------------------------

    def enabled(self) -> bool:
        return time.monotonic() < self.enabled_until

    def wanted(self) -> bool:
        return bool(self.viewers) or self.enabled()

    def status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            me = dict(self.me, age_s=round(now - self.me["t"], 2)) if self.me else None
            if me:
                del me["t"]
            return {"enabled": self.enabled(), "camera": self.camera_on, "viewers": len(self.viewers),
                    "enrolled": self.gallery.count, "enrolling": now < self.enrol_until,
                    "people": self.people if now - self.people_time < 1.0 else [],
                    "me": me, "hz": round(self.rate, 1), "error": self.error,
                    "accept": self.settings.accept, "margin": self.settings.margin}

    def control(self, verb: str, body: dict) -> dict:
        now = time.monotonic()
        if verb == "enable":
            self.enabled_until = now + max(1.0, min(600.0, float(body.get("ttl", 20.0))))
        elif verb == "disable":
            self.enabled_until = 0.0
        elif verb == "enrol":
            with self.lock:
                self.enrolling, self.enrol_until = Gallery(), now + ENROL_S
            self.enabled_until = max(self.enabled_until, now + ENROL_S + 2.0)
        elif verb == "forget":
            with self.lock:
                self.gallery, self.me = Gallery(), None
            self.gallery_path.unlink(missing_ok=True)
        else:
            raise ValueError(f"no action {verb!r}")
        return self.status()

    # The camera -------------------------------------------------------------

    def camera_loop(self) -> None:
        import cv2
        from picamera2 import Picamera2
        camera = None
        while True:
            if not self.wanted():
                if camera is not None:
                    camera.stop()
                    camera.close()
                    camera, self.camera_on = None, False
                time.sleep(0.1)
                continue
            try:
                if camera is None:
                    camera = Picamera2()
                    # picamera2's RGB888 is B, G, R in memory: what OpenCV takes.
                    camera.configure(camera.create_video_configuration(
                        main={"size": (WIDTH, HEIGHT), "format": "RGB888"},
                        controls={"FrameDurationLimits": (int(1e6 / self.args.fps),) * 2}, buffer_count=2))
                    camera.start()
                    self.camera_on, self.error = True, None
                frame = camera.capture_array()
            except Exception as error:  # noqa: BLE001 - no camera must not end the service
                self.error = f"camera: {error}"
                if camera is not None:
                    try:
                        camera.close()
                    except Exception:  # noqa: BLE001
                        pass
                camera, self.camera_on = None, False
                time.sleep(2.0)
                continue
            with self.lock:
                self.frame, self.frame_seq = frame, self.frame_seq + 1
                viewers = list(self.viewers)
                people = self.people if time.monotonic() - self.people_time < 1.0 else []
                enrolling = time.monotonic() < self.enrol_until
            if viewers:
                shown = frame.copy()
                self.draw(cv2, shown, people, enrolling)
                ok, jpeg = cv2.imencode(".jpg", shown, [cv2.IMWRITE_JPEG_QUALITY, 60])
                if ok:
                    self.send(viewers, jpeg.tobytes())

    def draw(self, cv2, frame, people, enrolling) -> None:
        for p in people:
            colour = (80, 220, 80) if p["me"] else (170, 170, 170)
            x0, y0, x1, y1 = p["box"]
            cv2.rectangle(frame, (x0, y0), (x1, y1), colour, 3 if p["me"] else 1)
            label = f"{'me ' if p['me'] else ''}{p['score']:.2f}" if p["score"] is not None else "person"
            cv2.putText(frame, label, (x0 + 4, max(18, y0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
        if enrolling:
            cv2.putText(frame, "enrolling: stand in view, turn around once", (10, HEIGHT - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 200, 255), 2)

    def send(self, viewers, jpeg: bytes) -> None:
        for viewer in viewers:
            try:
                viewer.sendall(jpeg)
            except OSError:
                with self.lock:
                    if viewer in self.viewers:
                        self.viewers.remove(viewer)
                viewer.close()

    def stream_loop(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", self.args.stream_port))
        server.listen(4)
        while True:
            viewer, _ = server.accept()
            viewer.settimeout(2.0)          # a viewer that does not read is dropped, not waited for
            with self.lock:
                self.viewers.append(viewer)

    # The recognition --------------------------------------------------------

    def recognise_loop(self) -> None:
        seen_seq, period = -1, 1.0 / self.args.max_hz
        while True:
            started = time.monotonic()
            if not self.enabled():
                time.sleep(0.2)
                continue
            with self.lock:
                frame, seq = self.frame, self.frame_seq
            if frame is None or seq == seen_seq:
                time.sleep(0.02)
                continue
            seen_seq = seq
            try:
                if self.models is None:
                    self.models = Models(Path(self.args.models), self.args.threads)
                self.step(frame, started)
                self.error = None
            except Exception as error:  # noqa: BLE001 - one bad picture must not end the service
                self.error = f"recognition: {error}"
                time.sleep(1.0)
            took = time.monotonic() - started
            self.rate += 0.2 * (1.0 / max(took, period) - self.rate)
            time.sleep(max(0.0, period - took))

    def step(self, frame, now: float) -> None:
        found = self.models.people(frame)
        found.sort(key=lambda p: -(p[0][2] - p[0][0]) * (p[0][3] - p[0][1]))
        found = found[:MAX_PEOPLE]
        described = [self.models.describe(frame, box) for box, _ in found]
        with self.lock:
            enrolling = self.enrolling if now < self.enrol_until else None
            if enrolling is not None and described:
                enrolling.add(*described[0], self.settings.gallery)      # the largest person in view
            if self.enrolling is not None and now >= self.enrol_until:
                # Too few pictures of anybody: the enrolment before stays.
                if self.enrolling.count >= self.settings.min_enrol:
                    self.gallery, self.me = self.enrolling, None
                    self.gallery.save(self.gallery_path)
                self.enrolling = None
            gallery = self.gallery
        scores = [gallery.score(e, h, self.settings) for e, h in described] if gallery.count else []
        mine = pick([s[0] for s in scores], self.settings) if enrolling is None else None
        people = []
        for i, (box, confidence) in enumerate(found):
            people.append({"box": box, "confidence": round(confidence, 2),
                           "score": round(scores[i][0], 3) if scores else None,
                           "embedding": round(scores[i][1], 3) if scores else None,
                           "colour": round(scores[i][2], 3) if scores else None,
                           "bearing_rad": round(bearing(0.5 * (box[0] + box[2]), frame.shape[1], self.settings), 3),
                           "height_px": box[3] - box[1], "me": i == mine})
        with self.lock:
            self.people, self.people_time = people, time.monotonic()
            if mine is not None:
                self.me = dict(people[mine], t=time.monotonic())
        if self.args.tell_port:
            told = {"me": mine is not None, "people": len(people)}
            if mine is not None:
                told.update(bearing_rad=people[mine]["bearing_rad"], score=people[mine]["score"])
            try:
                self.teller.sendto(json.dumps(told).encode(), ("127.0.0.1", self.args.tell_port))
            except OSError:
                pass


def serve_control(who: Who, port: int) -> None:
    class Handler(BaseHTTPRequestHandler):
        def answer(self, code: int, body: dict) -> None:
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):  # noqa: N802
            self.answer(200, who.status()) if self.path == "/status" else self.answer(404, {"error": "no such page"})

        def do_POST(self):  # noqa: N802
            try:
                length = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(length) or b"{}") if length else {}
                self.answer(200, who.control(self.path.strip("/"), body))
            except (ValueError, TypeError) as error:
                self.answer(400, {"error": str(error)})

        def log_message(self, *args) -> None:
            pass

    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--models", required=True)
    parser.add_argument("--gallery", default=str(Path.home() / "sandro" / "who-me.npz"))
    parser.add_argument("--stream-port", type=int, default=8554)
    parser.add_argument("--control-port", type=int, default=8555)
    parser.add_argument("--tell-port", type=int, default=8557)
    parser.add_argument("--threads", type=int, default=1)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--max-hz", type=float, default=5.0)
    parser.add_argument("--accept", type=float, default=Settings.accept)
    parser.add_argument("--margin", type=float, default=Settings.margin)
    parser.add_argument("--mirror", action="store_true")
    who = Who(parser.parse_args())
    for target in (who.stream_loop, who.recognise_loop, lambda: serve_control(who, who.args.control_port)):
        threading.Thread(target=target, daemon=True).start()
    who.camera_loop()


if __name__ == "__main__":
    main()
