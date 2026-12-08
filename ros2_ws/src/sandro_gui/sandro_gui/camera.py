"""The preview camera: the Raspberry Pi camera on the CSI connector, for the Overview page.

The panel does not touch the camera. On the Pi's host, sandro-camera.service
(deploy/pi) keeps `rpicam-vid --listen` waiting on a local TCP port: the sensor
is off until someone connects, the Pi's hardware encoder makes the JPEGs, and
the process is niced and kept off the control loop's core. This reader
connects only while a browser watches, cuts the byte stream into JPEGs and
hands the latest to every viewer; when the last one leaves it closes the
connection, which ends the streamer (systemd arms it again).
"""

from __future__ import annotations

import socket
import threading
import time
from collections import deque

SOI, EOI = b"\xff\xd8\xff", b"\xff\xd9"
# More than this without one whole JPEG is not a stream of JPEGs.
MAX_BUFFER = 4 * 1024 * 1024


class CameraError(Exception):
    pass


def split_jpegs(buffer: bytearray) -> list[bytes]:
    """The whole JPEGs at the head of `buffer`, removed from it; the rest stays for later."""
    frames = []
    while True:
        start = buffer.find(SOI)
        if start < 0:
            del buffer[:max(0, len(buffer) - 2)]   # a marker may be split across reads
            break
        end = buffer.find(EOI, start + 3)
        if end < 0:
            del buffer[:start]
            break
        frames.append(bytes(buffer[start:end + 2]))
        del buffer[:end + 2]
    return frames


class Camera:
    def __init__(self, cfg: dict | None = None) -> None:
        cfg = cfg or {}
        self.address = (cfg.get("host", "127.0.0.1"), int(cfg.get("port", 8554)))
        # The stream stays open this long after the last viewer: a reload, or
        # snapshots asked one after the other, do not restart the sensor.
        self.linger_s = float(cfg.get("linger_s", 3.0))
        # How long the streamer may take to answer and to send a frame
        # (it re-arms within a second or two of the last viewer leaving).
        self.start_timeout_s = float(cfg.get("start_timeout_s", 8.0))
        self.cond = threading.Condition()
        self.frame: bytes | None = None
        self.seq = 0
        self.viewers = 0
        self.error: str | None = None
        self._running = False
        self._left = 0.0
        self._times: deque[float] = deque(maxlen=30)

    # Viewers --------------------------------------------------------------

    def attach(self) -> int:
        """A viewer arrives: the stream starts if it is not running. Returns the sequence to wait from."""
        with self.cond:
            self.viewers += 1
            if not self._running:
                self._start()
            return self.seq

    def detach(self) -> None:
        with self.cond:
            self.viewers -= 1
            self._left = time.monotonic()

    def next(self, seq: int, timeout: float) -> tuple[int, bytes | None]:
        """The frame after `seq`; (seq, None) when none came in time. Raises once the stream ended."""
        with self.cond:
            self.cond.wait_for(lambda: self.seq != seq or not self._running, timeout=timeout)
            if self.seq != seq and self.frame is not None:
                return self.seq, self.frame
            if not self._running:
                raise CameraError(self.error or "the camera stream stopped")
            return seq, None

    def status(self) -> dict:
        with self.cond:
            times = list(self._times)
            rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 2 and times[-1] > times[0] else None
            return {"streaming": self._running and self.frame is not None, "viewers": self.viewers,
                    "error": self.error, "fps": rate,
                    "frame_bytes": len(self.frame) if self.frame else None}

    # The reader -----------------------------------------------------------

    def _start(self) -> None:   # with self.cond held
        self._running = True
        self.error = None
        self._times.clear()
        threading.Thread(target=self._run, name="camera", daemon=True).start()

    def _wanted(self) -> bool:
        with self.cond:
            return self.viewers > 0 or time.monotonic() - self._left < self.linger_s

    def _open(self) -> socket.socket:
        deadline = time.monotonic() + self.start_timeout_s
        while True:
            try:
                return socket.create_connection(self.address, timeout=2.0)
            except OSError as error:
                if time.monotonic() > deadline or not self._wanted():
                    raise CameraError(
                        f"no camera streamer on {self.address[0]}:{self.address[1]} ({error}): on the "
                        "robot that is sandro-camera.service (deploy/pi/pi camera)") from error
                time.sleep(0.5)

    def _run(self) -> None:
        sock, error = None, None
        try:
            sock = self._open()
            sock.settimeout(1.0)
            buffer = bytearray()
            last = time.monotonic()
            while self._wanted():
                try:
                    data = sock.recv(65536)
                except TimeoutError:
                    if time.monotonic() - last > self.start_timeout_s:
                        error = "the camera streamer sends no pictures"
                        break
                    continue
                if not data:
                    error = "the camera streamer closed the stream"
                    break
                buffer += data
                frames = split_jpegs(buffer)
                if frames:
                    last = time.monotonic()
                    with self.cond:
                        self.frame = frames[-1]
                        self.seq += 1
                        self._times.append(last)
                        self.cond.notify_all()
                elif len(buffer) > MAX_BUFFER:
                    error = "the camera streamer does not send JPEGs"
                    break
        except CameraError as failure:
            error = str(failure)
        except OSError as failure:
            error = f"camera stream: {failure}"
        finally:
            if sock is not None:
                sock.close()
            with self.cond:
                self.frame = None
                self.error = error
                self._times.clear()
                # A viewer that arrived while this was closing down gets a new stream.
                if error is None and self.viewers > 0:
                    self._start()
                else:
                    self._running = False
                self.cond.notify_all()
