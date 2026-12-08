"""The preview camera's reader: cutting the stream into JPEGs, and streaming only while watched."""

import socket
import threading
import time

import pytest

from sandro_gui.camera import Camera, CameraError, split_jpegs


def jpeg(body: bytes) -> bytes:
    return b"\xff\xd8\xff\xe0" + body + b"\xff\xd9"


def test_a_stream_is_cut_into_whole_jpegs_wherever_the_reads_fall():
    first, second = jpeg(b"one" * 50), jpeg(b"two" * 70)
    stream = b"\x00junk" + first + second + jpeg(b"three")[:6]
    for size in (1, 2, 3, 7, 64, len(stream)):
        buffer, frames = bytearray(), []
        for at in range(0, len(stream), size):
            buffer += stream[at:at + size]
            frames += split_jpegs(buffer)
        assert frames == [first, second], size
        assert bytes(buffer) == jpeg(b"three")[:6]       # the started picture waits for its end


class Streamer:
    """What rpicam-vid --listen is to the panel: one client, JPEGs until it leaves."""

    def __init__(self):
        self.server = socket.create_server(("127.0.0.1", 0))
        self.port = self.server.getsockname()[1]
        self.clients = 0
        self.serving = threading.Event()
        self.left = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                client, _ = self.server.accept()
            except OSError:
                return
            self.clients += 1
            self.left.clear()
            self.serving.set()
            try:
                n = 0
                while True:
                    client.sendall(jpeg(b"%d" % n))
                    n += 1
                    time.sleep(0.01)
            except OSError:
                pass
            finally:
                client.close()
                self.serving.clear()
                self.left.set()


def test_the_camera_streams_only_while_someone_watches():
    streamer = Streamer()
    camera = Camera({"port": streamer.port, "linger_s": 0.1, "start_timeout_s": 2.0})
    time.sleep(0.2)
    assert streamer.clients == 0                          # nobody watches: not even connected

    seq = camera.attach()
    seq, frame = camera.next(seq, 2.0)
    assert frame.startswith(b"\xff\xd8\xff") and frame.endswith(b"\xff\xd9")
    other = camera.attach()                               # a second browser shares the stream
    assert camera.next(other, 2.0)[1] is not None
    assert streamer.clients == 1 and camera.status()["viewers"] == 2
    camera.detach()
    time.sleep(0.4)
    assert streamer.serving.is_set()                      # one viewer left: still streaming
    camera.detach()
    assert streamer.left.wait(3.0)                        # the last one left: the stream is closed
    time.sleep(0.1)
    assert camera.status() == {"streaming": False, "viewers": 0, "error": None, "fps": None,
                               "frame_bytes": None}

    seq = camera.attach()                                 # and it starts again when asked
    assert camera.next(seq, 2.0)[1] is not None
    assert streamer.clients == 2
    camera.detach()
    streamer.server.close()


def test_a_missing_streamer_is_an_error_that_names_the_service():
    free = socket.create_server(("127.0.0.1", 0))
    port = free.getsockname()[1]
    free.close()
    camera = Camera({"port": port, "start_timeout_s": 0.3})
    seq = camera.attach()
    with pytest.raises(CameraError, match="sandro-camera.service"):
        camera.next(seq, 5.0)
    camera.detach()
    assert "sandro-camera.service" in camera.status()["error"]
