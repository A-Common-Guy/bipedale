"""Who in the camera's view is "me": the panel's side of deploy/pi/who/who.py.

That service runs on the robot's host, owns the Pi camera and, while it is
switched on, finds the people in the picture and scores each against the
person enrolled; its boxes and scores are drawn into the preview the Overview
shows. This is its remote control: switch the recognition on and off, enrol,
forget, and read what it sees. Switched on here, it is kept on by asking
again every few seconds; a panel that is gone lets it run out, so the camera
and the processor are not left busy.
"""

from __future__ import annotations

import json
import time
import urllib.error
import urllib.request


class Who:
    def __init__(self, cfg: dict | None = None, clock=time.monotonic) -> None:
        cfg = cfg or {}
        self.url = f"http://{cfg.get('host', '127.0.0.1')}:{int(cfg.get('port', 8555))}"
        self.ttl_s = float(cfg.get("ttl_s", 20.0))
        self.timeout_s = float(cfg.get("timeout_s", 0.5))
        self.clock = clock
        self.on = False
        self._asked = -1e9
        self._seen: tuple[float, dict] | None = None

    def _call(self, path: str, body: dict | None = None) -> dict:
        data = None if body is None else json.dumps(body).encode()
        request = urllib.request.Request(self.url + path, data=data,
                                         headers={"Content-Type": "application/json"} if data else {})
        try:
            with urllib.request.urlopen(request, timeout=self.timeout_s) as answer:
                return json.loads(answer.read())
        except urllib.error.HTTPError as error:
            try:
                raise RuntimeError(json.loads(error.read()).get("error") or str(error)) from None
            except ValueError:
                raise RuntimeError(str(error)) from None
        except (OSError, ValueError) as error:
            raise RuntimeError(f"the recognition service does not answer ({getattr(error, 'reason', error)}): "
                               "on the robot that is deploy/pi/pi who") from None

    def act(self, verb: str) -> dict:
        """on, off, enrol or forget."""
        if verb == "on":
            self.on, self._asked = True, self.clock()
            status = self._call("/enable", {"ttl": self.ttl_s})
        elif verb == "off":
            self.on = False
            status = self._call("/disable", {})
        elif verb == "enrol":
            self.on, self._asked = True, self.clock()
            self._call("/enable", {"ttl": self.ttl_s})
            status = self._call("/enrol", {})
        elif verb == "forget":
            status = self._call("/forget", {})
        else:
            raise ValueError(f"no action who/{verb}")
        self._seen = (self.clock(), status)
        return self.status()

    def status(self) -> dict:
        """What the service sees, at most twice a second; {"error"} when it does not answer."""
        now = self.clock()
        try:
            if self.on and now - self._asked > self.ttl_s / 4:
                self._asked = now
                self._seen = (now, self._call("/enable", {"ttl": self.ttl_s}))
            elif self._seen is None or now - self._seen[0] > 0.45:
                self._seen = (now, self._call("/status"))
        except RuntimeError as error:
            self._seen = None
            return {"available": False, "on": self.on, "error": str(error)}
        return dict(self._seen[1], available=True, on=self.on)
