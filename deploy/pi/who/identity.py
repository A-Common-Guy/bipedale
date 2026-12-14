"""Who of the people in view is the one enrolled (numpy only; no camera, no models).

A person is described by two things taken from their box in the image: an
embedding from a re-identification network (OSNet: what the clothes and the
build look like, a unit vector) and a colour histogram of the torso. Enrolling
keeps a few seconds of both. Afterwards every person in view gets a score
against that, and one is "me" when its score is high enough and clearly above
everybody else's. What is not clear is nobody: following the wrong person is
worse than standing still.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Settings:
    accept: float = 0.72           # the least score that is me
    margin: float = 0.06           # and this much above the next person in view
    weight_hist: float = 0.25      # share of the colour histogram in the score
    gallery: int = 40              # embeddings kept from enrolling
    min_enrol: int = 6             # fewer samples than this is not an enrolment
    hfov_deg: float = 53.5         # the camera's horizontal field of view (OV5647, full width)
    mirror: bool = False           # the picture is mirrored left to right (camera mounted that way)


def unit(vector) -> np.ndarray:
    vector = np.asarray(vector, np.float32).ravel()
    return vector / (float(np.linalg.norm(vector)) + 1e-9)


def bearing(centre_x: float, width: float, s: Settings) -> float:
    """rad to the left of straight ahead of a column of the picture."""
    focal = 0.5 * width / math.tan(math.radians(0.5 * s.hfov_deg))
    offset = centre_x - 0.5 * width
    return math.atan2(offset if s.mirror else -offset, focal)


@dataclass
class Gallery:
    embeddings: list = field(default_factory=list)
    hist: np.ndarray | None = None
    count: int = 0

    def add(self, embedding, hist, limit: int) -> None:
        if len(self.embeddings) < limit:
            self.embeddings.append(unit(embedding))
        hist = np.asarray(hist, np.float32)
        self.hist = hist.copy() if self.hist is None else (self.hist * self.count + hist) / (self.count + 1)
        self.count += 1

    def score(self, embedding, hist, s: Settings) -> tuple[float, float, float]:
        """(score, embedding similarity, histogram similarity), each 0..1 for a person."""
        if not self.embeddings:
            return 0.0, 0.0, 0.0
        cos = float(np.max(np.stack(self.embeddings) @ unit(embedding)))
        # Bhattacharyya coefficient of two histograms that each sum to 1.
        colour = float(np.sum(np.sqrt(np.clip(self.hist, 0, None) * np.clip(np.asarray(hist, np.float32), 0, None))))
        return (1.0 - s.weight_hist) * max(cos, 0.0) + s.weight_hist * colour, cos, colour

    def save(self, path) -> None:
        np.savez(path, embeddings=np.stack(self.embeddings) if self.embeddings else np.zeros((0, 1), np.float32),
                 hist=self.hist if self.hist is not None else np.zeros((1,), np.float32), count=self.count)

    @classmethod
    def load(cls, path) -> "Gallery":
        try:
            with np.load(path) as data:
                count = int(data["count"])
                if count <= 0:
                    return cls()
                return cls([row for row in data["embeddings"]], data["hist"], count)
        except (OSError, ValueError, KeyError):
            return cls()


def pick(scores: list[float], s: Settings) -> int | None:
    """Which of the people in view is me, by their scores; None when nobody clearly is."""
    if not scores:
        return None
    order = sorted(range(len(scores)), key=lambda i: -scores[i])
    best = order[0]
    if scores[best] < s.accept:
        return None
    if len(order) > 1 and scores[best] - scores[order[1]] < s.margin:
        return None
    return best
