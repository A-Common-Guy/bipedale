import math

import numpy as np
import pytest

from identity import Gallery, Settings, bearing, pick


def person(seed, noise=0.15, rng=None):
    """An embedding and a histogram of a person: the same seed is the same person, seen again."""
    base = np.random.default_rng(seed)
    again = rng or np.random.default_rng()
    e = base.normal(size=512) + noise * again.normal(size=512)
    h = np.abs(base.normal(size=(16, 16))) + noise * np.abs(again.normal(size=(16, 16)))
    return e, h / h.sum()


def enrolled(seed, s):
    gallery, rng = Gallery(), np.random.default_rng(100)
    for _ in range(12):
        gallery.add(*person(seed, rng=rng), s.gallery)
    return gallery


def test_me_scores_above_a_stranger_and_is_picked():
    s, rng = Settings(), np.random.default_rng(1)
    gallery = enrolled(7, s)
    me = gallery.score(*person(7, rng=rng), s)[0]
    other = gallery.score(*person(8, rng=rng), s)[0]
    assert me > s.accept > other
    assert pick([other, me], s) == 1
    assert pick([other], s) is None and pick([], s) is None


def test_two_who_look_alike_are_nobody():
    s = Settings()
    assert pick([0.80, 0.78], s) is None
    assert pick([0.80, 0.60], s) == 0


def test_nobody_enrolled_nobody_is_me():
    s = Settings()
    assert Gallery().score(*person(1), s) == (0.0, 0.0, 0.0)


def test_the_gallery_comes_back_from_its_file(tmp_path):
    s = Settings()
    gallery = enrolled(3, s)
    gallery.save(tmp_path / "me.npz")
    back = Gallery.load(tmp_path / "me.npz")
    probe = person(3, rng=np.random.default_rng(5))
    assert back.count == gallery.count and back.score(*probe, s) == pytest.approx(gallery.score(*probe, s))
    assert Gallery.load(tmp_path / "none.npz").count == 0
    Gallery().save(tmp_path / "empty.npz")
    assert Gallery.load(tmp_path / "empty.npz").count == 0


def test_bearing_is_left_positive_and_spans_the_field_of_view():
    s = Settings()
    assert bearing(320, 640, s) == 0.0
    assert bearing(0, 640, s) == pytest.approx(math.radians(s.hfov_deg / 2))
    assert bearing(640, 640, s) == pytest.approx(-math.radians(s.hfov_deg / 2))
    assert bearing(0, 640, Settings(mirror=True)) < 0
