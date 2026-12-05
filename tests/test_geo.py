import pytest

from companion.geo import distance_m, offset


def test_offset_roundtrip():
    lat, lon = offset(50.45, 30.52, 300, -400)
    assert distance_m(50.45, 30.52, lat, lon) == pytest.approx(500, rel=1e-3)


def test_known_distance_kyiv_lviv():
    assert distance_m(50.4501, 30.5234, 49.8397, 24.0297) == pytest.approx(468_000, rel=0.01)
