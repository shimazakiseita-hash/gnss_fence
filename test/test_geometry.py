# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''幾何計算と経度の連続化を確認する。'''

import math

import pytest

from gnss_fence.geometry import (
    distance_to_segment,
    horizontal_sigma,
    is_inside,
    parse_polygon,
    signed_margin,
    to_local,
    unwrap_longitudes,
)


SQUARE = [(35.0, 140.0), (35.0, 140.0011),
          (35.0009, 140.0011), (35.0009, 140.0)]
CONCAVE = [(35, 140), (35, 140.002), (35.001, 140.002),
           (35.001, 140.001), (35.002, 140.001), (35.002, 140)]
DATELINE = [(0, 179.999), (0, -179.999),
            (0.001, -179.999), (0.001, 179.999)]


@pytest.mark.parametrize('east, north, correlation, expected', [
    (4, 1, 0, 2),
    (1, 4, 0, 2),
    (2, 2, 1, math.sqrt(3)),
    (2, 2, -1, math.sqrt(3)),
])
@pytest.mark.parametrize('up, east_up, north_up', [(1, 0, 0), (100, 0, 0), (100, 3, -4)])
def test_horizontal_sigma(east, north, correlation, expected, up, east_up, north_up):
    covariance = [east, correlation, east_up, correlation, north, north_up,
                  east_up, north_up, up]
    assert horizontal_sigma(covariance) == pytest.approx(expected)


@pytest.mark.parametrize('reverse', [False, True])
@pytest.mark.parametrize('polygon, lat, lon, expected', [
    (SQUARE, 35.00045, 140.00055, 49.92),
    (SQUARE, 35.00045, 140.0020, -82.16),
    (SQUARE, 35.00045, 140.00002, 1.83),
    (CONCAVE, 35.0015, 140.0015, -45.64),
    (CONCAVE, 35.0015, 140.0005, 45.64),
    (DATELINE, 0.0005, 180.0, 55.29),
    (DATELINE, 0.0005, -180.0, 55.29),
])
def test_signed_margin(polygon, lat, lon, expected, reverse):
    vertices = polygon[::-1] if reverse else polygon
    assert signed_margin(lat, lon, vertices) == pytest.approx(expected, abs=0.01)


def test_opposite_longitude():
    assert signed_margin(35.00045, -39.99945, SQUARE) < 0


def test_on_edge():
    assert abs(signed_margin(35.0, 140.0005, SQUARE)) <= 1e-6


def test_nearest_vertex():
    east, north = to_local(34.999, 139.999, *SQUARE[0])
    expected = -math.hypot(east, north)
    assert signed_margin(34.999, 139.999, SQUARE) == pytest.approx(expected, abs=0.01)


@pytest.mark.parametrize('a, b, expected', [
    ((-2, 3), (2, 3), 3),
    ((3, 4), (6, 8), 5),
    ((6, 8), (3, 4), 5),
    ((3, 4), (3, 4), 5),
    ((0, 0), (0, 0), 0),
])
def test_distance_to_segment(a, b, expected):
    assert distance_to_segment(a, b) == pytest.approx(expected, abs=0.01)


def test_to_local():
    assert to_local(0, 0, 0.001, 0.001) == pytest.approx(
        (111.319490793, 110.574275822), abs=0.01)
    assert to_local(35, 140, 35, 140) == (0, 0)
    assert to_local(0, 0, 0, 360)[0] == pytest.approx(40075016.6856, abs=0.01)


def test_unwrap_longitudes():
    assert unwrap_longitudes(180, [179, -179, -178, 179]) == [179, 181, 182, 179]
    assert unwrap_longitudes(0, []) == []
    assert unwrap_longitudes(720, [-179, 179, -179]) == [541, 539, 541]
    assert unwrap_longitudes(-39.99945, [p[1] for p in SQUARE]) == pytest.approx(
        [140, 140.0011, 140.0011, 140], abs=0.01)


@pytest.mark.parametrize('reverse', [False, True])
def test_is_inside(reverse):
    inside = [(-2, -2), (2, -2), (2, 1), (-1, 1), (-1, 2), (-2, 2)]
    outside = [(-2, -2), (2, -2), (2, -1), (-1, -1), (-1, 2), (-2, 2)]
    assert is_inside(inside[::-1] if reverse else inside)
    assert not is_inside(outside[::-1] if reverse else outside)


@pytest.mark.parametrize('polygon', [
    SQUARE, SQUARE[::-1], CONCAVE, DATELINE,
    [(0, 0), (0, 0.0001), (0, 0.0002), (0.0002, 0.0002), (0.0002, 0)],
])
def test_parse_polygon(polygon):
    assert parse_polygon([value for vertex in polygon for value in vertex]) == polygon


@pytest.mark.parametrize('values, reason', [
    (None, 'polygon.*required'),
    ([], 'polygon.*three'),
    ([0, 0, 1], 'polygon.*pairs'),
    ([0, 0, 1, 1], 'polygon.*three'),
    ([91, 0, 0, 1, 1, 0], 'polygon.*range'),
    ([-91, 0, 0, 1, 1, 0], 'polygon.*range'),
    ([0, 181, 0, 1, 1, 0], 'polygon.*range'),
    ([0, -181, 0, 1, 1, 0], 'polygon.*range'),
    ([math.nan, 0, 0, 1, 1, 0], 'polygon.*range'),
    ([0, math.inf, 0, 1, 1, 0], 'polygon.*range'),
    ([0, 0, 0, 0, 1, 1], 'polygon.*same.*repeat'),
    ([0, 0, 0, 1, 1, 1, 0, 0], 'polygon.*same.*repeat'),
    ([0, 180, 0, -180, 1, 179], 'polygon.*same.*repeat'),
    ([0, 0, 1, 1, 0, 1, 1, 0], 'polygon.*intersection'),
    ([0, 0, 2, 3, 0, 3, 1, 0], 'polygon.*intersection'),
    ([0, 0, 0, 2, 2, 2, 0, 1, 2, 0], 'polygon.*intersection'),
    ([0, 0, 0.0001, 0.0001, 0.0002, 0.0002], 'polygon.*area'),
    ([0, 0, 0, 2, 0, 1, 1, 1, 1, 0], 'polygon.*intersection'),
    ([0, 0, 0, 2, 1, 2, 1, 0, 2, 0], 'polygon.*intersection'),
])
def test_parse_polygon_invalid(values, reason):
    with pytest.raises(ValueError, match=reason):
        parse_polygon(values)
