# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''測位の利用可否と状態判定の境界を確認する。'''

import math

import pytest
from sensor_msgs.msg import NavSatFix

from gnss_fence.fence_monitor import classify, is_usable
from gnss_fence.geometry import horizontal_sigma


def make_fix():
    '''正常な測位データを作る。'''
    fix = NavSatFix()
    fix.status.status = 0
    fix.latitude = 35.0
    fix.longitude = 140.0
    fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    fix.position_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    return fix


def test_usable():
    assert is_usable(make_fix())


@pytest.mark.parametrize('latitude', [-90.0, 90.0])
@pytest.mark.parametrize('longitude', [-180.0, 180.0])
def test_coordinate_limits(latitude, longitude):
    fix = make_fix()
    fix.latitude, fix.longitude = latitude, longitude
    assert is_usable(fix)


@pytest.mark.parametrize('field, value', [
    ('latitude', math.nan), ('latitude', math.inf), ('latitude', -math.inf),
    ('latitude', -90.1), ('latitude', 90.1),
    ('longitude', math.nan), ('longitude', math.inf), ('longitude', -math.inf),
    ('longitude', -180.1), ('longitude', 180.1),
    ('position_covariance_type', NavSatFix.COVARIANCE_TYPE_UNKNOWN),
])
def test_unusable_field(field, value):
    fix = make_fix()
    setattr(fix, field, value)
    assert not is_usable(fix)


def test_no_fix():
    fix = make_fix()
    fix.status.status = -1
    assert not is_usable(fix)


@pytest.mark.parametrize('index', [0, 4])
@pytest.mark.parametrize('value', [0.0, -1.0, math.nan, math.inf, -math.inf])
def test_unusable_variance(index, value):
    fix = make_fix()
    fix.position_covariance[index] = value
    assert not is_usable(fix)


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_unusable_correlation(value):
    fix = make_fix()
    fix.position_covariance[1] = value
    assert not is_usable(fix)


def test_vertical_ignored():
    fix = make_fix()
    for index in [2, 5, 6, 7, 8]:
        fix.position_covariance[index] = math.nan
    assert is_usable(fix)


@pytest.mark.parametrize('margin, expected', [
    (-2.1, 'outside'), (-2.0, 'uncertain'), (0.0, 'uncertain'),
    (2.0, 'uncertain'), (2.1, 'inside'),
])
def test_classify(margin, expected):
    assert classify(margin, 1.0, 2.0) == expected


def test_large_horizontal_sigma():
    assert horizontal_sigma([1e200, 1e200, 0, 0, 1e200]) == pytest.approx(
        math.sqrt(2e200))
