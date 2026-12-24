# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''測位点を原点とした平面上で多角形との距離を求める。'''

import math


def horizontal_sigma(covariance):
    '''水平共分散行列の最大固有値から標準偏差を求める。'''
    east, correlation, north = covariance[0], covariance[1], covariance[4]
    largest = (east + north + math.sqrt((east - north) ** 2 + 4 * correlation ** 2)) / 2
    return math.sqrt(largest)


def to_local(lat0, lon0, lat, lon):
    '''WGS84の曲率半径を使い、東向きと北向きの距離に変換する。'''
    semi_major = 6378137.0
    flattening = 1 / 298.257223563
    eccentricity_squared = flattening * (2 - flattening)
    latitude = math.radians(lat0)
    factor = 1 - eccentricity_squared * math.sin(latitude) ** 2
    meridian = semi_major * (1 - eccentricity_squared) / factor ** 1.5
    prime_vertical = semi_major / math.sqrt(factor)
    east = prime_vertical * math.cos(latitude) * math.radians(lon - lon0)
    north = meridian * math.radians(lat - lat0)
    return east, north


def unwrap_longitudes(lon0, lons):
    '''直前の経度からの差が±180度以内になるよう順番に連続化する。'''
    result = []
    previous = lon0
    for lon in lons:
        continuous = previous + (lon - previous + 180) % 360 - 180
        result.append(continuous)
        previous = continuous
    return result


def is_inside(polygon):
    '''原点から右向きの半直線と辺の交差数で内外を判定する。'''
    inside = False
    for index, (ax, ay) in enumerate(polygon):
        bx, by = polygon[(index + 1) % len(polygon)]
        if (ay > 0) != (by > 0):
            crossing = ax + (bx - ax) * (-ay) / (by - ay)
            if crossing > 0:
                inside = not inside
    return inside


def distance_to_segment(a, b):
    '''原点の射影を線分内に収めて最短距離を求める。'''
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return math.hypot(ax, ay)
    fraction = max(0.0, min(1.0, -(ax * dx + ay * dy) / length_squared))
    return math.hypot(ax + fraction * dx, ay + fraction * dy)


def signed_margin(lat, lon, polygon):
    '''全辺への最短距離を内側なら正、外側なら負で返す。'''
    longitudes = unwrap_longitudes(lon, [vertex[1] for vertex in polygon])
    local = [to_local(lat, lon, vertex[0], longitude)
             for vertex, longitude in zip(polygon, longitudes)]
    distance = min(distance_to_segment(vertex, local[(index + 1) % len(local)])
                   for index, vertex in enumerate(local))
    return distance if is_inside(local) else -distance
