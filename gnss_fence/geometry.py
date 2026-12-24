# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''測位点を原点とした平面上で多角形との距離を求める。'''

import math

LENGTH_TOLERANCE = 1e-6


def horizontal_sigma(covariance):
    '''水平共分散行列の最大固有値から標準偏差を求める。'''
    east, correlation, north = covariance[0], covariance[1], covariance[4]
    largest = (east + north + math.hypot(east - north, 2 * correlation)) / 2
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


def point_segment_distance(point, a, b):
    '''指定点を原点に移して線分までの距離を求める。'''
    return distance_to_segment((a[0] - point[0], a[1] - point[1]),
                               (b[0] - point[0], b[1] - point[1]))


def segments_intersect(a, b, c, d):
    '''端点の接触と辺どうしの交差を調べる。'''
    if min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
           point_segment_distance(c, a, b), point_segment_distance(d, a, b)
           ) <= LENGTH_TOLERANCE:
        return True

    def cross(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    return (cross(a, b, c) * cross(a, b, d) < 0
            and cross(c, d, a) * cross(c, d, b) < 0)


def parse_polygon(values):
    '''平らな緯度経度列を検査して頂点の列を返す。'''
    if values is None:
        raise ValueError('polygon is required.')
    if len(values) % 2:
        raise ValueError('polygon must contain latitude/longitude pairs.')
    if len(values) < 6:
        raise ValueError('polygon must have at least three vertices.')
    polygon = list(zip(values[::2], values[1::2]))
    if any(not math.isfinite(lat) or not -90 <= lat <= 90
           or not math.isfinite(lon) or not -180 <= lon <= 180 for lat, lon in polygon):
        raise ValueError('polygon coordinates must be finite and within range.')
    lat0 = sum(lat for lat, lon in polygon) / len(polygon)
    lon0 = polygon[0][1]
    longitudes = unwrap_longitudes(lon0, [lon for lat, lon in polygon])
    local = [to_local(lat0, lon0, lat, lon)
             for (lat, _), lon in zip(polygon, longitudes)]
    edges = list(zip(local, local[1:] + local[:1]))
    lengths = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in edges]
    if min(lengths) <= LENGTH_TOLERANCE:
        raise ValueError('polygon has the same consecutive vertices; '
                         'do not repeat the first vertex at the end.')
    for i, (a, b) in enumerate(edges):
        for j in range(i + 1, len(edges)):
            if j == i + 1 or (i == 0 and j == len(edges) - 1):
                continue
            if segments_intersect(a, b, *edges[j]):
                raise ValueError('polygon has a self-intersection or touching edges.')
    area = abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in edges)) / 2
    if area <= LENGTH_TOLERANCE * sum(lengths):
        raise ValueError('polygon has zero area.')
    return polygon
