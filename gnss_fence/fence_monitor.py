# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''GNSSの位置からフェンスの内外と境界までの距離を配信する。'''

import math
import signal
import sys
import threading

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.exceptions import InvalidParameterTypeException
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, String

from gnss_fence.geometry import horizontal_sigma, parse_polygon, signed_margin


def is_usable(fix):
    '''測位状態と水平位置および共分散の利用可否を調べる。'''
    covariance = fix.position_covariance
    return (fix.status.status >= 0
            and fix.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN
            and math.isfinite(fix.latitude) and -90 <= fix.latitude <= 90
            and math.isfinite(fix.longitude) and -180 <= fix.longitude <= 180
            and all(math.isfinite(covariance[index]) and covariance[index] > 0
                    for index in [0, 4])
            and math.isfinite(covariance[1]))


def classify(margin, sigma, k_sigma):
    '''境界までの距離と標準偏差から内外と不確実を判定する。'''
    threshold = k_sigma * sigma
    if margin > threshold:
        return 'inside'
    if margin < -threshold:
        return 'outside'
    return 'uncertain'


class FenceMonitor(Node):
    def __init__(self):
        super().__init__('fence_monitor')
        polygon = self.declare_parameter('polygon', Parameter.Type.DOUBLE_ARRAY).value
        self.polygon = parse_polygon(polygon)
        self.k_sigma = self.declare_parameter('k_sigma', 2.0).value
        self.timeout = self.declare_parameter('timeout', 2.0).value
        for name in ['k_sigma', 'timeout']:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and greater than zero.')
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_fix_time = self.steady_clock.now()
        self.state_publisher = self.create_publisher(String, 'fence/state', 10)
        self.margin_publisher = self.create_publisher(Float64, 'fence/margin', 10)
        self.subscription = self.create_subscription(
            NavSatFix, 'fix', self.on_fix, qos_profile_sensor_data)
        self.timer = self.create_timer(0.5, self.on_timer, clock=self.steady_clock)

    def on_fix(self, fix):
        self.last_fix_time = self.steady_clock.now()
        if not is_usable(fix):
            self.publish('unknown', math.nan)
            return
        margin = signed_margin(fix.latitude, fix.longitude, self.polygon)
        sigma = horizontal_sigma(fix.position_covariance)
        self.publish(classify(margin, sigma, self.k_sigma), margin)

    def on_timer(self):
        elapsed = (self.steady_clock.now() - self.last_fix_time).nanoseconds / 1e9
        if elapsed >= self.timeout:
            self.publish('unknown', math.nan)

    def publish(self, state, margin):
        self.state_publisher.publish(String(data=state))
        self.margin_publisher.publish(Float64(data=margin))


def main(args=None):
    stop_event = threading.Event()
    signal.signal(signal.SIGINT, lambda signum, frame: stop_event.set())
    signal.signal(signal.SIGTERM, lambda signum, frame: stop_event.set())
    try:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = FenceMonitor()
        except (ValueError, InvalidParameterTypeException) as error:
            print(f'fence_monitor: {error}', file=sys.stderr)
            return 1
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        # 0.5秒周期のタイマーがあるため、spin_once() は待ち続けない。
        while not stop_event.is_set():
            executor.spin_once()
    finally:
        # 終了間際に届く2回目の SIGINT で強制終了されないようにする。
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        rclpy.try_shutdown()
