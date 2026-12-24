# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''GNSSの位置からフェンスの内外と境界までの距離を配信する。'''

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, String

from gnss_fence.geometry import signed_margin


class FenceMonitor(Node):
    def __init__(self):
        super().__init__('fence_monitor')
        polygon = self.declare_parameter('polygon', Parameter.Type.DOUBLE_ARRAY).value
        self.polygon = list(zip(polygon[::2], polygon[1::2]))
        self.state_publisher = self.create_publisher(String, 'fence/state', 10)
        self.margin_publisher = self.create_publisher(Float64, 'fence/margin', 10)
        self.subscription = self.create_subscription(
            NavSatFix, 'fix', self.on_fix, qos_profile_sensor_data)

    def on_fix(self, fix):
        margin = signed_margin(fix.latitude, fix.longitude, self.polygon)
        self.state_publisher.publish(String(data='inside' if margin > 0 else 'outside'))
        self.margin_publisher.publish(Float64(data=margin))


def main(args=None):
    try:
        rclpy.init(args=args)
        node = FenceMonitor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
