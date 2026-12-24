# SPDX-FileCopyrightText: 2026 Seita Shimazaki
# SPDX-License-Identifier: BSD-3-Clause
'''設定ファイルを指定してフェンス監視ノードを起動する。'''

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    '''設定ファイルの引数と監視ノードを定義する。'''
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([
                FindPackageShare('gnss_fence'), 'config', 'sample.yaml',
            ]),
            description='フェンス監視ノードのパラメータファイル',
        ),
        Node(
            package='gnss_fence',
            executable='fence_monitor',
            name='fence_monitor',
            parameters=[LaunchConfiguration('config')],
            output='screen',
        ),
    ])
