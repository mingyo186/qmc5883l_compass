# Copyright 2025 The qmc5883l_compass Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Launch file for qmc5883l_compass package."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for QMC5883L compass node."""
    pkg_dir = get_package_share_directory('qmc5883l_compass')
    default_params = os.path.join(pkg_dir, 'config', 'qmc5883l_params.yaml')

    return LaunchDescription([
        # ── Launch arguments (override on CLI) ────────
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to the parameter YAML file',
        ),

        # ── QMC5883L Compass Node ────────────────────
        Node(
            package='qmc5883l_compass',
            executable='qmc5883l_node.py',
            name='qmc5883l_compass_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
            remappings=[
                ('mag/data', 'mag/data'),
            ],
        ),
    ])
