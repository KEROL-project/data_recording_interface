#!/usr/bin/env python3
# Author: Alex Mitrevski

import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    data_dir = os.path.join(os.environ['HOME'], 'robot-data')

    return LaunchDescription([
        Node(
            package='data_collection_interface',
            executable='data_recorder',
            name='data_collection_interface',
            parameters=[
                {'data_dir': data_dir}
            ]
        )
    ])