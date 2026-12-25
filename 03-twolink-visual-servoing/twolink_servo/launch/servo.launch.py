import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('twolink_servo'), 'config', 'servo.yaml')
    return LaunchDescription([
        Node(package='twolink_servo', executable='servo_node', name='twolink_servo',
             parameters=[cfg], output='screen'),
    ])
