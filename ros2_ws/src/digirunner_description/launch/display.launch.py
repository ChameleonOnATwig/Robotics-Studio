import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('digirunner_description')
    xacro_path = os.path.join(share, 'urdf', 'digirunner.urdf.xacro')
    rviz_config = os.path.join(share, 'rviz', 'display.rviz')
    robot_description = xacro.process_file(xacro_path).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            additional_env={'QT_QPA_PLATFORM': 'xcb'},
        ),
    ])
