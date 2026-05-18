from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


CONFIGURATION_FILE = 'Test.yaml'


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('msimu_cpp'),
        'config',
        CONFIGURATION_FILE
    )

    return LaunchDescription([
        Node(
            package='msimu_cpp',
            executable='mag_simu_node',
            name='mag_simu_node',
            output='screen',
            parameters=[config]
        )
    ])
