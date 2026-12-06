
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg_share = FindPackageShare('greenswip_robotics')

    ekf_config = PathJoinSubstitution([
        pkg_share,
        'config',
        'ekf_buggy.yaml'
    ])

    rviz_config = PathJoinSubstitution([
        pkg_share,
        'rviz',
        'module_A.rviz'
    ])

    mock_sensor_node = Node(
        package='greenswip_robotics',
        executable='mock_sensors',
        name='mock_sensors',
        output='screen'
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    return LaunchDescription([
        mock_sensor_node,
        ekf_node,
        rviz_node
    ])
