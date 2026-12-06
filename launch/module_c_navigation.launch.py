
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg_share = FindPackageShare('greenswip_robotics')

    # Nav2 configuration file
    nav2_config = PathJoinSubstitution([
        pkg_share,
        'config',
        'nav2_params_snippet.yaml'
    ])

    # Saved RViz configuration
    rviz_config = PathJoinSubstitution([
        pkg_share,
        'rviz',
        'module_c.rviz'
    ])

    # 1. Mock Nav2 server
    mock_nav2_node = Node(
        package='greenswip_robotics',
        executable='mock_nav2_server',
        name='mock_nav2_server',
        output='screen',
        parameters=[
            {'params_file': nav2_config}
        ]
    )

    # 2. Nav2 Commander waypoint task
    commander_node = Node(
        package='greenswip_robotics',
        executable='nav2_commander_task',
        name='nav2_commander_task',
        output='screen'
    )

    # 3. RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    return LaunchDescription([
        mock_nav2_node,
        commander_node,
        rviz_node
    ])
