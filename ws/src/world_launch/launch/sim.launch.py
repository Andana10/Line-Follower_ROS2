"""
Launch utama simulasi line follower (ROS 2 Humble + Gazebo Fortress).

  ros2 launch line_follower_sim sim.launch.py
Argumen:
  controller:=true|false   jalankan node line follower (default true)
  rviz:=true|false         buka RViz (default false)
  image_view:=true|false   buka rqt_image_view untuk debug kamera (default true)
  headless:=true|false     Gazebo tanpa GUI (default false)
  x, y, yaw                pose awal robot (default = garis start)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('line_follower_sim')
    world = os.path.join(pkg, 'worlds', 'line_track.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'line_follower.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    ctrl_cfg = os.path.join(pkg, 'config', 'controller.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'line_follower.rviz')

    controller = LaunchConfiguration('controller')
    rviz = LaunchConfiguration('rviz')
    image_view = LaunchConfiguration('image_view')
    headless = LaunchConfiguration('headless')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]),
                                       value_type=str)

    gz_args = PythonExpression([
        "'-r -s ' if '", headless, "' == 'true' else '-r '"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [gz_args, world],
                          'on_exit_shutdown': 'true'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', 'line_follower', '-topic', 'robot_description',
                   '-x', LaunchConfiguration('x'),
                   '-y', LaunchConfiguration('y'),
                   '-z', '0.005',
                   '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    ir_array = Node(
        package='line_follower_sim', executable='ir_sensor_array',
        parameters=[ctrl_cfg],
        output='screen',
    )

    follower = Node(
        package='line_follower_sim', executable='line_follower',
        parameters=[ctrl_cfg],
        output='screen',
        condition=IfCondition(controller),
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    image_view_node = Node(
        package='rqt_image_view', executable='rqt_image_view',
        arguments=['/line_follower/debug_image'],
        condition=IfCondition(image_view),
    )

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('image_view', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('x', default_value='3.723'),
        DeclareLaunchArgument('y', default_value='0.800'),
        DeclareLaunchArgument('yaw', default_value='1.549'),

        # Gazebo Fortress memakai IGN_GAZEBO_RESOURCE_PATH
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',
                                  os.path.join(pkg, 'models') + ':' + os.path.dirname(pkg)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(pkg, 'models') + ':' + os.path.dirname(pkg)),

        gazebo, rsp, spawn, bridge, ir_array,
        # beri waktu robot ter-spawn sebelum kontroler mulai jalan
        TimerAction(period=4.0, actions=[follower]),
        rviz_node, image_view_node,
    ])


