import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('atlas_description')
    world_arg = DeclareLaunchArgument(
        'world', default_value='atlas_world.sdf',
        description='World SDF filename: atlas_world.sdf, follow_room.sdf, warehouse.sdf, hospital.sdf, campus.sdf'
    )

    robot_description = xacro.process_file(
        os.path.join(pkg, 'urdf', 'atlas.urdf.xacro')
    ).toxml()

    world_path = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', world_path]}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'atlas', '-z', '0.05'],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'), 'use_sim_time': True}],
    )

    return LaunchDescription([world_arg, gz_sim, rsp, spawn, bridge])
