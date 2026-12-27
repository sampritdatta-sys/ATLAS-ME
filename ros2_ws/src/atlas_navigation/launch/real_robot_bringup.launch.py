import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory('atlas_description')
    use_fake_esp32 = LaunchConfiguration('use_fake_esp32')
    lidar_port = LaunchConfiguration('lidar_port')
    esp32_port = LaunchConfiguration('esp32_port')
    use_imu_yaw = LaunchConfiguration('use_imu_yaw')

    robot_description = xacro.process_file(
        os.path.join(desc_pkg, 'urdf', 'atlas.urdf.xacro')
    ).toxml()

    return LaunchDescription([
        DeclareLaunchArgument('use_fake_esp32', default_value='false'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('esp32_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('use_imu_yaw', default_value='true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        ),

        # RPLIDAR A1M8 driver -> publishes /scan on frame "laser"
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[{
                'serial_port': lidar_port,
                'serial_baudrate': 115200,
                'frame_id': 'laser',
                'angle_compensate': True,
            }],
        ),

        # Real ESP32 USB serial bridge (subscribes /cmd_vel, publishes /odom + /imu + TF)
        Node(
            package='atlas_firmware_test',
            executable='esp32_serial_bridge',
            output='screen',
            condition=UnlessCondition(use_fake_esp32),
            parameters=[{
                'serial_port': esp32_port,
                'baudrate': 115200,
                'use_imu_yaw': use_imu_yaw,
                'imu_yaw_alpha': 0.85,
            }],
        ),

        # Fake ESP32 for hardware-free Pi 5 testing
        Node(
            package='atlas_firmware_test',
            executable='fake_esp32_node',
            output='screen',
            condition=IfCondition(use_fake_esp32),
        ),
    ])
