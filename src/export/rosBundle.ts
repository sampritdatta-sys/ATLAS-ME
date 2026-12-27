import JSZip from 'jszip';
import standaloneSimPy from '../../python/atlas_start_finish_sim.py?raw';
import atlasWorldsPy from '../../python/atlas_worlds.py?raw';
import atlasCharacterPy from '../../python/atlas_character.py?raw';
import atlasCorePy from '../../python/atlas_core.py?raw';
import atlasAppPy from '../../python/atlas_app.py?raw';
import atlas3dPy from '../../python/atlas_3d.py?raw';
import runAtlasBat from '../../run_atlas.bat?raw';
import runAtlasSh from '../../run_atlas.sh?raw';
import runAtlas3dBat from '../../run_atlas_3d.bat?raw';
import runAtlas3dSh from '../../run_atlas_3d.sh?raw';
import pythonReadmeMd from '../../python/README.md?raw';
import pythonReqsTxt from '../../python/requirements.txt?raw';
import wanderSearchNodePy from '../../hardware/ros2_nodes/wander_search_node.py?raw';
import lidarFollowNodePy from '../../hardware/ros2_nodes/lidar_follow_node.py?raw';
import wiringGuideMd from '../../hardware/WIRING_AND_SETUP.md?raw';
import {
  ATLAS_URDF,
  LIDAR_SPEC,
  WORLD_SPEC,
  type Nav2Config,
} from '../sim/constants.ts';
import type { PidConfig } from '../sim/pidController.ts';
import { WORLD_LIST, type WorldDefinition } from '../sim/worlds.ts';

export interface GeneratedBundleFile {
  path: string;
  language: string;
  description: string;
  content: string;
}

function worldToSdf(world: WorldDefinition): string {
  const boxXml = world.boxes
    .map(
      (b) => `        <collision name="${b.id}"><pose>${b.x} ${b.y} ${b.z} 0 0 0</pose><geometry><box><size>${b.sx} ${b.sy} ${b.sz}</size></box></geometry></collision>
        <visual name="${b.id}"><pose>${b.x} ${b.y} ${b.z} 0 0 0</pose><geometry><box><size>${b.sx} ${b.sy} ${b.sz}</size></box></geometry></visual>`
    )
    .join('\n');

  const cylXml = world.cylinders
    .map(
      (c) => `        <collision name="${c.id}"><pose>${c.x} ${c.y} ${c.z} 0 0 0</pose><geometry><cylinder><radius>${c.radius}</radius><length>${c.length}</length></cylinder></geometry></collision>
        <visual name="${c.id}"><pose>${c.x} ${c.y} ${c.z} 0 0 0</pose><geometry><cylinder><radius>${c.radius}</radius><length>${c.length}</length></cylinder></geometry></visual>`
    )
    .join('\n');

  return `<?xml version="1.0"?>
<sdf version="1.9">
  <world name="${world.id}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
      <cast_shadows>true</cast_shadows>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>${world.groundSize} ${world.groundSize}</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>${world.groundSize} ${world.groundSize}</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material></visual>
      </link>
    </model>

    <model name="environment">
      <static>true</static>
      <link name="link">
${boxXml}
${cylXml}
      </link>
    </model>
  </world>
</sdf>
`;
}

export function generateRos2BundleFiles(
  pid: PidConfig,
  nav: Nav2Config
): GeneratedBundleFile[] {
  const halfX = (ATLAS_URDF.bodyX * 0.5).toFixed(3);
  const halfY = (ATLAS_URDF.bodyY * 0.5).toFixed(3);
  const ticksPerRev = pid.encoderPpr * pid.gearRatio * 4;

  const files: GeneratedBundleFile[] = [
    // ---------- atlas_description ----------
    {
      path: 'atlas_description/CMakeLists.txt',
      language: 'cmake',
      description: 'ROS 2 CMake build file for atlas_description',
      content: `cmake_minimum_required(VERSION 3.8)
project(atlas_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch config worlds
  DESTINATION share/\${PROJECT_NAME}
)

ament_package()
`,
    },
    {
      path: 'atlas_description/package.xml',
      language: 'xml',
      description: 'ROS 2 package manifest with Gazebo & IMU dependencies',
      content: `<?xml version="1.0"?>
<package format="3">
  <name>atlas_description</name>
  <version>0.2.0</version>
  <description>ATLAS robot model, IMU, and 4 simulation worlds</description>
  <maintainer email="atlas@example.com">ATLAS Team</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>xacro</exec_depend>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
`,
    },
    {
      path: 'atlas_description/urdf/atlas.urdf.xacro',
      language: 'xml',
      description: 'Updated URDF with RPLIDAR A1M8, DiffDrive, and MPU6050 IMU sensor',
      content: `<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="atlas">

  <!-- sizes in metres -->
  <xacro:property name="body_x" value="${ATLAS_URDF.bodyX}"/>
  <xacro:property name="body_y" value="${ATLAS_URDF.bodyY}"/>
  <xacro:property name="body_z" value="${ATLAS_URDF.bodyZ}"/>
  <xacro:property name="wheel_r" value="${ATLAS_URDF.wheelR}"/>
  <xacro:property name="wheel_w" value="${ATLAS_URDF.wheelW}"/>
  <xacro:property name="wheel_y" value="${ATLAS_URDF.wheelY}"/>
  <xacro:property name="caster_r" value="${ATLAS_URDF.casterR}"/>
  <xacro:property name="caster_x" value="${ATLAS_URDF.casterX}"/>

  <xacro:macro name="wheel" params="name y">
    <link name="\${name}_wheel">
      <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="\${wheel_r}" length="\${wheel_w}"/></geometry>
        <material name="black"><color rgba="0.1 0.1 0.1 1"/></material></visual>
      <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="\${wheel_r}" length="\${wheel_w}"/></geometry></collision>
      <inertial><mass value="0.1"/><inertia ixx="0.00005" iyy="0.00005" izz="0.00005" ixy="0" ixz="0" iyz="0"/></inertial>
    </link>
    <joint name="\${name}_wheel_joint" type="continuous">
      <parent link="base_link"/><child link="\${name}_wheel"/>
      <origin xyz="0 \${y} 0"/><axis xyz="0 1 0"/>
    </joint>
  </xacro:macro>

  <xacro:macro name="caster" params="name x">
    <link name="\${name}_caster">
      <visual><geometry><sphere radius="\${caster_r}"/></geometry></visual>
      <collision><geometry><sphere radius="\${caster_r}"/></geometry></collision>
      <inertial><mass value="0.02"/><inertia ixx="0.000001" iyy="0.000001" izz="0.000001" ixy="0" ixz="0" iyz="0"/></inertial>
    </link>
    <joint name="\${name}_caster_joint" type="fixed">
      <parent link="base_link"/><child link="\${name}_caster"/>
      <origin xyz="\${x} 0 \${-(wheel_r-caster_r)}"/>
    </joint>
    <gazebo reference="\${name}_caster"><mu1>0.0</mu1><mu2>0.0</mu2></gazebo>
  </xacro:macro>

  <link name="base_link">
    <visual><origin xyz="0 0 ${ATLAS_URDF.bodyOffsetZ}"/><geometry><box size="\${body_x} \${body_y} \${body_z}"/></geometry>
      <material name="blue"><color rgba="0.1 0.3 0.8 1"/></material></visual>
    <collision><origin xyz="0 0 ${ATLAS_URDF.bodyOffsetZ}"/><geometry><box size="\${body_x} \${body_y} \${body_z}"/></geometry></collision>
    <inertial><origin xyz="0 0 ${ATLAS_URDF.bodyOffsetZ}"/><mass value="2.0"/>
      <inertia ixx="0.0057" iyy="0.0112" izz="0.0148" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>

  <xacro:wheel name="left" y="\${wheel_y}"/>
  <xacro:wheel name="right" y="\${-wheel_y}"/>
  <xacro:caster name="front" x="\${caster_x}"/>
  <xacro:caster name="back" x="\${-caster_x}"/>

  <!-- Laser scanner link (alias laser -> lidar_link matches WORK naming) -->
  <link name="laser">
    <visual><geometry><cylinder radius="${ATLAS_URDF.lidarRadius}" length="${ATLAS_URDF.lidarLength}"/></geometry>
      <material name="red"><color rgba="0.8 0.1 0.1 1"/></material></visual>
    <inertial><mass value="0.17"/><inertia ixx="0.0001" iyy="0.0001" izz="0.0001" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/><child link="laser"/><origin xyz="0 0 ${ATLAS_URDF.lidarOffsetZ}"/>
  </joint>

  <!-- MPU6050 IMU link -->
  <link name="imu_link">
    <inertial><mass value="0.01"/><inertia ixx="0.00001" iyy="0.00001" izz="0.00001" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/><child link="imu_link"/><origin xyz="0 0 0.055"/>
  </joint>

  <gazebo reference="left_wheel"><mu1>1.0</mu1><mu2>1.0</mu2></gazebo>
  <gazebo reference="right_wheel"><mu1>1.0</mu1><mu2>1.0</mu2></gazebo>

  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>\${2*wheel_y}</wheel_separation>
      <wheel_radius>\${wheel_r}</wheel_radius>
      <topic>cmd_vel</topic>
      <odom_topic>odom</odom_topic>
      <tf_topic>tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_link</child_frame_id>
      <odom_publish_frequency>${ATLAS_URDF.odomPublishHz}</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>joint_states</topic>
    </plugin>
  </gazebo>

  <gazebo reference="laser">
    <sensor name="lidar" type="gpu_lidar">
      <topic>scan</topic>
      <gz_frame_id>laser</gz_frame_id>
      <update_rate>${LIDAR_SPEC.updateRateHz}</update_rate>
      <always_on>true</always_on>
      <lidar>
        <scan><horizontal>
          <samples>${LIDAR_SPEC.samples}</samples><resolution>1</resolution>
          <min_angle>${LIDAR_SPEC.minAngle.toFixed(5)}</min_angle><max_angle>${LIDAR_SPEC.maxAngle.toFixed(5)}</max_angle>
        </horizontal></scan>
        <range><min>${LIDAR_SPEC.minRange}</min><max>${LIDAR_SPEC.maxRange}</max><resolution>${LIDAR_SPEC.resolution}</resolution></range>
      </lidar>
    </sensor>
  </gazebo>

  <gazebo reference="imu_link">
    <sensor name="imu" type="imu">
      <topic>imu</topic>
      <gz_frame_id>imu_link</gz_frame_id>
      <update_rate>${ATLAS_URDF.imuPublishHz}</update_rate>
      <always_on>true</always_on>
    </sensor>
  </gazebo>
</robot>
`,
    },
    {
      path: 'atlas_description/config/bridge.yaml',
      language: 'yaml',
      description: 'ros_gz_bridge config including /imu topic',
      content: `- ros_topic_name: "clock"
  gz_topic_name: "clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
- ros_topic_name: "odom"
  gz_topic_name: "odom"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.Odometry"
  direction: GZ_TO_ROS
- ros_topic_name: "imu"
  gz_topic_name: "imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS
- ros_topic_name: "tf"
  gz_topic_name: "tf"
  ros_type_name: "tf2_msgs/msg/TFMessage"
  gz_type_name: "gz.msgs.Pose_V"
  direction: GZ_TO_ROS
- ros_topic_name: "joint_states"
  gz_topic_name: "joint_states"
  ros_type_name: "sensor_msgs/msg/JointState"
  gz_type_name: "gz.msgs.Model"
  direction: GZ_TO_ROS
- ros_topic_name: "scan"
  gz_topic_name: "scan"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS
`,
    },
    {
      path: 'atlas_description/launch/sim.launch.py',
      language: 'python',
      description: 'Gazebo launch file supporting world:=atlas_world|warehouse|hospital|campus',
      content: `import os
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
        description='World SDF filename: atlas_world.sdf, warehouse.sdf, hospital.sdf, campus.sdf'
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
`,
    },
    ...WORLD_LIST.map((w) => ({
      path: `atlas_description/worlds/${w.id}.sdf`,
      language: 'xml',
      description: `Gazebo SDF world: ${w.name} (${w.subtitle})`,
      content: worldToSdf(w),
    })),

    // ---------- atlas_slam ----------
    {
      path: 'atlas_slam/CMakeLists.txt',
      language: 'cmake',
      description: 'ROS 2 CMake build file for atlas_slam',
      content: `cmake_minimum_required(VERSION 3.8)
project(atlas_slam)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps
  DESTINATION share/\${PROJECT_NAME}
)

ament_package()
`,
    },
    {
      path: 'atlas_slam/package.xml',
      language: 'xml',
      description: 'ROS 2 manifest for SLAM Toolbox package',
      content: `<?xml version="1.0"?>
<package format="3">
  <name>atlas_slam</name>
  <version>0.1.0</version>
  <description>SLAM Toolbox configuration and maps for ATLAS</description>
  <maintainer email="atlas@example.com">ATLAS Team</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>slam_toolbox</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
`,
    },
    {
      path: 'atlas_slam/config/mapper_params_online_async.yaml',
      language: 'yaml',
      description: 'SLAM Toolbox tuned for 5 cm resolution & RPLIDAR A1M8 (5–10 Hz)',
      content: `slam_toolbox:
  ros__parameters:
    solver_plugin: solver_plugins::CeresSolver
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_preconditioner: SCHUR_JACOBI
    ceres_trust_strategy: LEVENBERG_MARQUARDT
    ceres_dogleg_type: TRADITIONAL_DOGLEG
    ceres_loss_function: None

    odom_frame: odom
    map_frame: map
    base_frame: base_link
    scan_topic: /scan
    mode: mapping

    resolution: ${WORLD_SPEC.mapCellSize}
    max_laser_range: ${LIDAR_SPEC.maxRange}
    minimum_time_interval: 0.25
    transform_timeout: 0.3
    tf_buffer_duration: 30.0
    minimum_travel_distance: 0.15
    minimum_travel_heading: 0.15
    scan_buffer_size: 10
    scan_buffer_maximum_scan_distance: ${LIDAR_SPEC.maxRange}
    do_loop_closing: true
    loop_search_maximum_distance: 3.0
    use_scan_matching: true
    use_scan_barycenter: true
`,
    },
    {
      path: 'atlas_slam/launch/slam.launch.py',
      language: 'python',
      description: 'Launch SLAM Toolbox (works on both sim and real Pi 5)',
      content: `import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('atlas_slam')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                os.path.join(pkg, 'config', 'mapper_params_online_async.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        ),
    ])
`,
    },
    {
      path: 'atlas_slam/maps/README.md',
      language: 'markdown',
      description: 'Instructions for saving maps from SLAM Toolbox',
      content: `# ATLAS Saved Maps

Save a live map on the Raspberry Pi 5 while \`slam.launch.py\` is running:

\`\`\`bash
ros2 run nav2_map_server map_saver_cli -f ~/atlas_ws/src/atlas_slam/maps/atlas_map
\`\`\`

You can also export \`atlas_map.png\` and \`atlas_map.yaml\` directly from the web simulator's **Pi 5 Bundle** tab.
`,
    },

    // ---------- atlas_navigation ----------
    {
      path: 'atlas_navigation/CMakeLists.txt',
      language: 'cmake',
      description: 'ROS 2 CMake build file for atlas_navigation',
      content: `cmake_minimum_required(VERSION 3.8)
project(atlas_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/\${PROJECT_NAME}
)

ament_package()
`,
    },
    {
      path: 'atlas_navigation/package.xml',
      language: 'xml',
      description: 'ROS 2 manifest for Nav2 + real robot bringup',
      content: `<?xml version="1.0"?>
<package format="3">
  <name>atlas_navigation</name>
  <version>0.1.0</version>
  <description>Nav2 configuration and real Raspberry Pi 5 bringup for ATLAS</description>
  <maintainer email="atlas@example.com">ATLAS Team</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>nav2_bringup</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>rplidar_ros</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
`,
    },
    {
      path: 'atlas_navigation/config/nav2_params.yaml',
      language: 'yaml',
      description: 'Nav2 params tuned with your live speed, inflation & footprint settings',
      content: `amcl:
  ros__parameters:
    base_frame_id: base_link
    global_frame_id: map
    odom_frame_id: odom
    scan_topic: /scan
    robot_model_type: nav2_amcl::DifferentialMotionModel

bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_link
    odom_topic: /odom

controller_server:
  ros__parameters:
    controller_frequency: 10.0
    min_x_velocity_threshold: 0.001
    min_theta_velocity_threshold: 0.001
    progress_checker_plugins: ["progress_checker"]
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.15
      movement_time_allowance: 12.0
    general_goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: ${nav.goalTolerance.toFixed(2)}
      yaw_goal_tolerance: 0.25
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      max_vel_x: ${nav.maxLinearSpeed.toFixed(2)}
      min_vel_x: 0.0
      max_vel_theta: ${nav.maxAngularSpeed.toFixed(2)}
      max_speed_xy: ${nav.maxLinearSpeed.toFixed(2)}
      acc_lim_x: 0.8
      acc_lim_theta: 1.5
      decel_lim_x: -0.8
      decel_lim_theta: -1.5

local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom
      robot_base_frame: base_link
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      footprint: "[ [${halfX}, ${halfY}], [${halfX}, -${halfY}], [-${halfX}, -${halfY}], [-${halfX}, ${halfY}] ]"
      plugins: ["obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        observation_sources: scan
        scan:
          topic: /scan
          data_type: LaserScan
          clearing: true
          marking: true
          max_obstacle_height: 1.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: ${nav.inflationRadius.toFixed(2)}

global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      robot_base_frame: base_link
      resolution: 0.05
      footprint: "[ [${halfX}, ${halfY}], [${halfX}, -${halfY}], [-${halfX}, -${halfY}], [-${halfX}, ${halfY}] ]"
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: true
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        observation_sources: scan
        scan:
          topic: /scan
          data_type: LaserScan
          clearing: true
          marking: true
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: ${nav.inflationRadius.toFixed(2)}

planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.2
      use_astar: true
      allow_unknown: true
`,
    },
    {
      path: 'atlas_navigation/launch/real_robot_bringup.launch.py',
      language: 'python',
      description: 'Raspberry Pi 5 real hardware launch (RPLIDAR A1M8 + ESP32 bridge + TF)',
      content: `import os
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
`,
    },
    {
      path: 'atlas_navigation/launch/real_robot_nav.launch.py',
      language: 'python',
      description: 'Launches Nav2 stack on Raspberry Pi 5 using ATLAS real-hardware parameters',
      content: `import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    nav_pkg = get_package_share_directory('atlas_navigation')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    params_file = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': params_file,
            }.items(),
        ),
    ])
`,
    },

    // ---------- atlas_firmware_test ----------
    {
      path: 'atlas_firmware_test/package.xml',
      language: 'xml',
      description: 'ROS 2 Python package for fake ESP32 & real USB serial bridge',
      content: `<?xml version="1.0"?>
<package format="3">
  <name>atlas_firmware_test</name>
  <version>0.1.0</version>
  <description>ESP32 serial bridge, fake ESP32 test node, and PID Arduino firmware</description>
  <maintainer email="atlas@example.com">ATLAS Team</maintainer>
  <license>Apache-2.0</license>
  <depend>rclpy</depend>
  <depend>geometry_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>tf2_ros</depend>
  <export><build_type>ament_python</build_type></export>
</package>
`,
    },
    {
      path: 'atlas_firmware_test/setup.py',
      language: 'python',
      description: 'Python setuptools entry points for atlas_firmware_test nodes',
      content: `from setuptools import setup

package_name = 'atlas_firmware_test'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='ATLAS Team',
    maintainer_email='atlas@example.com',
    description='Fake ESP32 & real ESP32 USB serial bridge for ATLAS',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fake_esp32_node = atlas_firmware_test.fake_esp32_node:main',
            'esp32_serial_bridge = atlas_firmware_test.esp32_serial_bridge:main',
            'wander_search_node = atlas_firmware_test.wander_search_node:main',
            'lidar_follow_node = atlas_firmware_test.lidar_follow_node:main',
        ],
    },
)
`,
    },
    {
      path: 'atlas_firmware_test/resource/atlas_firmware_test',
      language: 'text',
      description: 'ament resource marker file',
      content: '',
    },
    {
      path: 'atlas_firmware_test/atlas_firmware_test/__init__.py',
      language: 'python',
      description: 'Python package initializer',
      content: '',
    },
    {
      path: 'atlas_firmware_test/atlas_firmware_test/fake_esp32_node.py',
      language: 'python',
      description: 'Hardware-free fake ESP32 ROS 2 node with watchdog timeout & /odom publisher',
      content: `#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

WATCHDOG_SEC = ${(pid.watchdogMs / 1000).toFixed(3)}


class FakeEsp32Node(Node):
    def __init__(self):
        super().__init__('fake_esp32_node')
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_br = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd = time.monotonic()
        self.last_tick = time.monotonic()

        self.create_timer(1.0 / ${ATLAS_URDF.odomPublishHz}.0, self.update)
        self.get_logger().info('Fake ESP32 ready: /cmd_vel -> /odom + /tf')

    def on_cmd_vel(self, msg: Twist):
        self.cmd_vx = msg.linear.x
        self.cmd_wz = msg.angular.z
        self.last_cmd = time.monotonic()

    def update(self):
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now

        if (now - self.last_cmd) > WATCHDOG_SEC:
            vx, wz = 0.0, 0.0
        else:
            vx, wz = self.cmd_vx, self.cmd_wz

        mid_yaw = self.yaw + wz * dt * 0.5
        self.x += vx * math.cos(mid_yaw) * dt
        self.y += vx * math.sin(mid_yaw) * dt
        self.yaw += wz * dt

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = FakeEsp32Node()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
`,
    },
    {
      path: 'atlas_firmware_test/atlas_firmware_test/esp32_serial_bridge.py',
      language: 'python',
      description: 'Real USB serial bridge with MPU6050 gyro Z + encoder yaw fusion',
      content: `#!/usr/bin/env python3
"""
Serial protocol (115200 baud, newline-terminated CSV):
  Pi -> ESP32:  V,<linear_x_mps>,<angular_z_radps>\\n
  ESP32 -> Pi:  O,<left_ticks>,<right_ticks>,<gyro_z_radps>\\n
"""
import math
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

WHEEL_RADIUS = ${ATLAS_URDF.wheelR}
WHEEL_SEPARATION = ${ATLAS_URDF.wheelSeparation}
TICKS_PER_WHEEL_REV = ${ticksPerRev}
METERS_PER_TICK = (2.0 * math.pi * WHEEL_RADIUS) / TICKS_PER_WHEEL_REV


class Esp32SerialBridge(Node):
    def __init__(self):
        super().__init__('esp32_serial_bridge')
        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('imu_yaw_alpha', 0.85)
        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baudrate').value
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.imu_alpha = max(0.0, min(1.0, float(self.get_parameter('imu_yaw_alpha').value)))

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.tf_br = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.prev_l = None
        self.prev_r = None
        self.last_time = self.get_clock().now()

        self.create_timer(0.02, self.read_serial)
        self.get_logger().info(
            f'Connected to ESP32 on {port} @ {baud} (use_imu_yaw={self.use_imu_yaw})'
        )

    def on_cmd_vel(self, msg: Twist):
        line = f'V,{msg.linear.x:.4f},{msg.angular.z:.4f}\\n'
        try:
            self.ser.write(line.encode('ascii'))
        except serial.SerialException as exc:
            self.get_logger().warn(f'Serial write error: {exc}')

    def read_serial(self):
        while self.ser.in_waiting:
            raw = self.ser.readline().decode('ascii', errors='ignore').strip()
            if raw.startswith('# '):
                self.get_logger().info(f'ESP32: {raw[2:]}')
                continue
            if not raw.startswith('O,'):
                continue
            parts = raw.split(',')
            if len(parts) < 4:
                continue
            try:
                ticks_l, ticks_r = int(parts[1]), int(parts[2])
                gyro_z = float(parts[3])
            except ValueError:
                continue

            now = self.get_clock().now()
            dt = max(1e-4, (now - self.last_time).nanoseconds * 1e-9)
            self.last_time = now

            if self.prev_l is None:
                self.prev_l, self.prev_r = ticks_l, ticks_r
                continue

            dl = (ticks_l - self.prev_l) * METERS_PER_TICK
            dr = (ticks_r - self.prev_r) * METERS_PER_TICK
            self.prev_l, self.prev_r = ticks_l, ticks_r

            dist = 0.5 * (dr + dl)
            d_yaw_enc = (dr - dl) / WHEEL_SEPARATION
            if self.use_imu_yaw and abs(gyro_z) > 1e-4:
                d_yaw = self.imu_alpha * (gyro_z * dt) + (1.0 - self.imu_alpha) * d_yaw_enc
            else:
                d_yaw = d_yaw_enc

            self.x += dist * math.cos(self.yaw + 0.5 * d_yaw)
            self.y += dist * math.sin(self.yaw + 0.5 * d_yaw)
            self.yaw += d_yaw

            stamp = now.to_msg()
            qz = math.sin(self.yaw * 0.5)
            qw = math.cos(self.yaw * 0.5)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.pose.covariance[0] = 0.02
            odom.pose.covariance[7] = 0.02
            odom.pose.covariance[35] = 0.04
            odom.twist.twist.linear.x = dist / dt
            odom.twist.twist.angular.z = d_yaw / dt
            odom.twist.covariance[0] = 0.04
            odom.twist.covariance[35] = 0.06
            self.odom_pub.publish(odom)

            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = 'imu_link'
            imu.orientation.z = qz
            imu.orientation.w = qw
            imu.angular_velocity.z = gyro_z
            imu.angular_velocity_covariance[8] = 0.01
            self.imu_pub.publish(imu)

            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = Esp32SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.ser.write(b'V,0.0,0.0\\n')
            node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
`,
    },
    {
      path: 'atlas_firmware_test/atlas_firmware_test/wander_search_node.py',
      language: 'python',
      description: 'Collision-free lidar exploratory search node for real Pi 5 hardware',
      content: wanderSearchNodePy,
    },
    {
      path: 'atlas_firmware_test/atlas_firmware_test/lidar_follow_node.py',
      language: 'python',
      description: 'RPLIDAR A1M8 cluster-tracking person follower node for real Pi 5 hardware',
      content: lidarFollowNodePy,
    },
    {
      path: 'atlas_firmware_test/firmware/esp32_pid_cytron.ino',
      language: 'cpp',
      description: 'ESP32 + Cytron MDD10A + 4x Quadrature Encoders + MPU6050 IMU firmware (your tuned PID)',
      content: `// ATLAS ESP32 Motor PID + MPU6050 IMU Firmware
// Configured for your exact hardware:
//   Cytron MDD10A + 2x 12V geared motors w/ encoders + MPU6050 IMU (I2C) + 3S LiPo
//   Exported directly from ATLAS Simulation with your tuned parameters.
//
// WARNING: ESP32 GPIO is 3.3V logic — use voltage dividers/level shifter if encoders output 5V!
// All 4 encoder pins (32, 33, 18, 19) support internal INPUT_PULLUP + hardware interrupts.

#include <Wire.h>

// Default profile: Amazon India standard JGB37-520 12V (1:30, 11 PPR Hall encoder, 3.3V-5V)
//                  + 65 mm rubber wheels + 220 mm track width (1320 ticks/rev @ 4x).
const float WHEEL_RADIUS = ${ATLAS_URDF.wheelR}f;
const float WHEEL_SEPARATION = ${ATLAS_URDF.wheelSeparation}f;
const float GEAR_RATIO = ${pid.gearRatio}.0f;
const float ENCODER_PPR = ${pid.encoderPpr}.0f;
const float TICKS_PER_WHEEL_REV = ENCODER_PPR * GEAR_RATIO * 4.0f;  // true 4x quadrature

const bool INVERT_LEFT_MOTOR = false;
const bool INVERT_RIGHT_MOTOR = false;
const bool INVERT_LEFT_ENC = false;
const bool INVERT_RIGHT_ENC = false;

// Tuned PID gains
const float KP = ${pid.kp.toFixed(3)}f;
const float KI = ${pid.ki.toFixed(3)}f;
const float KD = ${pid.kd.toFixed(3)}f;
const unsigned long WATCHDOG_MS = ${pid.watchdogMs};

// Pin assignments (all encoder pins support INPUT_PULLUP — avoids GPIOs 34/35!)
const int L_PWM = 25, L_DIR = 26, L_ENC_A = 32, L_ENC_B = 33;
const int R_PWM = 27, R_DIR = 14, R_ENC_A = 18, R_ENC_B = 19;
const int I2C_SDA = 21, I2C_SCL = 22;
const uint8_t MPU_ADDR = 0x68;
const float GYRO_LSB_PER_DPS = 131.0f;
const float DEG_TO_RAD_F = 0.0174532925f;

volatile long leftTicks = 0;
volatile long rightTicks = 0;
long prevLeftTicks = 0;
long prevRightTicks = 0;

float targetLeftRad = 0.0f;
float targetRightRad = 0.0f;
float intL = 0.0f, prevErrL = 0.0f;
float intR = 0.0f, prevErrR = 0.0f;

bool imuPresent = false;
float gyroZBiasRad = 0.0f;
float latestGyroZ = 0.0f;

unsigned long lastCmdMs = 0;
unsigned long lastLoopMs = 0;
unsigned long lastPubMs = 0;

void IRAM_ATTR isrLeftA() {
  long d = (digitalRead(L_ENC_A) == digitalRead(L_ENC_B)) ? 1 : -1;
  leftTicks += INVERT_LEFT_ENC ? -d : d;
}
void IRAM_ATTR isrLeftB() {
  long d = (digitalRead(L_ENC_A) != digitalRead(L_ENC_B)) ? 1 : -1;
  leftTicks += INVERT_LEFT_ENC ? -d : d;
}
void IRAM_ATTR isrRightA() {
  long d = (digitalRead(R_ENC_A) == digitalRead(R_ENC_B)) ? -1 : 1;
  rightTicks += INVERT_RIGHT_ENC ? -d : d;
}
void IRAM_ATTR isrRightB() {
  long d = (digitalRead(R_ENC_A) != digitalRead(R_ENC_B)) ? -1 : 1;
  rightTicks += INVERT_RIGHT_ENC ? -d : d;
}

bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool mpuReadGyroZRaw(int16_t &outRaw) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2) != 2) return false;
  outRaw = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void initImu() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!mpuWriteReg(0x6B, 0x00)) {
    imuPresent = false;
    Serial.println("# WARN: MPU6050 not detected on I2C (0x68); using 0.0 gyro Z");
    return;
  }
  mpuWriteReg(0x1B, 0x00);
  mpuWriteReg(0x1A, 0x03);
  delay(60);
  long sum = 0; int okCount = 0;
  for (int i = 0; i < 200; i++) {
    int16_t raw = 0;
    if (mpuReadGyroZRaw(raw)) { sum += raw; okCount++; }
    delay(4);
  }
  if (okCount > 20) {
    gyroZBiasRad = ((float)sum / (float)okCount / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
    imuPresent = true;
    Serial.print("# INFO: MPU6050 ready, gyroZ_bias_rad=");
    Serial.println(gyroZBiasRad, 5);
  }
}

float readGyroZRad() {
  if (!imuPresent) return 0.0f;
  int16_t raw = 0;
  if (!mpuReadGyroZRaw(raw)) return latestGyroZ;
  float gz = (raw / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F - gyroZBiasRad;
  return (fabs(gz) < 0.008f) ? 0.0f : gz;
}

void setMotor(int pwmPin, int dirPin, float cmd, bool invert) {
  float signedCmd = invert ? -cmd : cmd;
  int pwm = constrain((int)fabs(signedCmd), 0, 255);
  digitalWrite(dirPin, signedCmd >= 0.0f ? HIGH : LOW);
  analogWrite(pwmPin, pwm);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(25);
  pinMode(L_PWM, OUTPUT); pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_DIR, OUTPUT);
  setMotor(L_PWM, L_DIR, 0, INVERT_LEFT_MOTOR);
  setMotor(R_PWM, R_DIR, 0, INVERT_RIGHT_MOTOR);
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrLeftA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_ENC_B), isrLeftB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrRightA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_B), isrRightB, CHANGE);
  initImu();
  lastLoopMs = millis(); lastPubMs = lastLoopMs; lastCmdMs = lastLoopMs;
  Serial.println("# INFO: ATLAS ESP32 firmware ready");
}

void loop() {
  while (Serial.available()) {
    String line = Serial.readStringUntil('\\n');
    line.trim();
    if (line.startsWith("V,")) {
      int c1 = line.indexOf(',');
      int c2 = line.indexOf(',', c1 + 1);
      if (c2 > c1) {
        float vx = line.substring(c1 + 1, c2).toFloat();
        float wz = line.substring(c2 + 1).toFloat();
        targetLeftRad = (vx - wz * WHEEL_SEPARATION * 0.5f) / WHEEL_RADIUS;
        targetRightRad = (vx + wz * WHEEL_SEPARATION * 0.5f) / WHEEL_RADIUS;
        lastCmdMs = millis();
      }
    } else if (line == "R") {
      noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
      prevLeftTicks = 0; prevRightTicks = 0;
      intL = 0; intR = 0; prevErrL = 0; prevErrR = 0;
    }
  }

  unsigned long now = millis();
  if (now - lastLoopMs >= 20) {
    float dt = (now - lastLoopMs) / 1000.0f;
    lastLoopMs = now;
    long tl, tr;
    noInterrupts(); tl = leftTicks; tr = rightTicks; interrupts();
    float measL = ((tl - prevLeftTicks) / TICKS_PER_WHEEL_REV) * TWO_PI / dt;
    float measR = ((tr - prevRightTicks) / TICKS_PER_WHEEL_REV) * TWO_PI / dt;
    prevLeftTicks = tl; prevRightTicks = tr;
    latestGyroZ = readGyroZRad();

    if (now - lastCmdMs > WATCHDOG_MS || (fabs(targetLeftRad) < 0.05f && fabs(targetRightRad) < 0.05f)) {
      intL = 0; intR = 0; prevErrL = 0; prevErrR = 0;
      setMotor(L_PWM, L_DIR, 0, INVERT_LEFT_MOTOR);
      setMotor(R_PWM, R_DIR, 0, INVERT_RIGHT_MOTOR);
    } else {
      float errL = targetLeftRad - measL;
      float errR = targetRightRad - measR;
      intL = constrain(intL + errL * dt, -8.0f, 8.0f);
      intR = constrain(intR + errR * dt, -8.0f, 8.0f);
      float derL = (errL - prevErrL) / dt;
      float derR = (errR - prevErrR) / dt;
      prevErrL = errL; prevErrR = errR;
      setMotor(L_PWM, L_DIR, (KP * errL + KI * intL + KD * derL) * 18.0f, INVERT_LEFT_MOTOR);
      setMotor(R_PWM, R_DIR, (KP * errR + KI * intR + KD * derR) * 18.0f, INVERT_RIGHT_MOTOR);
    }
  }

  if (now - lastPubMs >= 33) {
    lastPubMs = now;
    long tl, tr;
    noInterrupts(); tl = leftTicks; tr = rightTicks; interrupts();
    Serial.print("O,");
    Serial.print(tl); Serial.print(",");
    Serial.print(tr); Serial.print(",");
    Serial.println(latestGyroZ, 4);
  }
}
`,
    },
    {
      path: 'pi5_setup.sh',
      language: 'bash',
      description: 'One-shot Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy) installer, dialout permissions & colcon build',
      content: `#!/usr/bin/env bash
set -e

echo "=== ATLAS Raspberry Pi 5 Setup (Ubuntu 24.04 + ROS 2 Jazzy) ==="
sudo apt update
sudo apt install -y \\
  ros-jazzy-robot-state-publisher \\
  ros-jazzy-xacro \\
  ros-jazzy-slam-toolbox \\
  ros-jazzy-navigation2 \\
  ros-jazzy-nav2-bringup \\
  ros-jazzy-rplidar-ros \\
  ros-jazzy-teleop-twist-keyboard \\
  ros-jazzy-tf2-ros \\
  python3-serial \\
  python3-colcon-common-extensions

# Allow USB serial access to RPLIDAR (/dev/ttyUSB0) and ESP32 (/dev/ttyUSB1)
sudo usermod -aG dialout "$USER"

mkdir -p ~/atlas_ws/src
cp -r atlas_description atlas_slam atlas_navigation atlas_firmware_test ~/atlas_ws/src/

source /opt/ros/jazzy/setup.bash
cd ~/atlas_ws
colcon build --symlink-install

grep -qxF 'source ~/atlas_ws/install/setup.bash' ~/.bashrc || echo "source ~/atlas_ws/install/setup.bash" >> ~/.bashrc
echo ""
echo "Done! Log out & back in once for USB dialout permissions."
echo "1. Bring up real hardware (RPLIDAR A1M8 + ESP32 + MPU6050 fusion):"
echo "   ros2 launch atlas_navigation real_robot_bringup.launch.py lidar_port:=/dev/ttyUSB0 esp32_port:=/dev/ttyUSB1"
echo "2. Start live SLAM mapping:"
echo "   ros2 launch atlas_slam slam.launch.py use_sim_time:=false"
echo "3. Start Nav2 autonomous navigation:"
echo "   ros2 launch atlas_navigation real_robot_nav.launch.py"
echo "4. Or run collision-free wandering / lidar person follow:"
echo "   ros2 run atlas_firmware_test wander_search_node"
echo "   ros2 run atlas_firmware_test lidar_follow_node"
`,
    },
    {
      path: 'HARDWARE_CHECKLIST.md',
      language: 'markdown',
      description: 'Complete wiring, calibration & ROS 2 setup guide for your exact parts list',
      content: `${wiringGuideMd}

## Current Exported Software Parameters
- Chassis Body: ${ATLAS_URDF.bodyX} × ${ATLAS_URDF.bodyY} × ${ATLAS_URDF.bodyZ} m
- Wheel Radius: ${ATLAS_URDF.wheelR} m · Wheel Separation: ${ATLAS_URDF.wheelSeparation} m
- Nav2 Max Speed: ${nav.maxLinearSpeed.toFixed(2)} m/s · Inflation: ${nav.inflationRadius.toFixed(2)} m
- ESP32 PID: Kp=${pid.kp.toFixed(2)}, Ki=${pid.ki.toFixed(2)}, Kd=${pid.kd.toFixed(2)}
- Motor Gear Ratio: ${pid.gearRatio}:1 · Encoder PPR: ${pid.encoderPpr} (${ticksPerRev} ticks/rev @ 4x)
- Watchdog Timeout: ${pid.watchdogMs} ms
`,
    },
    {
      path: 'python/atlas_start_finish_sim.py',
      language: 'python',
      description: 'Standalone Python CLI simulator (Start -> Finish, Explore, Follow)',
      content: standaloneSimPy,
    },
    {
      path: 'python/atlas_app.py',
      language: 'python',
      description: 'Native Python 2D Tkinter desktop application (no browser required)',
      content: atlasAppPy,
    },
    {
      path: 'python/atlas_3d.py',
      language: 'python',
      description: 'Native Python 3D MuJoCo physics simulator (pip install mujoco)',
      content: atlas3dPy,
    },
    {
      path: 'run_atlas.bat',
      language: 'batch',
      description: 'Windows launcher for 2D ATLAS Python desktop app',
      content: runAtlasBat,
    },
    {
      path: 'run_atlas.sh',
      language: 'bash',
      description: 'Linux/macOS launcher for 2D ATLAS Python desktop app',
      content: runAtlasSh,
    },
    {
      path: 'run_atlas_3d.bat',
      language: 'batch',
      description: 'Windows launcher for 3D MuJoCo ATLAS simulator',
      content: runAtlas3dBat,
    },
    {
      path: 'run_atlas_3d.sh',
      language: 'bash',
      description: 'Linux/macOS launcher for 3D MuJoCo ATLAS simulator',
      content: runAtlas3dSh,
    },
    {
      path: 'python/atlas_core.py',
      language: 'python',
      description: 'Core Python robotics engine (lidar, SLAM, frontiers, A*, follow, PID)',
      content: atlasCorePy,
    },
    {
      path: 'python/atlas_character.py',
      language: 'python',
      description: 'Python walking character controller for Follow Room mode',
      content: atlasCharacterPy,
    },
    {
      path: 'python/atlas_worlds.py',
      language: 'python',
      description: 'Shared Python room definitions including clean Follow Room',
      content: atlasWorldsPy,
    },
    {
      path: 'python/requirements.txt',
      language: 'text',
      description: 'Zero-dependency desktop notes + optional hardware/packaging extras',
      content: pythonReqsTxt,
    },
    {
      path: 'python/README.md',
      language: 'markdown',
      description: 'How to run the native Python desktop app & build with PyInstaller',
      content: pythonReadmeMd,
    },
  ];

  return files;
}

export async function downloadBundleZip(
  files: GeneratedBundleFile[],
  mapPngBlob: Blob | null,
  mapYaml: string | null
): Promise<void> {
  const zip = new JSZip();
  for (const f of files) {
    zip.file(f.path, f.content);
  }
  if (mapPngBlob) {
    zip.file('atlas_slam/maps/atlas_map.png', mapPngBlob);
  }
  if (mapYaml) {
    zip.file('atlas_slam/maps/atlas_map.yaml', mapYaml);
  }
  const blob = await zip.generateAsync({ type: 'blob' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'atlas_pi5_ros2_bundle.zip';
  a.click();
  URL.revokeObjectURL(url);
}
