export interface BoxObstacle {
  id: string;
  x: number;
  y: number;
  z: number;
  sx: number;
  sy: number;
  sz: number;
  kind: 'wall' | 'obstacle';
}

export interface CylinderObstacle {
  id: string;
  x: number;
  y: number;
  z: number;
  radius: number;
  length: number;
}

export const ATLAS_URDF = {
  bodyX: 0.26,
  bodyY: 0.18,
  bodyZ: 0.05,
  bodyOffsetZ: 0.03,
  wheelR: 0.0325,
  wheelW: 0.026,
  wheelY: 0.11,
  wheelSeparation: 0.22,
  casterR: 0.0125,
  casterX: 0.1,
  casterOffsetZ: -(0.0325 - 0.0125),
  lidarRadius: 0.035,
  lidarLength: 0.04,
  lidarOffsetZ: 0.1,
  massBody: 2.0,
  massWheel: 0.1,
  massCaster: 0.02,
  massLidar: 0.17,
  spawnZ: 0.05,
  odomPublishHz: 30,
} as const;

export const LIDAR_SPEC = {
  samples: 360,
  updateRateHz: 10,
  minAngle: -Math.PI,
  maxAngle: Math.PI,
  minRange: 0.15,
  maxRange: 12.0,
  resolution: 0.01,
} as const;

export const TELEOP_DEFAULTS = {
  linearSpeed: 0.2,
  angularSpeed: 0.6,
  pulseDuration: 0.25,
} as const;

export const WORLD_SPEC = {
  groundSize: 20,
  sunDirection: [-0.5, 0.1, -0.9] as const,
  mapCellSize: 0.05,
  mapExtent: 7.0,
} as const;

export const BOX_OBSTACLES: BoxObstacle[] = [
  { id: 'wall_n', x: 0, y: 3, z: 0.25, sx: 6.1, sy: 0.1, sz: 0.5, kind: 'wall' },
  { id: 'wall_s', x: 0, y: -3, z: 0.25, sx: 6.1, sy: 0.1, sz: 0.5, kind: 'wall' },
  { id: 'wall_e', x: 3, y: 0, z: 0.25, sx: 0.1, sy: 6.1, sz: 0.5, kind: 'wall' },
  { id: 'wall_w', x: -3, y: 0, z: 0.25, sx: 0.1, sy: 6.1, sz: 0.5, kind: 'wall' },
  { id: 'obs_box', x: 1.2, y: 0.8, z: 0.25, sx: 0.5, sy: 0.5, sz: 0.5, kind: 'obstacle' },
];

export const CYLINDER_OBSTACLES: CylinderObstacle[] = [
  { id: 'obs_cyl', x: -1.0, y: -1.0, z: 0.25, radius: 0.25, length: 0.5 },
];

export interface BridgeTopicMeta {
  topic: string;
  rosType: string;
  gzType: string;
  direction: 'GZ_TO_ROS' | 'ROS_TO_GZ';
  rateLabel: string;
}

export const BRIDGE_TOPICS: BridgeTopicMeta[] = [
  {
    topic: '/clock',
    rosType: 'rosgraph_msgs/msg/Clock',
    gzType: 'gz.msgs.Clock',
    direction: 'GZ_TO_ROS',
    rateLabel: '1 kHz step',
  },
  {
    topic: '/cmd_vel',
    rosType: 'geometry_msgs/msg/Twist',
    gzType: 'gz.msgs.Twist',
    direction: 'ROS_TO_GZ',
    rateLabel: 'on input',
  },
  {
    topic: '/odom',
    rosType: 'nav_msgs/msg/Odometry',
    gzType: 'gz.msgs.Odometry',
    direction: 'GZ_TO_ROS',
    rateLabel: '30 Hz',
  },
  {
    topic: '/tf',
    rosType: 'tf2_msgs/msg/TFMessage',
    gzType: 'gz.msgs.Pose_V',
    direction: 'GZ_TO_ROS',
    rateLabel: '30 Hz',
  },
  {
    topic: '/joint_states',
    rosType: 'sensor_msgs/msg/JointState',
    gzType: 'gz.msgs.Model',
    direction: 'GZ_TO_ROS',
    rateLabel: '30 Hz',
  },
  {
    topic: '/scan',
    rosType: 'sensor_msgs/msg/LaserScan',
    gzType: 'gz.msgs.LaserScan',
    direction: 'GZ_TO_ROS',
    rateLabel: '10 Hz',
  },
];
