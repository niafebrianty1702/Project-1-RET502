import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_sim_v6 import course


def _setup(context):
    side = LaunchConfiguration('side').perform(context)
    pkg = get_package_share_directory('robot_sim_v6')
    world = os.path.join(pkg, 'worlds', 'arena.sdf')
    with open(os.path.join(pkg, 'urdf', 'ferrari_bot.urdf')) as f:
        urdf = f.read()
    x, y = course.world_xy(*course.START, side)
    yaw = course.START_YAW
    sim = {'use_sim_time': True}
    cfg = os.path.join(pkg, 'config', 'detect.yaml')
    drive = LaunchConfiguration('drive').perform(context)
    detect = LaunchConfiguration('detect').perform(context) == 'true'
    drive_nodes = []
    if detect or drive == 'planner':
        drive_nodes.append(Node(package='robot_sim_v6', executable='detector', name='detector', output='screen',
                                parameters=[cfg]))
    if drive == 'planner':   # robot jalan berdasarkan objek yang terdeteksi kamera + A*
        drive_nodes.append(Node(package='robot_sim_v6', executable='planner', name='planner', output='screen',
                                parameters=[cfg, {'side': side}]))
    elif drive == 'route':   # pengikut rute spline lama (tanpa deteksi)
        drive_nodes.append(Node(package='robot_sim_v6', executable='route_follower', output='screen',
                                parameters=[{'side': side, 'speed': 0.5, 'start_delay': 3.0}, sim]))

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())

    return [
        gz,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}, sim]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'ferrari_bot', '-topic', 'robot_description',
                        '-x', str(x), '-y', str(y), '-z', '0.05', '-Y', str(yaw)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                        '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                        '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                        '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                        '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                        '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                        '/model/ferrari_bot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']),
        # map = frame dunia; odom dimulai dari pose spawn robot
        Node(package='tf2_ros', executable='static_transform_publisher', parameters=[sim],
             arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='robot_sim_v6', executable='arena_markers', parameters=[sim]),
        Node(package='robot_sim_v6', executable='encoder', output='screen', parameters=[sim],
             condition=IfCondition(LaunchConfiguration('encoder'))),
        *drive_nodes,
        Node(package='rviz2', executable='rviz2', parameters=[sim],
             arguments=['-d', os.path.join(pkg, 'rviz', 'castle.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='left', description='left | right'),
        DeclareLaunchArgument('drive', default_value='planner',
                              description='planner = deteksi kamera + A* | route = rute spline lama | none = diam'),
        DeclareLaunchArgument('detect', default_value='true', description='jalankan detektor kamera'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('encoder', default_value='true', description='publish /encoder/ticks dan /encoder/rpm'),
        OpaqueFunction(function=_setup),
    ])
