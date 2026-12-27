"""Headless copy of norm_nav_bringup_sim.launch.py.

Same nodes and the authors' parameter files. Left out: gzclient, RViz and the GroundedSAM2 tracker
(its launch file needs a conda environment; see Dockerfile.perception).
The lidar sensor gets <always_on>: without it Gazebo updates the sensor only while a client watches it, so with no
gzclient window no point cloud is published. LIDAR_DOWNSAMPLE (default 4, the plugin's own parameter) keeps every
4th ray, because 20000 rays per scan run at 0.1-0.2 x real time on 3 CPU cores.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

SIM = {'use_sim_time': True}
BRINGUP = os.environ.get('BRINGUP_DIR') or share('navibot_bringup')  # run_task.py --fixes sets a patched copy


def include(package, name, **arguments):
    """Include one of the authors' launch files."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share(package), 'launch', name)),
        launch_arguments=arguments.items())


def static_tf(parent, child):
    """Identity transform, as in the authors' bringup."""
    return Node(package='tf2_ros', executable='static_transform_publisher', name=f'static_tf_{parent}_to_{child}',
                arguments=['--frame-id', parent, '--child-frame-id', child])


def robot_xml():
    """The authors' robot, with a lidar that also runs without a GUI."""
    text = xacro.process_file(os.path.join(BRINGUP, 'urdf', 'NaviBot_sim.xacro')).toxml()
    marker = '<sensor name="lidar_link" type="ray">'
    if marker not in text:
        raise RuntimeError('lidar sensor not found in the robot description')
    text = text.replace(marker, marker + '<always_on>true</always_on>')
    keep = int(os.environ.get('LIDAR_DOWNSAMPLE', '4'))
    return text.replace('<downsample>1</downsample>', f'<downsample>{keep}</downsample>')


def generate_launch_description():
    """Start simulator, localisation, costmap layers, object modeling and Nav2."""
    cfg = os.path.join(BRINGUP, 'config', 'simulation')
    cost = os.path.join(cfg, 'costmap')
    robot = ParameterValue(robot_xml(), value_type=str)
    description = [SIM, {'robot_description': robot}]
    names = ('world', 'x', 'y', 'yaw', 'seed')
    arg = {n: LaunchConfiguration(n) for n in names}
    return LaunchDescription([DeclareLaunchArgument(n) for n in names] + [
        DeclareLaunchArgument('fusion', default_value=os.path.join(cost, 'costmap_fusion_params_sim.yaml')),
        DeclareLaunchArgument('directional', default_value=os.path.join(
            cost, 'directional_constraint_costmap_params_sim.yaml')),
        ExecuteProcess(cmd=['gzserver', arg['world'], '--seed', arg['seed'], '-s', 'libgazebo_ros_init.so',
                            '-s', 'libgazebo_ros_factory.so'], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=description),
        Node(package='joint_state_publisher', executable='joint_state_publisher', parameters=description),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'robot', '-topic', 'robot_description', '-x', arg['x'], '-y', arg['y'],
                        '-z', '0.1', '-Y', arg['yaw'], '-timeout', '120']),
        Node(package='navibot_pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='pointcloud_to_laserscan',
             remappings=[('cloud_in', '/livox/lidar/pointcloud'), ('scan', '/scan')],
             parameters=[{'target_frame': 'imu_link', 'transform_tolerance': 0.01, 'min_height': -0.1,
                          'max_height': 0.5, 'angle_min': -math.pi, 'angle_max': math.pi,
                          'angle_increment': math.pi / 720.0, 'scan_time': 0.3333, 'range_min': 0.2,
                          'range_max': 10.0, 'use_inf': True, 'inf_epsilon': 1.0, 'use_sim_time': True}]),
        static_tf('map', 'odom'), static_tf('odom', 'camera_init'),
        Node(package='fast_lio', executable='fastlio_mapping', output='screen',
             parameters=[os.path.join(cfg, 'fastlio_mid360_sim.yaml'), SIM, {'pcd_save.pcd_save_en': False}]),
        Node(package='navibot_lio_interface', executable='lioInterface', name='lioInterface',
             parameters=[{'stateEstimationTopic': '/Odometry', 'registeredScanTopic': '/cloud',
                          'flipStateEstimation': False, 'flipRegisteredScan': False, 'sendTF': True,
                          'reverseTF': False, 'use_sim_time': True}]),
        include('navibot_costmap', 'global_costmap_bringup.launch.py', use_sim_time='True',
                geometric_params_file=os.path.join(cost, 'geometric_traversability_costmap_params_sim.yaml'),
                semantic_params_file=os.path.join(cost, 'semantic_traversability_costmap_params_sim.yaml'),
                directional_params_file=LaunchConfiguration('directional'),
                fusion_params_file=LaunchConfiguration('fusion'),
                constraint_params_file=os.path.join(cost, 'constraint_compensation_params_sim.yaml'),
                velocity_params_file=os.path.join(cost, 'velocity_constraint_params_sim.yaml')),
        include('navibot_object_modeling', 'object_modeling_bringup.launch.py', use_sim_time='True',
                config_file=os.path.join(cfg, 'modeling_params_sim.yaml')),
        include('navibot_navigation', 'bringup_classic_navigation.py', use_sim_time='True',
                params_file=os.path.join(cfg, 'nav2_params_sim.yaml'), nav_rviz='False'),
    ])
