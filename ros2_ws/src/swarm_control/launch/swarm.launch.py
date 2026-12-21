"""swarm.launch.py — namespaced multi-UAV ROS 2 layout.

ROS 2 (ROS_DOMAIN_ID=0)
├── /uav_1  (drone_server -> PX4 inst 0, DDS ns /fmu, target_system 1)
│   ├── position   /uav_1/position     nav_msgs/Odometry (frame=world_ned)
│   ├── status     /uav_1/status       drone_control_interfaces/DroneState
│   └── mission    /uav_1/mission      drone_control_interfaces/Mission
├── /uav_2  (drone_server -> PX4 inst 1, DDS ns /uav_1/fmu, target_system 2)
├── /uav_N  ...
├── /swarm_manager
├── /network_monitor   (publishes /swarm/network_state)
├── /exploration_map   (publishes /map + /swarm/coverage)
└── /experiment_logger

Run:  ros2 launch swarm_control swarm.launch.py n_uav:=3
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

from swarm_control.frames import default_spawn_poses_enu, px4_dds_namespace


def _uav_group(i: int, spawn_pose_enu):
    ns = f'uav_{i}'
    px4_ns = px4_dds_namespace(i)
    return GroupAction([
        PushRosNamespace(ns),
        Node(
            package='drone_control',
            executable='drone_server',
            name='drone_server',
            parameters=[{
                'namespace': px4_ns,
                'target_system': i,
                'drone_id': i,
                'spawn_pose_enu': spawn_pose_enu,
            }],
            remappings=[
                ('drone_server/state', 'status'),
                ('drone_server/position', 'position'),
                ('drone_server/mission', 'mission'),
            ],
            output='screen',
        ),
    ])


def _launch_setup(context, *_args, **_kwargs):
    n_uav = max(1, int(LaunchConfiguration('n_uav').perform(context)))
    sdf_world = LaunchConfiguration('sdf_world').perform(context)
    comm_range = float(LaunchConfiguration('comm_range_m').perform(context))
    poses = default_spawn_poses_enu(n_uav)

    actions = [_uav_group(i + 1, poses[i]) for i in range(n_uav)]
    actions.extend([
        Node(package='swarm_control', executable='swarm_manager',
             name='swarm_manager', output='screen',
             parameters=[{'n_uav': n_uav}]),
        Node(package='swarm_control', executable='network_monitor',
             name='network_monitor', output='screen',
             parameters=[{'n_uav': n_uav, 'comm_range_m': comm_range}]),
        Node(package='swarm_control', executable='exploration_map',
             name='exploration_map', output='screen',
             parameters=[{'n_uav': n_uav, 'sdf_world': sdf_world}]),
        Node(package='swarm_control', executable='experiment_logger',
             name='experiment_logger', output='screen',
             parameters=[{'n_uav': n_uav}]),
        Node(package='swarm_control', executable='policy_runner',
             name='policy_runner', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_policy')),
             parameters=[{
                 'n_uav': n_uav,
                 'policy_type': LaunchConfiguration('policy_type'),
                 'auto_start': LaunchConfiguration('policy_auto_start'),
                 'comm_range_m': comm_range,
                 'sdf_world': sdf_world,
             }]),
        Node(package='swarm_control', executable='resilient_nav',
             name='resilient_nav', output='screen',
             parameters=[{'n_uav': n_uav}]),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('n_uav', default_value='3'),
        DeclareLaunchArgument('sdf_world', default_value=''),
        DeclareLaunchArgument('comm_range_m', default_value='30.0'),
        DeclareLaunchArgument('enable_policy', default_value='false'),
        DeclareLaunchArgument('policy_type', default_value='mappo'),
        DeclareLaunchArgument('policy_auto_start', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
