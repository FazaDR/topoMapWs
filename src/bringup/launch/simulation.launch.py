from datetime import datetime
import os
from pathlib import Path

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import ShutdownProcess
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLDS_DIR = '/home/faza/topoMapWs/src/scenarios/worlds/'
GROUND_TRUTH_DIR = '/home/faza/topoMapWs/src/scenarios/groundTruths/'
MODELS_DIR = '/home/faza/topoMapWs/src/scenarios/models/'
DEFAULT_CONTROLLER_PARAMS = '/home/faza/topoMapWs/src/controller/config/controller.yaml'
PREPROCESS_CONFIG_DIR = '/home/faza/topoMapWs/src/preprocess/config/'
RECORD_BAG_DIR = '/home/faza/topoMapWs/recordBag'

RECORD_STOP_SCRIPT = r'''
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

limit = float(sys.argv[1])
rclpy.init()
node = Node('record_stop_timer')
st = {'first': None, 't0': None}

def cb(msg):
    t = msg.clock.sec + msg.clock.nanosec * 1e-9
    if st['first'] is None:
        st['first'] = t
        return
    if st['t0'] is None:
        if t > st['first'] + 1e-6:          # clock is advancing: play was pressed
            st['t0'] = t
            node.get_logger().info('Sim running, recording for %.1f s of sim time' % limit)
        return
    if t - st['t0'] >= limit:
        node.get_logger().info('Record time reached, stopping recorder')
        rclpy.shutdown()

node.create_subscription(
    Clock, '/clock', cb, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
try:
    rclpy.spin(node)
except Exception:
    pass
'''


def generate_launch_description():
    robot_model = LaunchConfiguration('robot_model')
    world_name = LaunchConfiguration('world')
    record_bag = LaunchConfiguration('record_bag')
    record_duration = LaunchConfiguration('record_duration_s')
    controller_params = LaunchConfiguration('controller_params')
    mission_arg = LaunchConfiguration('mission_file')
    lidar_config_name = LaunchConfiguration('lidar_config')
    lidar_noise = LaunchConfiguration('lidar_noise')
    lidar_config = PythonExpression([
        "'", PREPROCESS_CONFIG_DIR, "' + '", lidar_config_name, "' + '.yaml'"
    ])
    with (Path(PREPROCESS_CONFIG_DIR) / 'grid.yaml').open() as config_file:
        grid_params = yaml.safe_load(config_file)['/**']['ros__parameters']
    grid_spacing = float(grid_params['grid_spacing'])
    if grid_spacing <= 0.0:
        raise ValueError('grid.yaml grid_spacing must be positive')
    grid_spacing_label = f"{grid_spacing:g}".replace('.', 'p')
    bag_path = PythonExpression([
        "'", RECORD_BAG_DIR, "/' + '", world_name, "' + '_' + '",
        lidar_config_name, "' + ('_s", grid_spacing_label, "' if '",
        lidar_config_name, "' == 'grid' else '') + '_' + '", robot_model, "' + '_' + '",
        datetime.now().strftime('%Y%m%d_%H%M%S_%f'), "'"
    ])

    # Empty mission_file -> worlds/<world>.mission.yaml
    mission_file = PythonExpression([
        "'", mission_arg, "' if '", mission_arg, "' else '", WORLDS_DIR, "' + '",
        world_name, "' + '.mission.yaml'"
    ])

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=MODELS_DIR
    )

    gazebo_server = ExecuteProcess(
        cmd=[
            'gz', 'sim', '-s',
            PythonExpression(["'", WORLDS_DIR, "' + '", world_name, "' + '.world'"])
        ],
        output='screen'
    )

    gazebo_gui = TimerAction(
        period=2.0,
        actions=[ExecuteProcess(cmd=['gz', 'sim', '-g'], output='screen')],
    )

    spawn_robot = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'run', 'ros_gz_sim', 'create',
                    '-world', world_name,
                    '-file',
                    PythonExpression([
                        "'", MODELS_DIR, "' + '", robot_model, "' + '/model.sdf'"
                    ]),
                    '-name', robot_model,
                    '-x',
                    PythonExpression([
                        "'-3.10' if '", robot_model, "' == 'idealized_lidar' and '",
                        world_name, "' == 'divider_room' else "
                        "'1.5' if '", world_name, "' == 'long_room' else '-8.5'",
                    ]),
                    '-y',
                    PythonExpression([
                        "'-4.0' if '", robot_model, "' == 'idealized_lidar' and '",
                        world_name, "' == 'divider_room' else "
                        "'0.0' if '", world_name, "' == 'long_room' else '8.5'",
                    ]),
                    '-z',
                    PythonExpression([
                        "'0.5' if '", robot_model, "' == 'idealized_lidar' and '",
                        world_name, "' == 'divider_room' else "
                        "'0.65' if '", robot_model, "' == 'idealized_lidar' else '0.16'",
                    ]),
                    '-Y',
                    PythonExpression([
                        "'1.57079632679' if '", world_name, "' == 'divider_room' else '0.0'",
                    ]),
                ],
                output='screen',
            ),
        ],
    )

    point_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/points/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked'],
        output='screen'
    )

    cmd_vel_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist'],
        output='screen'
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    preprocess = Node(
        package='preprocess',
        executable='preprocess_node',
        parameters=[
            mission_file,
            lidar_config,
            {
                'robot_name': robot_model,
                'world': world_name,
                'boxes_file': ParameterValue(
                    PythonExpression([
                        "'", GROUND_TRUTH_DIR, "' + '", world_name, "' + '.boxes'"
                    ]),
                    value_type=str),
                'publish_separate_outputs': True,
                'remove_box': ParameterValue(
                    PythonExpression([
                        "'disappearing_wall' if '", world_name, "' == 'divider_room' else ''"]),
                    value_type=str),
                'lidar_offset_z': ParameterValue(
                    PythonExpression(["0.49 if '", robot_model, "' == 'ddmr' else 0.0"]),
                    value_type=float),
                'use_sim_time': True,
                'hold_pose': ParameterValue(
                    PythonExpression([
                        "'true' if '", robot_model, "' == 'idealized_lidar' else 'false'"]),
                    value_type=bool),
                'noise_enabled': ParameterValue(lidar_noise, value_type=bool),
            },
        ],
        output='screen',
    )

    # Controllers: tuning from controller.yaml, waypoints from the mission file.
    # Later entries override earlier ones.
    idealized_lidar_controller = Node(
        package='controller',
        executable='idealized_lidar_controller',
        name='idealized_lidar_controller',
        parameters=[
            controller_params,
            mission_file,
            {'world': world_name, 'use_sim_time': True},
        ],
        condition=IfCondition(PythonExpression(["'", robot_model, "' == 'idealized_lidar'"])),
        output='screen',
    )

    ddmr_controller = Node(
        package='controller',
        executable='controller_node',
        name='ddmr_controller',
        parameters=[
            controller_params,
            mission_file,
            {'world': world_name, 'use_sim_time': True},
        ],
        condition=IfCondition(PythonExpression(["'", robot_model, "' == 'ddmr'"])),
        output='screen',
    )

    bag_recorder = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', bag_path,
            '-s', 'sqlite3',
            '/points/points',
            '/mapping/processed_scan',
            '/mapping/global_cloud',
            '/mapping/global_pose',
            '/mission/events',
            '/clock',
            '/tf',
            '/tf_static',
        ],
        condition=IfCondition(record_bag),
        output='screen',
    )
    os.makedirs(RECORD_BAG_DIR, exist_ok=True)

    record_timer = ExecuteProcess(
        cmd=['python3', '-c', RECORD_STOP_SCRIPT, record_duration],
        condition=IfCondition(PythonExpression([
            "'", record_bag, "' == 'true' and float('", record_duration, "') > 0"
        ])),
        output='screen',
    )

    stop_recorder = RegisterEventHandler(
        OnProcessExit(
            target_action=record_timer,
            on_exit=[EmitEvent(event=ShutdownProcess(
                process_matcher=matches_action(bag_recorder)))],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_model', default_value='idealized_lidar',
            choices=['ddmr', 'idealized_lidar'],
            description='Model to spawn: ddmr or idealized_lidar'),
        DeclareLaunchArgument(
            'world', default_value='winding_room',
            choices=['winding_room', 'divider_room', 'long_room'],
            description='Simulation world to launch'),
        DeclareLaunchArgument(
            'controller_params', default_value=DEFAULT_CONTROLLER_PARAMS,
            description='YAML with controller tuning (sections per node name)'),
        DeclareLaunchArgument(
            'mission_file', default_value='',
            description='YAML with waypoints (empty = worlds/<world>.mission.yaml)'),
        DeclareLaunchArgument(
            'lidar_config', default_value='ideal_360',
            choices=[
                'ideal_360',
                'mid360_front',
                'mid360_upright',
                'grid',
                'rosette_360',
            ],
            description=(
                'Preprocess preset: ideal_360, mid360_front, mid360_upright, grid, or rosette_360')),
        DeclareLaunchArgument(
            'lidar_noise', default_value='true', choices=['true', 'false'],
            description='Enable range noise, angular jitter, dropout, quantization'),
        DeclareLaunchArgument(
            'record_bag', default_value='false',
            description='Whether to record the lidar point cloud and related topics to rosbag2'),
        DeclareLaunchArgument(
            'record_duration_s', default_value='11.0',
            description='Stop the bag recorder this many SIM seconds after play; <=0 disables'),
        gz_resource_path,
        gazebo_server,
        spawn_robot,
        gazebo_gui,
        clock_bridge,
        point_bridge,
        cmd_vel_bridge,
        preprocess,
        idealized_lidar_controller,
        ddmr_controller,
        bag_recorder,
        record_timer,
        stop_recorder,
    ])
