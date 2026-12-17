"""Launch oni_nav_controller on the real robot or with Gazebo.

Set sim:=true (or ONI_NAV_SIM=true) to select the Gazebo defaults.
Parameters are applied in order, later entries win:

  1. params_file           shared tuning (config/nav_controller.yaml)
  2. override_params_file  robot- or simulator-specific YAML (optional)
  3. cmd_vel_topic / odom_topic / use_sim_time launch arguments

On the real robot (use_sim_time:=false), publishes static TF
for the tracker camera and the MID-360 (base_link -> lidar_link).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

# oni_msgs/msg/SystemState
SYSTEM_STATES = {'idle': 0, 'chase': 1, 'lost': 2, 'stop': 3}

# REP-103 optical frame: z forward, x right, y down
_OPTICAL_ROLL = str(-math.pi / 2)
_OPTICAL_PITCH = '0'
_OPTICAL_YAW = str(-math.pi / 2)
_NAV_NODE_NAME = 'nav_controller_node'


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _split_triple(value, name):
    parts = value.split()
    if len(parts) != 3:
        raise RuntimeError(f'{name} must be three space-separated numbers, got {value!r}')
    return parts


def _launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    params_file = arg('params_file')
    override_params_file = arg('override_params_file')
    sim = _is_true(arg('sim'))
    use_sim_time = _is_true(arg('use_sim_time'))
    parameters = [params_file]
    if not override_params_file and sim:
        sim_share = get_package_share_directory('omni_sim_nav_test')
        override_params_file = os.path.join(sim_share, 'config', 'nav_controller_sim.yaml')
    if override_params_file:
        parameters.append(override_params_file)
    for path in parameters:
        if not os.path.isfile(path):
            raise RuntimeError(f'parameter file not found: {path}')

    overrides = {'use_sim_time': use_sim_time}
    for key in ('cmd_vel_topic', 'odom_topic'):
        if arg(key):
            overrides[key] = arg(key)

    system_state = arg('system_state').lower()
    external_state = arg('use_external_system_state').lower()
    state_note = ''
    if system_state:
        allowed = set(SYSTEM_STATES) | {'auto'}
        if system_state not in allowed:
            raise RuntimeError(
                f"system_state must be one of {sorted(allowed)} or '', got '{system_state}'")
        # A pinned or auto mode is owned by this node, even if a YAML asked
        # for an external publisher (bring-up on the robot).
        overrides['system_state_mode'] = system_state
        overrides['use_external_system_state'] = False
        state_note = (
            f'system_state_mode={system_state} (nav_controller_node publishes /system/state)')
    elif external_state:
        overrides['use_external_system_state'] = _is_true(external_state)
        if _is_true(external_state):
            state_note = '/system/state comes from an external publisher'
    parameters.append(overrides)

    # install/setup.bash already adds the Acados used at build time;
    # ACADOS_INSTALL_DIR lets a relocated install take precedence.
    additional_env = None
    acados_dir = os.environ.get('ACADOS_INSTALL_DIR', '')
    if acados_dir:
        ld_paths = [os.path.join(acados_dir, 'lib'), os.environ.get('LD_LIBRARY_PATH', '')]
        additional_env = {'LD_LIBRARY_PATH': os.pathsep.join(p for p in ld_paths if p)}

    actions = [
        LogInfo(msg=f"[oni_nav] params: {' -> '.join(parameters[:-1])}, overrides: {overrides}"),
    ]
    if state_note:
        actions.append(LogInfo(msg=f'[oni_nav] {state_note}'))
    actions.append(Node(
            package='oni_nav_controller',
            executable='nav_controller_node',
            name=_NAV_NODE_NAME,
            output='screen',
            parameters=parameters,
            arguments=['--ros-args', '--log-level', arg('log_level')],
            respawn=_is_true(arg('respawn')),
            respawn_delay=2.0,
            additional_env=additional_env,
        ))

    if _is_true(arg('use_cmd_vel_odom')):
        actions.append(Node(
            package='oni_nav_controller',
            executable='cmd_vel_odom_node',
            name='cmd_vel_odom_node',
            output='screen',
            parameters=[*parameters[:-1], {'nav_node_name': _NAV_NODE_NAME}],
            arguments=['--ros-args', '--log-level', arg('log_level')],
        ))

    # Real robot only: Gazebo robot_state_publisher already owns camera_link.
    if _is_true(arg('publish_camera_tf')) and not use_sim_time:
        xyz = _split_triple(arg('camera_xyz'), 'camera_xyz')
        rpy = _split_triple(arg('camera_rpy'), 'camera_rpy')
        actions.append(LogInfo(
            msg=f'[oni_nav] static TF base_link -> camera_link '
                f'(xyz={xyz}, rpy={rpy}) -> camera_optical_frame'))
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_tf',
            arguments=[
                '--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                '--frame-id', 'base_link',
                '--child-frame-id', 'camera_link',
            ],
        ))
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_optical_tf',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', _OPTICAL_ROLL, '--pitch', _OPTICAL_PITCH, '--yaw', _OPTICAL_YAW,
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_optical_frame',
            ],
        ))

    if _is_true(arg('publish_lidar_tf')) and not use_sim_time:
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_link_tf',
            arguments=[
                '--x', '0.3', '--y', '0', '--z', '0.2',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'lidar_link',
            ],
        ))

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('oni_nav_controller')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value=EnvironmentVariable('ONI_NAV_SIM', default_value='false'),
            choices=['true', 'false'],
            description='Use Gazebo defaults for use_sim_time and override_params_file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav_controller.yaml'),
            description='Shared parameter YAML (tuned in simulation)',
        ),
        DeclareLaunchArgument(
            'override_params_file', default_value='',
            description='Robot- or simulator-specific YAML applied on top of params_file '
                        '(empty with sim:=true: use omni_sim_nav_test Gazebo YAML)',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='',
            description='Override cmd_vel_topic (empty: use YAML)',
        ),
        DeclareLaunchArgument(
            'odom_topic', default_value='',
            description='Override odom_topic (empty: use YAML)',
        ),
        DeclareLaunchArgument('use_sim_time', default_value=LaunchConfiguration('sim')),
        DeclareLaunchArgument(
            'use_cmd_vel_odom', default_value='false',
            description='Start temporary odometry from the navigation velocity commands',
        ),
        DeclareLaunchArgument(
            'publish_lidar_tf', default_value='true',
            description='Publish base_link -> lidar_link on the real robot only',
        ),
        DeclareLaunchArgument(
            'publish_camera_tf', default_value='true',
            description='Publish base_link -> camera_link -> camera_optical_frame '
                        '(skipped when use_sim_time is true)',
        ),
        DeclareLaunchArgument(
            'camera_xyz', default_value='0 0 0.64',
            description='base_link -> camera_link translation [m] (space-separated x y z)',
        ),
        DeclareLaunchArgument(
            'camera_rpy', default_value='0 0 0',
            description='base_link -> camera_link RPY [rad] (space-separated roll pitch yaw); '
                        'keep 0 0 0 for level forward camera_link (optical tilt is on the child)',
        ),
        DeclareLaunchArgument(
            'system_state', default_value='',
            description='auto | idle | chase | lost | stop. Empty uses the YAML '
                        'system_state_mode (default auto: this node publishes '
                        '/system/state). A non-empty value forces that mode and '
                        'turns off use_external_system_state',
        ),
        DeclareLaunchArgument(
            'use_external_system_state', default_value='',
            description='true: subscribe to /system/state and do not publish it '
                        '(simulator and mock). Empty: use the YAML value. '
                        'Ignored when system_state is set',
        ),
        DeclareLaunchArgument(
            'respawn', default_value='false',
            description='Restart nav_controller_node 2 s after it exits',
        ),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_launch_setup),
    ])
