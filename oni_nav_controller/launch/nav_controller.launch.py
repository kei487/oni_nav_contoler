"""Launch oni_nav_controller on the real robot.

The simulator (omni_sim_nav_test) includes this same file, so parameters tuned
there carry over. Parameters are applied in order, later entries win:

  1. params_file           shared tuning (config/nav_controller.yaml)
  2. override_params_file  robot- or simulator-specific YAML (optional)
  3. cmd_vel_topic / odom_topic / use_sim_time launch arguments
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# oni_msgs/msg/SystemState
SYSTEM_STATES = {'idle': 0, 'chase': 1, 'lost': 2, 'stop': 3}


def _is_true(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    params_file = arg('params_file')
    override_params_file = arg('override_params_file')
    for path in filter(None, (params_file, override_params_file)):
        if not os.path.isfile(path):
            raise RuntimeError(f'parameter file not found: {path}')

    parameters = [params_file]
    if override_params_file:
        parameters.append(override_params_file)
    overrides = {'use_sim_time': _is_true(arg('use_sim_time'))}
    for key in ('cmd_vel_topic', 'odom_topic'):
        if arg(key):
            overrides[key] = arg(key)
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
        Node(
            package='oni_nav_controller',
            executable='nav_controller_node',
            name='nav_controller_node',
            output='screen',
            parameters=parameters,
            arguments=['--ros-args', '--log-level', arg('log_level')],
            respawn=_is_true(arg('respawn')),
            respawn_delay=2.0,
            additional_env=additional_env,
        ),
    ]

    system_state = arg('system_state').lower()
    if system_state:
        if system_state not in SYSTEM_STATES:
            raise RuntimeError(
                f"system_state must be one of {sorted(SYSTEM_STATES)} or '', got '{system_state}'")
        actions.append(LogInfo(
            msg=f'[oni_nav] publishing /system/state = {system_state.upper()} at 10 Hz '
                '(bring-up without Node 4)'))
        actions.append(ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '-r', '10', '-p', '0',
                 '-n', 'oni_nav_system_state_pub',
                 '/system/state', 'oni_msgs/msg/SystemState',
                 f'{{state: {SYSTEM_STATES[system_state]}}}'],
            name='system_state_pub',
            output='log',
        ))

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('oni_nav_controller')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav_controller.yaml'),
            description='Shared parameter YAML (tuned in simulation)',
        ),
        DeclareLaunchArgument(
            'override_params_file', default_value='',
            description='Robot- or simulator-specific YAML applied on top of params_file',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='',
            description='Override cmd_vel_topic (empty: use YAML)',
        ),
        DeclareLaunchArgument(
            'odom_topic', default_value='',
            description='Override odom_topic (empty: use YAML)',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'system_state', default_value='',
            description='idle | chase | lost | stop: publish /system/state at 10 Hz for '
                        'bring-up without Node 4. Empty: Node 4 publishes it',
        ),
        DeclareLaunchArgument(
            'respawn', default_value='false',
            description='Restart nav_controller_node 2 s after it exits',
        ),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_launch_setup),
    ])
