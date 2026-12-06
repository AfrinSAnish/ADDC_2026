"""
Master launch: Gazebo Harmonic world + bridge + web tools + perception + planner + mission.

ArduPilot SITL is started SEPARATELY (see GUIDE.md) — it must connect to the
ArduPilotPlugin inside the iris model, which only exists once Gazebo is running.

Args (all optional — leave out to use mission_params.yaml):
  gz:=true|false          start Gazebo
  web:=true|false         rosbridge + web_video_server + static web GCS on :8000
  mission:=true|false     start mission_node (false = test perception/planner only)
  headless:=true|false    Gazebo server only (no GUI, faster on weak laptops)
  search_alt:=7.0         lawnmower altitude in m (planner AND mission)
  scan_alt:=2.5           QR scan altitude in m
  cruise_speed:=5.0       horizontal speed in m/s (applied to ArduPilot WP_SPD, or WPNAV_SPEED on older firmware)
  world:=qr_search_world.sdf   or qr_search_world_qr_only.sdf (rulebook cache: QR only + a decoy sheet)

Example experiment, no code edits:
  ros2 launch bringup sim_bringup.launch.py headless:=true search_alt:=5.0 cruise_speed:=8.0
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess,
                            TimerAction, AppendEnvironmentVariable, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node

# launch args that override mission_params.yaml, if given
OVERRIDABLE = ['search_alt', 'scan_alt', 'cruise_speed']


def _overrides(context):
    out = {}
    for name in OVERRIDABLE:
        value = LaunchConfiguration(name).perform(context)
        if value:
            out[name] = float(value)
    return out


def _make_nodes(context, params, sim_time):
    over = _overrides(context)
    if over:
        print(f'[sim_bringup] parameter overrides from command line: {over}')
    planner_params = [params, sim_time] + ([over] if over else [])
    mission_params = [params, sim_time] + ([over] if over else [])
    planner = Node(package='path_planner', executable='path_planner_node',
                   parameters=planner_params, output='screen')
    mission = TimerAction(period=5.0, actions=[
        Node(package='mission', executable='mission_node', parameters=mission_params,
             output='screen', emulate_tty=True, condition=IfCondition(LaunchConfiguration('mission')))])
    return [planner, mission]


def generate_launch_description():
    bringup = get_package_share_directory('bringup')
    desc = get_package_share_directory('description')
    web = get_package_share_directory('web_gcs')
    params = os.path.join(bringup, 'config', 'mission_params.yaml')
    bridge_cfg = os.path.join(bringup, 'config', 'bridge_config.yaml')
    world = PathJoinSubstitution([desc, 'worlds', LaunchConfiguration('world')])

    apg = os.environ.get('ARDUPILOT_GAZEBO_DIR', str(Path.home() / 'ardupilot_gazebo'))
    env = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(desc, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(desc, 'worlds')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(apg, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(apg, 'worlds')),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(apg, 'build')),
    ]

    gz_on = LaunchConfiguration('gz')
    web_on = LaunchConfiguration('web')
    headless = LaunchConfiguration('headless')
    sim_time = {'use_sim_time': True}

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PythonExpression(
            ["'-v 3 -r ' + ('-s ' if '", headless, "' == 'true' else '') + '", world, "'"])
        }.items(),
        condition=IfCondition(gz_on))

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                  parameters=[{'config_file': bridge_cfg}, sim_time], output='screen')

    rosbridge = Node(package='rosbridge_server', executable='rosbridge_websocket',
                     parameters=[{'port': 9090}], condition=IfCondition(web_on))
    video = Node(package='web_video_server', executable='web_video_server',
                 parameters=[{'port': 8080}], condition=IfCondition(web_on))
    static_site = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', '8000', '--directory', os.path.join(web, 'www')],
        condition=IfCondition(web_on), output='log')

    # gz sim 8 + GUI starts PAUSED despite -r (world comes from the GUI). Unpause after load.
    unpause = TimerAction(period=12.0, actions=[ExecuteProcess(
        cmd=['gz', 'service', '-s', '/world/qr_search/control',
             '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '5000', '--req', 'pause: false'],
        output='log')], condition=IfCondition(gz_on))

    perception = Node(package='perception', executable='qr_detector_node',
                      parameters=[params, sim_time], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gz', default_value='true'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('world', default_value='qr_search_world.sdf'),
        DeclareLaunchArgument('search_alt', default_value=''),
        DeclareLaunchArgument('scan_alt', default_value=''),
        DeclareLaunchArgument('cruise_speed', default_value=''),
        *env, gz, unpause, bridge, rosbridge, video, static_site, perception,
        OpaqueFunction(function=_make_nodes, args=[params, sim_time]),
    ])
