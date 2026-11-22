"""av_stack.launch.py - the full stack in one command.

Brings up urban_world (gazebo + sedan + bridge + EKF + odom_compare + RViz) and
layers the perception / planning / control nodes on top. This launch is the
single place that reads the map spawn pose and fans it out as map_origin_* to
every map consumer - lane_node and local_planner both transform the world-frame
map into the spawn-zeroed odom frame, and a mismatch here puts the planned path
metres off the vehicle.

  ros2 launch robot_bringup av_stack.launch.py
  ros2 launch robot_bringup av_stack.launch.py world:=urban_2x2
  ros2 launch robot_bringup av_stack.launch.py rviz:=false
  # tune between sim cycles without touching code: copy the default MPC yaml
  # (av_behavior_cpp/config/mpc_params.yaml) and point at your copy
  ros2 launch robot_bringup av_stack.launch.py mpc_config:=/path/to/mpc_params_tuned.yaml
  # lane_node debug surfaces (defaults: debug_tap=false, the two debug_* true)
  ros2 launch robot_bringup av_stack.launch.py lane_debug_tap:=true lane_debug_markers:=false
  # local_planner: turn on the map-derived road-curvature assist (default false)
  ros2 launch robot_bringup av_stack.launch.py curve_splice_enable:=true
  # Three setups, never more than one at once (start_course_demo.sh
  # vlm|aeb|lidar picks the matching arguments):
  #   vlm    aeb:=false - no aeb_node, no arbiter, the MPC publishes /cmd_vel
  #   aeb    (default) aeb_node on the depth image + control_arbiter own
  #          /cmd_vel; the MPC publishes /control/mpc_cmd
  #   lidar  aeb_sensor:=lidar - as aeb, but aeb_node reads the front lidar,
  #          which is rendered only in this setup (or with an explicit lidar:=true)
  # RViz gets a copy of config/av_stack.rviz per setup ($TMPDIR/av_stack_<setup>.rviz)
  # without the other setups' displays: vlm keeps /maneuver/debug_image, aeb and
  # lidar keep the AEB debug image + markers + arbiter label, and the lidar/points
  # cloud display stays only while the lidar is rendered. Edit the base file; the
  # copies are regenerated every launch.
  ros2 launch robot_bringup av_stack.launch.py aeb:=false
  ros2 launch robot_bringup av_stack.launch.py aeb_sensor:=lidar
  # front lidar on the sedan + /lidar/front/points (sensor only; AEB stays on depth)
  ros2 launch robot_bringup av_stack.launch.py lidar:=true
  # lidar setup + ACC: acc_node (lidar lead tracking) and the cruise target become
  # VelocityConstraints that trajectory_coordinator merges into the plan; the MPC
  # alone reads /planning/authorized/{path,speed_profile}, every other /plan/*
  # consumer is unchanged. A required constraint going quiet holds the car at 0.
  ros2 launch robot_bringup av_stack.launch.py aeb_sensor:=lidar acc:=true
  # + overtaking through the left lane (the road read as two lanes in one
  # direction): overtake_manager republishes lane_node's path for local_planner,
  # shifted while it passes a slower vehicle, and adds a required speed constraint
  ros2 launch robot_bringup av_stack.launch.py aeb_sensor:=lidar acc:=true overtake:=true
"""
import json
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bool_arg(context, name):
    # Launch args arrive as strings ('true'/'false'); the parameters dicts built
    # here are plain Python values (not Substitutions), so this has to produce a
    # real bool - a string 'true' would declare a string parameter and fail the
    # node's bool-typed default.
    return context.launch_configurations[name].lower() == 'true'


# av_stack.rviz holds the displays of every setup; each setup gets a copy
# without the others' (by display Name), so none shows an empty panel.
VLM_ONLY_DISPLAYS = {'maneuver/debug_image'}
AEB_ONLY_DISPLAYS = {'aeb/debug_image', 'aeb/debug_obstacles', 'aeb/debug_corridor',
                     'control/active_source'}
LIDAR_ONLY_DISPLAYS = {'lidar/points'}
ACC_ONLY_DISPLAYS = {'acc/debug_markers'}
OVERTAKE_ONLY_DISPLAYS = {'overtake/debug_markers', 'overtake/debug_image'}


def _setup_rviz_config(base_cfg, setup, lidar, acc, overtake):
    """setup: vlm | aeb | lidar. lidar: whether the sensor is rendered (an
    explicit lidar:=true in the aeb setup also shows the cloud). acc: whether
    acc_node runs (lidar setup with acc:=true). overtake: whether
    overtake_manager runs (acc with overtake:=true)."""
    with open(base_cfg) as f:
        cfg = yaml.safe_load(f)
    drop = set()
    if setup != 'vlm':
        drop |= VLM_ONLY_DISPLAYS
    if setup == 'vlm':
        drop |= AEB_ONLY_DISPLAYS
    if not lidar:
        drop |= LIDAR_ONLY_DISPLAYS
    if not acc:
        drop |= ACC_ONLY_DISPLAYS
    if not overtake:
        drop |= OVERTAKE_ONLY_DISPLAYS
    displays = cfg['Visualization Manager']['Displays']
    cfg['Visualization Manager']['Displays'] = [d for d in displays if d.get('Name') not in drop]
    out = os.path.join(tempfile.gettempdir(), f'av_stack_{setup}.rviz')
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    return out


def setup(context):
    world = context.launch_configurations['world']
    ws = os.path.expanduser('~/vlm_av_ws')
    map_path = os.path.join(ws, 'maps', f'{world}.json')

    pkg_bringup = get_package_share_directory('robot_bringup')
    world_launch = os.path.join(pkg_bringup, 'launch', 'urban_world.launch.py')

    # mpc_config defaults to the package's checked-in yaml; pass a path to a
    # copy of it to tune without editing code (see module docstring).
    mpc_config = context.launch_configurations['mpc_config']
    if not mpc_config:
        pkg_behavior = get_package_share_directory('av_behavior_cpp')
        mpc_config = os.path.join(pkg_behavior, 'config', 'mpc_params.yaml')
        
    
    aeb_config = context.launch_configurations['aeb_config']
    if not aeb_config:
        pkg_safety = get_package_share_directory('av_safety_cpp')
        aeb_config = os.path.join(pkg_safety, 'config', 'aeb_params.yaml')

    arbiter_config = context.launch_configurations['arbiter_config']
    if not arbiter_config:
        pkg_control = get_package_share_directory('av_control_cpp')
        arbiter_config = os.path.join(pkg_control, 'config', 'control_arbiter_params.yaml')

    # resolved below only when overtaking, so the other setups still launch
    # without av_overtake_cpp built
    overtake_config = context.launch_configurations['overtake_config']

    # Spawn pose = origin of the odom frame. Same read as urban_world.launch.py;
    # kept here too so the map_origin_* fan-out has a single owner.
    spawn = {'x': 10.0, 'y': -1.75, 'yaw': 0.0}
    try:
        with open(map_path) as f:
            spawn = {**spawn, **json.load(f).get('spawn', {})}
    except OSError:
        pass

    map_origin = {
        'use_sim_time': True,
        'map_path': map_path,
        'map_origin_x': float(spawn['x']),
        'map_origin_y': float(spawn['y']),
        'map_origin_yaw': float(spawn['yaw']),
    }

    lane_debug = {
        'debug_tap': _bool_arg(context, 'lane_debug_tap'),
        'debug_markers': _bool_arg(context, 'lane_debug_markers'),
        'debug_image': _bool_arg(context, 'lane_debug_image'),
    }

    # local_planner's road-curvature assist (build_course_lane): bridges turns
    # using the map's course centerline instead of the vision-only lane chain.
    planner_opts = {
        'curve_splice_enable': _bool_arg(context, 'curve_splice_enable'),
    }

    # Safety chain on: the arbiter is the only /cmd_vel publisher and stops the
    # car whenever /safety/aeb_status is missing, so aeb_node and the arbiter
    # come as a pair. Off: neither runs and the MPC drives /cmd_vel itself -
    # keeping the arbiter without aeb_node would hold the car at 0 forever.
    aeb = _bool_arg(context, 'aeb')

    # aeb_node's obstacle input: depth (default) or lidar. lidar needs aeb:=true,
    # since it selects the input of an aeb_node that only runs in the aeb setup.
    aeb_sensor = context.launch_configurations['aeb_sensor']
    if aeb_sensor == 'lidar' and not aeb:
        raise RuntimeError('aeb_sensor:=lidar needs aeb:=true (it selects the AEB input)')
    # the lidar is rendered when lidar AEB needs it, or when asked for explicitly
    lidar = aeb_sensor == 'lidar' or _bool_arg(context, 'lidar')

    control_nodes = []
    if aeb:
        control_nodes += [
            Node(package='av_safety_cpp', executable='aeb_node',
                 name='aeb_node', output='screen',
                 parameters=[aeb_config, {'obstacle_source': aeb_sensor, 'use_sim_time': True}],
                 remappings=[('nominal_cmd', '/control/mpc_cmd')]),
            Node(package='av_control_cpp', executable='control_arbiter_node',
                 name='control_arbiter', output='screen',
                 parameters=[arbiter_config, {'use_sim_time': True}]),
        ]

    # ACC: lidar lead tracking -> VelocityConstraint, merged with the cruise
    # target by trajectory_coordinator; only the MPC is moved onto the
    # authorized plan, every /plan/* consumer is unchanged.
    acc = _bool_arg(context, 'acc')
    # the lidar setup, not merely a rendered lidar: lidar:=true with depth AEB
    # would otherwise pass, and ACC would run beside a depth AEB nobody tested
    if acc and aeb_sensor != 'lidar':
        raise RuntimeError('acc:=true needs the lidar setup (aeb_sensor:=lidar)')
    # Overtaking: overtake_manager becomes the single owner of local_planner's
    # input path (lane_node's path, shifted into the left lane while passing)
    # and adds a required speed constraint, so it needs the coordinator (acc).
    overtake = _bool_arg(context, 'overtake')
    if overtake and not acc:
        raise RuntimeError('overtake:=true needs acc:=true (its speed constraint goes '
                           'through trajectory_coordinator)')
    # the curve splice swaps the map's right-lane curve into the plan, which
    # would pull a shifted path back into the right lane in a bend
    if overtake and planner_opts['curve_splice_enable']:
        raise RuntimeError('overtake:=true cannot run with curve_splice_enable:=true')
    planner_remaps = [('/lane/path_odom', '/overtake/path_odom')] if overtake else []

    mpc_remaps = [('/cmd_vel', '/control/mpc_cmd')] if aeb else []
    acc_nodes = []
    if acc:
        mpc_remaps += [('/plan/path_odom', '/planning/authorized/path'),
                       ('/plan/speed_profile', '/planning/authorized/speed_profile')]
        pkg_coord = get_package_share_directory('av_planning_coordinator')
        pkg_feat = get_package_share_directory('av_features_cpp')
        # with overtaking, its constraint is required too (a dead
        # overtake_manager mid-pass must hold the car, not leave it unprotected)
        coord_yaml = 'coordinator_lidar_acc_overtake.yaml' if overtake else 'coordinator_lidar_acc.yaml'
        acc_nodes = [
            Node(package='av_planning_coordinator', executable='constraint_from_maneuver_node',
                 name='cruise_constraint', output='screen',
                 parameters=[{'source': 'cruise', 'use_sim_time': True}],
                 remappings=[('constraint', '/feature/cruise/constraint')]),
            Node(package='av_features_cpp', executable='acc_node', name='acc_node', output='screen',
                 parameters=[os.path.join(pkg_feat, 'config', 'acc_params.yaml'), {'use_sim_time': True}]),
            Node(package='av_planning_coordinator', executable='trajectory_coordinator_node',
                 name='trajectory_coordinator', output='screen',
                 parameters=[os.path.join(pkg_coord, 'config', coord_yaml),
                             {'use_sim_time': True}]),
        ]
        if overtake:
            if not overtake_config:
                overtake_config = os.path.join(get_package_share_directory('av_overtake_cpp'),
                                               'config', 'overtake_params.yaml')
            acc_nodes.append(
                Node(package='av_overtake_cpp', executable='overtake_manager',
                     name='overtake_manager', output='screen',
                     # map_origin carries use_sim_time and the map for the road-end check
                     parameters=[overtake_config, map_origin]))
            # the overtake's own camera view, /overtake/debug_image (AEB's image stays AEB's)
            acc_nodes.append(
                Node(package='av_overtake_cpp', executable='overtake_monitor',
                     name='overtake_monitor', output='screen',
                     parameters=[os.path.join(get_package_share_directory('av_overtake_cpp'), 'config',
                                              'overtake_monitor_params.yaml'),
                                 {'use_sim_time': True}]))
    control_nodes = [
        Node(package='av_behavior_cpp', executable='mpc_tracker_v2',
             name='mpc_tracker_v2', output='screen',
             parameters=[mpc_config, {'use_sim_time': True}],
             remappings=mpc_remaps),
        *control_nodes,
        *acc_nodes,
    ]

    setup_name = 'vlm' if not aeb else ('lidar' if aeb_sensor == 'lidar' else 'aeb')


    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(world_launch),
            launch_arguments={
                'world': world,
                'rviz': LaunchConfiguration('rviz'),
                'rviz_config': _setup_rviz_config(
                    os.path.join(pkg_bringup, 'config', 'av_stack.rviz'), setup_name, lidar, acc,
                    overtake),
                'ekf': LaunchConfiguration('ekf'),
                'gz_gl': LaunchConfiguration('gz_gl'),
                # the computed value, not the raw arg: aeb_sensor:=lidar must
                # also put the sensor in the model and start its bridge
                'lidar': 'true' if lidar else 'false',
                'gz_gui': LaunchConfiguration('gz_gui'),
            }.items()),

        # Perception + planning + control. Started after EKF (urban_world starts
        # it at 9 s) so /odom_ekf is already flowing.
        TimerAction(period=12.0, actions=[
            Node(package='av_perception_cpp', executable='lane_node',
                 name='lane_node', output='screen',
                 parameters=[map_origin, lane_debug]),
            Node(package='av_behavior_cpp', executable='local_planner',
                 name='local_planner', output='screen',
                 parameters=[map_origin, planner_opts],
                 remappings=planner_remaps),
            *control_nodes,
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='urban_course'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('gz_gl', default_value='software',
                              choices=['software', 'gpu'],
                              description='Gazebo OpenGL backend: software (llvmpipe) or gpu (WSLg d3d12)'),
        DeclareLaunchArgument('lidar', default_value='false',
                              choices=['true', 'false'],
                              description='add the front lidar and bridge /lidar/front/points '
                                          '(sensor only; aeb_sensor:=lidar is what feeds it to AEB)'),
        DeclareLaunchArgument('gz_gui', default_value='true',
                              choices=['true', 'false'],
                              description='open the Gazebo GUI; false = server only, so no window '
                                          'can be closed mid-run (unattended laps)'),
        DeclareLaunchArgument('mpc_config', default_value='',
                              description='mpc_tracker_v2 params yaml; '
                                          'empty = av_behavior_cpp/config/mpc_params.yaml'),
        DeclareLaunchArgument('aeb', default_value='true',
                              description='true = aeb_node + control_arbiter own /cmd_vel; '
                                          'false = neither runs, the MPC publishes /cmd_vel '
                                          '(the VLM setup)'),
        DeclareLaunchArgument('aeb_config', default_value='',
                              description='aeb_node params yaml; empty = av_safety_cpp/config/aeb_params.yaml'),
        DeclareLaunchArgument('arbiter_config', default_value='',
                              description='control_arbiter params yaml; empty = av_control_cpp/config/control_arbiter_params.yaml'), 
        DeclareLaunchArgument('lane_debug_tap', default_value='false',
                              description='lane_node: enable av::DebugTap dump'),
        DeclareLaunchArgument('lane_debug_markers', default_value='true',
                              description='lane_node: publish /lane/debug_markers'),
        DeclareLaunchArgument('lane_debug_image', default_value='true',
                              description='lane_node: publish /lane/debug_image'),
        DeclareLaunchArgument('curve_splice_enable', default_value='false',
                              description='local_planner: bridge turns with the '
                                          "map's course centerline (road-curvature "
                                          'assist); false = vision-only'),
        DeclareLaunchArgument('aeb_sensor', default_value='depth',
                              choices=['depth', 'lidar'],
                              description='aeb_node obstacle input; lidar also adds the front '
                                          'lidar and its bridge (implies lidar:=true)'),
        DeclareLaunchArgument('acc', default_value='false',
                              choices=['true', 'false'],
                              description='lidar setup only: ACC + trajectory_coordinator in front of '
                                          'the MPC (needs aeb_sensor:=lidar)'),
        DeclareLaunchArgument('overtake', default_value='false',
                              choices=['true', 'false'],
                              description='overtake slower vehicles through the left lane '
                                          '(needs acc:=true; refuses curve_splice_enable:=true)'),
        DeclareLaunchArgument('overtake_config', default_value='',
                              description='overtake_manager params yaml; '
                                          'empty = av_overtake_cpp/config/overtake_params.yaml'),
        OpaqueFunction(function=setup),
    ])
