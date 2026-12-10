"""urban_world.launch.py - gazebo (urban world) + sedan spawn + bridge + EKF + RViz.
v1 launches untouched.

  ros2 launch robot_bringup urban_world.launch.py            # urban_course
  ros2 launch robot_bringup urban_world.launch.py world:=urban_2x2
  ros2 launch robot_bringup urban_world.launch.py rviz:=false # no RViz
  ros2 launch robot_bringup urban_world.launch.py rviz:=false gz_gui:=false # no windows at all
  ros2 launch robot_bringup urban_world.launch.py ekf:=false  # no odom TF (run your own)
  ros2 launch robot_bringup urban_world.launch.py lidar:=true # + front lidar, /lidar/front/points
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    world = context.launch_configurations['world']
    ws = os.path.expanduser('~/vlm_av_ws')
    map_path = os.path.join(ws, 'maps', f'{world}.json')

    pkg_sedan = get_package_share_directory('sedan_description')
    pkg_urban = get_package_share_directory('urban_gazebo')
    pkg_bringup = get_package_share_directory('robot_bringup')
    pkg_loc = get_package_share_directory('robotcar_localization')

    world_file = os.path.join(pkg_urban, 'worlds', f'{world}.world.sdf')
    urdf_file = os.path.join(pkg_sedan, 'urdf', 'sedan.urdf.xacro')
    bridge_cfg = os.path.join(pkg_bringup, 'config', 'bridge_sedan.yaml')
    # av_stack.launch.py passes a per-setup copy (vlm / aeb displays only)
    rviz_cfg = (context.launch_configurations['rviz_config']
                or os.path.join(pkg_bringup, 'config', 'av_stack.rviz'))
    ekf_cfg = os.path.join(pkg_loc, 'config', 'ekf_sedan.yaml')

    # spawn pose from the map (generator emits it). This is also the origin of
    # the odom frame (map_origin_* for every map consumer, and odom_compare).
    spawn = {'x': 10.0, 'y': -1.75, 'yaw': 0.0}
    try:
        with open(map_path) as f:
            spawn = {**spawn, **json.load(f).get('spawn', {})}
    except OSError:
        pass

    # The robot description carries the front lidar only when asked for: the
    # setups that don't use it must not pay its rendering cost (it shares the
    # Gazebo process with the RGB-D camera).
    lidar = context.launch_configurations['lidar'].lower() == 'true'
    bridge_lidar_cfg = os.path.join(pkg_bringup, 'config', 'bridge_lidar.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file, ' lidar:=', 'true' if lidar else 'false']),
        value_type=str)

    # model:// resolution for the course-demo sign boards: urban_gazebo/models
    # (sign_*_urban) + robotcar_gazebo/models/signs (the v1 meshes/textures the
    # urban models reference). Path entries must be the immediate PARENT of
    # each model.config dir. Prepend, preserving anything already set.
    ign_resource_path = os.pathsep.join([
        os.path.join(pkg_urban, 'models'),
        os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')])

    # Gazebo's OpenGL backend. Every rendering sensor (RGB-D camera, and any
    # gpu_lidar) lives in this one process's Sensors system, so this is all or
    # nothing. software: Mesa llvmpipe (CPU). gpu: Mesa's d3d12 driver on the
    # WSLg /dev/dxg GPU. ~/.bashrc exports LIBGL_ALWAYS_SOFTWARE=1, so gpu
    # must remove it from the inherited environment, not just leave it unset.
    # Mesa 23.2's d3d12 driver advertises only GL 4.2, without
    # GL_ARB_copy_image; Ogre-Next 2.2's GL3Plus backend needs it for texture
    # mipmaps and aborts the whole server during scene creation
    # (UnimplementedException in GL3PlusTextureGpu::copyTo). The driver does
    # implement the copy, so the extension is force-enabled.
    gz_gl = context.launch_configurations['gz_gl']
    gz_env = dict(os.environ, IGN_GAZEBO_RESOURCE_PATH=ign_resource_path)
    if gz_gl == 'software':
        gz_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    elif gz_gl == 'gpu':
        gz_env.pop('LIBGL_ALWAYS_SOFTWARE', None)
        gz_env['GALLIUM_DRIVER'] = 'd3d12'
        gz_env['MESA_EXTENSION_OVERRIDE'] = ' '.join(
            filter(None, [gz_env.get('MESA_EXTENSION_OVERRIDE'), 'GL_ARB_copy_image']))
    else:
        raise RuntimeError(f"gz_gl must be 'software' or 'gpu', got '{gz_gl}'")

    # gz_gui:=false runs the server only (-s). The GUI and server share one
    # `ign gazebo` process, so closing the GUI window stops the server (SIGINT)
    # and freezes the whole sim; unattended runs must not depend on a window.
    # Sensors still render on the display's GL context either way.
    gz_gui = context.launch_configurations['gz_gui'].lower() == 'true'

    return [
        # 1. Gazebo - server(+GUI)+run; NEVER --headless-rendering (WSL freeze)
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r'] + ([] if gz_gui else ['-s']) + [world_file],
            env=gz_env,
            output='screen'),

        # 2. robot_state_publisher
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': True}]),

        # 3. bridge after Gazebo loads (CLAUDE.md ordering). The joint_state
        # topic embeds the world name, so it is bridged as a positional arg
        # built from `world` (the yaml holds only world-independent topics -
        # a hardcoded urban_2x2 there broke wheel TFs on urban_course).
        # TWO separate parameter_bridge nodes: combining a CLI positional
        # topic arg with a config_file param on ONE node silently drops every
        # config_file bridge (odom/imu/camera/cmd_vel/clock all vanished,
        # confirmed by log diff 2026-07-16 - no error, just missing). Each
        # mechanism works fine alone, so run them as separate nodes.
        TimerAction(period=3.0, actions=[
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='gz_ros_bridge_joint_state',
                 arguments=[f'/world/{world}/model/sedan/joint_state@'
                            'sensor_msgs/msg/JointState[ignition.msgs.Model'],
                 remappings=[(f'/world/{world}/model/sedan/joint_state',
                              '/joint_states')],
                 output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='gz_ros_bridge',
                 parameters=[{'config_file': bridge_cfg}],
                 output='screen'),
            # front lidar cloud on its own bridge node, so it can be dropped
            # alone without taking /clock, /cmd_vel and the camera with it
            *([Node(package='ros_gz_bridge', executable='parameter_bridge',
                    name='gz_ros_bridge_lidar',
                    parameters=[{'config_file': bridge_lidar_cfg}],
                    output='screen')] if lidar else []),

            # odom_noise: relays the bridge's pristine /odom_wheel_raw to /odom
            # (what the EKF/RViz/odom_compare expect) with Gaussian noise
            # overlaid on the twist - the EKF-vs-wheel-odom noise experiment,
            # independent of sedan.urdf.xacro's slip1/slip2 (see odom_noise.cpp).
            Node(package='robot_bringup', executable='odom_noise',
                 name='odom_noise', output='screen',
                 parameters=[{'use_sim_time': True}])]),

        # 4. spawn sedan (world name explicit - multi-world gotcha)
        TimerAction(period=6.0, actions=[
            Node(package='ros_gz_sim', executable='create',
                 arguments=['-name', 'sedan', '-world', world,
                            '-topic', 'robot_description',
                            '-x', str(spawn['x']), '-y', str(spawn['y']),
                            '-z', '0.45', '-Y', str(spawn['yaw'])],
                 output='screen')]),

        # 5. EKF (robot_localization) - the ONLY publisher of the odom -> base_link
        # TF. Without it RViz's `odom` fixed frame has no transform and nothing
        # renders. Fuses /odom (wheel twist) + /imu from the bridge; publishes
        # /odom_ekf (remapped from odometry/filtered) for lane_node / local_planner.
        # Started at 9 s: ign gazebo's /clock stutters (jumps back) for the first
        # several seconds of world init, and robot_localization spams "jump back
        # in time / clearing TF buffer" and drops updates if it comes up into
        # that. By 9 s the sim clock is monotonic and the sedan (spawn at 6 s) is
        # already publishing /odom.
        TimerAction(period=9.0, actions=[
            Node(package='robot_localization', executable='ekf_node',
                 name='ekf_filter_node', output='screen',
                 parameters=[ekf_cfg, {'use_sim_time': True}],
                 remappings=[('odometry/filtered', '/odom_ekf')],
                 condition=IfCondition(LaunchConfiguration('ekf')))]),

        # 5b. odom_compare - /odom_truth from the Gazebo ground-truth plugin is in
        # ABSOLUTE world coords (it starts at the spawn pose, not the origin)
        # while /odom_ekf and /odom (wheel) are spawn-zeroed. This node applies
        # the same world->odom shift the map gets (map_origin_* = spawn) and
        # publishes /odom_truth_spawn, so RViz can overlay all three. Viz only -
        # nothing controls off it.
        TimerAction(period=10.0, actions=[
            Node(package='robot_bringup', executable='odom_compare',
                 name='odom_compare', output='screen',
                 parameters=[{'use_sim_time': True,
                              'map_origin_x': float(spawn['x']),
                              'map_origin_y': float(spawn['y']),
                              'map_origin_yaw': float(spawn['yaw'])}])]),

        # 6. RViz - last, so robot_description (latched), the odom TF, and the
        # sensor topics are all up by the time it subscribes. /lane/debug_image
        # and /lane/debug_markers are BEST_EFFORT (see lane_node.cpp); the shipped
        # config sets those two displays to Best Effort so they actually render.
        # The config also carries Odometry displays for /odom_ekf (orange, the
        # fused estimate) and /odom_truth (white, the Gazebo ground truth) so the
        # EKF drift is visible at a glance.
        TimerAction(period=13.0, actions=[
            Node(package='rviz2', executable='rviz2', name='rviz2',
                 arguments=['-d', rviz_cfg],
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('rviz')),
                 output='screen')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='urban_course'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='launch RViz2 with the av_stack config'),
        DeclareLaunchArgument('rviz_config', default_value='',
                              description='RViz config path; empty = robot_bringup/config/av_stack.rviz'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='launch the robot_localization EKF (odom->base_link TF, /odom_ekf)'),
        DeclareLaunchArgument('gz_gl', default_value='software',
                              choices=['software', 'gpu'],
                              description='Gazebo OpenGL backend: software (llvmpipe) or gpu (WSLg d3d12)'),
        DeclareLaunchArgument('lidar', default_value='false',
                              choices=['true', 'false'],
                              description='add the front lidar to the sedan and bridge /lidar/front/points'),
        DeclareLaunchArgument('gz_gui', default_value='true',
                              choices=['true', 'false'],
                              description='open the Gazebo GUI; false = server only, for unattended runs'),
        OpaqueFunction(function=setup),
    ])
