"""rover_real.launch.py - the real rover (no Gazebo, wall-clock time).

What it starts:
  always        imu_bridge + wheel_odometry (rover_base), the RPLIDAR, static transforms, ekf_node
  mode:=autonomous  Nav2 (with its bundled slam_toolbox). explore_lite too, but only with explore:=true
  mode:=manual      nothing else - drive with teleop_twist_keyboard in its own terminal

Run system_mode_manager and safety_monitor in their own terminals, as in the sim.

  ros2 launch my_rover_nodes rover_real.launch.py mode:=manual
  ros2 launch my_rover_nodes rover_real.launch.py mode:=autonomous                 # Nav2 + SLAM, you give the goals
  ros2 launch my_rover_nodes rover_real.launch.py mode:=autonomous explore:=true   # also start exploring by itself

/cmd_vel message type: this Nav2 config has enable_stamped_cmd_vel: true, so in autonomous mode
the bridge listens for TwistStamped; in manual mode it listens for Twist (teleop_twist_keyboard).
Override with  cmd_vel_stamped:=true|false  if `ros2 topic info /cmd_vel --verbose` shows otherwise.

Who owns odom -> base_footprint (heading):
  heading:=ekf     (default) the EKF does. Heading and yaw rate come from the IMU; the wheels contribute
                   forward speed only. wheel_odometry still publishes /odom but not the transform.
  heading:=wheels  the old setup: wheel_odometry owns the transform and the EKF only publishes
                   /odometry/filtered. Use it to compare, or if the IMU yaw misbehaves.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# ---- Where things sit on the rover (meters, ROS convention: x forward, y left, z up) ----
# base_footprint = centre of the 11.75 in x 8 in plan view, on the ground. base_link is identical
# (Nav2's costmaps use base_link, SLAM uses base_footprint). Measured Dec 19:
#   LiDAR centre: 6 in from the front, 4 in from the side, 6 in up -> 0.125 in behind centre, on the centreline
#   IMU centre:   1.5 in from the front, 4 in from the side, 4.5 in up
# LiDAR zero direction and IMU X both point forward, so no yaw offset on either.
LIDAR_XYZ = (-0.003175, 0.0, 0.1524)
IMU_XYZ = (0.111125, 0.0, 0.1143)


def static_tf(parent, child, xyz=(0.0, 0.0, 0.0), yaw=0.0):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_%s_to_%s' % (parent, child),
        arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                   '--yaw', str(yaw), '--pitch', '0', '--roll', '0',
                   '--frame-id', parent, '--child-frame-id', child],
    )


def generate_launch_description():
    pkg = get_package_share_directory('my_rover_nodes')
    ekf_params = os.path.join(pkg, 'config', 'ekf_params_real.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params_real.yaml')

    mode = LaunchConfiguration('mode')
    stamped_arg = LaunchConfiguration('cmd_vel_stamped')
    heading = LaunchConfiguration('heading')
    ekf_owns_tf = PythonExpression(["'", heading, "' == 'ekf'"])      # 'True' / 'False'
    wheels_own_tf = PythonExpression(["'", heading, "' != 'ekf'"])
    is_autonomous = IfCondition(PythonExpression(["'", mode, "' == 'autonomous'"]))
    # explore_lite drives the rover by itself the moment it has a frontier, so it is opt-in
    is_explore = IfCondition(PythonExpression(
        ["'", mode, "' == 'autonomous' and '", LaunchConfiguration('explore'), "' == 'true'"]))

    # 'auto' -> TwistStamped for autonomous (Nav2), Twist for manual (teleop_twist_keyboard)
    cmd_vel_stamped = PythonExpression([
        "('true' if '", mode, "' == 'autonomous' else 'false') if '", stamped_arg,
        "' == 'auto' else '", stamped_arg, "'"])

    rover_base = os.path.join(pkg, 'launch', 'rover_base.launch.py')
    rover_lidar = os.path.join(pkg, 'launch', 'rover_lidar.launch.py')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')
    explore_launch = os.path.join(get_package_share_directory('explore_lite'), 'launch', 'explore.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='autonomous',
                              description="'autonomous' or 'manual'. Chosen at launch, not switchable at runtime."),
        DeclareLaunchArgument('cmd_vel_stamped', default_value='auto',
                              description="'auto', 'true' or 'false': /cmd_vel type the bridge listens for."),
        DeclareLaunchArgument('explore', default_value='false',
                              description="'true' also starts explore_lite (autonomous mode only). Default false: "
                                          "Nav2 + SLAM only, the rover moves only when you send a goal or teleop."),
        DeclareLaunchArgument('heading', default_value='ekf',
                              description="'ekf' (IMU heading, EKF publishes odom->base_footprint) or "
                                          "'wheels' (wheel_odometry publishes it)."),
        DeclareLaunchArgument('map', default_value=os.path.expanduser(
                                  '~/rover_ws/src/my_rover_nodes/maps/my_rover_world_map.yaml'),
                              description='Ignored while slam:=True, but bringup_launch.py wants it.'),

        # --- hardware: STM32 bridge + wheel odometry, and the LiDAR ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rover_base),
            launch_arguments={'cmd_vel_stamped': cmd_vel_stamped,
                              'odom_publish_tf': wheels_own_tf}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rover_lidar),
            launch_arguments={'serial_port': '/dev/rplidar', 'frame_id': 'lidar_link'}.items()),

        # --- the transform tree below base_footprint (no URDF on the Pi) ---
        static_tf('base_footprint', 'base_link'),
        static_tf('base_link', 'lidar_link', LIDAR_XYZ),
        static_tf('base_link', 'imu_link', IMU_XYZ),

        # --- sensor fusion. Exactly one node may publish odom->base_footprint: the EKF (heading:=ekf) or wheel_odometry ---
        TimerAction(period=2.0, actions=[
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 output='screen',
                 parameters=[ekf_params, {'publish_tf': ParameterValue(ekf_owns_tf, value_type=bool),
                                          'use_sim_time': False}]),
        ]),

        # --- autonomous only. Delays are first guesses for hardware, not tuned. ---
        TimerAction(period=15.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    'use_sim_time': 'False',
                    'slam': 'True',
                    'params_file': nav2_params,
                    'map': LaunchConfiguration('map'),
                }.items(),
                condition=is_autonomous),
        ]),
        TimerAction(period=35.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(explore_launch),
                launch_arguments={'use_sim_time': 'false'}.items(),   # explore.launch.py defaults to true
                condition=is_explore),
        ]),
    ])