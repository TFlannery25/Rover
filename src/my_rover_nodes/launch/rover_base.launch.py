import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Shared drivetrain numbers (wheel diameter, counts/rev, track width) for both nodes.
    geometry = os.path.join(get_package_share_directory('my_rover_nodes'),
                            'config', 'rover_geometry.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/stm32'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('frame_id', default_value='imu_link'),
        # false = geometry_msgs/Twist (Nav2, teleop_twist_keyboard); true = TwistStamped (TurtleBot3 teleop)
        DeclareLaunchArgument('cmd_vel_stamped', default_value='false'),
        # true = wheel_odometry broadcasts odom->base_footprint (stand-alone use, calibration).
        # false = something else (the EKF) owns that transform; /odom is still published either way.
        DeclareLaunchArgument('odom_publish_tf', default_value='true'),
        Node(
            package='my_rover_nodes',
            executable='imu_bridge',
            name='imu_bridge',
            output='screen',
            parameters=[geometry, {
                'serial_port': LaunchConfiguration('serial_port'),
                'baudrate': ParameterValue(LaunchConfiguration('baudrate'), value_type=int),
                'frame_id': LaunchConfiguration('frame_id'),
                'cmd_vel_stamped': ParameterValue(LaunchConfiguration('cmd_vel_stamped'), value_type=bool),
                'use_sim_time': False,
            }],
        ),
        Node(
            package='my_rover_nodes',
            executable='wheel_odometry',
            name='wheel_odometry',
            output='screen',
            parameters=[geometry, {
                'publish_tf': ParameterValue(LaunchConfiguration('odom_publish_tf'), value_type=bool),
                'use_sim_time': False,
            }],
        ),
    ])