"""Start every simulated vehicle node: joystick, LiDAR, OAK and VESC."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('f1tenth_sim_sensors'),
                                  'config', 'sim_sensors.yaml')
    config = LaunchConfiguration('config')
    vehicle_id = ParameterValue(LaunchConfiguration('vehicle_id'), value_type=int)
    common = [config, {'vehicle_id': vehicle_id}]
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Parameter file for the simulated sensor nodes'),
        DeclareLaunchArgument('vehicle_id', default_value='1',
                              description='AutoDRIVE vehicle number (V1, V2, ...)'),
        Node(package='f1tenth_sim_joystick', executable='sim_joystick', name='sim_joystick',
             output='screen', parameters=common),
        Node(package='f1tenth_sim_sensors', executable='sim_lidar', name='sim_lidar',
             output='screen', parameters=common),
        Node(package='f1tenth_sim_sensors', executable='sim_oak', name='sim_oak',
             output='screen', parameters=common),
        Node(package='f1tenth_sim_sensors', executable='sim_vesc', name='sim_vesc',
             output='screen', parameters=common),
    ])
