from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from display_model import create_model, mount_defaults

def nodes(context):
    namespace = LaunchConfiguration('name').perform(context).strip('/')
    mount_xyz = LaunchConfiguration('mount_xyz').perform(context)
    mount_rpy = LaunchConfiguration('mount_rpy').perform(context)
    model = create_model(mount_xyz, mount_rpy)
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
            namespace='e0509_view', name='robot_state_publisher',
            parameters=[{'robot_description':ParameterValue(model,value_type=str), 'frame_prefix':'e0509_view/'}],
            remappings=[('joint_states',f'/{namespace}/joint_states')],
            output='screen'),
        Node(package='rviz2', executable='rviz2', name='e0509_robotis_rviz',
            arguments=['-d',str(ROOT/'e0509_robotis.rviz')], output='screen')
    ]

def generate_launch_description():
    mount_xyz,mount_rpy=mount_defaults()
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='dsr01'),
        DeclareLaunchArgument('mount_xyz', default_value=mount_xyz),
        DeclareLaunchArgument('mount_rpy', default_value=mount_rpy),
        OpaqueFunction(function=nodes)
    ])
