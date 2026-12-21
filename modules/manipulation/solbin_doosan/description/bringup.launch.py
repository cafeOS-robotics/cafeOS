"""Start the vendor driver and the combined, read-only RViz visual model."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

sys.path.insert(0,str(Path(__file__).parent))
from display_model import mount_defaults

def generate_launch_description():
    mount_xyz,mount_rpy=mount_defaults()
    defaults={'name':'dsr01','mode':'real','model':'e0509','host':'192.0.2.10',
              'rt_host':'192.0.2.10','port':'12345','mount_xyz':mount_xyz,'mount_rpy':mount_rpy,'display':'true','planning':'false'}
    vendor=Path(get_package_share_directory('dsr_bringup2'))/'launch/dsr_bringup2_rviz.launch.py'
    visual=Path(__file__).parent/'visualize.launch.py'
    planner=Path(__file__).parent.parent/'moveit/real_planner.launch.py'
    return LaunchDescription([
        *[DeclareLaunchArgument(name,default_value=value) for name,value in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(vendor)),launch_arguments={
            **{key:LaunchConfiguration(key) for key in ('name','mode','model','host','rt_host','port')},
            'gui':'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(visual)),condition=IfCondition(LaunchConfiguration('display')),launch_arguments={
            key:LaunchConfiguration(key) for key in ('name','mount_xyz','mount_rpy')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(planner)),condition=IfCondition(LaunchConfiguration('planning')),launch_arguments={
            key:LaunchConfiguration(key) for key in ('name','mount_xyz','mount_rpy')}.items()),
    ])
