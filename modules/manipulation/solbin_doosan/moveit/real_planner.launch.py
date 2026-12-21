"""Plan on the existing driver joint state. This launch creates no hardware nodes."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'description'))
from display_model import create_model, mount_defaults, tool_settings

def nodes(context):
    config=ROOT/'config'
    def load(name):
        return yaml.safe_load((config/name).read_text())
    ns=LaunchConfiguration('name').perform(context).strip('/')
    xyz=LaunchConfiguration('mount_xyz').perform(context)
    rpy=LaunchConfiguration('mount_rpy').perform(context)
    model=create_model(xyz,rpy,collision_envelope=True)
    semantic=ET.parse(config/'dsr.srdf').getroot()
    semantic.set('name','e0509_rh_p12_rn_a')
    pairs=[('link_6','rh_p12_rn_base')]
    if ET.fromstring(model).find("link[@name='rh_p12_rn_adapter']") is not None:
        pairs.extend([('link_6','rh_p12_rn_adapter'),('rh_p12_rn_adapter','rh_p12_rn_base')])
    for a,b in pairs:
        ET.SubElement(semantic,'disable_collisions',{'link1':a,'link2':b,'reason':'Adjacent'})
    params=[
        {'robot_description':ParameterValue(model,value_type=str),
         'robot_description_semantic':ET.tostring(semantic,encoding='unicode'),
         'robot_description_kinematics':load('kinematics.yaml'),
         'robot_description_planning':load('joint_limits.yaml'),
         'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
         'ompl':load('ompl_planning.yaml'),'allow_trajectory_execution':False,
         'solbin_tool_model_revision':tool_settings()['model_revision']},
        load('moveit_controllers.yaml')]
    return [Node(package='moveit_ros_move_group',executable='move_group',namespace=ns,parameters=params,
                 remappings=[('/joint_states',f'/{ns}/joint_states')],output='screen')]

def generate_launch_description():
    mount_xyz,mount_rpy=mount_defaults()
    return LaunchDescription([DeclareLaunchArgument('name',default_value='dsr01'),
      DeclareLaunchArgument('mount_xyz',default_value=mount_xyz),
      DeclareLaunchArgument('mount_rpy',default_value=mount_rpy),OpaqueFunction(function=nodes)])
