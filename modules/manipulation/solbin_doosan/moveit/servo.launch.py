"""MoveIt Servo with isolated output. Only the web deadman bridge can forward trajectories."""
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
from display_model import create_model

def nodes(context):
    ns=LaunchConfiguration('name').perform(context).strip('/')
    config=ROOT/'config'
    def load(name):
        return yaml.safe_load((config/name).read_text())
    model=create_model(collision_envelope=True)
    semantic=ET.parse(config/'dsr.srdf').getroot()
    semantic.set('name','e0509_rh_p12_rn_a')
    for first,second in [('link_6','rh_p12_rn_base'),('link_6','rh_p12_rn_adapter'),('rh_p12_rn_adapter','rh_p12_rn_base')]:
        ET.SubElement(semantic,'disable_collisions',{'link1':first,'link2':second,'reason':'Adjacent'})
    servo={
        'move_group_name':'manipulator',
        'command_in_type':'speed_units',
        'scale':{'linear':0.1,'rotational':0.2666666667,'joint':0.1},
        'publish_period':1.0/30.0,
        'max_expected_latency':0.10,
        'incoming_command_timeout':0.12,
        'cartesian_command_in_topic':f'/{ns}/solbin/jog_twist',
        'joint_topic':f'/{ns}/joint_states',
        'monitored_planning_scene_topic':f'/{ns}/monitored_planning_scene',
        'status_topic':f'/{ns}/solbin/jog_status',
        'command_out_topic':f'/{ns}/solbin/jog_trajectory',
        'command_out_type':'trajectory_msgs/JointTrajectory',
        'publish_joint_positions':True,'publish_joint_velocities':True,
        'publish_joint_accelerations':False,
        'is_primary_planning_scene_monitor':False,
        'check_collisions':True,'collision_check_rate':20.0,
        'self_collision_proximity_threshold':0.01,'scene_collision_proximity_threshold':0.02,
        'use_smoothing':True,
        'smoothing_filter_plugin_name':'online_signal_smoothing::AccelerationLimitedPlugin',
        'apply_twist_commands_about_ee_frame':True,
    }
    return [Node(package='moveit_servo',executable='servo_node',name='solbin_servo',namespace=ns,
        output='screen',parameters=[
            {'robot_description':ParameterValue(model,value_type=str),
             'robot_description_semantic':ET.tostring(semantic,encoding='unicode'),
             'robot_description_kinematics':load('kinematics.yaml'),
             'robot_description_planning':load('joint_limits.yaml'),
             'moveit_servo':servo,'update_period':1.0/30.0,'planning_group_name':'manipulator'}
        ])]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('name',default_value='dsr01'),OpaqueFunction(function=nodes)])
