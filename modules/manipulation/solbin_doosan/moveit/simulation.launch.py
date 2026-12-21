"""MoveIt + mock hardware in a separate ROS domain; never accesses DRFL."""
from pathlib import Path
import yaml
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    config=Path(__file__).parent/'config'
    def load(name):
        return yaml.safe_load((config/name).read_text())
    robot=xacro.process_file(str(config/'e0509.urdf.xacro')).toxml()
    desc={'robot_description':ParameterValue(robot,value_type=str)}
    semantic={'robot_description_semantic':(config/'dsr.srdf').read_text()}
    moveit_params=[desc,semantic,{'robot_description_kinematics':load('kinematics.yaml'),
       'robot_description_planning':load('joint_limits.yaml'),
       'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
       'ompl':load('ompl_planning.yaml'),'allow_trajectory_execution':False},load('moveit_controllers.yaml')]
    return LaunchDescription([
      Node(package='robot_state_publisher',executable='robot_state_publisher',namespace='e0509_sim',parameters=[desc]),
      Node(package='controller_manager',executable='ros2_control_node',namespace='e0509_sim',parameters=[desc,{'update_rate':50,'joint_state_broadcaster.type':'joint_state_broadcaster/JointStateBroadcaster',
       'dsr_moveit_controller.type':'joint_trajectory_controller/JointTrajectoryController'}],remappings=[('~/robot_description','/e0509_sim/robot_description')]),
      Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','-c','/e0509_sim/controller_manager']),
      Node(package='controller_manager',executable='spawner',namespace='e0509_sim',arguments=['dsr_moveit_controller','-c','/e0509_sim/controller_manager','--param-file',str(config/'sim_trajectory_controller.yaml')]),
      Node(package='moveit_ros_move_group',executable='move_group',namespace='e0509_sim',parameters=moveit_params,remappings=[('/joint_states','/e0509_sim/joint_states')])
    ])
