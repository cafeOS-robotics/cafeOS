"""Multi-axis and joint jog checks using mocked ROS publishers/services only."""
import math
from pathlib import Path
import sys
import threading
from unittest.mock import Mock
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from jog import ServoJog
from motion import E0509_FLANGE_LEVERS
from builtin_interfaces.msg import Time

node=Mock()
node.lock=threading.RLock()
node.planning='대기'
node.motion_armed=True
node.control_mode.return_value='normal'
node.motion_blockers.return_value=[]
node.manual_posture_allowed.return_value=True
node.plan_generation=1
node.execution_healthy.return_value=True
node.get_clock.return_value.now.return_value.to_msg.return_value=Time(sec=1)
publishers=[]
def publisher(*args):
    mock=Mock()
    mock.get_subscription_count.return_value=1
    publishers.append(mock)
    return mock
node.create_publisher.side_effect=publisher
node.create_subscription.return_value.get_publisher_count.return_value=1
node.create_client.return_value.service_is_ready.return_value=True
future=node.create_client.return_value.call_async.return_value
future.done.return_value=True
future.result.return_value=SimpleNamespace(success=True)

jog=ServoJog(node,'/mock')
assert jog.start('cartesian-token',None,None,100,'cartesian',{'x':1,'y':1,'yaw':-1})[0]
assert jog.pulse('cartesian-token',100,{'x':1,'y':1,'yaw':-1})[0]
jog.tick()
twist=jog.twist.publish.call_args.args[0].twist
assert abs(math.hypot(twist.linear.x,twist.linear.y)-.1)<1e-9 and twist.angular.z<0
assert jog.pulse('cartesian-token',100,{'y':1})[0]
jog.tick()
twist=jog.twist.publish.call_args.args[0].twist
assert twist.linear.x==0 and abs(twist.linear.y-.1)<1e-9
jog.stop('cartesian-token',brake=False)
assert jog.twist.publish.call_args.args[0].twist.linear.y==0
assert not jog.pulse('cartesian-token',100,{'x':1})[0]

assert jog.start('joint-token',None,None,100,'joint',{'joint_1':1,'joint_3':-1,'joint_6':1})[0]
assert jog.pulse('joint-token',100,{'joint_1':1,'joint_3':-1,'joint_6':1})[0]
jog.tick()
command=jog.joint_jog.publish.call_args.args[0]
assert command.velocities[0]>0 and command.velocities[2]<0 and command.velocities[5]>0
assert len(command.velocities)==6
bound=sum(E0509_FLANGE_LEVERS[k]*abs(v) for k,v in zip(command.joint_names,command.velocities))
assert bound<=.1000001
assert jog.pulse('joint-token',100,{'joint_3':-1})[0]
jog.tick()
assert jog.joint_jog.publish.call_args.args[0].velocities[0]==0
assert not jog.pulse('joint-token',100,{'joint_7':1})[0]
assert all(v==0 for v in jog.joint_jog.publish.call_args.args[0].velocities)
assert not jog.pulse('joint-token',100,{'joint_3':-1})[0]
print('Multi-axis Cartesian, simultaneous joint velocity, combined speed cap, partial release, and stopped-token checks passed')
