"""Integration test for the Jazzy gripper adapter using only a mock ROS service."""
import os
import sys
from pathlib import Path
import threading

if os.environ.get('ROS_DOMAIN_ID') != '49':
    raise SystemExit('Run in isolated ROS_DOMAIN_ID=49')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from solbin_interfaces.srv import FlangeExchange
from modbus_rtu import frame
from gripper import Gripper, gap_position, nominal_gap
from std_msgs.msg import Float64

registers = {0:35074,3:0x010c,5:0x0500,256:0,259:0,282:0,283:0,
             285:0,287:0,290:0,291:0,19:500,20:1000,21:0,
             22:1000,23:0,24:1150,25:0,26:0,27:0}

transactions=[]

def receive(request,response):
    packet=bytes(request.packet)
    assert request.port==1 and packet[0]==1
    fc=packet[1]
    reg=int.from_bytes(packet[2:4],'big')
    transactions.append((fc,reg))
    if fc==3:
        count=int.from_bytes(packet[4:6],'big')
        data=b''.join(registers.get(reg+i,0).to_bytes(2,'big') for i in range(count))
        reply=frame(bytes([1,3,len(data)])+data)
    elif fc==6:
        registers[reg]=int.from_bytes(packet[4:6],'big')
        reply=packet
    elif fc==16:
        registers[reg]=int.from_bytes(packet[7:9],'big')
        registers[reg+1]=int.from_bytes(packet[9:11],'big')
        if reg==282:
            registers[290]=registers[282]
            registers[291]=registers[283]
        reply=frame(packet[:6])
    else:
        raise AssertionError('Unexpected function code')
    response.success=True
    response.reply=list(reply)
    return response

rclpy.init()
server=Node('solbin_mock_flange_server')
client=Node('solbin_mock_gripper_test')
current_samples=[]
subscriber=client.create_subscription(Float64,'/e0509_test/solbin/gripper/current_ma',lambda msg:current_samples.append(msg.data),10)
service=server.create_service(FlangeExchange,'/e0509_test/solbin/flange_exchange',receive)
executor=MultiThreadedExecutor()
executor.add_node(server);executor.add_node(client)
spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
adapter=Gripper(client,'/e0509_test',{'legacy_open':False,'control_verified':True,
    'open_position':0,'close_position':700,'goal_current_raw':60,'profile_velocity':50,'profile_acceleration':50})
try:
    assert adapter.client.wait_for_service(timeout_sec=5)
    assert adapter.check(1)['model_number']==35074
    before=len(current_samples)
    assert adapter.move(1,'close',25)['present_position']==gap_position(25)
    import time
    time.sleep(.1)
    assert len(current_samples)>before and current_samples[-1]==registers[287]
    assert registers[256]==1
    assert nominal_gap(registers[290])>=25
    before_transactions=len(transactions)
    assert adapter.move(1,'toggle')['present_position']==0
    warm_transactions=transactions[before_transactions:]
    assert len(warm_transactions)==4, warm_transactions
    assert not any(fc in (6,16) and reg in (275,278,280) for fc,reg in warm_transactions)
    print('Warm gripper toggle uses',len(warm_transactions),'RS485 transactions; unchanged profiles are not rewritten')
    assert adapter.move(1,'toggle',84)['present_position']==gap_position(84)
    assert 84<=nominal_gap(registers[290])<84.2
    assert adapter.move(1,'toggle',84)['present_position']==0
    assert adapter.move(1,'toggle',0)['present_position']==1150
    print('Mock gripper: grouped read, torque-on, gap-limited close, open and full close verified')
finally:
    executor.shutdown()
    server.destroy_node();client.destroy_node();rclpy.shutdown()
