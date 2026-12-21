"""Deadman-gated Cartesian velocity control via an isolated MoveIt Servo stream."""
import math
import time
from collections import deque

from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from trajectory_msgs.msg import JointTrajectory
from motion import JOINTS

LEASE_SECONDS = 0.25
BRAKE_SECONDS = 0.24
MAX_LINEAR_SPEED = 0.100
ANGULAR_SPEED = 0.2666666667


class ServoJog:
    def __init__(self, node, namespace):
        self.node = node
        self.token = None
        self.direction = None
        self.last_pulse = 0.0
        self.speed_mm_s = 30.0
        self.stream_started = 0.0
        self.generation = 0
        self.brake_until = 0.0
        self.last_status = None
        self.last_output = 0.0
        self.stopped_tokens = deque(maxlen=128)
        self.message = '연속 조종 대기'
        self.received_command = False
        self.twist = node.create_publisher(TwistStamped, namespace+'/solbin/jog_twist', 10)
        self.controller = node.create_publisher(JointTrajectory, namespace+'/dsr_moveit_controller/joint_trajectory', 1)
        self.output = node.create_subscription(JointTrajectory, namespace+'/solbin/jog_trajectory', self.receive_trajectory, 1)
        self.status_sub = node.create_subscription(ServoStatus, namespace+'/solbin/jog_status', self.receive_status, 10)
        self.switch = node.create_client(ServoCommandType, namespace+'/solbin_servo/switch_command_type')
        self.timer = node.create_timer(0.02, self.tick)

    def ready(self):
        return (self.switch.service_is_ready() and self.twist.get_subscription_count()>0
                and self.controller.get_subscription_count()>0
                and self.output.get_publisher_count()>0)

    def active(self):
        return self.token is not None or time.monotonic()<self.brake_until

    def snapshot(self):
        return {'active':self.active(),'held':self.token is not None,'message':self.message,
                'ready':self.ready(),'servo_status':self.last_status,'speed_mm_s':self.speed_mm_s}

    def start(self, token, axis, sign, speed):
        with self.node.lock:
            if not isinstance(token,str) or not 8<=len(token)<=80 or token in self.stopped_tokens:
                return False,'해제된 조종 입력입니다.'
            if axis not in ('x','y','z','yaw') or sign not in (-1,1) or not self.valid_speed(speed):
                return False,'이동 방향 오류'
            if self.token==token:
                return True,'연속 조종 준비'
            if self.active() or self.node.planning in ('계획 중','실행 중','영점 복귀 실행 중','관절 이동 실행 중','새 목표 정지 대기'):
                return False,'이전 이동 정지 대기'
            if self.node.control_mode()!='normal' or not self.node.motion_armed or self.node.motion_blockers():
                return False,'일반 조종 실행 승인 및 안전 조건 확인 필요'
            if not self.node.manual_posture_allowed(enter=True):
                return False,self.node.manual_posture_status()['message']
            if not self.ready():
                return False,'MoveIt Servo 연결 대기'
            self.token=token
            self.direction=(axis,sign)
            self.speed_mm_s=float(speed)
            self.stream_started=0.0
            self.last_pulse=time.monotonic()
            self.generation=self.node.plan_generation
            self.last_output=0.0
            self.last_status=None
            self.received_command=False
            self.message='연속 조종 준비'
        # Set the input type without holding the node lock while ROS processes the service.
        request=ServoCommandType.Request()
        request.command_type=request.TWIST
        future=self.switch.call_async(request)
        deadline=time.monotonic()+1
        while not future.done() and time.monotonic()<deadline:
            time.sleep(.01)
        with self.node.lock:
            if self.token!=token:
                return False,'키 입력 해제'
            if not future.done() or not future.result().success:
                self.stop(token,'Servo 입력 모드 변경 실패',brake=False)
                return False,self.message
            self.last_pulse=time.monotonic()
            return True,self.message

    @staticmethod
    def valid_speed(speed):
        return isinstance(speed,(int,float)) and math.isfinite(speed) and 1<=speed<=MAX_LINEAR_SPEED*1000

    def pulse(self, token, speed):
        with self.node.lock:
            if self.token!=token:
                return False,self.message
            if time.monotonic()-self.last_pulse>LEASE_SECONDS:
                self.stop(token,'키 입력 신호 시간 초과')
                return False,self.message
            if not self.valid_speed(speed):
                self.stop(token,'속도 범위 오류')
                return False,self.message
            self.speed_mm_s=float(speed)
            self.last_pulse=time.monotonic()
            if not self.received_command:
                self.stream_started=self.last_pulse
            self.received_command=True
            return True,self.message

    def send_twist(self, direction=None):
        command=TwistStamped()
        command.header.stamp=self.node.get_clock().now().to_msg()
        command.header.frame_id='base_link'
        if direction:
            axis,sign=direction
            if axis=='yaw':
                command.twist.angular.z=sign*ANGULAR_SPEED*self.speed_mm_s/(MAX_LINEAR_SPEED*1000)
            else:
                setattr(command.twist.linear,axis,sign*self.speed_mm_s/1000)
        self.twist.publish(command)

    def stop(self, token=None, reason='키 해제 · 정지', brake=True):
        with self.node.lock:
            if token:
                self.stopped_tokens.append(token)
                if token!=self.token:
                    return
            if self.token is not None:
                self.stopped_tokens.append(self.token)
                self.token=None
                self.direction=None
                self.received_command=False
                self.brake_until=time.monotonic()+BRAKE_SECONDS if brake and self.node.motion_armed else 0.0
                self.send_twist()
                self.message=reason
            elif not brake:
                self.brake_until=0.0
            if not self.active():
                self.brake_until=0.0

    def tick(self):
        with self.node.lock:
            if self.token is not None:
                if time.monotonic()-self.last_pulse>LEASE_SECONDS:
                    self.stop(self.token,'키 입력 신호 시간 초과')
                elif not self.node.execution_healthy(self.generation) or not self.ready():
                    self.stop(self.token,'실행 조건 상실 · 정지',brake=False)
                    self.node.disarm('연속 조종 통신 또는 안전 조건 상실')
                elif not self.node.manual_posture_allowed():
                    self.stop(self.token,'그리퍼 하향 자세 벗어남 · 수동 조종 잠금')
                elif self.received_command:
                    self.send_twist(self.direction)
                    if time.monotonic()-(self.last_output or self.stream_started)>0.5:
                        self.stop(self.token,'Servo 궤적 수신 중단',brake=False)
                        self.node.disarm('Servo 궤적 수신 중단')
            if self.token is None and self.brake_until:
                if time.monotonic()<self.brake_until and self.node.execution_healthy(self.generation):
                    self.send_twist()
                else:
                    self.brake_until=0.0

    def receive_status(self, status):
        with self.node.lock:
            self.last_status={'code':int(status.code),'message':status.message}
            if self.token and status.code in (-1,2,5,6):
                self.stop(self.token,'Servo 정지 · '+status.message)
            elif self.token and status.code in (1,3,4):
                self.message='Servo 감속 · '+status.message
            elif self.token and status.code==0:
                self.message='연속 조종 중'

    def receive_trajectory(self, message):
        with self.node.lock:
            if not self.active() or not self.node.execution_healthy(self.generation):
                return
            if self.token and (not self.received_command or time.monotonic()-self.last_pulse>LEASE_SECONDS):
                return
            stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9
            if stamp and message.points:
                last=message.points[-1].time_from_start
                end=stamp+last.sec+last.nanosec/1e9
                now=self.node.get_clock().now().nanoseconds/1e9
                if end<=now+.02:
                    return  # Do not forward expired rolling windows.
            if not self.valid_trajectory(message):
                self.stop(self.token,'Servo 출력 검증 실패',brake=False)
                self.node.disarm('Servo 출력 검증 실패')
                return
            self.last_output=time.monotonic()
            # The rolling horizon is replaced before its tail during a key hold.
            # A zero-velocity terminal point provides a finite stop if updates cease.
            message.points[-1].velocities=[0.0]*6
            self.controller.publish(message)

    def valid_trajectory(self, message):
        if len(message.joint_names)!=6 or set(message.joint_names)!=JOINTS or not message.points:
            return False
        reference=self.node.data.get('joints',{})
        if any(reference.get(name) is None for name in message.joint_names):
            return False
        previous=-1.0
        for point in message.points:
            seconds=point.time_from_start.sec+point.time_from_start.nanosec/1e9
            if not previous<seconds<=0.30 or len(point.positions)!=6 or len(point.velocities)!=6:
                return False
            if not all(math.isfinite(v) and abs(v-reference[name])<=0.18
                       for name,v in zip(message.joint_names,point.positions)):
                return False
            if not all(math.isfinite(v) and abs(v)<=0.60 for v in point.velocities):
                return False
            previous=seconds
        return True
