"""Local E0509 monitoring, camera and MoveIt planning server."""
from collections import deque
import glob
import ipaddress
import json
import math
import os
import re
import socket
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlparse

import yaml
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState, Image
from std_msgs.msg import UInt8MultiArray
from cv_bridge import CvBridge
from dsr_msgs2.srv import GetRobotState, GetRobotMode, GetLastAlarm, GetCurrentPosx
from dsr_msgs2.msg import RobotDisconnection
from controller_manager_msgs.srv import ListControllers,LoadController,ConfigureController,SwitchController
from rcl_interfaces.srv import GetParameters,SetParameters
from rclpy.parameter import Parameter
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionFK
from moveit_msgs.msg import Constraints, JointConstraint
from geometry_msgs.msg import Pose
from tf2_ros import Buffer, TransformListener
from motion import TrajectoryExecutor, limit_flange_speed
from jog import ServoJog
from camera_sources import rgb_devices, preferred_rgb_profile
from recording import ActionRecorder, DATE_FOLDER, SESSION_FOLDER, LEGACY_SESSION, find_recording_directory
from gripper import Gripper
from bringup import BringupManager

ROOT = Path(__file__).resolve().parent.parent
WEB_PORT = int(os.environ.get('E0509_WEB_PORT', '8765'))
CONFIG = json.loads((ROOT / 'config/settings.json').read_text())
JOINT_LIMITS = yaml.safe_load((ROOT / 'moveit/config/joint_limits.yaml').read_text())['joint_limits']
JOINT_LIMITS_DEG = {name:[math.degrees(limits['min_position']),math.degrees(limits['max_position'])]
                    for name,limits in JOINT_LIMITS.items()}
SIMULATION = os.environ.get('ROS_DOMAIN_ID') == '49' and os.environ.get('E0509_SIMULATION') == '1'
if SIMULATION:
    CONFIG.update(mode='simulation', namespace='e0509_sim', host='127.0.0.1')
def recording_root():
    if SIMULATION:
        return ROOT/'recordings'
    try:
        desktop = Path(subprocess.check_output(['xdg-user-dir', 'DESKTOP'], text=True).strip())
    except (OSError, subprocess.CalledProcessError):
        desktop = Path.home()/'Desktop'
    return desktop/'보고서'


STATES = ["Initializing","Standby","Moving","Safe Off","Teaching","Safe Stop","Emergency Stop","Homing","Recovery","Safe Stop 2","Safe Off 2"]
MODES = ["Manual","Autonomous","Recovery","Backdrive","Measure","Initialize"]

def finite(values):
    return [float(x) if math.isfinite(x) else None for x in values]

def result(ok, message, **extra):
    return dict(ok=ok, message=message, **extra)

def matching_tool_model(urdf, settings):
    try:
        robot=ET.fromstring(urdf)
        mount=robot.find("joint[@name='rh_p12_rn_mount']/origin")
        adapter=robot.find("link[@name='rh_p12_rn_adapter']/collision[@name='adapter_collision']")
        swept=robot.find("link[@name='rh_p12_rn_base']/collision[@name='gripper_swept_collision']")
        def vector(element, name, expected):
            values=[float(v) for v in element.attrib[name].split()]
            return len(values)==len(expected) and all(math.isclose(a,b,abs_tol=1e-8) for a,b in zip(values,expected))
        cylinder=adapter.find('geometry/cylinder')
        return (vector(mount,'xyz',settings['xyz_m']) and vector(mount,'rpy',settings['rpy_rad'])
                and math.isclose(float(cylinder.attrib['length']),settings['xyz_m'][2],abs_tol=1e-8)
                and math.isclose(float(cylinder.attrib['radius']),settings['adapter_collision_radius_m'],abs_tol=1e-8)
                and vector(adapter.find('origin'),'xyz',[0,0,settings['xyz_m'][2]/2])
                and vector(swept.find('origin'),'xyz',settings['gripper_collision_center_m'])
                and vector(swept.find('geometry/box'),'size',settings['gripper_collision_box_m']))
    except (ET.ParseError,AttributeError,TypeError,KeyError,ValueError):
        return False

class Control(Node):
    def __init__(self):
        super().__init__('e0509_web_monitor')
        self.lock = threading.RLock()
        self.config = CONFIG.copy()
        self.attached = False
        self.subs, self.driver_clients = [], {}
        self.bound_namespace = None
        self.resource_cache = {}
        self.data, self.pending = {}, {}
        self.joint_time = self.disconnected = None
        self.joint_samples = deque(maxlen=250)
        self.network_ok = False
        self.camera = None
        self.camera_source = None
        self.camera_error = None
        self.camera_generation = 0
        self.frame = None
        self.camera_data = {}
        self.camera_times=deque(maxlen=180)
        self.camera_target_fps=None
        self.frame_sequence=0
        self.current_poll_busy=False
        self.recorder=ActionRecorder(recording_root(),self.recording_snapshot)
        self.planning = '대기'
        self.plan_generation = 0
        self.trajectory_executor = None
        self.jog = None
        self.gripper_adapter = None
        self.flange_config = None
        self.gripper_state = None
        self.gripper_error = None
        self.gripper_checking = False
        self.motion_armed = False
        self.finite_motion_generation = None
        self.manual_posture_latched = False
        self.target_lock = threading.Lock()
        self.last_disarm_reason = None
        self.heartbeat_time = 0.0
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_timer(1.0, self.poll)
        self.bringup=BringupManager(ROOT,self,enabled=not SIMULATION)

    @property
    def prefix(self):
        return '/' + self.config['namespace']

    def connected_socket(self,host):
        """Read the existing TCP session; never open an extra controller connection."""
        try:
            target=socket.inet_aton(host)[::-1].hex().upper()+f':{self.config["port"]:04X}'
            rows=Path('/proc/net/tcp').read_text().splitlines()[1:]
            return any(len(fields:=row.split())>3 and fields[2]==target and fields[3]=='01' for row in rows)
        except (OSError,ValueError):
            return False

    def detach(self):
        with self.lock:
            self.attached = False
            self.motion_armed = False
            self.finite_motion_generation = None
            self.manual_posture_latched = False
            if self.jog:
                self.jog.stop(brake=False)
            self.plan_generation += 1
            if self.trajectory_executor:
                self.trajectory_executor.cancel()
            # Do not destroy active ROS entities while MultiThreadedExecutor may
            # be handling their futures. Keep namespace resources for reconnect.
            for key,(future,_) in self.pending.items():
                client=self.driver_clients.get(key)
                if client and not future.done():
                    client.remove_pending_request(future)
            self.pending.clear()
            self.flange_config = self.gripper_state = None
            self.gripper_error = None
            self.data.clear()
            self.joint_samples.clear()
            self.network_ok = False
            self.joint_time = self.disconnected = None
            self.planning = '대기'
        return result(True, '웹 모니터 연결 해제')

    def attach(self, body):
        host = str(ipaddress.IPv4Address(body['host']))
        ns = body['namespace'].strip('/')
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', ns):
            raise ValueError('유효한 ROS namespace를 입력하세요.')
        if SIMULATION and ns != 'e0509_sim':
            raise ValueError('시뮬레이션 namespace는 e0509_sim입니다.')
        with self.lock:
            if self.attached and self.config['host']==host and self.config['namespace']==ns and not self.disconnected:
                self.network_ok=self.connected_socket(host)
                return result(True,'기존 ROS 연결 유지 · 상태 확인 중')
            self.detach()
            self.config.update(host=host, namespace=ns)
            self.network_ok=self.connected_socket(host)
            if ns not in self.resource_cache:
                prefix='/'+ns
                trajectory=TrajectoryExecutor(self,prefix)
                gripper=Gripper(self,prefix,self.config["gripper"])
                def guarded(callback):
                    def receive(message):
                        with self.lock:
                            if self.attached and self.config['namespace']==ns:
                                callback(message)
                    return receive
                subscriptions=[
                    self.create_subscription(JointState,prefix+'/joint_states',guarded(self.joints),qos_profile_sensor_data),
                    self.create_subscription(RobotDisconnection,prefix+'/robot_disconnection',guarded(self.lost),10),
                    self.create_subscription(UInt8MultiArray,prefix+'/solbin/flange_config',guarded(self.flange_data),10)]
                clients={}
                for key,kind,path in [
                    ('state',GetRobotState,'/system/get_robot_state'),('mode',GetRobotMode,'/system/get_robot_mode'),
                    ('alarm',GetLastAlarm,'/system/get_last_alarm'),('tcp',GetCurrentPosx,'/aux_control/get_current_posx'),
                    ('controllers',ListControllers,'/controller_manager/list_controllers'),('cartesian',GetCartesianPath,'/compute_cartesian_path'),
                    ('motion_plan',GetMotionPlan,'/plan_kinematic_path'),('fk',GetPositionFK,'/compute_fk'),
                    ('tool_model',GetParameters,'/move_group/get_parameters'),
                    ('load_controller',LoadController,'/controller_manager/load_controller'),
                    ('configure_controller',ConfigureController,'/controller_manager/configure_controller'),
                    ('switch_controller',SwitchController,'/controller_manager/switch_controller'),
                    ('set_gripper_parameter',SetParameters,'/dsr_controller2/set_parameters')]:
                    clients[key]=self.create_client(kind,prefix+path)
                jog=None if SIMULATION else ServoJog(self,prefix)
                self.resource_cache[ns]=(trajectory,gripper,subscriptions,clients,jog)
            self.trajectory_executor,self.gripper_adapter,self.subs,self.driver_clients,self.jog=self.resource_cache[ns]
            self.bound_namespace=ns
            self.attached=True
        if not SIMULATION:
            self.bringup.ensure_servo(ns)
        return result(True,'ROS 서비스 및 관절 데이터 연결을 확인합니다.')

    def call_connection_service(self,key,request,timeout=8):
        client=self.driver_clients[key]
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(key+' 서비스 미연결')
        future=client.call_async(request)
        deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline:
            time.sleep(.04)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(key+' 응답 시간 초과')
        return future.result()

    def prepare_connection_controller(self):
        status=self.status()
        if SIMULATION or status.get('state')!=1 or status.get('mode')!=1 or status.get('motion_enabled'):
            raise RuntimeError('Standby / Autonomous 및 실행 승인 해제 상태에서 연결 준비 가능')
        if not self.config.get('tool_verified') or not self.active_tool_model_ready():
            raise RuntimeError('검증된 MoveIt 장착 모델 준비 필요')
        name='dsr_moveit_controller'
        state=status.get('controllers',{}).get(name)
        if state=='active':
            return
        if state is None:
            request=LoadController.Request()
            request.name=name
            if not self.call_connection_service('load_controller',request).ok:
                raise RuntimeError('궤적 컨트롤러 로드 실패')
            state='unconfigured'
        if state=='unconfigured':
            request=ConfigureController.Request()
            request.name=name
            if not self.call_connection_service('configure_controller',request).ok:
                raise RuntimeError('궤적 컨트롤러 구성 실패')
        request=SwitchController.Request()
        request.activate_controllers=[name]
        request.strictness=request.STRICT
        request.activate_asap=True
        request.timeout.sec=5
        if not self.call_connection_service('switch_controller',request).ok:
            raise RuntimeError('궤적 컨트롤러 활성화 실패')

    def prepare_connection_gripper(self):
        if not self.config.get('gripper',{}).get('control_verified'):
            return False
        if self.status().get('state')!=1:
            raise RuntimeError('그리퍼 준비에는 로봇 정지 상태 필요')
        request=SetParameters.Request()
        request.parameters=[Parameter('solbin_allow_gripper_writes',Parameter.Type.BOOL,True).to_parameter_msg()]
        response=self.call_connection_service('set_gripper_parameter',request)
        return bool(response.results and response.results[0].successful)

    def flange_data(self,msg):
        if len(msg.data)!=12:
            return
        raw=bytes(msg.data[5:]).rstrip(b'\x00')
        if not raw.isdigit():
            return
        self.flange_config={'port':'X1','pin_mux_raw':msg.data[0],
            'voltage_raw':msg.data[1],'data_bits_raw':msg.data[2],'parity_raw':msg.data[3],
            'stop_bits_raw':msg.data[4],'baud_rate':int(raw),'monitoring_raw':list(msg.data),'time':time.monotonic()}

    def check_gripper(self,body):
        with self.lock:
            if self.gripper_checking:
                return result(False,'그리퍼 연결 확인 진행 중')
            self.gripper_checking=True
            self.gripper_error=None
        try:
            if SIMULATION or not self.gripper_adapter or not self.status()['connected']:
                raise RuntimeError('실물 ROS 연결 필요')
            if body.get('legacy_open') is True:
                baud=int(body.get('baud_rate') or 0)
                if baud not in (9600,57600,115200):
                    raise ValueError('확인된 legacy baud rate 입력 필요')
                self.config['gripper'].update(legacy_open=True,baud_rate=baud)
            else:
                self.config['gripper']['legacy_open']=False
            if not self.flange_config or time.monotonic()-self.flange_config['time']>2:
                if not (self.config['gripper'].get('legacy_open') and self.config['gripper'].get('baud_rate')):
                    raise RuntimeError('플랜지 설정의 실제 수신 또는 확인된 legacy 설정 필요')
            if body.get('device_id') is None:
                raise ValueError('확인된 Device ID를 입력하세요.')
            self.gripper_state=self.gripper_adapter.check(int(body['device_id']))
            return result(True,'그리퍼 모델 확인 · 일부 상태 재확인 필요' if self.gripper_state.get('partial') else '그리퍼 모델과 상태 응답 확인',data=self.gripper_state)
        except Exception as e:
            self.gripper_state=None
            self.gripper_error=str(e)
            return result(False,str(e))
        finally:
            self.gripper_checking=False

    def move_gripper(self,body):
        with self.lock:
            if self.gripper_checking:
                return result(False,'그리퍼 이전 명령 또는 조회 진행 중')
            if SIMULATION or not self.gripper_adapter or not self.status()['connected']:
                return result(False,'실물 그리퍼 연결이 필요합니다.')
            if self.data.get('state')!=1 or not self.gripper_state or (self.jog and self.jog.active()) or self.planning in ('계획 중','실행 중','영점 복귀 실행 중','관절 이동 실행 중','새 목표 정지 대기'):
                return result(False,'로봇 정지 및 실제 그리퍼 상태 확인 필요')
            if body.get('approved') is not True or not self.motion_armed:
                return result(False,'사용자 그리퍼 동작 승인 필요')
            self.gripper_checking=True
            self.gripper_error=None
            device_id=self.gripper_state['device_id']
        try:
            self.gripper_state=self.gripper_adapter.move(device_id,body['action'],float(body.get('gap_mm',0)))
            return result(True,f"그리퍼 {self.gripper_state['action']} 완료 · 예상 간격 {self.gripper_state['gap_mm_estimated']:.1f} mm",data=self.gripper_state)
        except Exception as e:
            self.gripper_error=str(e)
            return result(False,str(e))
        finally:
            self.gripper_checking=False

    def lost(self, _):
        self.disconnected = time.monotonic()
        self.disarm()
        self.network_ok = False
        self.plan_generation += 1
        self.planning = '연결 끊김 • 재연결 필요'

    def joints(self, msg):
        with self.lock:
            now = time.monotonic()
            self.joint_samples.append(now)
            if len(self.joint_samples)>1:
                dt = now-self.joint_samples[0]
                self.data['hz'] = round((len(self.joint_samples)-1)/dt,1) if dt>0 else None
            self.joint_time = now
            self.data.update(joints=dict(zip(msg.name, finite(msg.position))),
                             velocities=dict(zip(msg.name, finite(msg.velocity))))

    def recording_snapshot(self):
        with self.lock:
            fresh=self.joint_time is not None and time.monotonic()-self.joint_time<1
            joints=self.data.get('joints',{}) if fresh else {}
            angles=[math.degrees(joints[name]) if isinstance(joints.get(name),(int,float)) else None
                    for name in (f'joint_{i}' for i in range(1,7))]
            sample=self.gripper_adapter.current_sample if self.gripper_adapter else None
            current=sample[1] if sample and time.monotonic()-sample[0]<1.5 else None
            return {'joints_deg':angles,'gripper_current_ma':current}

    def poll_gripper_current(self):
        if self.current_poll_busy or not self.gripper_adapter or not self.gripper_state or self.gripper_checking:
            return
        if self.data.get('state')!=1 or self.finite_motion_generation is not None or (self.jog and self.jog.active()):
            return
        adapter=self.gripper_adapter
        device_id=self.gripper_state['device_id']
        self.current_poll_busy=True
        def read():
            try:
                adapter.read_current(device_id)
            except Exception:
                pass  # No sample is published for a failed read.
            finally:
                with self.lock:self.current_poll_busy=False
        threading.Thread(target=read,daemon=True).start()

    def recording_start(self):
        with self.lock:
            if not self.status()['camera_connected']:
                return result(False,'카메라 RGB 연결 후 녹화를 시작하세요.')
            if not self.status()['connected']:
                return result(False,'실물 로봇 연결 후 녹화를 시작하세요.')
            fps=self.camera_target_fps or self.camera_data.get('fps') or 30
            try:
                return result(True,'행동 녹화 시작',recording=self.recorder.start(fps))
            except Exception as error:
                return result(False,str(error))

    def recording_stop(self):
        return result(True,'녹화 종료 · 보고서 생성 중',recording=self.recorder.stop())

    def poll(self):
        with self.lock:
            if not self.attached:
                return
            if self.recorder.state=='recording' and not SIMULATION:
                self.poll_gripper_current()
            if not SIMULATION:
                self.network_ok=self.connected_socket(self.config['host'])
                if not self.network_ok and self.has_motion_authority():
                    self.disarm('실물 TCP 세션 끊김')
            if self.motion_armed and time.monotonic()-self.heartbeat_time>1.5:
                self.release_operator_approval('브라우저 실행 승인 신호(heartbeat) 중단')
            for key, client in self.driver_clients.items():
                if key in ('cartesian','motion_plan','fk','load_controller','configure_controller','switch_controller','set_gripper_parameter'):
                    continue
                old = self.pending.get(key)
                if old and not old[0].done() and time.monotonic()-old[1]<3:
                    continue
                if old and not old[0].done():
                    client.remove_pending_request(old[0])
                    self.data.pop(key,None)
                if not client.service_is_ready():
                    self.data.pop(key,None)
                    continue
                request = client.srv_type.Request()
                if key=='tool_model':
                    request.names=['robot_description']
                future = client.call_async(request)
                self.pending[key] = (future,time.monotonic())
                future.add_done_callback(lambda f,k=key,c=client: self.read_response(k,c,f))

    def read_response(self,key,client,future):
        with self.lock:
            if not self.attached or self.driver_clients.get(key) is not client or self.pending.get(key,(None,))[0] is not future:
                return
            try:
                r = future.result()
                if hasattr(r,'success') and not r.success:
                    raise RuntimeError('service returned false')
                value = {'state': lambda: r.robot_state, 'mode': lambda: r.robot_mode,
                         'alarm': lambda: dict(level=r.log_alarm.level,group=r.log_alarm.group,index=r.log_alarm.index,parameters=list(r.log_alarm.param)),
                         'tcp': lambda: finite(r.task_pos_info[0].data[:6]),
                         'controllers': lambda: {c.name:c.state for c in r.controller},
                         'tool_model': lambda: {'valid':matching_tool_model(r.values[0].string_value,self.config.get('tool_mount',{})),'time':time.monotonic()}}[key]()
                self.data[key] = value
                if key=='tool_model' and not value['valid'] and self.has_motion_authority() and self.control_mode()=='normal' and not SIMULATION:
                    self.disarm('MoveIt 충돌 모델 불일치')
                if key=='state' and value not in (1,2) and self.has_motion_authority():
                    self.disarm(f'로봇 상태 변경 ({value})')
            except Exception:
                self.data.pop(key,None)

    def devices(self):
        cameras=rgb_devices()
        cameras += [{'id':name,'label':'ROS '+name,'realsense':False} for name,types in self.get_topic_names_and_types() if 'sensor_msgs/msg/Image' in types]
        return cameras

    def connect_realsense(self):
        if self.status()['camera_connected']:
            return result(True,'기존 카메라 연결 유지')
        preferred=next((item for item in self.devices() if item.get('realsense')),None)
        if not preferred:
            return result(False,'RealSense RGB 미탐색')
        return self.camera_start(preferred['id'])

    def camera_stop(self):
        with self.lock:
            self.camera_generation += 1
            if self.camera and not isinstance(self.camera,str):
                self.destroy_subscription(self.camera)
            self.camera = None
            self.camera_source = None
            self.camera_error = None
            self.frame = None
            self.camera_data = {}
            self.camera_times.clear()
            self.camera_target_fps=None
        return result(True,'카메라 연결 해제')

    def update_frame(self, frame, generation, lag=None):
        ok, jpeg = cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,80])
        if not ok:
            return
        with self.lock:
            if generation != self.camera_generation:
                return
            now = time.monotonic()
            self.camera_times.append(now)
            fps=(len(self.camera_times)-1)/(now-self.camera_times[0]) if len(self.camera_times)>1 and now>self.camera_times[0] else None
            self.frame=jpeg.tobytes()
            self.frame_sequence+=1
            self.camera_data=dict(time=now,resolution=f'{frame.shape[1]} × {frame.shape[0]}',fps=round(fps,1) if fps else None,target_fps=self.camera_target_fps,lag_ms=lag)
            self.recorder.accept_frame(frame,now)

    def camera_start(self,source):
        candidates=self.devices()
        if source.startswith('/dev/'):
            matched=next((item for item in candidates if item['id'].startswith('/dev/') and os.path.realpath(item['id'])==os.path.realpath(source)),None)
            if matched:
                source=matched['id']
        if source not in [x['id'] for x in candidates] and not source.startswith(('rtsp://','http://','https://')):
            raise ValueError('탐색된 RGB 카메라를 선택하세요.')
        matched=next((item for item in candidates if item['id']==source),{})
        profile=preferred_rgb_profile(source) if matched.get('realsense') else None
        self.camera_stop()
        self.camera_target_fps=profile['fps'] if profile else None
        self.camera_source=source
        generation = self.camera_generation
        if source.startswith('/') and not source.startswith('/dev/'):
            def receive(msg):
                try:
                    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
                    lag = (time.time()-stamp)*1000 if stamp else None
                    self.update_frame(self.bridge.imgmsg_to_cv2(msg,'bgr8'),generation,lag)
                except Exception as e:
                    self.get_logger().warning(str(e))
            self.camera = self.create_subscription(Image,source,receive,qos_profile_sensor_data)
        else:
            self.camera = source
            def read():
                capture = cv2.VideoCapture(source,cv2.CAP_V4L2) if source.startswith('/dev/') else cv2.VideoCapture(source)
                try:
                    if not capture.isOpened():
                        raise RuntimeError('RGB 카메라를 열 수 없습니다.')
                    if profile:
                        capture.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'YUYV'))
                        capture.set(cv2.CAP_PROP_FRAME_WIDTH,profile['width'])
                        capture.set(cv2.CAP_PROP_FRAME_HEIGHT,profile['height'])
                        capture.set(cv2.CAP_PROP_FPS,profile['fps'])
                        with self.lock:
                            if generation==self.camera_generation:
                                self.camera_target_fps=capture.get(cv2.CAP_PROP_FPS) or profile['fps']
                    while generation == self.camera_generation:
                        ok,frame = capture.read()
                        if not ok:
                            raise RuntimeError('RGB 영상 프레임을 수신하지 못했습니다.')
                        self.update_frame(frame,generation)
                except Exception as error:
                    with self.lock:
                        if generation==self.camera_generation:
                            self.camera_error=str(error)
                finally:
                    capture.release()
            threading.Thread(target=read,daemon=True).start()
        return result(True,'영상 수신 대기')

    def status(self):
        with self.lock:
            age = time.monotonic()-self.joint_time if self.joint_time else None
            camera = self.camera_data.copy()
            fresh_camera = bool(camera and time.monotonic()-camera['time']<2)
            data = self.data.copy()
            fresh = bool(self.attached and age is not None and age<2 and not self.disconnected)
            if not fresh:
                for key in ('joints','velocities','tcp','state','mode','hz','controllers'):
                    data.pop(key,None)
            state,mode = data.get('state'),data.get('mode')
            return dict(**data, attached=self.attached, connected=fresh and (SIMULATION or (self.network_ok and state is not None)), ros_joint_fresh=fresh, network_verified=self.network_ok,
                        joint_age=age, state_label=STATES[state] if state is not None and 0<=state<len(STATES) else 'N/A',
                        mode_label=MODES[mode] if mode is not None and 0<=mode<len(MODES) else 'N/A',
                        camera=camera if fresh_camera else {},camera_connected=fresh_camera,camera_source=self.camera_source,camera_error=self.camera_error,recording=self.recorder.status(),gripper_current_ma=self.recording_snapshot()['gripper_current_ma'],gripper_current_topic=self.prefix+'/solbin/gripper/current_ma',
                        moveit=bool(self.attached and self.driver_clients.get('cartesian') and self.driver_clients['cartesian'].service_is_ready()),
                        ros=True, planning=self.planning, config=self.config,
                        gripper='RH-P12-RN(A) · 응답 확인' if self.gripper_state else 'RH-P12-RN(A) · Flange X1 통신 미검증',
                        flange_config=self.flange_config,gripper_state=self.gripper_state,gripper_error=self.gripper_error,gripper_checking=self.gripper_checking, motion_enabled=self.motion_armed,finite_motion_active=self.finite_motion_generation is not None,disarm_reason=self.last_disarm_reason,
                        action_ready=bool(self.trajectory_executor and self.trajectory_executor.ready()),
                        motion_blockers=self.motion_blockers(),manual_posture=self.manual_posture_status(),replacement_blockers=self.motion_blockers(replacing=True),joint_limits_deg=JOINT_LIMITS_DEG,jog=self.jog.snapshot() if self.jog else None,control_mode=self.control_mode(),trial_enabled=self.trial_enabled(),bringup=self.bringup.status(self.config['host'],self.config['namespace']))

    def control_mode(self):
        if SIMULATION:
            return 'normal'
        return self.config.get('control_mode', 'trial' if self.config.get('trial', {}).get('enabled') else 'normal')

    def set_control_mode(self, mode):
        with self.lock:
            if mode not in ('trial', 'normal') or (SIMULATION and mode != 'normal'):
                return result(False, '지원하지 않는 조종 모드')
            if mode == self.control_mode():
                return result(True, '조종 모드 유지')
            if self.planning in ('계획 중', '실행 중', '영점 복귀 실행 중', '관절 이동 실행 중', '새 목표 정지 대기') or self.data.get('state') == 2 or (self.jog and self.jog.active()):
                return result(False, '이전 이동 완료 후 모드를 변경하세요.')
            self.disarm('조종 모드 변경 · 실행 재승인 필요')
            self.plan_generation += 1
            self.config['control_mode'] = mode
            self.planning = '대기'
            blockers = self.motion_blockers()
            message = '일반 수동 조종 선택' if mode == 'normal' else '±5 mm 시험 조종 선택'
            if blockers:
                message += ' · ' + ' · '.join(blockers)
            return result(True, message, control_mode=mode, motion_blockers=blockers)

    def trial_enabled(self):
        trial=self.config.get('trial',{})
        return (not SIMULATION and self.control_mode() == 'trial'
                and trial.get('enabled') is True and trial.get('operator_confirmed') is True
                and trial.get('radius_mm')==5)

    def trial_trajectory_valid(self,trajectory):
        if not self.trial_enabled():
            return True
        reference=self.data.get('joints',{})
        limit=math.radians(self.config['trial']['max_joint_delta_deg'])
        return (bool(trajectory.points) and all(name in reference and reference[name] is not None for name in trajectory.joint_names)
                and all(abs(value-reference[name])<=limit for point in trajectory.points
                        for name,value in zip(trajectory.joint_names,point.positions)))

    def active_tool_model_ready(self):
        model=self.data.get('tool_model',{})
        return bool(model.get('valid') and time.monotonic()-model.get('time',0)<3)

    def manual_posture_status(self):
        settings=self.config['manual_posture']
        joints=self.data.get('joints',{})
        fresh=bool(self.attached and self.joint_time and time.monotonic()-self.joint_time<1)
        entry=fresh and all(joints.get(name) is not None and abs(math.degrees(joints[name])-target)<=settings['entry_tolerance_deg']
                            for name,target in settings['entry_joint_degrees'].items())
        tilt=None
        if fresh:
            try:
                stamped=self.tf.lookup_transform('base_link','link_6',rclpy.time.Time())
                timestamp=stamped.header.stamp.sec+stamped.header.stamp.nanosec/1e9
                if abs(self.get_clock().now().nanoseconds/1e9-timestamp)<1:
                    q=stamped.transform.rotation
                    z=1-2*(q.x*q.x+q.y*q.y)
                    tilt=math.degrees(math.acos(max(-1.0,min(1.0,-z))))
            except Exception:
                pass
        downward=tilt is not None and tilt<=settings['down_tolerance_deg']
        if not downward:
            self.manual_posture_latched=False
        allowed=downward and (entry or self.manual_posture_latched)
        return {'allowed':bool(allowed),'entry':bool(entry),'downward':bool(downward),'tilt_deg':tilt,
                'latched':self.manual_posture_latched,
                'message':'하향 파지 자세 · 로봇팔 수동 조종 가능' if allowed else '로봇팔 수동 조종 잠금 · 표준 Home (J3/J5 90°, 그리퍼 하향)에서 진입 · 그리퍼 개폐 가능'}

    def manual_posture_allowed(self, enter=False):
        status=self.manual_posture_status()
        if enter and status['allowed']:
            self.manual_posture_latched=True
        return status['allowed']

    def motion_blockers(self, replacing=False):
        reasons=[]
        if self.finite_motion_generation is not None and not replacing:
            reasons.append('지시된 관절 목표 이동 완료 대기')
        if self.gripper_checking:
            reasons.append('그리퍼 응답 또는 동작 완료 대기')
        if not self.attached or not self.joint_time or time.monotonic()-self.joint_time>1:
            reasons.append('관절 데이터 미수신')
        if not self.trajectory_executor or not self.trajectory_executor.ready():
            reasons.append('FollowJointTrajectory 컨트롤러 미연결')
        if not SIMULATION:
            if not self.network_ok or self.disconnected:
                reasons.append('실물 연결 확인 필요')
            if self.data.get('state') in (3,10):
                alarm=self.data.get('alarm',{}).get('index')
                description=' · 관절 위치 추종 오류' if alarm in (7073,1025) else ''
                reasons.append(f'Safe Off · 마지막 알람 {alarm if alarm is not None else "미확인"}{description} · 안전 확인 후 정상 복구 필요')
            elif self.data.get('state') not in ((1,2) if replacing else (1,)) or self.data.get('mode')!=1:
                reasons.append('Standby / Autonomous 필요')
            if self.data.get('controllers',{}).get('dsr_moveit_controller')!='active':
                reasons.append('dsr_moveit_controller 활성 필요')
            if self.control_mode() == 'trial':
                if not self.trial_enabled() or not self.config['workspace_bounds_mm']:
                    reasons.append('검증된 시험 영역 설정 필요')
            elif not self.config['tool_verified']:
                reasons.append('일반 조종용 실제 장착 충돌 모델 검증 필요')
            elif not self.active_tool_model_ready():
                reasons.append('MoveIt 장착 충돌 모델 확인 필요')
            elif self.jog and self.jog.output.get_publisher_count()>1:
                reasons.append('MoveIt Servo 중복 궤적 발행 · 중복 노드 정리 필요')
            elif not self.jog or not self.jog.ready():
                reasons.append('MoveIt Servo 연속 조종 연결 필요')
        return reasons

    def arm(self):
        with self.lock:
            blockers=self.motion_blockers(replacing=self.finite_motion_generation is not None)
            if blockers:
                return result(False,' · '.join(blockers))
            self.motion_armed=True
            self.last_disarm_reason=None
            self.heartbeat_time=time.monotonic()
            return result(True,'실물 저속 5 mm 시험 모드 승인' if self.trial_enabled() else '일반 수동 조종 실행 승인 활성화')

    def has_motion_authority(self):
        return self.motion_armed or self.finite_motion_generation is not None

    def release_operator_approval(self,reason):
        with self.lock:
            if self.finite_motion_generation is None:
                self.disarm(reason)
                return False
            # Revoke authority for new commands, while allowing exactly the
            # accepted finite trajectory to finish under robot-side monitoring.
            self.motion_armed=False
            self.last_disarm_reason=reason
            if self.jog:
                self.jog.stop(brake=False)
            return True

    def disarm(self,reason=None):
        with self.lock:
            if self.has_motion_authority() or (reason and not self.last_disarm_reason):
                self.last_disarm_reason=reason or '실행 승인 해제'
            self.motion_armed=False
            self.finite_motion_generation=None
            if self.jog:
                self.jog.stop(brake=False)
            if self.trajectory_executor:
                self.trajectory_executor.cancel()

    def jog_command(self, operation, body):
        if not self.jog:
            return result(False,'MoveIt Servo 미연결')
        token=body.get('token')
        if not isinstance(token,str) or not 8<=len(token)<=80:
            return result(False,'유효한 조종 입력 필요')
        if operation=='start':
            ok,message=self.jog.start(token,body.get('axis'),body.get('sign'),body.get('speed'),body.get('mode','cartesian'),body.get('directions'))
        elif operation=='pulse':
            ok,message=self.jog.pulse(token,body.get('speed'),body.get('directions'))
        else:
            self.jog.stop(token)
            ok,message=True,self.jog.message
        return result(ok,message)

    def heartbeat(self):
        with self.lock:
            if self.motion_armed:
                self.heartbeat_time=time.monotonic()
        return result(True,'heartbeat')

    def execution_healthy(self,generation):
        with self.lock:
            fresh=bool(self.joint_time and time.monotonic()-self.joint_time<1)
            status=self.data.get('state')
            operator_live=self.motion_armed and time.monotonic()-self.heartbeat_time<1.5
            committed=self.finite_motion_generation==generation
            return ((operator_live or committed) and generation==self.plan_generation and fresh
                    and not self.disconnected and self.attached
                    and (SIMULATION or (self.network_ok and status in (1,2)
                         and self.data.get('mode')==1
                         and (self.control_mode()=='trial' or self.active_tool_model_ready()))))

    def active_workspace_bounds(self):
        if self.control_mode() == 'trial':
            return self.config.get('workspace_bounds_mm')
        return self.config.get('normal_workspace_bounds_mm')

    def target_within_bounds(self,target):
        bounds=self.active_workspace_bounds()
        if SIMULATION or (self.control_mode() == 'normal' and bounds is None):
            return True
        if not isinstance(bounds,dict):
            return False
        return all(axis in bounds and len(bounds[axis])==2 and
                   bounds[axis][0]<=getattr(target.position,axis)*1000<=bounds[axis][1]
                   for axis in ('x','y','z'))

    def validate_path_bounds(self,trajectory,generation):
        if SIMULATION or (self.control_mode() == 'normal' and self.active_workspace_bounds() is None):
            return generation == self.plan_generation
        client=self.driver_clients.get('fk')
        if not client or not client.service_is_ready():
            return False
        for point in trajectory.points:
            if generation!=self.plan_generation:
                return False
            req=GetPositionFK.Request()
            req.header.frame_id='base_link'
            req.fk_link_names=['link_6']
            req.robot_state.joint_state.name=list(trajectory.joint_names)
            req.robot_state.joint_state.position=list(point.positions)
            future=client.call_async(req)
            deadline=time.monotonic()+1.0
            while not future.done() and time.monotonic()<deadline:
                time.sleep(.02)
            if not future.done():
                return False
            response=future.result()
            if response.error_code.val!=1 or not response.pose_stamped or not self.target_within_bounds(response.pose_stamped[0].pose):
                return False
        return True

    def home(self,execute=False,speed_mm_s=None):
        if execute and not SIMULATION and not self.config['home_verified']:
            return result(False,'표준 Home 자세 검증 필요')
        return self.move_joints({'speed_mm_s':speed_mm_s},execute=execute,home=True)

    def move_joints(self,body=None,execute=False,home=False):
        body=body or {}
        label='표준 Home' if home else '관절 이동'
        speed=body.get('speed_mm_s')
        if speed is None:
            speed=self.config['jog']['default_speed_mm_s']
        if type(speed) not in (int,float) or not math.isfinite(speed) or not 1<=speed<=self.config['jog']['max_speed_mm_s']:
            return result(False,'이동 속도 허용 범위 초과')
        with self.lock:
            st=self.status()
            client=self.driver_clients.get('motion_plan')
            if not st['connected'] or not st['ros_joint_fresh'] or not client or not client.service_is_ready():
                return result(False,'관절 계획 서비스/실제 관절 데이터 확인 필요')
            replacing=execute and self.finite_motion_generation is not None
            if (self.planning in ('계획 중','실행 중','영점 복귀 실행 중','관절 이동 실행 중','새 목표 정지 대기') and not replacing) or (self.jog and self.jog.active()):
                return result(False,'이전 명령 처리 중')
            if execute and (not self.motion_armed or time.monotonic()-self.heartbeat_time>=1.5
                            or self.motion_blockers(replacing=replacing) or self.control_mode()=='trial'):
                return result(False,'일반 수동 조종 실행 승인 및 안전 조건 필요')
            names=[f'joint_{i}' for i in range(1,7)]
            current=[st.get('joints',{}).get(name) for name in names]
            if not all(isinstance(value,(int,float)) and math.isfinite(value) for value in current):
                return result(False,'6축 실제 관절값 미수신')
            fixed=[]
            if home:
                targets=list(self.config['home_joint_degrees'])
            elif 'joint_targets' in body:
                requested=body['joint_targets']
                if not isinstance(requested,dict) or not requested or any(key not in {'1','2','3','4','5','6'} for key in requested):
                    return result(False,'유효한 동시 관절 목표 필요')
                targets=[math.degrees(value) for value in current]
                for key,angle in requested.items():
                    targets[int(key)-1]=angle
                fixed=[i for i in range(6) if str(i+1) not in requested]
                label='동시 관절 이동' if len(requested)>1 else f'J{next(iter(requested))} 이동'
            elif 'joint' in body:
                index=body['joint']
                if type(index) is not int or not 1<=index<=6:
                    return result(False,'유효한 J1~J6 번호 필요')
                targets=[math.degrees(value) for value in current]
                targets[index-1]=body.get('angle_deg')
                fixed=[i for i in range(6) if i!=index-1]
                label=f'J{index} 이동'
            else:
                targets=body.get('angles_deg')
            if not isinstance(targets,list) or len(targets)!=6:
                return result(False,'6개 목표 관절 각도 필요')
            for name,angle in zip(names,targets):
                if type(angle) not in (int,float) or not math.isfinite(angle):
                    return result(False,'유한한 관절 각도(도) 필요')
                lower,upper=JOINT_LIMITS_DEG[name]
                if not lower<=angle<=upper:
                    return result(False,f'{name} 허용 범위 {lower:.2f}°~{upper:.2f}° 초과')
            self.plan_generation+=1
            generation=self.plan_generation
            self.planning='새 목표 정지 대기' if replacing else '계획 중'
            if execute:
                self.finite_motion_generation=generation
                self.manual_posture_latched=False
            if replacing:
                self.trajectory_executor.cancel()
        acquired=False
        try:
            # Only the latest generation may acquire the executor. A replacement
            # cancels the old action immediately, then replans from actual rest.
            while generation==self.plan_generation:
                if self.target_lock.acquire(timeout=.05):
                    acquired=True
                    break
            if not acquired or generation!=self.plan_generation:
                raise RuntimeError('최신 관절 목표로 대체됨')
            if replacing:
                deadline=time.monotonic()+6
                stationary_since=None
                while time.monotonic()<deadline and self.execution_healthy(generation):
                    with self.lock:
                        velocities=self.data.get('velocities',{})
                        stopped=(self.data.get('state')==1 and len(velocities)>=6
                                 and all(isinstance(velocities.get(name),(float,int))
                                         and abs(velocities[name])<.03 for name in names))
                        if stopped:
                            stationary_since=stationary_since or time.monotonic()
                            if time.monotonic()-stationary_since>=.10:
                                current=[self.data['joints'][name] for name in names]
                                for i in fixed:
                                    targets[i]=math.degrees(current[i])
                                break
                        else:
                            stationary_since=None
                    time.sleep(.05)
                else:
                    if generation==self.plan_generation:
                        self.disarm('최신 목표 재계획 전 정지 상태 확인 실패')
                    raise RuntimeError('이전 이동 정지 확인 실패 또는 새로운 명령으로 대체')
            if generation!=self.plan_generation:
                raise RuntimeError('최신 관절 목표로 대체됨')
            self.planning='계획 중'
            req=GetMotionPlan.Request()
            motion=req.motion_plan_request
            motion.group_name='manipulator'
            motion.pipeline_id='ompl'
            motion.allowed_planning_time=5.0
            motion.num_planning_attempts=1
            motion.start_state.is_diff=True
            motion.max_velocity_scaling_factor=min(1.0,self.config['velocity_scale']*speed/30.0)
            motion.max_acceleration_scaling_factor=min(1.0,self.config['acceleration_scale']*max(1.0,speed/30.0))
            goal=Constraints()
            for i,angle in enumerate(targets):
                joint=JointConstraint()
                joint.joint_name=names[i]
                joint.position=math.radians(angle)
                joint.tolerance_above=joint.tolerance_below=0.003
                joint.weight=1.0
                goal.joint_constraints.append(joint)
                if i in fixed:
                    motion.path_constraints.joint_constraints.append(joint)
            motion.goal_constraints=[goal]
            future=client.call_async(req)
            deadline=time.monotonic()+8
            while not future.done() and generation==self.plan_generation and time.monotonic()<deadline:
                time.sleep(.05)
            if not future.done() or generation!=self.plan_generation:
                raise RuntimeError('관절 계획 취소/시간 초과')
            response=future.result().motion_plan_response
            trajectory=response.trajectory.joint_trajectory
            if response.error_code.val!=1 or not trajectory.points:
                raise RuntimeError(f'{label} 계획 실패 ({response.error_code.val})')
            # A single-axis command must keep the other five axes stationary.
            for i in fixed:
                index=trajectory.joint_names.index(names[i])
                if any(abs(point.positions[index]-current[i])>.006 for point in trajectory.points):
                    raise RuntimeError('단일 관절 이동 경로에서 다른 관절 변화 감지')
            if not execute:
                message=f'{label} 계획 성공 · 실행 승인 대기'
                return result(True,message,targets_deg=targets)
            if not self.validate_path_bounds(trajectory,generation):
                raise RuntimeError('관절 경로 작업 영역 검증 실패')
            limit_flange_speed(trajectory,speed/1000.0)
            self.planning='영점 복귀 실행 중' if home else '관절 이동 실행 중'
            ok,message=self.trajectory_executor.execute(trajectory,lambda:self.execution_healthy(generation),max_duration=1800)
            if ok:
                error=self.verify_actual_joint_goal(names,targets,generation)
                if error is None or error>0.5:
                    ok=False
                    message=f'{label} 실측 목표 미도달' + (f' · 최대 관절 오차 {error:.2f}°' if error is not None else ' · 정지 상태 또는 관절 수신 미확인')
                else:
                    message=f'{label} 완료 · 최대 실측 오차 {error:.2f}°'
            with self.lock:
                if generation!=self.plan_generation:
                    return result(False,'최신 관절 목표로 대체됨')
                if not ok:
                    self.disarm(f'{label} 컨트롤러 오류 또는 실행 중단')
            return result(ok,message,executed=ok,targets_deg=targets)
        except Exception as e:
            message=str(e)
            return result(False,message)
        finally:
            if acquired:
                self.target_lock.release()
            with self.lock:
                if self.finite_motion_generation==generation:
                    self.finite_motion_generation=None
                if generation==self.plan_generation:
                    self.planning=locals().get('message','관절 계획 실패')

    def verify_actual_joint_goal(self,names,targets,generation):
        """Confirm physical arrival and rest before treating an action as complete."""
        # The driver holds the end pose for 1 s after a move, so Standby may come later than the arrival.
        deadline=time.monotonic()+4.0
        error=None
        while time.monotonic()<deadline and self.execution_healthy(generation):
            with self.lock:
                positions=self.data.get('joints',{})
                velocities=self.data.get('velocities',{})
                values=[positions.get(name) for name in names]
                speeds=[velocities.get(name) for name in names]
                if all(isinstance(v,(int,float)) and math.isfinite(v) for v in values+speeds):
                    stationary=(SIMULATION or self.data.get('state')==1) and max(map(abs,speeds))<.03
                    error=max(abs(math.degrees(value)-target) for value,target in zip(values,targets)) if stationary else None
                    if error is not None and error<=.5:
                        return error
            time.sleep(.08)
        return error if self.execution_healthy(generation) else None

    def verify_actual_translation(self,start,target,axis,sign,generation):
        if axis not in ('x','y','z'):
            return None
        deadline=time.monotonic()+2.0
        measured=None
        while time.monotonic()<deadline and generation==self.plan_generation:
            try:
                tf=self.tf.lookup_transform('base_link','link_6',rclpy.time.Time())
                pos=tf.transform.translation
                delta={name:(getattr(pos,name)-start[name])*1000 for name in ('x','y','z')}
                error=1000*math.sqrt(sum((getattr(pos,name)-getattr(target.position,name))**2 for name in ('x','y','z')))
                requested=abs(getattr(target.position,axis)-start[axis])*1000
                measured={'delta_mm':delta,'error_mm':error,'reached':error<=min(0.5,requested*0.5) and delta[axis]*sign>=max(0.05,requested*0.3)}
                if measured['reached']:
                    break
            except Exception:
                pass
            time.sleep(.08)
        return measured

    def plan(self, axis, sign, step, execute=False):
        # Cartesian control uses the flange frame; MoveIt checks the verified tool collision envelope.
        with self.lock:
            st = self.status()
            if not st['moveit'] or (not SIMULATION and (not st['connected'] or st.get('state') != 1)) or not st['ros_joint_fresh']:
                return result(False,'정상 대기 상태 및 연결된 ROS/MoveIt 데이터가 필요합니다.')
            if self.planning in ('계획 중','실행 중','영점 복귀 실행 중','관절 이동 실행 중','새 목표 정지 대기') or (self.jog and self.jog.active()):
                return result(False,'이전 계획 처리 중')
            if execute and self.trial_enabled() and (axis=='yaw' or step>self.config['trial']['max_step_mm']):
                return result(False,'5 mm 시험 모드는 1 mm 직선 이동만 허용합니다.')
            if execute and not self.manual_posture_allowed(enter=True):
                return result(False,self.manual_posture_status()['message'])
            if execute and (not self.motion_armed or self.motion_blockers()):
                return result(False,'실행 승인/안전 조건 필요: '+' · '.join(self.motion_blockers()))
            limit=self.config['max_rotation_step_deg'] if axis=='yaw' else self.config['max_step_mm']
            if axis not in ('x','y','z','yaw') or sign not in (-1,1) or not 0<step<=limit:
                raise ValueError('이동 방향/단위 오류')
            self.plan_generation += 1
            generation = self.plan_generation
            client = self.driver_clients['cartesian']
            self.planning = '계획 중'
        try:
            transform = self.tf.lookup_transform('base_link','link_6',rclpy.time.Time()).transform
            target = Pose()
            target.position.x,target.position.y,target.position.z = transform.translation.x,transform.translation.y,transform.translation.z
            start_position={name:getattr(target.position,name) for name in ('x','y','z')}
            target.orientation = transform.rotation
            if axis=='yaw':
                # Viewed from +Base Z toward the workspace, +yaw is CCW.
                half=math.radians(sign*step)/2
                c,s=math.cos(half),math.sin(half)
                qx,qy,qz,qw=transform.rotation.x,transform.rotation.y,transform.rotation.z,transform.rotation.w
                target.orientation.x=c*qx-s*qy
                target.orientation.y=c*qy+s*qx
                target.orientation.z=c*qz+s*qw
                target.orientation.w=c*qw-s*qz
            else:
                setattr(target.position,axis,getattr(target.position,axis)+sign*step/1000)
            req = GetCartesianPath.Request()
            req.header.frame_id='base_link'
            req.group_name='manipulator'
            req.link_name='link_6'
            req.waypoints=[target]
            req.max_step=0.001
            req.avoid_collisions=True
            req.start_state.is_diff=True
            req.max_velocity_scaling_factor=self.config['velocity_scale']
            req.max_acceleration_scaling_factor=self.config['acceleration_scale']
            if execute and not self.target_within_bounds(target):
                raise RuntimeError('검증 작업 영역 밖 또는 미설정')
            future=client.call_async(req)
            deadline=time.monotonic()+5
            while not future.done() and time.monotonic()<deadline and generation==self.plan_generation:
                time.sleep(.05)
            if not future.done() or generation!=self.plan_generation:
                raise RuntimeError('계획 취소/시간 초과')
            response=future.result()
            success=response.error_code.val==1 and response.fraction>=0.999 and bool(response.solution.joint_trajectory.points)
            if execute and success:
                if not self.trial_trajectory_valid(response.solution.joint_trajectory):
                    raise RuntimeError('시험 모드 관절 변화 한도 초과')
                if not self.validate_path_bounds(response.solution.joint_trajectory,generation):
                    raise RuntimeError('경로 전체 작업 영역 검증 실패')
                self.planning='실행 중'
                success, detail=self.trajectory_executor.execute(response.solution.joint_trajectory,lambda:self.execution_healthy(generation))
                measured=self.verify_actual_translation(start_position,target,axis,sign,generation) if success and not SIMULATION else None
                message=f'{detail} · 경로 {response.fraction:.1%}'
                if measured:
                    delta=measured['delta_mm']
                    message+=f' · 실측 이동 X {delta["x"]:+.2f}, Y {delta["y"]:+.2f}, Z {delta["z"]:+.2f} mm'
                    if not measured['reached']:
                        message+=' · 목표 오차 '+f'{measured["error_mm"]:.2f} mm · 실행 승인 해제'
                        success=False
                elif success and not SIMULATION and axis in ('x','y','z'):
                    message+=' · 실제 이동량 미확인 · 실행 승인 해제'
                    success=False
                if not success:
                    self.disarm('실행 결과 검증 또는 컨트롤러 오류')
                return result(success,message,fraction=response.fraction,executed=success,measurement=measured)
            message=f'계획 {"성공" if success else "실패"} • 경로 {response.fraction:.1%} • flange 기준 • 실행 차단'
            return result(success,message,fraction=response.fraction)
        except Exception as e:
            message=f'계획 실패: {e}'
            return result(False,message)
        finally:
            with self.lock:
                if generation==self.plan_generation:
                    self.planning=locals().get('message','계획 실패')

    def diagnose(self):
        cfg=self.config
        interface=cfg['interface']
        try:
            carrier=Path('/sys/class/net',interface,'carrier').read_text().strip()=='1'
        except OSError:
            carrier=None
        def command(args):
            try:
                p=subprocess.run(args,capture_output=True,text=True,timeout=3)
                return {'ok':p.returncode==0,'detail':(p.stdout+p.stderr).strip()}
            except Exception as e:
                return {'ok':False,'detail':str(e)}
        if self.connected_socket(cfg['host']):
            tcp=result(True,'기존 실물 TCP 세션 ESTABLISHED')
        else:
            tcp=result(False,'기존 실물 TCP 세션 미확인')
        self.network_ok = self.connected_socket(cfg['host'])
        return dict(carrier=carrier, pc_ip=command(['ip','-br','addr','show',interface]),ping=command(['ping','-c','1','-W','1',cfg['host']]),tcp=tcp,
                    nodes=self.get_node_names_and_namespaces(),services=[name for name,_ in self.get_service_names_and_types() if name.startswith(self.prefix+'/')],
                    serial=glob.glob('/dev/ttyUSB*')+glob.glob('/dev/ttyACM*')+glob.glob('/dev/serial/by-id/*'),status=self.status())

class Handler(BaseHTTPRequestHandler):
    def send_json(self,data,code=200):
        raw=json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type','application/json; charset=utf-8')
        self.send_header('Content-Length',str(len(raw)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        path=urlparse(self.path).path
        if path=='/api/status': return self.send_json(control.status())
        if path=='/api/devices': return self.send_json(control.devices())
        if path=='/api/diagnose': return self.send_json(control.diagnose())
        guide_match=re.fullmatch(r'/guide(?:_(0[1-8]))?\.png',path)
        if guide_match:
            suffix=f'_{guide_match.group(1)}' if guide_match.group(1) else ''
            guide=ROOT/'Doc'/f'E0509_UI_Guide{suffix}.png'
            if not guide.is_file():
                return self.send_error(404)
            raw=guide.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type','image/png')
            self.send_header('Content-Length',str(len(raw)))
            self.end_headers()
            return self.wfile.write(raw)
        if path=='/guide.html':
            raw=(ROOT/'src/static/guide.html').read_bytes()
            self.send_response(200)
            self.send_header('Content-Type','text/html; charset=utf-8')
            self.send_header('Content-Length',str(len(raw)))
            self.end_headers()
            return self.wfile.write(raw)
        if path=='/camera.mjpg':
            self.send_response(200)
            self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            last=-1
            try:
                while True:
                    with control.lock:
                        sequence=control.frame_sequence
                        frame=control.frame
                    if frame and sequence!=last:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(frame)).encode()+b'\r\n\r\n'+frame+b'\r\n')
                        last=sequence
                    time.sleep(.005)
            except (BrokenPipeError,ConnectionResetError,OSError):
                return
        match=re.fullmatch(rf'/recordings/({DATE_FOLDER}/{SESSION_FOLDER}|{LEGACY_SESSION})/(report\.html|report\.xlsx|top\.mp4|playback\.mp4|samples\.csv)',unquote(path))
        if match:
            session,filename=match.groups()
            directory=find_recording_directory(control.recorder.root,session)
            if directory is None or not (directory/filename).is_file():
                directory=find_recording_directory(ROOT/'recordings',session)
            if directory is None or not (directory/filename).is_file():
                return self.send_error(404)
            file=directory/filename
            content_type={'report.html':'text/html; charset=utf-8','report.xlsx':'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet',
                          'top.mp4':'video/mp4','playback.mp4':'video/mp4','samples.csv':'text/csv; charset=utf-8'}[file.name]
            size=file.stat().st_size
            first,last=0,size-1
            is_video=content_type=='video/mp4'
            range_header=self.headers.get('Range') if is_video else None
            if range_header:
                requested=re.fullmatch(r'bytes=(\d*)-(\d*)',range_header)
                if not requested or not any(requested.groups()):
                    return self.send_error(416)
                start_at,end_at=requested.groups()
                if start_at:
                    first=int(start_at)
                    last=min(last,int(end_at)) if end_at else last
                else:
                    first=max(0,size-int(end_at))
                if first>last:
                    self.send_response(416)
                    self.send_header('Content-Range',f'bytes */{size}')
                    self.end_headers()
                    return
            self.send_response(206 if range_header else 200)
            self.send_header('Content-Type',content_type)
            self.send_header('Content-Length',str(last-first+1))
            if is_video:
                self.send_header('Accept-Ranges','bytes')
                if range_header:
                    self.send_header('Content-Range',f'bytes {first}-{last}/{size}')
            elif file.suffix!='.html':
                self.send_header('Content-Disposition',f'attachment; filename="{file.name}"')
            self.end_headers()
            try:
                with file.open('rb') as stream:
                    stream.seek(first)
                    remaining=last-first+1
                    while remaining and (chunk:=stream.read(min(65536,remaining))):
                        self.wfile.write(chunk)
                        remaining-=len(chunk)
            except (BrokenPipeError,ConnectionResetError):
                pass
            return
        if path=='/camera.jpg':
            with control.lock: frame=control.frame
            if not frame: return self.send_error(404)
            self.send_response(200); self.send_header('Content-Type','image/jpeg'); self.send_header('Cache-Control','no-store'); self.end_headers()
            return self.wfile.write(frame)
        asset={'/':'index.html','/app.js':'app.js','/style.css':'style.css'}.get(path)
        if not asset: return self.send_error(404)
        raw=(ROOT/'src'/'static'/asset).read_bytes()
        self.send_response(200); self.send_header('Content-Type',{'index.html':'text/html; charset=utf-8','app.js':'application/javascript','style.css':'text/css'}[asset]); self.end_headers()
        self.wfile.write(raw)

    def do_POST(self):
        try:
            if self.headers.get('Origin') not in (f'http://127.0.0.1:{WEB_PORT}',f'http://localhost:{WEB_PORT}'):
                return self.send_json(result(False,'허용되지 않은 Origin'),403)
            body=json.loads(self.rfile.read(min(int(self.headers.get('Content-Length',0)),8192)) or b'{}')
            routes={'/api/robot/connect':lambda:control.bringup.connect_sequence(body),
                    '/api/control-mode':lambda:control.set_control_mode(body.get('mode')),
                    '/api/jog/start':lambda:control.jog_command('start',body),
                    '/api/jog/pulse':lambda:control.jog_command('pulse',body),
                    '/api/jog/stop':lambda:control.jog_command('stop',body),
                    '/api/bringup/start':lambda:control.bringup.operate('start',body),
                    '/api/bringup/stop':lambda:control.bringup.operate('stop',body),
                    '/api/bringup/restart':lambda:control.bringup.operate('restart',body),
                    '/api/connect':lambda:control.attach(body),'/api/disconnect':control.detach,
                    '/api/recording/start':control.recording_start,'/api/recording/stop':control.recording_stop,
                    '/api/camera/start':lambda:control.camera_start(body['source']),'/api/camera/stop':control.camera_stop,
                    '/api/plan':lambda:control.plan(body['axis'],body['sign'],float(body['step']),bool(body.get('execute',False))),
                    '/api/cancel':lambda:cancel_plan(body.get('reason')),'/api/arm':control.arm,'/api/home':lambda:control.home(body.get('execute') is True,body.get('speed_mm_s')),'/api/joint/move':lambda:control.move_joints(body,execute=body.get('execute') is True),'/api/heartbeat':control.heartbeat,'/api/disarm':lambda:cancel_plan(),'/api/gripper':lambda:control.check_gripper(body),'/api/gripper/move':lambda:control.move_gripper(body)}
            if self.path not in routes: return self.send_error(404)
            response=routes[self.path]()
            if self.path=='/api/plan':
                print(f'KEYBOARD axis={body.get("axis")} sign={body.get("sign")} step={body.get("step")} execute={bool(body.get("execute"))} result={response.get("message")}',flush=True)
            elif self.path=='/api/cancel':
                print(f'KEYBOARD approval cancelled: {body.get("reason") or "unspecified"}',flush=True)
            self.send_json(response)
        except Exception as e:
            self.send_json(result(False,str(e)),400)

    def log_message(self,fmt,*args):
        if self.path not in ('/api/status','/camera.jpg','/camera.mjpg','/api/jog/pulse'):
            super().log_message(fmt,*args)

def cancel_plan(reason=None):
    reasons={'focus_lost':'브라우저 포커스 상실로 신규 실행 승인 해제','manual':'사용자 실행 취소'}
    with control.lock:
        if reason=='focus_lost' and control.release_operator_approval(reasons[reason]):
            return result(True,'기존 목표 이동 계속 · 신규 실행 승인 해제',finite_motion_active=True)
        control.disarm(reasons.get(reason,'실행 승인 해제'))
        control.plan_generation+=1
        control.planning='웹 계획 취소 요청'
        return result(True,control.last_disarm_reason or '실행 승인 해제')

if __name__=='__main__':
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    control=Control()
    executor=MultiThreadedExecutor()
    executor.add_node(control)
    threading.Thread(target=executor.spin,daemon=True).start()
    server=ThreadingHTTPServer(('127.0.0.1',WEB_PORT),Handler)
    def request_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,request_shutdown)
    signal.signal(signal.SIGINT,request_shutdown)
    try:
        print(f'E0509 Control Center http://127.0.0.1:{WEB_PORT}',flush=True)
        server.serve_forever()
    finally:
        control.recorder.close()
        control.camera_stop()
        control.detach()
        executor.shutdown()
        control.destroy_node()
        rclpy.shutdown()
