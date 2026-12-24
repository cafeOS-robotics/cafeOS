"""Explicit local lifecycle management for the E0509 ROS launch process."""
from dataclasses import dataclass
import ipaddress
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import threading
import time

@dataclass(frozen=True)
class LaunchProcess:
    pid: int
    started: str
    namespace: str
    host: str
    project_launch: bool


def parse_launch(pid, started, arguments, root):
    """Accept only known E0509 real-mode launch commands; exclude RViz/planner/sim."""
    if len(arguments) < 3:
        return None
    executable = next((i for i, arg in enumerate(arguments[:3])
                       if Path(arg).name == 'ros2'), None)
    if executable is None or arguments[executable+1:executable+2] != ['launch']:
        return None
    launch_args = arguments[executable+2:]
    if not launch_args:
        return None
    project = launch_args[0] == str(root/'description/bringup.launch.py')
    vendor = launch_args[:2] in (
        ['dsr_bringup2','dsr_bringup2_rviz.launch.py'],
        ['dsr_bringup2','dsr_bringup2_moveit.launch.py'],
    )
    if not (project or vendor):
        return None
    params = dict(arg.split(':=',1) for arg in launch_args if ':=' in arg)
    if params.get('mode','real' if project else 'virtual') != 'real':
        return None
    if params.get('model','e0509' if project else '') != 'e0509':
        return None
    return LaunchProcess(pid,started,params.get('name','dsr01').strip('/'),
                         params.get('host','192.0.2.10' if project else ''),project)


class BringupManager:
    def __init__(self, root, node, enabled=True):
        self.root = Path(root)
        self.node = node
        self.enabled = enabled
        self.operation_lock = threading.Lock()
        self.transition = None
        self.stage = None
        self.process = None
        self.planner_process = None
        self.servo_process = None

    def _read(self, pid):
        try:
            entry = Path('/proc')/str(pid)
            if entry.stat().st_uid != os.getuid():
                return None
            argv = entry.joinpath('cmdline').read_bytes().decode().rstrip('\0').split('\0')
            # Linux /proc/<pid>/stat field 22 is the process start time.
            started = entry.joinpath('stat').read_text().rsplit(')',1)[1].split()[19]
            return parse_launch(pid,started,argv,self.root)
        except (OSError,ValueError,IndexError,UnicodeError):
            return None

    def processes(self):
        return [process for entry in Path('/proc').iterdir() if entry.name.isdigit()
                if (process:=self._read(int(entry.name))) is not None]

    @staticmethod
    def target(body):
        namespace = str(body.get('namespace','')).strip('/')
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*',namespace):
            raise ValueError('유효한 ROS namespace를 입력하세요.')
        host = str(ipaddress.IPv4Address(body.get('host','')))
        return host,namespace

    def graph_has(self, name, namespace):
        return (name,namespace) in self.node.get_node_names_and_namespaces()

    def status(self, host, namespace):
        if not self.enabled:
            return dict(state='disabled',message='시뮬레이션에서는 실물 Bringup 관리 비활성', processes=[])
        candidates = [p for p in self.processes()
                      if p.namespace == namespace or p.host == host]
        controller = self.graph_has('controller_manager','/'+namespace)
        extension = (self.root/'driver_overlay/install/dsr_controller2/lib/libdsr_controller2.so').is_file()
        return dict(state=self.transition or ('running' if candidates else 'external_node' if controller else 'stopped'),
                    processes=[dict(pid=p.pid,host=p.host,namespace=p.namespace,project=p.project_launch)
                               for p in candidates],
                    controller=controller,extension_available=extension,
                    message='확장 드라이버 설치 확인' if extension else '공식 드라이버 사용',stage=self.stage)

    def _stop(self, host, namespace):
        candidates = [p for p in self.processes() if p.host==host and p.namespace==namespace]
        if len(candidates)!=1:
            raise RuntimeError('일치하는 Bringup 프로세스를 하나만 확인해야 종료할 수 있습니다.')
        process = candidates[0]
        if self._read(process.pid)!=process:
            raise RuntimeError('Bringup 프로세스가 변경되었습니다.')
        # A pidfd avoids sending a signal to a reused process ID.
        descriptor = os.pidfd_open(process.pid)
        try:
            if self._read(process.pid)!=process:
                raise RuntimeError('Bringup 프로세스가 변경되었습니다.')
            signal.pidfd_send_signal(descriptor,signal.SIGINT)
            if not select.select([descriptor],[],[],15)[0]:
                raise RuntimeError('정상 종료 대기 시간이 초과되었습니다. 터미널 로그를 확인하세요.')
        finally:
            os.close(descriptor)
        deadline=time.monotonic()+8
        while self.graph_has('controller_manager','/'+namespace) and time.monotonic()<deadline:
            time.sleep(.2)
        if self.graph_has('controller_manager','/'+namespace):
            raise RuntimeError('기존 ROS 컨트롤러가 남아 있습니다. 재시작하지 않았습니다.')

    def _start(self, host, namespace):
        if any(p.namespace==namespace or p.host==host for p in self.processes()) or self.graph_has('controller_manager','/'+namespace):
            raise RuntimeError('기존 Bringup 또는 컨트롤러가 실행 중입니다. 중복 기동하지 않습니다.')
        if self.process is not None and self.process.poll() is None:
            raise RuntimeError('웹에서 시작한 Bringup이 기동 중입니다.')
        env=os.environ.copy()
        extension=(self.root/'driver_overlay/install/dsr_controller2/lib/libdsr_controller2.so').is_file()
        env['SOLBIN_DRIVER_EXTENSION']='1' if extension else '0'
        display=not self.graph_has('robot_state_publisher','/e0509_view')
        planning=not self.graph_has('move_group','/'+namespace)
        args=[str(self.root/'scripts/bringup.sh'),f'host:={host}',f'rt_host:={host}',
              f'name:={namespace}','mode:=real','model:=e0509',
              f'display:={"true" if display else "false"}',f'planning:={"true" if planning else "false"}']
        log_dir=self.root/'logs'
        log_dir.mkdir(exist_ok=True)
        with (log_dir/'web-bringup.log').open('a') as log:
            self.process=subprocess.Popen(args,cwd=self.root,env=env,
                        stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            if self.process.poll() is not None:
                raise RuntimeError('Bringup 프로세스 종료. logs/web-bringup.log를 확인하세요.')
            if self.graph_has('dsr_controller2','/'+namespace):
                self.node.attach({'host':host,'namespace':namespace})
                return 'Bringup 실행 및 ROS 모니터 재연결 요청 완료'
            time.sleep(.4)
        return 'Bringup 실행 중. ROS 초기화 완료 후 Connect Robot으로 상태를 확인하세요.'

    def ensure_planner(self,namespace):
        if self.graph_has('move_group','/'+namespace):
            return
        if self.planner_process is not None and self.planner_process.poll() is None:
            return
        launch=str(self.root/'moveit/real_planner.launch.py')
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                if entry.stat().st_uid!=os.getuid():
                    continue
                argv=entry.joinpath('cmdline').read_bytes().decode().rstrip('\0').split('\0')
                if launch in argv and f'name:={namespace}' in argv:
                    return
            except (OSError,UnicodeError):
                continue
        with (self.root/'logs/web-planner.log').open('a') as log:
            self.planner_process=subprocess.Popen(
                [str(self.root/'scripts/planner.sh'),f'name:={namespace}'],
                cwd=self.root,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)

    def ensure_servo(self, namespace):
        # ROS discovery can lag after a web restart. Check the existing project
        # processes as well as the graph before launching a new Servo.
        launch=str(self.root/'moveit/servo.launch.py')
        launchers=[]
        nodes=[]
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                if entry.stat().st_uid!=os.getuid():
                    continue
                argv=entry.joinpath('cmdline').read_bytes().decode().rstrip('\0').split('\0')
                if launch in argv and f'name:={namespace}' in argv:
                    launchers.append(entry.name)
                if (argv and Path(argv[0]).name=='servo_node' and '__node:=solbin_servo' in argv
                        and f'__ns:=/{namespace}' in argv):
                    nodes.append(entry.name)
            except (OSError,UnicodeError):
                continue
        if len(launchers)>1 or len(nodes)>1:
            raise RuntimeError('MoveIt Servo 중복 실행 감지 · 정지 상태에서 중복 프로세스 정리 필요')
        if launchers or nodes or self.graph_has('solbin_servo','/'+namespace):
            return
        if self.servo_process is not None and self.servo_process.poll() is None:
            return
        with (self.root/'logs/servo.log').open('a') as log:
            self.servo_process=subprocess.Popen(
                [str(self.root/'scripts/servo.sh'),f'name:={namespace}'],
                cwd=self.root,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)

    def connect_sequence(self,body):
        try:
            host,namespace=self.target(body)
        except (ValueError,KeyError) as error:
            return dict(ok=False,message=str(error))
        if not self.operation_lock.acquire(blocking=False):
            return dict(ok=False,message='연결 과정이 이미 진행 중입니다.')
        try:
            self.transition='connecting'
            self.stage='1/7 기존 Bringup 확인'
            current=self.status(host,namespace)
            if self.enabled:
                active=[p for p in current['processes'] if p['host']==host and p['namespace']==namespace]
                if current['processes'] and len(active)!=1:
                    return dict(ok=False,message='다른 로봇 또는 중복 Bringup을 확인했습니다.')
                if not active and not current['controller']:
                    if body.get('approved') is not True:
                        return dict(ok=False,message='Bringup 시작 전 작업 반경 및 Servo ON 확인이 필요합니다.')
                    self.stage='2/7 Bringup 시작 및 ROS 준비'
                    self._start(host,namespace)
            return self.prepare_connected(host,namespace)
        except (ValueError,RuntimeError,OSError) as error:
            return dict(ok=False,message=str(error))
        finally:
            self.stage=None
            self.transition=None
            self.operation_lock.release()

    def prepare_connected(self,host,namespace):
        self.stage='3/7 기존 TCP 세션 및 ROS 연결 확인'
        self.node.attach({'host':host,'namespace':namespace})
        controller_requested=False
        deadline=time.monotonic()+40
        while time.monotonic()<deadline:
            status=self.node.status()
            if status['connected']:
                self.stage='4/7 MoveIt 및 궤적 컨트롤러 준비'
                if self.enabled:
                    if not status.get('moveit'):
                        self.ensure_planner(namespace)
                    self.ensure_servo(namespace)
                    if (status.get('tool_model',{}).get('valid') and status.get('state')==1
                            and status.get('mode')==1 and not status.get('motion_enabled')
                            and status.get('controllers') is not None and not controller_requested):
                        self.node.prepare_connection_controller()
                        controller_requested=True
                    ready=(status.get('moveit') and status.get('action_ready')
                           and status.get('controllers',{}).get('dsr_moveit_controller')=='active'
                           and status.get('jog',{}).get('ready') and status.get('tool_model',{}).get('valid'))
                else:
                    ready=status.get('moveit')
                if ready:
                    self.stage='5/7 MoveIt Servo 연속 조종 확인'
                    gripper_cfg=self.node.config.get('gripper',{})
                    if self.enabled and gripper_cfg.get('connection_verified'):
                        self.stage='6/7 그리퍼 상태 및 개폐 준비 확인'
                        writes_ready=self.node.prepare_connection_gripper()
                        gripper=self.node.check_gripper({'device_id':gripper_cfg['device_id'],'legacy_open':gripper_cfg['legacy_open'],'baud_rate':gripper_cfg['baud_rate']})
                        suffix=' · 그리퍼 준비 확인' if gripper['ok'] and writes_ready else ' · 그리퍼 상태 확인 필요'
                    else:
                        suffix=''
                    self.stage='7/7 RealSense RGB 확인'
                    if self.enabled:
                        camera=self.node.connect_realsense()
                        if camera['ok']:
                            suffix+=' · RealSense 연결 요청'
                    status=self.node.status()
                    return dict(ok=True,message='로봇 연결 확인 · 궤적 컨트롤러 및 Servo 준비 완료'+suffix,status=status)
            time.sleep(.35)
        status=self.node.status()
        return dict(ok=False,message='연결 준비 미완료 · '+' · '.join(status.get('motion_blockers',[])),status=status)

    def operate(self, operation, body):
        if not self.enabled:
            return dict(ok=False,message='시뮬레이션에서 실물 Bringup을 관리할 수 없습니다.')
        if body.get('approved') is not True:
            return dict(ok=False,message='로봇 작업 반경 및 안전 확인 후 승인하세요.')
        if not self.operation_lock.acquire(blocking=False):
            return dict(ok=False,message='이전 Bringup 작업을 처리 중입니다.')
        try:
            host,namespace=self.target(body)
            self.transition={'start':'starting','stop':'stopping','restart':'restarting'}[operation]
            current=self.node.status()
            if current.get('state')==2 or current.get('planning') in ('실행 중','영점 복귀 실행 중','관절 이동 실행 중','새 목표 정지 대기'):
                raise RuntimeError('로봇 이동 중입니다. 정지 상태를 확인하세요.')
            if operation in ('stop','restart'):
                if self.node.config['namespace']==namespace:
                    self.node.disarm()
                self._stop(host,namespace)
                if self.node.config['namespace']==namespace:
                    self.node.detach()
            if operation in ('start','restart'):
                self.node.disarm()
                self._start(host,namespace)
                return self.prepare_connected(host,namespace)
            return dict(ok=True,message='Bringup 정상 종료 확인')
        except (ValueError,RuntimeError,OSError,KeyError) as error:
            return dict(ok=False,message=str(error))
        finally:
            self.transition=None
            self.operation_lock.release()
