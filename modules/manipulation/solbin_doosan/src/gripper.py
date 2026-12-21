"""ROBOTIS RH-P12-RN(A) protocol 2.0 read-only identity and state helpers."""
import math
import struct
import time
import threading
from std_msgs.msg import Float64
from modbus_rtu import read_holding, response_words, value, write_register, write_pair, validate_write_reply
try:
    from solbin_interfaces.srv import FlangeExchange
except ImportError:
    FlangeExchange = None

MODEL_NUMBER=35074
REGISTERS = {'model':(0,2),'firmware':(6,1),'operating_mode':(11,1),
             'hardware_error':(518,1),'torque':(512,1),'goal_position':(564,4),
             'moving':(570,1),'present_current':(574,2),'present_position':(580,4),
             'current_limit':(38,2),'velocity_limit':(44,4),'acceleration_limit':(40,4),
             'min_position':(52,4),'max_position':(48,4),
             'goal_current':(550,2),'profile_acceleration':(556,4),'profile_velocity':(560,4)}

def crc16(data):
    crc=0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc=((crc<<1)^0x8005)&0xffff if crc&0x8000 else (crc<<1)&0xffff
    return crc

def packet_read(device_id,address,length):
    if not 0<=device_id<=252:
        raise ValueError('DYNAMIXEL ID 범위 오류')
    body=bytes([2])+struct.pack('<HH',address,length)
    body=body.replace(b'\xff\xff\xfd',b'\xff\xff\xfd\xfd')
    packet=b'\xff\xff\xfd\x00'+bytes([device_id])+struct.pack('<H',len(body)+2)+body
    return packet+struct.pack('<H',crc16(packet))

def parse_status(packet,device_id,length):
    data=bytes(packet)
    if len(data)<11 or data[:4]!=b'\xff\xff\xfd\x00' or data[4]!=device_id:
        raise RuntimeError('응답 ID/헤더 불일치')
    if len(data)!=7+struct.unpack_from('<H',data,5)[0] or crc16(data[:-2])!=struct.unpack_from('<H',data,len(data)-2)[0]:
        raise RuntimeError('응답 길이 또는 CRC 오류')
    body=data[7:-2].replace(b'\xff\xff\xfd\xfd',b'\xff\xff\xfd')
    if body[0]!=0x55 or body[1]!=0 or len(body[2:])!=length:
        raise RuntimeError('그리퍼 상태 응답 오류')
    return body[2:]

# The manufacturer specifies 106 mm nominal stroke and 0..1150 encoder
# pulses. The vendor finger linkage supplies a non-linear gap relationship.
MAX_GAP_MM=106.0
MAX_POSITION=1150
MAX_FINGER_ANGLE=1.13514578304
CONFIG_CACHE_SECONDS=60.0
CONFIG_KEYS=('model_number','device_id','operating_mode','min_position','max_position',
             'current_limit','velocity_limit','acceleration_limit')
PROFILE_KEYS=('goal_current','profile_acceleration','profile_velocity')

def nominal_gap(position):
    angle=max(0.0,min(1.0,position/MAX_POSITION))*MAX_FINGER_ANGLE
    def linkage(theta):
        return 2*(.008+.0493634*math.cos(theta)-.0285*math.sin(theta)-.0039)*1000
    closed=linkage(MAX_FINGER_ANGLE)
    opened=linkage(0)
    return max(0.0,min(MAX_GAP_MM,MAX_GAP_MM*(linkage(angle)-closed)/(opened-closed)))

def gap_position(gap_mm):
    if not isinstance(gap_mm,(int,float)) or not math.isfinite(gap_mm) or not 0<=gap_mm<=MAX_GAP_MM:
        raise ValueError('핑거 간격은 0~106 mm입니다.')
    if gap_mm==0:
        return MAX_POSITION
    # Keep the gap at least as wide as requested in the nominal linkage model.
    low,high=0,MAX_POSITION
    while low<high:
        mid=(low+high+1)//2
        if nominal_gap(mid)>=gap_mm:
            low=mid
        else:
            high=mid-1
    return low

class Gripper:
    def __init__(self,node,namespace,config):
        self.config=config
        self.lock=threading.RLock()
        self.current_publisher=node.create_publisher(Float64,namespace+'/solbin/gripper/current_ma',10)
        self.current_sample=None
        self.configuration_sample=None
        self.verified_profile=None
        self.client=node.create_client(FlangeExchange,namespace+'/solbin/flange_exchange') if FlangeExchange else None

    def exchange(self, packet):
        if not self.client or not self.client.service_is_ready():
            raise RuntimeError('Flange RS485 브리지 미연결')
        request=FlangeExchange.Request()
        request.port=1
        request.legacy_open=bool(self.config.get('legacy_open',False))
        request.baudrate=int(self.config.get('baud_rate') or 0)
        request.packet=list(packet)
        future=self.client.call_async(request)
        deadline=time.monotonic()+6
        while not future.done() and time.monotonic()<deadline:
            time.sleep(.02)
        if not future.done():
            self.client.remove_pending_request(future)
            raise RuntimeError('그리퍼 응답 시간 초과')
        reply=future.result()
        if not reply.success:
            raise RuntimeError(reply.message)
        return reply.reply

    def publish_current(self, current):
        current=float(current)
        self.current_sample=(time.monotonic(),current)
        message=Float64()
        message.data=current
        self.current_publisher.publish(message)

    def read_current(self,device_id):
        # Recording polls must not compete with an active gripper command.
        if not self.lock.acquire(blocking=False):
            return None
        try:
            return self.read(device_id,'present_current')
        except Exception:
            self.invalidate_configuration()
            raise
        finally:
            self.lock.release()

    def motion_feedback(self,device_id):
        try:
            words=response_words(self.exchange(read_holding(device_id,285,7)),device_id,7)
            data={}
            for key in ('moving','present_current','present_position'):
                address,length=REGISTERS[key]
                data[key]=value(words[address//2-285:],address,length,signed=key!='moving')
            self.publish_current(data['present_current'])
            return data
        except Exception:
            # A telemetry failure must not pretend the current is zero or
            # discard the ability to verify the actual position.
            data={key:self.read_retry(device_id,key) for key in ('moving','present_position')}
            try:
                data['present_current']=self.read(device_id,'present_current')
            except Exception:
                data['present_current']=None
            return data

    def read(self,device_id,key):
        address,length=REGISTERS[key]
        register=address//2
        count=(address%2+length+1)//2
        reply=self.exchange(read_holding(device_id,register,count))
        result=value(response_words(reply,device_id,count),address,length,signed=key in ('present_current','present_position','goal_position'))
        if key=='present_current':
            self.publish_current(result)
        return result

    def read_retry(self,device_id,key):
        for attempt in range(2):
            try:
                return self.read(device_id,key)
            except Exception:
                if attempt:
                    raise
                time.sleep(.1)

    def connection_key(self,device_id):
        return device_id,self.config.get('legacy_open'),self.config.get('baud_rate')

    def invalidate_configuration(self):
        self.configuration_sample=None
        self.verified_profile=None

    def read_group(self,device_id,register,count,keys):
        words=response_words(self.exchange(read_holding(device_id,register,count)),device_id,count)
        data={}
        for key in keys:
            address,length=REGISTERS[key]
            data[key]=value(words[address//2-register:],address,length,
                            signed=key in ('present_current','present_position','goal_position'))
            if key=='present_current':
                self.publish_current(data[key])
        return data

    def check(self,device_id):
        with self.lock:
            self.invalidate_configuration()
            return self._check(device_id)

    def _check(self,device_id,essential_only=False):
        # Read model and mode together, then validate identity before continuing.
        identity_keys=('model','operating_mode') if essential_only else ('model','operating_mode','firmware')
        try:
            state=self.read_group(device_id,0,6,identity_keys)
        except Exception:
            state={key:self.read_retry(device_id,key) for key in identity_keys}
        model=state.pop('model')
        if model!=MODEL_NUMBER:
            raise RuntimeError(f'모델 번호 불일치: {model}')
        state.update(model_number=model,device_id=device_id)
        groups=[
            (256,4,('torque','hardware_error')),
            (285,7,('moving','present_current','present_position')),
            (19,5,('current_limit','acceleration_limit','velocity_limit')),
            (24,4,('max_position','min_position')),
            (275,7,PROFILE_KEYS),
        ]
        if not essential_only:
            groups.append((282,2,('goal_position',)))
        errors=[]
        for register,count,keys in groups:
            try:
                state.update(self.read_group(device_id,register,count,keys))
            except Exception:
                for key in keys:
                    try:
                        state[key]=self.read_retry(device_id,key)
                    except Exception as error:
                        errors.append(f'{key}: {error}')
        state['partial']=bool(errors)
        if errors:
            state['read_error']='; '.join(errors)
        if 'present_position' in state:
            state['gap_mm_estimated']=round(nominal_gap(state['present_position']),1)
        if not state['partial'] and all(key in state for key in CONFIG_KEYS):
            self.configuration_sample=(self.connection_key(device_id),time.monotonic(),{key:state[key] for key in CONFIG_KEYS})
            if all(key in state for key in PROFILE_KEYS):
                self.verified_profile=tuple(state[key] for key in PROFILE_KEYS)
        return state

    def command_state(self,device_id):
        cached=self.configuration_sample
        if not cached or cached[0]!=self.connection_key(device_id) or time.monotonic()-cached[1]>CONFIG_CACHE_SECONDS:
            self.invalidate_configuration()
            return self._check(device_id,essential_only=True)
        state=dict(cached[2])
        state.update(self.read_group(device_id,256,4,('torque','hardware_error')))
        # A power cycle or torque-off may invalidate the cached drive settings.
        if not state['torque']:
            self.invalidate_configuration()
            return self._check(device_id,essential_only=True)
        state.update(self.motion_feedback(device_id))
        return state

    def write_checked(self, packet):
        # A failed acknowledgement may mean the command was applied. Do not
        # blindly retransmit a physical command, especially torque or position.
        validate_write_reply(self.exchange(packet),packet)

    def move(self,device_id,action,gap_mm=0):
        with self.lock:
            try:
                return self._move(device_id,action,gap_mm)
            except Exception:
                self.invalidate_configuration()
                raise

    def _move(self,device_id,action,gap_mm):
        if not self.config.get('control_verified'):
            raise RuntimeError('그리퍼 위치 및 안전 프로파일 확인 필요')
        target_close=gap_position(gap_mm)
        state=self.command_state(device_id)
        required=('hardware_error','moving','torque','operating_mode','present_position','min_position','max_position','current_limit','velocity_limit','acceleration_limit')
        if any(key not in state for key in required):
            raise RuntimeError('그리퍼 필수 상태 응답 미수신: '+state.get('read_error',''))
        if state['hardware_error'] or state['moving'] or state['operating_mode']!=5:
            raise RuntimeError('그리퍼 상태 불안정 또는 이동 중')
        open_pos=state['min_position']
        close_pos=min(state['max_position'],target_close)
        current=self.config['goal_current_raw']
        velocity=self.config['profile_velocity']
        accel=self.config['profile_acceleration']
        if not all(isinstance(x,int) for x in (open_pos,close_pos,current,velocity,accel)):
            raise RuntimeError('검증된 정수 그리퍼 보정값 필요')
        if not (state['min_position']<=open_pos<=close_pos<=state['max_position']<=MAX_POSITION
                and 0<current<=state['current_limit'] and 0<velocity<=state['velocity_limit'] and 0<accel<=state['acceleration_limit']):
            raise RuntimeError('그리퍼 프로파일 또는 목표가 장치 한계를 초과')
        if action=='toggle':
            # From fully open, close to the requested minimum. From any
            # other position, the next toggle opens fully.
            action='close' if abs(state['present_position']-open_pos)<=15 else 'open'
        if action not in ('open','close'):
            raise ValueError('지원하지 않는 그리퍼 동작')
        target=open_pos if action=='open' else close_pos

        # Apply low current and bounded speed before energizing the actuator.
        profile=(current,accel,velocity)
        if self.verified_profile!=profile:
            for packet in (write_register(device_id,275,current),write_pair(device_id,278,accel),
                           write_pair(device_id,280,velocity)):
                self.write_checked(packet)
            self.verified_profile=profile
        if not state['torque']:
            self.write_checked(write_pair(device_id,282,state['present_position']))
            self.write_checked(write_register(device_id,256,1))
            if self.read_retry(device_id,'torque')!=1:
                raise RuntimeError('토크 활성화 응답 확인 실패')
        self.write_checked(write_pair(device_id,282,target))
        deadline=time.monotonic()+35
        actual=state['present_position']
        while time.monotonic()<deadline:
            feedback=self.motion_feedback(device_id)
            actual=feedback['present_position']
            if abs(actual-target)<=15:
                return {'model_number':MODEL_NUMBER,'device_id':device_id,'present_position':actual,
                        'goal_position':target,'torque':1,'moving':0,'hardware_error':0,'present_current':feedback['present_current'],
                        'gap_mm_estimated':round(nominal_gap(actual),1),'target_gap_mm':gap_mm if action=='close' else MAX_GAP_MM,
                        'action':action,'partial':False}
            if not feedback['moving']:
                raise RuntimeError(f'목표 위치 미도달: 현재 위치 {actual}, 목표 {target}. 접촉 또는 오류 확인.')
            time.sleep(.05)
        raise RuntimeError(f'그리퍼 위치 도달 시간 초과: 현재 {actual}, 목표 {target}')
