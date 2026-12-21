"""Modbus RTU frame handling for the RH-P12-RN(A) control table.
Based on the provided e0509_gripper_description example, with the vendor
manual's zero-based register mapping, response CRC, and word-order checks.
"""
import struct

def crc16(payload):
    crc=0xffff
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc=(crc>>1)^0xa001 if crc&1 else crc>>1
    return crc

def frame(payload):
    return payload+struct.pack('<H',crc16(payload))

def read_holding(device_id,register,count):
    if not 1<=device_id<=247 or not 0<=register<=65535 or not 1<=count<=8:
        raise ValueError('Modbus ID/register/count out of range')
    return frame(struct.pack('>BBHH',device_id,3,register,count))

def response_words(raw,device_id,count):
    data=bytes(raw)
    if len(data)<5 or data[0]!=device_id or crc16(data[:-2])!=int.from_bytes(data[-2:],'little'):
        raise RuntimeError('Modbus 응답 ID/CRC 오류')
    if data[1]&0x80:
        raise RuntimeError(f'Modbus exception {data[2]}')
    if data[1]!=3 or data[2]!=2*count or len(data)!=5+2*count:
        raise RuntimeError('Modbus 응답 길이 오류')
    return struct.unpack(f'>{count}H',data[3:-2])

def value(words,byte_address,size,signed=False):
    # ROBOTIS register pairs store low word first; Modbus register bytes use big endian.
    combined=sum(word<<(16*i) for i,word in enumerate(words))
    combined >>= 8 if byte_address%2 else 0
    bits=size*8
    combined &= (1<<bits)-1
    return combined-(1<<bits) if signed and combined&(1<<(bits-1)) else combined

def write_register(device_id,register,amount):
    if not 1<=device_id<=247 or not 0<=register<=65535 or not 0<=amount<=65535:
        raise ValueError('Modbus single register out of range')
    return frame(struct.pack('>BBHH',device_id,6,register,amount))

def write_pair(device_id,register,amount):
    if not 1<=device_id<=247 or not 0<=register<=65534 or not 0<=amount<=0xffffffff:
        raise ValueError('Modbus register pair out of range')
    return frame(struct.pack('>BBHHBHH',device_id,16,register,2,4,amount&0xffff,amount>>16))

def validate_write_reply(raw,request):
    data=bytes(raw)
    expected=request if request[1]==6 else frame(request[:6])
    if data!=expected:
        raise RuntimeError('Modbus 쓰기 응답 불일치')
