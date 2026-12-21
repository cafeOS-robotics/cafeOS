"""Identify usable RGB V4L2 capture nodes, excluding depth and metadata nodes."""
import fcntl
import glob
import os
from pathlib import Path
import struct

COLOR_FOURCC={'MJPG','YUYV','UYVY','RGB3','BGR3','NV12','NV21','YU12','YV12','H264'}


def pixel_formats(path):
    descriptor=os.open(path,os.O_RDONLY|os.O_NONBLOCK)
    try:
        formats=set()
        for index in range(64):
            buffer=bytearray(64)
            struct.pack_into('<II',buffer,0,index,1)  # V4L2_BUF_TYPE_VIDEO_CAPTURE
            try:
                fcntl.ioctl(descriptor,0xc0405602,buffer,True)  # VIDIOC_ENUM_FMT
            except OSError:
                break
            formats.add(bytes(buffer[44:48]).decode('ascii','replace'))
        return formats
    finally:
        os.close(descriptor)


def rgb_devices():
    devices=[]
    stable_paths=sorted(glob.glob('/dev/v4l/by-id/*'))
    for path in sorted(glob.glob('/dev/video*')):
        sysfs=Path('/sys/class/video4linux')/Path(path).name
        try:
            name=(sysfs/'name').read_text().strip()
            formats=pixel_formats(path)
            if not COLOR_FOURCC.intersection(formats):
                continue
            realsense='realsense' in name.lower()
            if realsense:
                # D455f exposes depth/IR on interface 00 and RGB on 03.
                interface=(sysfs/'device/bInterfaceNumber').read_text().strip()
                if interface!='03' or 'YUYV' not in formats:
                    continue
            stable=next((candidate for candidate in stable_paths if os.path.realpath(candidate)==path),path)
            label=f'RealSense · RGB Color ({path})' if realsense else f'{name} ({path})'
            devices.append({'id':stable,'label':label,'realsense':realsense})
        except OSError:
            continue
    return sorted(devices,key=lambda device: not device['realsense'])


def preferred_rgb_profile(path):
    """Prefer 848×480 at 60 FPS, falling back to the fastest supported mode."""
    descriptor=os.open(path,os.O_RDONLY|os.O_NONBLOCK)
    fourcc=int.from_bytes(b'YUYV','little')
    modes=[]
    try:
        for index in range(64):
            size=bytearray(44)
            struct.pack_into('<II',size,0,index,fourcc)
            try:
                fcntl.ioctl(descriptor,0xc02c564a,size,True)
            except OSError:
                break
            kind,width,height=struct.unpack_from('<III',size,8)
            if kind!=1:
                continue
            for rate_index in range(64):
                interval=bytearray(52)
                struct.pack_into('<IIII',interval,0,rate_index,fourcc,width,height)
                try:
                    fcntl.ioctl(descriptor,0xc034564b,interval,True)
                except OSError:
                    break
                kind,numerator,denominator=struct.unpack_from('<III',interval,16)
                if kind==1 and numerator:
                    modes.append((denominator/numerator,width,height))
    finally:
        os.close(descriptor)
    if not modes:
        return None
    preferred=(60.0,848,480)
    fps,width,height=preferred if preferred in modes else max(modes,key=lambda entry:(entry[0],entry[1]*entry[2]))
    return {'fps':fps,'width':width,'height':height}
