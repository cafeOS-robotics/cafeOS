"""Render a read-only RViz model using the vendor arm and gripper meshes."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import xacro

ROOT = Path(__file__).resolve().parent

def tool_settings():
    return json.loads((ROOT.parent/'config/settings.json').read_text())['tool_mount']

def vector_string(values):
    return ' '.join(str(value) for value in values)

def mount_defaults():
    settings=tool_settings()
    return vector_string(settings['xyz_m']),vector_string(settings['rpy_rad'])

def create_model(mount_xyz=None, mount_rpy=None, static_fingers=True, collision_envelope=False):
    settings=tool_settings()
    default_xyz,default_rpy=mount_defaults()
    mount_xyz=mount_xyz or default_xyz
    mount_rpy=mount_rpy or default_rpy
    document = xacro.process_file(str(ROOT/'e0509_rh_p12_rn_a.urdf.xacro'),
        mappings={'mesh_dir':(ROOT/'meshes/rh_p12_rn_a').as_uri(), 'mount_xyz':mount_xyz, 'mount_rpy':mount_rpy,
                  'adapter_visual_radius':str(settings['adapter_visual_radius_m']),
                  'adapter_collision_radius':str(settings['adapter_collision_radius_m'])})
    robot = ET.fromstring(document.toxml())
    if static_fingers:
        # RViz has no measured gripper state. A fixed, zero-angle illustration
        # avoids publishing fabricated JointState values or control interfaces.
        for joint in robot.findall('joint'):
            if joint.get('name','').startswith('rh_'):
                joint.set('type','fixed')
                for tag in ('limit','axis','dynamics','mimic'):
                    child=joint.find(tag)
                    if child is not None:
                        joint.remove(child)
    if collision_envelope:
        # The finger joint state is not measured. Replace individual finger
        # collision meshes with a single conservative box covering their sweep.
        for link in robot.findall('link'):
            if link.get('name') in ('rh_p12_rn_base','rh_p12_rn_l1','rh_p12_rn_l2','rh_p12_rn_r1','rh_p12_rn_r2'):
                for collision in link.findall('collision'):
                    link.remove(collision)
        base=robot.find("link[@name='rh_p12_rn_base']")
        collision=ET.SubElement(base,'collision',{'name':'gripper_swept_collision'})
        ET.SubElement(collision,'origin',{'xyz':vector_string(settings['gripper_collision_center_m']),'rpy':'0 0 0'})
        geometry=ET.SubElement(collision,'geometry')
        ET.SubElement(geometry,'box',{'size':vector_string(settings['gripper_collision_box_m'])})
    return ET.tostring(robot,encoding='unicode')

if __name__ == '__main__':
    print(create_model())
