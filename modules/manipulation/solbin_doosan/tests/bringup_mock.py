"""Lifecycle tests with a mock launch process, never starting real hardware."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from bringup import BringupManager, LaunchProcess

class BringupTests(unittest.TestCase):
    def setUp(self):
        self.node=Mock()
        self.node.config={'namespace':'dsr01'}
        self.node.status.return_value={'state':1,'planning':'대기'}
        self.node.get_node_names_and_namespaces.return_value=[]
        self.manager=BringupManager(ROOT,self.node)
        self.body={'host':'192.0.2.10','namespace':'dsr01','approved':True}

    def test_no_approval(self):
        with patch.object(self.manager,'_start') as start:
            self.assertFalse(self.manager.operate('start',{**self.body,'approved':False})['ok'])
            start.assert_not_called()

    def test_duplicate_conflict(self):
        existing=LaunchProcess(123,'42','dsr01','192.0.2.10',False)
        with patch.object(self.manager,'processes',return_value=[existing]), patch('bringup.subprocess.Popen') as launch:
            response=self.manager.operate('start',self.body)
            self.assertFalse(response['ok'])
            launch.assert_not_called()

    def test_stop_and_restart(self):
        with patch.object(self.manager,'_stop') as stop, patch.object(self.manager,'_start',return_value='ready') as start, patch.object(self.manager,'prepare_connected',return_value={'ok':True}):
            self.assertTrue(self.manager.operate('restart',self.body)['ok'])
            stop.assert_called_once_with('192.0.2.10','dsr01')
            start.assert_called_once_with('192.0.2.10','dsr01')
            self.node.detach.assert_called_once()

    def test_process_started_only_after_no_conflict(self):
        proc=Mock()
        proc.poll.return_value=None
        with patch.object(self.manager,'processes',return_value=[]), patch.object(self.manager,'graph_has',side_effect=[False,False,False,True]), patch('bringup.subprocess.Popen',return_value=proc) as launch, patch.object(self.manager,'prepare_connected',return_value={'ok':True}):
            response=self.manager.operate('start',self.body)
            self.assertTrue(response['ok'])
            args=launch.call_args.args[0]
            self.assertIn('mode:=real',args)
            self.assertIn('name:=dsr01',args)
            self.node.attach.assert_called_once()

    def test_connection_automatically_prepares_controller_servo_and_gripper(self):
        self.node.config['gripper']={'connection_verified':True,'device_id':1,'legacy_open':True,'baud_rate':57600}
        initial={'connected':True,'moveit':True,'state':1,'mode':1,'motion_enabled':False,
                 'tool_model':{'valid':True},'controllers':{},'action_ready':False,'jog':{'ready':False}}
        ready={**initial,'controllers':{'dsr_moveit_controller':'active'},'action_ready':True,'jog':{'ready':True}}
        self.node.status.side_effect=[initial,ready,ready]
        self.node.prepare_connection_gripper.return_value=True
        self.node.check_gripper.return_value={'ok':True}
        self.node.connect_realsense.return_value={'ok':True}
        with patch.object(self.manager,'ensure_servo'),patch('bringup.time.sleep'):
            response=self.manager.prepare_connected('192.0.2.10','dsr01')
        self.assertTrue(response['ok'])
        self.node.prepare_connection_controller.assert_called_once()
        self.node.prepare_connection_gripper.assert_called_once()
        self.node.check_gripper.assert_called_once()

    def test_moving_refused(self):
        self.node.status.return_value={'state':2}
        with patch.object(self.manager,'_stop') as stop:
            self.assertFalse(self.manager.operate('stop',self.body)['ok'])
            stop.assert_not_called()

if __name__=='__main__':
    unittest.main()
