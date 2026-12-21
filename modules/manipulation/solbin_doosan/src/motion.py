"""MoveIt trajectory execution with ROS action results and cancellation."""
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
import math
import threading
import time

JOINTS = {f'joint_{i}' for i in range(1,7)}

E0509_FLANGE_LEVERS = {
    'joint_1':.9185,'joint_2':.9185,'joint_3':.5455,'joint_4':.1725,'joint_5':.1725,'joint_6':0.0,
}

def limit_flange_speed(trajectory, max_speed_m_s=.03):
    """Retiming by a conservative bound on the interpolated Cartesian speed."""
    def seconds(point):
        return point.time_from_start.sec+point.time_from_start.nanosec/1e9
    points=trajectory.points
    if len(points)<2:
        return 1.0
    bound=0.0
    for first,last in zip(points,points[1:]):
        interval=seconds(last)-seconds(first)
        if interval<=0:
            raise ValueError('원점 경로 시간 오류')
        segment_bound=0.0
        for index,name in enumerate(trajectory.joint_names):
            start,end=first.positions[index],last.positions[index]
            if len(first.velocities)==len(last.velocities)==6:
                v0,v1=first.velocities[index],last.velocities[index]
                if len(first.accelerations)==len(last.accelerations)==6:
                    a0,a1=first.accelerations[index],last.accelerations[index]
                    controls=[start,start+v0*interval/5,
                              start+2*v0*interval/5+a0*interval**2/20,
                              end-2*v1*interval/5+a1*interval**2/20,
                              end-v1*interval/5,end]
                else:
                    controls=[start,start+v0*interval/3,end-v1*interval/3,end]
            else:
                controls=[start,end]
            # A Bezier derivative lies in the convex hull of its velocity controls.
            velocity=max(abs((b-a)*(len(controls)-1)/interval)
                         for a,b in zip(controls,controls[1:]))
            segment_bound+=E0509_FLANGE_LEVERS[name]*velocity
        bound=max(bound,segment_bound)
    factor=max(1.0,bound/max_speed_m_s)
    for point in points:
        duration=round(seconds(point)*factor*1e9)
        point.time_from_start.sec,point.time_from_start.nanosec=divmod(duration,1_000_000_000)
        point.velocities=[value/factor for value in point.velocities]
        point.accelerations=[value/(factor*factor) for value in point.accelerations]
    return factor

class TrajectoryExecutor:
    def __init__(self,node,namespace):
        self.client=ActionClient(node,FollowJointTrajectory,
            namespace+'/dsr_moveit_controller/follow_joint_trajectory')
        self.lock=threading.Lock()
        self.goal=None
        self.cancelled=threading.Event()

    def ready(self):
        return self.client.server_is_ready()

    def cancel(self):
        self.cancelled.set()
        with self.lock:
            if self.goal:
                self.goal.cancel_goal_async()

    def destroy(self):
        self.cancel()
        self.client.destroy()

    def execute(self,trajectory,healthy,max_duration=20):
        if set(trajectory.joint_names)!=JOINTS or not trajectory.points:
            return False,'유효하지 않은 6축 궤적'
        last=-1.0
        for point in trajectory.points:
            timestamp=point.time_from_start.sec+point.time_from_start.nanosec/1e9
            if timestamp<=last or len(point.positions)!=6 or not all(map(math.isfinite,point.positions)):
                return False,'유효하지 않은 궤적 시간 또는 좌표'
            last=timestamp
        if last<=0 or last>max_duration:
            return False,'궤적 시간 범위 초과'
        self.cancelled.clear()
        if not self.ready() or not healthy():
            return False,'실행 조건 불충족'
        goal=FollowJointTrajectory.Goal()
        goal.trajectory=trajectory
        # ExecuteTrajectory may return before the physical controller has accepted
        # the goal. The controller's action result is authoritative here.
        pending=self.client.send_goal_async(goal)
        deadline=time.monotonic()+3
        while not pending.done() and time.monotonic()<deadline:
            if not healthy():
                self.cancelled.set()
            time.sleep(.02)
        if not pending.done():
            # A late accepted goal must be cancelled.
            def cancel_late(future):
                handle=future.result()
                if handle.accepted:
                    handle.cancel_goal_async()
            pending.add_done_callback(cancel_late)
            return False,'컨트롤러 승인 타임아웃'
        handle=pending.result()
        if not handle.accepted:
            return False,'컨트롤러가 궤적 거부'
        with self.lock:
            self.goal=handle
        try:
            if self.cancelled.is_set() or not healthy():
                self.cancel()
                return False,'실행 중단 요청'
            done=handle.get_result_async()
            deadline=time.monotonic()+last+5
            while not done.done():
                if self.cancelled.is_set() or not healthy() or time.monotonic()>deadline:
                    self.cancel()
                    return False,'실행 중단 요청 / 상태 이상 / 타임아웃'
                time.sleep(.02)
            outcome=done.result()
            ok=outcome.status==GoalStatus.STATUS_SUCCEEDED and outcome.result.error_code==0
            return ok, '컨트롤러 실행 완료' if ok else f'컨트롤러 오류 {outcome.result.error_code}: {outcome.result.error_string}'
        finally:
            with self.lock:
                self.goal=None
