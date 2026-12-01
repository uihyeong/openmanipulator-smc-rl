"""관절 목표각으로 천천히 이동 (hardware.launch.py 위치 제어 사용).

사용:
  python3 move_joints.py 0 0 0 0            # joint1~4 목표각 [rad]
  python3 move_joints.py --signcheck        # 0 자세 → 관절 하나씩 +0.3 rad → 0 (Enter로 진행)
  python3 move_joints.py --speed 0.15 ...   # 최대 관절 속도 [rad/s], 기본 0.2

/joint_states 의 관절 순서는 joint2, joint3, joint1, joint4 라서 이름으로 다시 정렬한다.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
# URDF 관절 한계 [rad] (open_manipulator_x.urdf.xacro), 여유 0.05 rad
LIMITS = [(-math.pi, math.pi), (-1.5, 1.5), (-1.5, 1.4), (-1.7, 1.97)]
MARGIN = 0.05
MIN_DURATION = 5.0
SIGN_STEP = 0.3
SIGN_EXPECT = {
    'joint1': '위에서 내려다볼 때 반시계 방향으로 돈다 (팔 앞쪽이 로봇 기준 왼쪽으로)',
    'joint2': '위팔이 앞으로 숙여진다',
    'joint3': '아래팔이 아래로 내려간다',
    'joint4': '집게 끝이 아래로 숙여진다',
}


class Mover(Node):
    def __init__(self):
        super().__init__('move_joints')
        self.q = None
        self.t_js = 0.0
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.ac = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

    def _js(self, m):
        d = dict(zip(m.name, m.position))
        if all(j in d for j in JOINTS):
            self.q = [d[j] for j in JOINTS]
            self.t_js = time.monotonic()

    def wait_state(self, timeout=5.0):
        t0 = time.monotonic()
        while self.q is None or time.monotonic() - self.t_js > 0.5:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > timeout:
                raise RuntimeError('/joint_states 가 들어오지 않음 (ROS_DOMAIN_ID 확인)')
        return list(self.q)

    def move(self, target, speed):
        for j, (v, (lo, hi)) in enumerate(zip(target, LIMITS)):
            if not (lo + MARGIN <= v <= hi - MARGIN):
                raise ValueError(f'{JOINTS[j]} 목표 {v:.3f} rad 가 한계 [{lo:.2f}, {hi:.2f}] 밖')
        q0 = self.wait_state()
        dq = max(abs(a - b) for a, b in zip(target, q0))
        dur = max(MIN_DURATION, dq / speed)
        print(f'  현재 {fmt(q0)}\n  목표 {fmt(target)}  ({dur:.1f} s)')
        if not self.ac.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('arm_controller 액션 서버 없음')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in target]
        pt.velocities = [0.0] * 4
        pt.time_from_start = Duration(sec=int(dur), nanosec=int((dur % 1) * 1e9))
        goal.trajectory.points = [pt]
        fut = self.ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if not gh.accepted:
            raise RuntimeError('목표가 거부됨')
        rf = gh.get_result_async()
        t_end = time.monotonic() + dur + 5.0
        while not rf.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.monotonic() - self.t_js > 0.5:
                gh.cancel_goal_async()
                raise RuntimeError('이동 중 /joint_states 끊김 → 취소')
            if time.monotonic() > t_end:
                gh.cancel_goal_async()
                raise RuntimeError('시간 초과 → 취소')
        time.sleep(0.5)
        q1 = self.wait_state()
        err = [math.degrees(a - b) for a, b in zip(q1, target)]
        print(f'  도착 {fmt(q1)}  오차 [deg] ' + ' '.join(f'{e:+.2f}' for e in err)
              + f'  (error_code {rf.result().result.error_code})')
        return q1


def fmt(q):
    return '[' + ', '.join(f'{v:+.3f}' for v in q) + '] rad'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('target', nargs='*', type=float)
    ap.add_argument('--signcheck', action='store_true')
    ap.add_argument('--speed', type=float, default=0.2)
    a = ap.parse_args()
    if a.speed > 0.5:
        sys.exit('speed 는 0.5 rad/s 이하로')
    if not a.signcheck and len(a.target) != 4:
        sys.exit('목표각 4개를 주거나 --signcheck')

    rclpy.init()
    n = Mover()
    try:
        if not a.signcheck:
            n.move(a.target, a.speed)
            return
        zero = [0.0, 0.0, 0.0, 0.0]
        print('0 자세로 이동 (URDF 기준: 위팔은 위로 똑바로, 아래팔·집게는 앞쪽 수평)')
        n.move(zero, a.speed)
        for j, name in enumerate(JOINTS):
            input(f'\n[Enter] {name} 을 +{SIGN_STEP} rad (약 {math.degrees(SIGN_STEP):.0f}°) 움직임. '
                  f'URDF 예상: {SIGN_EXPECT[name]}')
            t = list(zero); t[j] = SIGN_STEP
            n.move(t, a.speed)
            input(f'[Enter] 0 자세로 되돌림')
            n.move(zero, a.speed)
        print('\n끝. 0 자세에 있음.')
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
