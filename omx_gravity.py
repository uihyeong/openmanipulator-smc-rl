"""OpenMANIPULATOR-X 중력 토크 G(q) [N*m] (export_gravity.m 이 8차와 같은 URDF 모델로 만든 파일, 직접 고치지 말 것).

q: 관절각 4개 [rad] (joint1~joint4, ROS /joint_states 와 같은 순서·부호여야 함 -> 9차에서 확인)
payload_kg: 집게 끝(end_effector_link)에 단 물체 질량 [kg]
집게 손가락 링크(gripper_left/right_link) 질량은 5~8차 모델처럼 빠져 있다.
"""
from math import sin, cos


def gravity_torque(q, payload_kg=0.0):
    gl1 = 0.0
    gp1 = 0.0
    gl2 = 0.06213413747*sin(q[1] + q[2])*sin(q[3]) - 0.2926719364*cos(q[1] + q[2]) - 0.0002918734589*sin(q[1] + q[2]) - 0.06213413747*cos(q[1] + q[2])*cos(q[3]) - 0.01252924967*cos(q[1] + q[2])*sin(q[3]) - 0.01252924967*sin(q[1] + q[2])*cos(q[3]) - 0.4911781976*cos(q[1] - 1.409270842)
    gp2 = - 1.23606*cos(q[1] + q[2] + q[3]) - 1.27756184*cos(q[1] - 1.385448377) - 1.21644*cos(q[1] + q[2])
    gl3 = 0.06213413747*sin(q[1] + q[2])*sin(q[3]) - 0.0002918734589*sin(q[1] + q[2]) - 0.06213413747*cos(q[1] + q[2])*cos(q[3]) - 0.01252924967*cos(q[1] + q[2])*sin(q[3]) - 0.01252924967*sin(q[1] + q[2])*cos(q[3]) - 0.2926719364*cos(q[1] + q[2])
    gp3 = - 1.23606*cos(q[1] + q[2] + q[3]) - 1.21644*cos(q[1] + q[2])
    gl4 = -0.06338480209*cos(q[1] + q[2] + q[3] - 0.1989800603)
    gp4 = -1.23606*cos(q[1] + q[2] + q[3])
    return [gl1 + payload_kg*gp1, gl2 + payload_kg*gp2, gl3 + payload_kg*gp3, gl4 + payload_kg*gp4]
