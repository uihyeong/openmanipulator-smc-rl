"""9차 ②③: DynamixelSDK로 직접 붙어 전류(토크) 제어. hardware.launch.py 를 끈 상태에서만 실행.

  # ② 주기 측정: 목표 전류 0 (전류 모드 관절은 힘이 빠지므로 손으로 받친다)
  python3 current_control.py --mode zero --joints 14 --start 0,0,0,0
  python3 current_control.py --mode zero --joints 14 --start 0,0,0,0 --period 0   # 쉬지 않고 반복
  # ③ 중력 버티기: 중력 토크만큼 전류를 준다 (손목부터)
  python3 current_control.py --mode gravity --joints 14 --start 0,0,0,0 --scale 0.5
  # 토크만 끄기 (hardware.launch.py 는 토크가 켜져 있으면 시작하지 않는다)
  python3 current_control.py --release

hardware.launch.py 는 꺼질 때 토크를 끄므로(팔이 떨어짐) 이 스크립트는 팔이 쉬는 자세에서 시작하는 걸 전제로 한다.

동작 순서
  1. ID 11~14 의 Operating Mode, Current Limit, Torque Enable, Return Delay Time, Profile 값을 읽어 기록한다.
  2. 11~14 를 위치 제어(모드 3)로 지금 자리에 붙잡는다. --start 가 있으면 그 자세로 천천히 옮긴다.
  3. --joints 관절은 토크를 끄고 모드 0(전류 제어), Current Limit 을 --limit-ma 로 바꾼 뒤 토크를 켠다.
  4. 매 반복: Sync Read(전류·속도·위치) → 목표 전류 계산 → Sync Write(Goal Current). 시간 간격을 기록한다.
  5. 끝나거나 안전장치가 걸리면: 전류 모드 관절을 원래 모드·Current Limit 으로 되돌려 그 자리를 붙잡는다.
     자동으로 다른 자세로 움직이지 않는다. 옮길 때는 알린 뒤 --move 로 따로 실행한다.
     그다음 Enter 를 누르면 11~14 토크를 끈다.
  gravity 모드의 시작 배율(--scale)은 1.0 이하만 허용한다. 더 큰 값은 --scale-end 로 천천히 올린다.

  python3 current_control.py --move 0,0,0,0     # 위치 제어로 천천히 옮기고 붙잡은 채 종료
집게(ID 15)는 건드리지 않는다.
"""
import argparse
import csv
import json
import math
import os
import subprocess
import sys
import time

from dynamixel_sdk import (COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler,
                           PortHandler)

from omx_gravity import gravity_torque

# XM430-W350 Protocol 2.0 (dynamixel_hardware_interface/param/dxl_model/xm430_w350.model 과 같음)
ADDR_RETURN_DELAY = 9
ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_ACCEL = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_CURRENT = 126   # 2 바이트, 이어서 Present Velocity(128, 4) · Present Position(132, 4)
READ_LEN = 10

MODE_CURRENT = 0
MODE_POSITION = 3

CURRENT_UNIT_MA = 2.69                 # Goal/Present Current 1 단위 [mA]
POS_UNIT_RAD = 2 * math.pi / 4096      # ROS 하드웨어 인터페이스와 같은 변환: rad = raw*단위 - pi
VEL_UNIT_RADS = 0.229 * 2 * math.pi / 60

ARM_IDS = [11, 12, 13, 14]             # joint1~joint4
JOINT_LIMITS = [(-3.0, 3.0), (-1.45, 1.45), (-1.45, 1.35), (-1.65, 1.9)]   # URDF 한계에서 0.05 rad 여유
PORT = '/dev/ttyUSB0'
BAUD = 1_000_000
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def s32(v):
    return v - 0x100000000 if v & 0x80000000 else v


def raw_to_rad(raw):
    return raw * POS_UNIT_RAD - math.pi


def rad_to_raw(rad):
    return int(round((rad + math.pi) / POS_UNIT_RAD))


def ma_to_raw(ma):
    return int(round(ma / CURRENT_UNIT_MA))


def gravity_current_ma(q, kt, scale, sign, payload):
    """관절 4개의 중력 보상 전류 [mA]. kt [N*m/A], sign 은 URDF 방향과 모터 방향의 부호."""
    g = gravity_torque(q, payload)
    return [sign[i] * scale * g[i] / kt * 1000.0 for i in range(4)]


class Bus:
    def __init__(self, port_name=PORT, baud=BAUD):
        self.port = PortHandler(port_name)
        self.pk = PacketHandler(2.0)
        if not self.port.openPort():
            raise RuntimeError(f'{port_name} 를 열 수 없음')
        if not self.port.setBaudRate(baud):
            raise RuntimeError('통신 속도 설정 실패')

    def _check(self, what, dxl_id, comm, err):
        if comm != COMM_SUCCESS:
            raise RuntimeError(f'ID {dxl_id} {what}: {self.pk.getTxRxResult(comm)}')
        if err:
            print(f'  [경고] ID {dxl_id} {what}: {self.pk.getRxPacketError(err)}')

    def read(self, dxl_id, addr, size):
        fn = {1: self.pk.read1ByteTxRx, 2: self.pk.read2ByteTxRx, 4: self.pk.read4ByteTxRx}[size]
        val, comm, err = fn(self.port, dxl_id, addr)
        self._check(f'read {addr}', dxl_id, comm, err)
        return val

    def write(self, dxl_id, addr, size, val):
        fn = {1: self.pk.write1ByteTxRx, 2: self.pk.write2ByteTxRx, 4: self.pk.write4ByteTxRx}[size]
        val = val & ((1 << (8 * size)) - 1)
        comm, err = fn(self.port, dxl_id, addr, val)
        self._check(f'write {addr}={val}', dxl_id, comm, err)

    def ping(self, dxl_id):
        model, comm, _ = self.pk.ping(self.port, dxl_id)
        return model if comm == COMM_SUCCESS else None

    def close(self):
        self.port.closePort()


def read_retry(bus, dxl_id, addr, size, tries=5):
    """읽기. 응답이 빠지면 다시 읽는다."""
    for n in range(tries):
        try:
            return bus.read(dxl_id, addr, size)
        except RuntimeError:
            if n == tries - 1:
                raise
            time.sleep(0.005)


def write_retry(bus, dxl_id, addr, size, val, tries=5):
    """쓰기. 응답(status packet)이 빠지면 값이 실제로 써졌는지 읽어 보고, 안 써졌으면 다시 쓴다.
    2026-12-07: Current Limit 쓰기 응답이 한 번 빠져(값은 써졌음) 뒤의 토크 켜기를 건너뛰어 아래팔이 처졌다."""
    want = val & ((1 << (8 * size)) - 1)
    for n in range(tries):
        try:
            bus.write(dxl_id, addr, size, val)
            return
        except RuntimeError:
            try:
                if bus.read(dxl_id, addr, size) == want:
                    print(f'  [알림] ID {dxl_id} write {addr} 응답이 빠졌지만 값은 써졌음')
                    return
            except RuntimeError:
                pass
            if n == tries - 1:
                raise
            time.sleep(0.005)


def hold_position(bus, dxl_id, mode_back=MODE_POSITION, current_limit_back=None):
    """토크 끔 → (모드·Current Limit 복원) → 목표 위치 = 현재 위치 → 토크 켬. 튀지 않게 목표 위치를 먼저 쓴다.
    통신 응답이 빠져도 다시 시도하고, Current Limit 복원이 끝내 실패해도 토크는 반드시 다시 켠다."""
    write_retry(bus, dxl_id, ADDR_TORQUE_ENABLE, 1, 0)
    problems = []
    try:
        if read_retry(bus, dxl_id, ADDR_OPERATING_MODE, 1) != mode_back:
            write_retry(bus, dxl_id, ADDR_OPERATING_MODE, 1, mode_back)
    except RuntimeError as e:
        problems.append(f'Operating Mode 복원 실패 ({e})')
    if current_limit_back is not None:
        try:
            write_retry(bus, dxl_id, ADDR_CURRENT_LIMIT, 2, current_limit_back)
        except RuntimeError as e:
            problems.append(f'Current Limit 복원 실패 ({e})')
    pos = s32(read_retry(bus, dxl_id, 132, 4))
    write_retry(bus, dxl_id, ADDR_GOAL_POSITION, 4, pos)
    write_retry(bus, dxl_id, ADDR_TORQUE_ENABLE, 1, 1)
    if problems:
        # 토크는 켜졌다. 모드가 위치 제어가 아니면 붙잡지 못하므로 호출한 쪽이 알리게 예외로 넘긴다.
        raise RuntimeError(f'ID {dxl_id} 토크는 켬, ' + ', '.join(problems))
    return pos


def read_q(bus):
    return [raw_to_rad(s32(read_retry(bus, i, 132, 4))) for i in ARM_IDS]


def set_profile(bus, speed_rads, accel_raw=10):
    """위치 제어 이동 속도 제한 (Profile Velocity, RAM). accel 1 단위 = 214.577 rev/min^2."""
    v = max(1, int(round(speed_rads / VEL_UNIT_RADS)))
    for i in ARM_IDS:
        bus.write(i, ADDR_PROFILE_ACCEL, 4, accel_raw)
        bus.write(i, ADDR_PROFILE_VELOCITY, 4, v)


def move_pose(bus, target, speed_rads, tol=0.03):
    """11~14 가 위치 제어·토크 켜짐 상태일 때 목표 자세로 천천히 이동하고 도착을 기다린다."""
    for k, (lo, hi) in enumerate(JOINT_LIMITS):
        if not (lo <= target[k] <= hi):
            raise ValueError(f'joint{k + 1} 목표 {target[k]:.3f} rad 가 한계 [{lo}, {hi}] 밖')
    q0 = read_q(bus)
    print('  이동 ' + ' '.join(f'{a:+.3f}' for a in q0) + ' → ' + ' '.join(f'{b:+.3f}' for b in target) + ' rad')
    for k, i in enumerate(ARM_IDS):
        bus.write(i, ADDR_GOAL_POSITION, 4, rad_to_raw(target[k]))
    t_end = time.monotonic() + max(abs(a - b) for a, b in zip(q0, target)) / speed_rads + 5.0
    while True:
        q = read_q(bus)
        if max(abs(a - b) for a, b in zip(q, target)) < tol:
            return q
        if time.monotonic() > t_end:
            raise RuntimeError('이동 시간 초과: ' + ' '.join(f'{a:+.3f}' for a in q))
        time.sleep(0.05)


def release(bus, ids):
    for i in ids:
        bus.write(i, ADDR_TORQUE_ENABLE, 1, 0)
    print(f'  ID {ids} 토크 끔')


def latency_timer():
    p = '/sys/bus/usb-serial/devices/ttyUSB0/latency_timer'
    try:
        return open(p).read().strip()
    except OSError:
        return '?'


def ros_driver_running():
    r = subprocess.run(['pgrep', '-f', 'ros2_control_node'], capture_output=True, text=True)
    return r.returncode == 0


def stats_ms(xs):
    if not xs:
        return {}
    s = sorted(xs)
    n = len(s)
    return {'n': n, 'mean': sum(s) / n, 'min': s[0], 'p50': s[n // 2], 'p99': s[min(n - 1, int(n * 0.99))],
            'max': s[-1], 'over10': sum(x > 10.0 for x in s) / n * 100, 'over11': sum(x > 11.0 for x in s) / n * 100}


def fmt_stats(name, st):
    if not st:
        return f'{name}: 데이터 없음'
    return (f"{name}: n={st['n']} 평균 {st['mean']:.2f} ms, 최소 {st['min']:.2f}, 중앙 {st['p50']:.2f}, "
            f"99% {st['p99']:.2f}, 최대 {st['max']:.2f}, 10 ms 초과 {st['over10']:.1f}%, 11 ms 초과 {st['over11']:.1f}%")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['zero', 'gravity'], default='zero')
    ap.add_argument('--joints', default='14', help='전류 제어로 바꿀 ID (쉼표), 예: 14 또는 11,12,13,14')
    ap.add_argument('--duration', type=float, default=5.0, help='반복 시간 [s]')
    ap.add_argument('--period', type=float, default=0.01, help='목표 주기 [s], 0 이면 쉬지 않고 반복')
    ap.add_argument('--limit-ma', type=float, default=300.0, help='전류 상한 [mA] (소프트웨어 + Current Limit)')
    ap.add_argument('--kt', type=float, default=1.8, help='토크/전류 변환값 [N*m/A]')
    ap.add_argument('--scale', type=float, default=1.0, help='중력 보상 배율 (처음엔 0.5 정도)')
    ap.add_argument('--sign', default='1,1,1,1', help='joint1~4 방향 부호 (URDF 대비)')
    ap.add_argument('--payload', type=float, default=0.0, help='집게 끝 물체 질량 [kg]')
    ap.add_argument('--scale-end', type=float, default=None,
                    help='주면 --hold 초 동안 --scale 을 유지한 뒤 끝날 때까지 이 배율로 천천히 바꾼다 (균형점 찾기)')
    ap.add_argument('--hold', type=float, default=1.0, help='--scale-end 를 쓸 때 처음 배율을 유지하는 시간 [s]')
    ap.add_argument('--ramp', type=float, default=0.0,
                    help='목표 전류를 0에서 올리는 시간 [s]. 0 이면 전환 순간부터 계산 전류를 준다')
    ap.add_argument('--pos-guard', type=float, default=0.5, help='시작 위치에서 이만큼 [rad] 벗어나면 중단')
    ap.add_argument('--vel-guard', type=float, default=2.0, help='속도가 이보다 [rad/s] 크면 중단')
    ap.add_argument('--start', default='', help='전류 제어 전에 위치 제어로 옮길 자세 joint1~4 [rad], 예: 0,0,0,0')
    ap.add_argument('--move-speed', type=float, default=0.3, help='위치 제어 이동 속도 [rad/s]')
    ap.add_argument('--move', default='', help='위치 제어로 이 자세 joint1~4 [rad]까지 천천히 옮기고 붙잡은 채 종료')
    ap.add_argument('--release', action='store_true', help='ID 11~14 토크만 끄고 종료')
    ap.add_argument('--yes', action='store_true', help='시작 전 확인 질문 생략')
    a = ap.parse_args()

    active = [int(x) for x in a.joints.split(',') if x.strip()]
    if not active or any(i not in ARM_IDS for i in active):
        sys.exit('--joints 는 11~14 중에서')
    sign = [float(x) for x in a.sign.split(',')]
    if len(sign) != 4:
        sys.exit('--sign 은 4개')
    if not (0 < a.limit_ma <= 1000):
        sys.exit('--limit-ma 는 0 초과 1000 이하 (처음엔 300 이하 권장)')
    start = [float(x) for x in a.start.split(',')] if a.start else None
    if start is not None and len(start) != 4:
        sys.exit('--start 는 4개')
    if not (0 < a.move_speed <= 0.5):
        sys.exit('--move-speed 는 0.5 rad/s 이하')
    for s in (a.scale, a.scale_end):
        if s is not None and not (0 <= s <= 2.0):
            sys.exit('--scale, --scale-end 는 0~2')
    if a.scale_end is not None and a.hold >= a.duration:
        sys.exit('--hold 는 --duration 보다 짧아야 한다')
    if a.mode == 'gravity' and a.scale > 1.0:
        # 2026-12-01: 1.6 배를 한꺼번에 주자 마찰이 바로 풀려 아래팔이 튀어 오름. 시작은 1.0 이하로만.
        sys.exit('--scale(시작 배율)은 1.0 이하. 더 큰 값은 --scale-end 로 천천히 올린다')
    move_to = [float(x) for x in a.move.split(',')] if a.move else None
    if move_to is not None and len(move_to) != 4:
        sys.exit('--move 는 4개')

    def scale_at(t):
        if a.scale_end is None or t <= a.hold:
            return a.scale
        return a.scale + (a.scale_end - a.scale) * min(1.0, (t - a.hold) / (a.duration - a.hold))

    if ros_driver_running():
        sys.exit('ros2_control_node(hardware.launch.py)가 실행 중이다. 먼저 끈다.')

    bus = Bus()
    print(f'포트 {PORT}, {BAUD} bps, latency_timer={latency_timer()}')
    for i in ARM_IDS:
        if bus.ping(i) is None:
            bus.close()
            sys.exit(f'ID {i} 응답 없음 (전원/케이블 확인)')

    if a.release:
        input('11~14 토크를 끕니다. 팔이 떨어지니 받치고 Enter')
        release(bus, ARM_IDS)
        bus.close()
        return

    if move_to is not None:
        try:
            for i in ARM_IDS:
                if not (bus.read(i, ADDR_OPERATING_MODE, 1) == MODE_POSITION
                        and bus.read(i, ADDR_TORQUE_ENABLE, 1) == 1):
                    hold_position(bus, i, MODE_POSITION)
            prof = {i: (bus.read(i, ADDR_PROFILE_ACCEL, 4), bus.read(i, ADDR_PROFILE_VELOCITY, 4)) for i in ARM_IDS}
            set_profile(bus, a.move_speed)
            try:
                # 위치 제어는 중력·마찰 때문에 2° 안팎이 남을 수 있다(관절 2). 0.05 rad(2.9°)까지 도착으로 본다.
                q = move_pose(bus, move_to, a.move_speed, tol=0.05)
                print('  도착 ' + ' '.join(f'{x:+.3f}' for x in q) + ' rad. 위치 제어로 붙잡은 채 종료 (토크 켜짐)')
            except RuntimeError as e:
                print(f'  [알림] 목표에 다 못 감: {e}. 그 자리에서 위치 제어로 붙잡고 있음 (토크 켜짐)')
            finally:
                for i, (acc, vel) in prof.items():
                    bus.write(i, ADDR_PROFILE_ACCEL, 4, acc)
                    bus.write(i, ADDR_PROFILE_VELOCITY, 4, vel)
        finally:
            bus.close()
        return

    # 1. 원래 설정 기록
    orig = {}
    for i in ARM_IDS + [15]:
        try:
            orig[i] = {'operating_mode': bus.read(i, ADDR_OPERATING_MODE, 1),
                       'current_limit': bus.read(i, ADDR_CURRENT_LIMIT, 2),
                       'torque_enable': bus.read(i, ADDR_TORQUE_ENABLE, 1),
                       'return_delay': bus.read(i, ADDR_RETURN_DELAY, 1),
                       'profile_accel': bus.read(i, ADDR_PROFILE_ACCEL, 4),
                       'profile_velocity': bus.read(i, ADDR_PROFILE_VELOCITY, 4)}
        except RuntimeError as e:
            if i == 15:
                print(f'  ID 15 읽기 실패 (무시): {e}')
                continue
            raise
    for i, o in orig.items():
        print(f'  ID {i}: {o}')
    os.makedirs(LOG_DIR, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    base = os.path.join(LOG_DIR, f'current_{stamp}_{a.mode}_{"-".join(map(str, active))}')
    with open(base + '_settings.json', 'w') as f:
        json.dump({'args': vars(a), 'original': orig, 'latency_timer': latency_timer()}, f, indent=1)

    limit_raw = ma_to_raw(a.limit_ma)
    others = [i for i in ARM_IDS if i not in active]
    rest_q = read_q(bus)
    print(f'\n지금 자세: ' + ' '.join(f'{x:+.3f}' for x in rest_q) + ' rad (끝나도 자동으로 돌아오지 않음)')
    if start:
        print(f'시작 자세로 이동: ' + ' '.join(f'{x:+.3f}' for x in start) + f' rad ({a.move_speed} rad/s)')
    print(f'전류 제어: ID {active} (모드 {a.mode}, 상한 {a.limit_ma:.0f} mA = {limit_raw} 단위)'
          f'\n위치로 붙잡을 관절: ID {others}')
    if a.mode == 'zero':
        print('목표 전류가 0이라 전류 제어 관절은 힘이 빠진다. 받쳐 둔다.')
    if not a.yes:
        input('준비되면 Enter (취소는 Ctrl-C)')

    switched = []
    moved = False
    rows, dts, comms = [], [], []
    reason = '시간 종료'
    try:
        # 2. 11~14 모두 위치 제어로 지금 자리 붙잡기 → (시작 자세로 천천히 이동)
        for i in ARM_IDS:
            if orig[i]['operating_mode'] == MODE_POSITION and orig[i]['torque_enable'] == 1:
                continue    # 이미 위치 제어로 붙잡고 있음 (토크를 껐다 켜면 잠깐 처지므로 그대로 둔다)
            hold_position(bus, i, MODE_POSITION)
        set_profile(bus, a.move_speed)
        if start:
            moved = True
            move_pose(bus, start, a.move_speed)
            time.sleep(0.5)
        # 3. 전류 제어로 전환. --ramp 0 이면 토크를 켜기 전에 Goal Current 를 계산 전류로 써 둬서
        #    전환하는 순간부터 중력을 버틴다 (0에서 올리면 그동안 팔이 먼저 처짐)
        q_now = read_q(bus)
        if a.mode == 'gravity' and a.ramp <= 0:
            init_ma = gravity_current_ma(q_now, a.kt, scale_at(0.0), sign, a.payload)
        else:
            init_ma = [0.0] * 4
        for k, i in enumerate(ARM_IDS):
            if i not in active:
                continue
            init_raw = max(-limit_raw, min(limit_raw, ma_to_raw(init_ma[k])))
            print(f'  ID {i} 전류 제어 시작값 {init_raw * CURRENT_UNIT_MA:+.1f} mA')
            bus.write(i, ADDR_TORQUE_ENABLE, 1, 0)
            switched.append(i)
            bus.write(i, ADDR_OPERATING_MODE, 1, MODE_CURRENT)
            bus.write(i, ADDR_CURRENT_LIMIT, 2, limit_raw)
            bus.write(i, ADDR_GOAL_CURRENT, 2, init_raw)
            bus.write(i, ADDR_TORQUE_ENABLE, 1, 1)

        gsr = GroupSyncRead(bus.port, bus.pk, ADDR_PRESENT_CURRENT, READ_LEN)
        for i in ARM_IDS:
            gsr.addParam(i)
        gsw = GroupSyncWrite(bus.port, bus.pk, ADDR_GOAL_CURRENT, 2)
        for i in active:
            gsw.addParam(i, [0, 0])

        q_start = None
        fails = 0
        t0 = time.perf_counter()
        t_next = t0
        t_prev = None
        while True:
            if a.period > 0:
                while True:
                    rem = t_next - time.perf_counter()
                    if rem <= 0:
                        break
                    if rem > 0.002:
                        time.sleep(rem - 0.0015)
                t_next += a.period
            t_loop = time.perf_counter()
            t = t_loop - t0
            if t >= a.duration:
                break
            dt = (t_loop - t_prev) * 1000 if t_prev is not None else float('nan')
            t_prev = t_loop

            c0 = time.perf_counter()
            comm = gsr.txRxPacket()
            ok = comm == COMM_SUCCESS and all(gsr.isAvailable(i, ADDR_PRESENT_CURRENT, READ_LEN) for i in ARM_IDS)
            if not ok:
                fails += 1
                if fails >= 5:
                    reason = f'Sync Read 연속 실패: {bus.pk.getTxRxResult(comm)}'
                    break
                continue
            fails = 0
            cur = [s16(gsr.getData(i, 126, 2)) for i in ARM_IDS]
            vel = [s32(gsr.getData(i, 128, 4)) * VEL_UNIT_RADS for i in ARM_IDS]
            q = [raw_to_rad(s32(gsr.getData(i, 132, 4))) for i in ARM_IDS]
            if q_start is None:
                q_start = list(q)

            scale = scale_at(t)
            if a.mode == 'gravity':
                target_ma = gravity_current_ma(q, a.kt, scale, sign, a.payload)
            else:
                target_ma = [0.0] * 4
            ramp = min(1.0, t / a.ramp) if a.ramp > 0 else 1.0
            goal_raw = [0] * 4
            for k, i in enumerate(ARM_IDS):
                if i in active:
                    goal_raw[k] = max(-limit_raw, min(limit_raw, ma_to_raw(ramp * target_ma[k])))
                    v = goal_raw[k] & 0xFFFF
                    gsw.changeParam(i, [v & 0xFF, v >> 8])
            gsw.txPacket()
            comms.append((time.perf_counter() - c0) * 1000)
            if dt == dt:
                dts.append(dt)
            rows.append([f'{t:.5f}', f'{dt:.3f}'] + [f'{x:.5f}' for x in q] + [f'{x:.4f}' for x in vel]
                        + [f'{x * CURRENT_UNIT_MA:.1f}' for x in cur]
                        + [f'{x * CURRENT_UNIT_MA:.1f}' for x in goal_raw]
                        + [f'{x:.1f}' for x in target_ma] + [f'{scale:.4f}'])

            # 안전장치 (전류 제어 관절만)
            bad = [k for k in range(4) if ARM_IDS[k] in active and
                   (abs(q[k] - q_start[k]) > a.pos_guard or abs(vel[k]) > a.vel_guard)]
            if bad:
                k = bad[0]
                reason = (f'안전장치: ID {ARM_IDS[k]} 위치 변화 {math.degrees(q[k] - q_start[k]):+.1f}° '
                          f'(한계 {math.degrees(a.pos_guard):.1f}°) 또는 속도 {vel[k]:+.2f} rad/s, '
                          f't={t:.2f} s, 배율 {scale:.3f}, 목표 전류 {goal_raw[k] * CURRENT_UNIT_MA:+.1f} mA')
                break
    except KeyboardInterrupt:
        reason = 'Ctrl-C'
    except Exception as e:      # 통신 오류 등: 아래 복원·기록·토크 끄기 단계는 그대로 진행
        reason = f'오류: {e}'
    finally:
        # 5. 원래 모드로 되돌리고 그 자리 붙잡기
        for i in switched:
            try:
                bus.write(i, ADDR_GOAL_CURRENT, 2, 0)
                hold_position(bus, i, orig[i]['operating_mode'], orig[i]['current_limit'])
            except RuntimeError as e:
                print(f'  [오류] ID {i} 복원 실패: {e}')
        print(f'\n종료 이유: {reason}')
        # 자동으로 처음 자세로 돌아가지 않는다 (2026-12-01: 예고 없이 움직여 위험했음).
        # 돌아갈 때는 알린 뒤 --move 로 따로 실행한다.
        if moved:
            print('처음 자세로 돌아가려면 (알린 뒤 실행): python3 current_control.py --move '
                  + ','.join(f'{x:.3f}' for x in rest_q))
        for i in ARM_IDS:
            try:
                bus.write(i, ADDR_PROFILE_ACCEL, 4, orig[i]['profile_accel'])
                bus.write(i, ADDR_PROFILE_VELOCITY, 4, orig[i]['profile_velocity'])
            except RuntimeError as e:
                print(f'  [오류] ID {i} Profile 복원 실패: {e}')

    header = (['t', 'dt_ms'] + [f'q{j}' for j in range(1, 5)] + [f'dq{j}' for j in range(1, 5)]
              + [f'I{j}_mA' for j in range(1, 5)] + [f'goal{j}_mA' for j in range(1, 5)]
              + [f'target{j}_mA' for j in range(1, 5)] + ['scale'])
    with open(base + '.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    s_dt, s_comm = stats_ms(dts), stats_ms(comms)
    print(fmt_stats('반복 간격', s_dt))
    print(fmt_stats('통신 시간(읽기+쓰기)', s_comm))
    with open(base + '_settings.json') as f:
        meta = json.load(f)
    meta.update({'reason': reason, 'loop_dt_ms': s_dt, 'comm_ms': s_comm})
    with open(base + '_settings.json', 'w') as f:
        json.dump(meta, f, indent=1)
    print(f'기록: {base}.csv')

    print('\n전류 제어 관절을 원래 모드로 되돌렸고 11~14 모두 위치 제어로 지금 자리를 붙잡고 있다.')
    try:
        input('Enter: 11~14 토크 끔 (hardware.launch.py 시작 조건, 팔이 떨어지니 받친다) / Ctrl-C: 붙잡은 채로 종료')
        release(bus, ARM_IDS)
    except (KeyboardInterrupt, EOFError):
        print('\n토크를 켠 채로 종료. hardware.launch.py 전에 `python3 current_control.py --release` 를 실행한다.')
    bus.close()


if __name__ == '__main__':
    main()
