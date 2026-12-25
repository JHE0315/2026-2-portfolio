"""로봇·카메라 없이 제어기(ServoCore)를 폐루프로 돌려 보는 시뮬레이터.

실행:  python tools/sim_servo.py      (윈도우·우분투 모두, ROS 필요 없음)

가짜 로봇: 관절이 명령을 1차 지연(tau)으로 따라감, 상태는 10 Hz.
가짜 카메라: 30 Hz, 시야각 ±34도, 위치에 잡음 3 mm, 가끔 인식 실패.
마커 움직임: 0~4초 정지 → 4~14초 옆으로 왕복 + 회전 → 14초에 깊이 방향으로 갑자기 이동 → 18초부터 2초간 가려짐.
"""
import math
import os
import random
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from twolink_servo.kinematics import PlanarArm, wrap  # noqa: E402
from twolink_servo.core import ServoConfig, ServoCore  # noqa: E402

L1, L2 = 0.143, 0.102
HFOV = math.radians(34.0)


def marker_truth(t):
    """바닥 기준 마커 (x, y, 앞면 방향)."""
    x, y, psi = 0.15, 0.40, -math.pi / 2
    if 4.0 <= t < 14.0:
        u = (t - 4.0) / 10.0
        x += 0.10 * math.sin(2 * math.pi * u)
        psi += math.radians(20.0) * math.sin(2 * math.pi * u)
    if t >= 14.0:
        y = 0.34
    return x, y, psi


def camera_sees(arm, q, mk, rnd):
    cx, cy, h = arm.camera_pose(*q)
    dx, dy = mk[0] - cx, mk[1] - cy
    f = dx * math.cos(h) + dy * math.sin(h)
    left = -dx * math.sin(h) + dy * math.cos(h)
    if f < 0.1 or abs(math.atan2(left, f)) > HFOV:
        return None
    nx, ny = math.cos(mk[2]), math.sin(mk[2])
    nf = nx * math.cos(h) + ny * math.sin(h)
    nl = -nx * math.sin(h) + ny * math.cos(h)
    if nf > -0.2:             # 마커 뒷면/옆면 → 인식 불가
        return None
    noise = lambda: rnd.gauss(0, 0.003)  # noqa: E731
    tvec = (-left + noise(), 0.0, f + noise())
    normal = (-nl + rnd.gauss(0, 0.02), 0.0, nf)
    return tvec, normal


def run(verbose=True):
    rnd = random.Random(0)
    arm = PlanarArm(L1, L2)
    core = ServoCore(arm, ServoConfig(distance=0.30))
    q = [0.0, math.pi / 2]            # 실제 로봇 초기 자세 (0도, 90도)
    q_cmd = None
    tau, dt = 0.15, 0.01
    t = 0.0
    log = []
    plan_times = []
    while t < 22.0:
        mk = marker_truth(t)
        # 실제 관절이 명령을 따라감
        if q_cmd is not None:
            for i in range(2):
                q[i] += (q_cmd[i] - q[i]) * dt / tau
        step = int(round(t / dt))
        if step % 10 == 0:                         # 10 Hz: robot_state + 명령
            core.on_robot_state(q[0], q[1])
            t0 = time.perf_counter()
            q_cmd = core.step(t, 0.1)
            plan_times.append(time.perf_counter() - t0)
        if step % 3 == 0 and not (18.0 <= t < 20.0):   # 30 Hz 카메라
            meas = camera_sees(arm, q, mk, rnd)
            if meas is not None and rnd.random() > 0.05:
                core.on_marker(meas[0], meas[1], t)
        if step % 50 == 0:
            cx, cy, h = arm.camera_pose(*q)
            dx, dy = mk[0] - cx, mk[1] - cy
            center = math.degrees(wrap(math.atan2(dy, dx) - h))
            dist = math.hypot(dx, dy)
            par = math.degrees(wrap(h - mk[2] - math.pi))
            log.append((t, center, dist, par, core.mode))
            if verbose:
                print(f't={t:5.1f}s  가운데 {center:6.1f}°  거리 {dist:5.3f} m  평행 {par:6.1f}°  모드 {core.mode}')
        t += dt
    if verbose and plan_times:
        print(f'제어 1주기 계산 시간(계획 포함): 평균 {1000 * sum(plan_times) / len(plan_times):.1f} ms, '
              f'최대 {1000 * max(plan_times):.1f} ms')
    return log


if __name__ == '__main__':
    run()
