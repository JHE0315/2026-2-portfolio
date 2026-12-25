"""기구학·제어 핵심 시험. ROS 없이 `python test/test_core.py` 로 돌아간다 (pytest 도 가능)."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from twolink_servo.kinematics import (PlanarArm, fk, ik, marker_to_base,  # noqa: E402
                                      quat_to_normal, wrap)
from twolink_servo.core import ServoConfig, plan  # noqa: E402

L1, L2 = 0.143, 0.102


def test_lecture_example():
    # 설명 때 쓴 예: l1=l2=1, (0, 90도) <-> (1, 1)
    x, y = fk(0.0, math.pi / 2, 1.0, 1.0)
    assert abs(x - 1) < 1e-9 and abs(y - 1) < 1e-9
    q1, q2 = ik(1.0, 1.0, 1.0, 1.0)[1]
    assert abs(q1) < 1e-9 and abs(q2 - math.pi / 2) < 1e-9


def test_real_board_sample():
    # 수업 저장소 test_serial_protocol.py 의 실제 로봇 응답: q=(3.0962, -2.6452) -> x,y=(-0.05105, 0.05095)
    x, y = fk(3.0962085724, -2.6451516151, L1, L2)
    assert abs(x + 0.0510541) < 1e-4 and abs(y - 0.0509512) < 1e-4


def test_fk_ik_roundtrip():
    rnd = random.Random(1)
    for _ in range(2000):
        q1 = rnd.uniform(-math.pi, math.pi)
        q2 = rnd.uniform(-3.0, 3.0)
        x, y = fk(q1, q2, L1, L2)
        sols = ik(x, y, L1, L2)
        assert sols, (q1, q2)
        ok = any(abs(wrap(a - q1)) < 1e-6 and abs(wrap(b - q2)) < 1e-6 for a, b in sols.values())
        assert ok, (q1, q2, sols)


def test_unreachable():
    assert ik(1.0, 0.0, L1, L2) == {}           # 너무 멂
    assert ik(0.0, 0.0, L1, L2) == {}           # 너무 가까움 (|l1-l2| 안쪽)


def test_quat_identity_normal():
    assert quat_to_normal(0, 0, 0, 1) == (0.0, 0.0, 1.0)


def test_camera_offset_vector():
    # 카메라가 link2 왼쪽으로 3cm 비껴 있으면 '길이만 더하기'와 결과가 달라야 한다
    arm = PlanarArm(L1, L2, cam_dx=0.02, cam_dy=0.03)
    x, y, _ = arm.camera_pose(0.0, 0.0)
    assert abs(x - (L1 + L2 + 0.02)) < 1e-9 and abs(y - 0.03) < 1e-9
    for k, (q1, q2) in arm.camera_ik(x, y).items():
        cx, cy, _ = arm.camera_pose(q1, q2)
        assert abs(cx - x) < 1e-9 and abs(cy - y) < 1e-9


def test_marker_transform():
    # 카메라 바로 앞 0.3 m, 마커가 카메라를 정면으로 봄
    arm = PlanarArm(L1, L2)
    q = (0.3, 1.0)
    cx, cy, h = arm.camera_pose(*q)
    (mx, my), psi_n = marker_to_base(arm, q[0], q[1], (0.0, 0.0, 0.3), (0.0, 0.0, -1.0))
    assert abs(mx - (cx + 0.3 * math.cos(h))) < 1e-9
    assert abs(my - (cy + 0.3 * math.sin(h))) < 1e-9
    assert abs(wrap(psi_n - (h + math.pi))) < 1e-9
    # 카메라 기준 오른쪽(+x) 은 바닥 기준으로 보는 방향의 오른쪽
    (mx2, my2), _ = marker_to_base(arm, q[0], q[1], (0.1, 0.0, 0.3), (0.0, 0.0, -1.0))
    right = (math.sin(h), -math.cos(h))
    assert abs((mx2 - mx) - 0.1 * right[0]) < 1e-9 and abs((my2 - my) - 0.1 * right[1]) < 1e-9


def test_plan_finds_exact_when_possible():
    # 어떤 자세에서 정면 0.3 m 에 마커를 놓으면 세 조건이 다 맞는 해가 존재한다
    arm = PlanarArm(L1, L2)
    cfg = ServoConfig(distance=0.30)
    q_true = (0.4, 1.2)
    cx, cy, h = arm.camera_pose(*q_true)
    m = (cx + 0.3 * math.cos(h), cy + 0.3 * math.sin(h))
    psi_n = wrap(h + math.pi)
    sol = plan(arm, m, psi_n, (0.0, 1.57), cfg)
    assert sol is not None
    q1, q2, s, psi = sol
    x, y, hh = arm.camera_pose(q1, q2)
    dist = math.hypot(m[0] - x, m[1] - y)
    center = wrap(math.atan2(m[1] - y, m[0] - x) - hh)
    par = wrap(hh - psi_n - math.pi)
    assert abs(center) < 1e-3 and abs(dist - 0.30) < 1e-3 and abs(par) < math.radians(1.5), \
        (center, dist, math.degrees(par))


def test_plan_always_centers():
    # 세 조건이 동시에 안 되는 경우에도 '가운데'는 정확히 맞춰야 한다
    arm = PlanarArm(L1, L2)
    cfg = ServoConfig()
    rnd = random.Random(7)
    found = 0
    for _ in range(40):
        m = (rnd.uniform(0.1, 0.5), rnd.uniform(-0.4, 0.4))
        psi_n = rnd.uniform(-math.pi, math.pi)
        sol = plan(arm, m, psi_n, (0.0, 1.57), cfg)
        if sol is None:
            continue
        found += 1
        x, y, hh = arm.camera_pose(sol[0], sol[1])
        assert abs(wrap(math.atan2(m[1] - y, m[0] - x) - hh)) < 2e-3
    assert found > 20


if __name__ == '__main__':
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print('PASS', name)
            except AssertionError as e:
                fails += 1
                print('FAIL', name, e)
    print('실패', fails, '개')
    sys.exit(1 if fails else 0)
