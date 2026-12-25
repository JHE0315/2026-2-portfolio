"""2링크 평면 로봇 기구학 (강의: 12주차 9_twolink로봇암 6~11쪽).

ROS 없이 순수 파이썬으로만 되어 있어서 윈도우·우분투 어디서나 시험할 수 있다.
단위: 길이 m, 각도 rad.
"""
import math

TWO_PI = 2.0 * math.pi


def wrap(a):
    """각도를 (-pi, pi] 범위로 접는다."""
    return math.atan2(math.sin(a), math.cos(a))


def near(a, ref):
    """a 와 같은 방향이면서 ref 에 가장 가까운 각도 (2pi 배수만 조정)."""
    return ref + wrap(a - ref)


def fk(q1, q2, l1, l2):
    """정기구학: 관절각 -> 팔 끝 위치.

    x = l1 cos q1 + l2 cos(q1+q2)
    y = l1 sin q1 + l2 sin(q1+q2)
    """
    return (l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
            l1 * math.sin(q1) + l2 * math.sin(q1 + q2))


def ik(x, y, l1, l2, eps=1e-9):
    """역기구학: 팔 끝 위치 -> 관절각.

    1) 코사인 법칙: cos q2 = (x^2 + y^2 - l1^2 - l2^2) / (2 l1 l2)
    2) 각도 빼기:   q1 = atan2(y, x) - atan2(l2 sin q2, l1 + l2 cos q2)

    돌려주는 값: {+1: (q1, q2), -1: (q1, q2)}
      +1 은 q2 > 0 쪽 팔꿈치, -1 은 q2 < 0 쪽 팔꿈치.
      닿을 수 없는 점이면 빈 dict.
    """
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c2 > 1.0 + eps or c2 < -1.0 - eps:
        return {}
    c2 = max(-1.0, min(1.0, c2))
    s2 = math.sqrt(max(0.0, 1.0 - c2 * c2))
    out = {}
    for sign in (1, -1):
        q2 = math.atan2(sign * s2, c2)
        q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
        out[sign] = (wrap(q1), q2)
    return out


class PlanarArm:
    """카메라가 link2 끝에 달린 2링크 팔.

    cam_dx : link2 끝(관절2에서 l2 떨어진 점)에서 카메라까지, link2 방향 거리 [m]
    cam_dy : 같은 점에서 카메라까지, link2 왼쪽 방향 거리 [m]
    cam_yaw: 카메라가 보는 방향과 link2 방향의 차이 [rad] (link2 를 따라 앞을 보면 0)

    카메라 오프셋은 방향이 있는 벡터라서, (l2+cam_dx, cam_dy) 를
    '길이 le, 꺾인 각 delta' 인 가상의 두 번째 링크로 바꿔 계산한다.
    오프셋이 link2 연장선 위(cam_dy=0)일 때만 단순히 l2 에 더한 것과 같다.
    """

    def __init__(self, l1, l2, cam_dx=0.0, cam_dy=0.0, cam_yaw=0.0):
        self.l1 = l1
        a = l2 + cam_dx
        b = cam_dy
        self.le = math.hypot(a, b)
        self.delta = math.atan2(b, a)
        self.cam_yaw = cam_yaw

    def camera_pose(self, q1, q2):
        """정기구학 + 장착 변환: 관절각 -> 카메라 (x, y, 보는 방향)."""
        x, y = fk(q1, q2 + self.delta, self.l1, self.le)
        return x, y, q1 + q2 + self.cam_yaw

    def camera_ik(self, x, y):
        """카메라를 (x, y) 에 두는 관절각 (팔꿈치 두 가지)."""
        return {k: (q1, q2 - self.delta)
                for k, (q1, q2) in ik(x, y, self.l1, self.le).items()}

    def reach(self):
        """카메라가 닿을 수 있는 거리 범위 (최소, 최대)."""
        return abs(self.l1 - self.le), self.l1 + self.le


def quat_to_normal(qx, qy, qz, qw):
    """쿼터니언(x, y, z, w) 의 회전행렬 세 번째 열 = 마커 z 축(마커 앞면 법선)."""
    return (2.0 * (qx * qz + qw * qy),
            2.0 * (qy * qz - qw * qx),
            1.0 - 2.0 * (qx * qx + qy * qy))


def marker_to_base(arm, q1, q2, tvec, normal):
    """카메라 기준 마커 -> 로봇 바닥(base) 기준 (강의: 9주차 좌표변환 9·11쪽).

    p_base = T_base_end(q) * T_end_cam * p_cam

    tvec, normal 은 카메라 광학 좌표(x 오른쪽, y 아래, z 앞).
    평면 로봇이라 수평 성분만 쓴다: 앞 = z, 왼쪽 = -x. (y=위아래는 맞출 관절이 없음)

    돌려주는 값: ((mx, my), psi_n)
      psi_n: 바닥 기준으로 마커 앞면이 향하는 방향 [rad]. 마커가 거의 위/아래를
             보고 있어 수평 방향이 불분명하면 None.
    """
    cx, cy, h = arm.camera_pose(q1, q2)
    ch, sh = math.cos(h), math.sin(h)
    f, left = tvec[2], -tvec[0]
    mx = cx + f * ch - left * sh
    my = cy + f * sh + left * ch
    nf, nl = normal[2], -normal[0]
    nx = nf * ch - nl * sh
    ny = nf * sh + nl * ch
    psi_n = math.atan2(ny, nx) if math.hypot(nx, ny) > 0.3 else None
    return (mx, my), psi_n
