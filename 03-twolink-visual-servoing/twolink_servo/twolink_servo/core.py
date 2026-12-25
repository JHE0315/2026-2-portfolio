"""비주얼 서보잉 핵심 로직 (ROS 없음 → 윈도우에서도 시뮬레이션으로 시험 가능).

흐름: 마커(카메라 기준) -> 좌표변환(바닥 기준) -> 필터 -> 목표 카메라 자세 계산
      -> 역기구학 -> 부드럽게(P 제어 + 속도 제한 + 데드존) -> 관절 명령

목표 세 가지(가운데·거리·평행)를 2자유도로 다 맞출 수 없을 때가 많아서
'가운데'는 반드시 맞추고, 거리·평행은 가중치로 절충한다.
"""
import math
from dataclasses import dataclass

from .kinematics import marker_to_base, near, wrap

MODE_HOLD = 0      # 마커 없음 → 제자리
MODE_TRACK = 1     # 가운데 + 거리/평행 절충 해를 찾음
MODE_AIM = 2       # 닿을 수 있는 해가 없음 → 손목만 돌려 가운데만 맞춤


@dataclass
class ServoConfig:
    # 목표
    distance: float = 0.30        # 마커-카메라 목표 거리 [m]
    s_min: float = 0.18           # 허용 거리 범위 (절충할 때 이 안에서만)
    s_max: float = 0.50
    s_step: float = 0.02
    psi_samples: int = 180        # 카메라가 설 수 있는 방향을 2도 간격으로 훑기
    # 절충 가중치 (비용 1 = 이만큼 어긋남)
    w_dist: float = 1.0 / 0.03    # 3 cm
    w_par: float = 1.0 / math.radians(20.0)   # 20도
    w_move: float = 1.0 / 1.0     # 관절 1 rad 이동
    # 관절 제한 (q1 은 continuous)
    q2_min: float = -2.9
    q2_max: float = 2.9
    # 부드럽게
    kp: float = 3.0               # [1/s] 남은 각도의 몇 배 속도로 갈지
    vmax: float = 1.0             # [rad/s] 관절 최대 속도
    deadband: float = 0.01        # [rad] 이보다 작게 어긋나면 안 움직임 (떨림 방지)
    max_lead: float = 0.5         # [rad] 명령이 실제 각도보다 너무 앞서지 않게
    filter_alpha: float = 0.35    # 마커 위치 저역통과 필터 (새 값 비중)
    jump_thresh: float = 0.15     # [m] 이보다 튀면 잘못 인식으로 보고 3번 연속일 때만 믿음
    marker_timeout: float = 0.5   # [s] 마커를 이만큼 못 보면 제자리


def _heading_error(arm, m, s, psi, branch):
    """카메라를 마커 기준 방향 psi, 거리 s 에 두었을 때 '마커를 정면으로 보는가' 오차."""
    cx = m[0] + s * math.cos(psi)
    cy = m[1] + s * math.sin(psi)
    sols = arm.camera_ik(cx, cy)
    if branch not in sols:
        return None, None
    q1, q2 = sols[branch]
    h = q1 + q2 + arm.cam_yaw
    return wrap(h - (psi + math.pi)), (q1, q2)


def plan(arm, m, psi_n, q_ref, cfg):
    """목표 관절각 찾기.

    카메라가 마커를 정면으로 보는(=화면 가운데) 자세들은 (거리 s, 방향 psi) 평면에서
    곡선을 이룬다. 각 s 마다 psi 를 훑어 '보는 방향 오차 = 0' 인 근을 이분법으로 찾고,
    그중 비용이 가장 작은 것을 고른다.
        비용 = w_dist |s - d| + w_par |psi - psi_n| + w_move |q - q_now|
    세 조건이 모두 맞는 자세가 있으면 비용 ~0 인 그 자세가 뽑힌다.

    돌려주는 값: (q1, q2, s, psi) 또는 None
    """
    n = max(36, int(cfg.psi_samples))
    s_values = {round(cfg.distance, 4)}
    s = cfg.s_min
    while s <= cfg.s_max + 1e-9:
        s_values.add(round(s, 4))
        s += cfg.s_step
    best = None
    best_cost = float('inf')
    for s in sorted(s_values):
        if s <= 0.0:
            continue
        for branch in (1, -1):
            prev_psi, prev_f = None, None
            for i in range(n + 1):
                psi = -math.pi + TWO_PI_STEP * i / n
                f, _ = _heading_error(arm, m, s, psi, branch)
                if (f is not None and prev_f is not None
                        and prev_f * f <= 0.0 and abs(prev_f - f) < math.pi):
                    root = _bisect(arm, m, s, branch, prev_psi, psi, prev_f)
                    if root is not None:
                        psi_r, (q1, q2) = root
                        cand = _score(psi_r, s, q1, q2, psi_n, q_ref, cfg)
                        if cand is not None and cand[0] < best_cost:
                            best_cost = cand[0]
                            best = (cand[1], cand[2], s, psi_r)
                prev_psi, prev_f = psi, f
    return best


TWO_PI_STEP = 2.0 * math.pi


def _bisect(arm, m, s, branch, a, b, fa, iters=30):
    for _ in range(iters):
        mid = 0.5 * (a + b)
        fm, _ = _heading_error(arm, m, s, mid, branch)
        if fm is None:
            return None
        if fa * fm <= 0.0:
            b = mid
        else:
            a, fa = mid, fm
    psi = 0.5 * (a + b)
    f, q = _heading_error(arm, m, s, psi, branch)
    if f is None or abs(f) > 1e-3:
        return None
    return psi, q


def _score(psi, s, q1, q2, psi_n, q_ref, cfg):
    q2w = wrap(q2)
    if not (cfg.q2_min <= q2w <= cfg.q2_max):
        return None
    q1n = near(q1, q_ref[0])
    q2n = near(q2w, q_ref[1])
    if not (cfg.q2_min <= q2n <= cfg.q2_max):
        q2n = q2w
    cost = cfg.w_dist * abs(s - cfg.distance)
    if psi_n is not None:
        cost += cfg.w_par * abs(wrap(psi - psi_n))
    cost += cfg.w_move * (abs(q1n - q_ref[0]) + abs(q2n - q_ref[1]))
    return cost, q1n, q2n


class ServoCore:
    """ROS 노드와 시뮬레이터가 같이 쓰는 제어기."""

    def __init__(self, arm, cfg=None):
        self.arm = arm
        self.cfg = cfg or ServoConfig()
        self.q_meas = None
        self.q_cmd = None
        self.q_goal = None
        self.m_f = None
        self.psi_f = None
        self.jump_count = 0
        self.last_marker_t = None
        self.mode = MODE_HOLD
        self._dirty = False
        self.errors = (float('nan'),) * 3   # (가운데[rad], 거리[m], 평행[rad])

    # ---------- 입력 ----------
    def on_robot_state(self, q1, q2):
        self.q_meas = (q1, q2)
        if self.q_cmd is None:
            self.q_cmd = (q1, q2)   # 처음엔 지금 자세 그대로 → 켜자마자 튀지 않음

    def on_marker(self, tvec, normal, t):
        """tvec, normal: 카메라 광학 좌표. t: 받은 시각 [s]."""
        if self.q_meas is None or tvec[2] <= 0.05:
            return
        m, psi_n = marker_to_base(self.arm, self.q_meas[0], self.q_meas[1], tvec, normal)

        # 1) 튀는 값 거르기 + 저역통과 필터 (바닥 기준이라 로봇이 움직여도 값이 안정적)
        cfg = self.cfg
        if self.m_f is None:
            self.m_f, self.psi_f = m, psi_n
        else:
            jump = math.hypot(m[0] - self.m_f[0], m[1] - self.m_f[1])
            if jump > cfg.jump_thresh:
                self.jump_count += 1
                if self.jump_count < 3:
                    return
                self.m_f, self.psi_f = m, psi_n      # 3번 연속이면 진짜로 옮겨 간 것
            else:
                a = cfg.filter_alpha
                self.m_f = (self.m_f[0] + a * (m[0] - self.m_f[0]),
                            self.m_f[1] + a * (m[1] - self.m_f[1]))
                if psi_n is None or self.psi_f is None:
                    self.psi_f = psi_n
                else:
                    self.psi_f = wrap(self.psi_f + a * wrap(psi_n - self.psi_f))
        self.jump_count = 0
        self.last_marker_t = t
        self._dirty = True        # 계획은 계산이 무거워서 제어 주기(step)에서만 한다

    def _replan(self):
        # 2) 목표 관절각 (역기구학 포함)
        cfg = self.cfg
        self._dirty = False
        ref = self.q_cmd if self.q_cmd is not None else self.q_meas
        sol = plan(self.arm, self.m_f, self.psi_f, ref, cfg)
        if sol is not None:
            self.q_goal = (sol[0], sol[1])
            self.mode = MODE_TRACK
        else:
            # 닿는 해가 없으면 손목(q2)만 돌려 마커를 가운데로
            cx, cy, h = self.arm.camera_pose(*self.q_meas)
            bearing = wrap(math.atan2(self.m_f[1] - cy, self.m_f[0] - cx) - h)
            q2 = min(cfg.q2_max, max(cfg.q2_min, self.q_meas[1] + bearing))
            self.q_goal = (self.q_meas[0], q2)
            self.mode = MODE_AIM
        self._update_errors()

    # ---------- 제어 주기마다 ----------
    def step(self, t, dt):
        """다음 관절 명령 (q1, q2) 또는 아직 로봇 상태가 없으면 None."""
        if self.q_meas is None:
            return None
        cfg = self.cfg
        if self._dirty and self.m_f is not None:
            self._replan()
        stale = self.last_marker_t is None or (t - self.last_marker_t) > cfg.marker_timeout
        if stale or self.q_goal is None:
            self.mode = MODE_HOLD
            goal = self.q_cmd
        else:
            goal = self.q_goal
        new = []
        for i in range(2):
            err = goal[i] - self.q_cmd[i]
            if abs(err) < cfg.deadband:
                v = 0.0
            else:
                v = max(-cfg.vmax, min(cfg.vmax, cfg.kp * err))   # P 제어 + 속도 제한
            q = self.q_cmd[i] + v * dt
            lo, hi = self.q_meas[i] - cfg.max_lead, self.q_meas[i] + cfg.max_lead
            new.append(min(hi, max(lo, q)))
        self.q_cmd = (new[0], new[1])
        self._update_errors()
        return self.q_cmd

    def _update_errors(self):
        if self.m_f is None or self.q_meas is None:
            return
        cx, cy, h = self.arm.camera_pose(*self.q_meas)
        dx, dy = self.m_f[0] - cx, self.m_f[1] - cy
        center = wrap(math.atan2(dy, dx) - h)
        dist = math.hypot(dx, dy) - self.cfg.distance
        par = float('nan') if self.psi_f is None else wrap(h - self.psi_f - math.pi)
        self.errors = (center, dist, par)
