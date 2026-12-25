# twolink_servo — 기구학·제어 담당 패키지

마커를 보고 twolink 로봇을 움직여 **가운데 · 일정 거리 · 평행**을 유지한다.

```
인식 노드 ──/marker_pose(Pose, 카메라 기준)──▶ servo_node ──/des_value(q1des,q2des)──▶ serial_node ──▶ 로봇
serial_node ──/robot_state(qpos1,qpos2)──────▶ servo_node ──/servo/status, /servo/marker_base──▶ 시각화
```

## 우분투(22.04 + ROS 2 Humble)에서 실행

```bash
# 1) 이 폴더를 ~/ros2_ws/src/twolink_servo 로 복사 (twolink_ros2 저장소도 src 에 있어야 함: twolink_msgs 필요)
cd ~/ros2_ws && colcon build --symlink-install --packages-select twolink_msgs twolink_servo
source install/setup.bash

# 2) 터미널마다 source 후
ros2 run twolink_control serial_node                 # 로봇 통신 (리모컨으로 로봇 시작 먼저)
ros2 run realsense2_camera realsense2_camera_node    # 카메라
(인식 노드)                                           # /marker_pose 발행 (marker_length=0.06 확인)
ros2 launch twolink_servo servo.launch.py            # 이 노드. command_node(키보드)와 같이 켜지 말 것
```

인식 노드가 다른 토픽 이름을 쓰면: `config/servo.yaml` 의 `marker_topic` 을 바꾼다.

## 로봇 없이 시험 (윈도우도 가능)

```bash
python test/test_core.py      # 기구학·좌표변환·계획 시험 9개
python tools/sim_servo.py     # 가짜 로봇+카메라로 폐루프 시뮬레이션
```

## 처음 로봇에 붙일 때 순서 (안전)

1. 켜면 **지금 자세를 유지하는 명령**부터 나간다 (켜자마자 튀지 않음). 마커가 0.5초 안 보이면 제자리.
2. 처음엔 `vmax: 0.3`, `kp: 1.5` 로 천천히 → 괜찮으면 올린다.
3. 마커를 카메라 정면에 대고 `ros2 topic echo /servo/status`:
   - 평행 오차가 0 근처가 아니라 **±180도 근처** → `normal_sign: -1.0`
   - 마커를 카메라 **오른쪽**으로 옮겼는데 로봇이 왼쪽으로 돈다 → 축 문제. 알려 줄 것.
4. 카메라 렌즈 위치를 자로 재서 `cam_dx`, `cam_dy`, `cam_yaw` 를 채운다.

## 제어 방법 (발표용 요약)

1. **좌표변환**: 카메라 기준 마커 → 바닥 기준. `p_base = T_base_end(q) · T_end_cam · p_cam`
   (카메라 광학축: x 오른쪽, y 아래, z 앞 → 평면에서 앞 = z, 왼쪽 = −x, 그다음 θ1+θ2 만큼 회전)
2. **필터**: 바닥 기준 마커 위치에 저역통과 필터, 15 cm 넘게 튀면 3번 연속일 때만 믿음.
3. **목표 자세 결정**: 2자유도라 세 조건을 늘 다 맞출 수는 없다.
   - '가운데'(마커를 정면으로 보기)는 **항상 정확히** 맞춘다 — 놓치면 끝이므로.
   - 카메라가 설 수 있는 곳을 마커 기준 (거리 s, 방향 ψ) 으로 훑으며, 각 후보 위치를 **역기구학**으로 풀고
     '정면으로 보는' 해를 이분법으로 찾는다.
   - 그중 `비용 = |s−d|/3cm + |ψ−ψ_n|/20° + |Δq|/1rad` 가 가장 작은 해를 고른다.
     세 조건이 다 되는 자세가 있으면 비용 0 인 그 자세가 자동으로 뽑힌다.
   - 팔꿈치 두 해 중 지금 자세에 가까운 쪽이 이동 비용 때문에 선택된다 (갑자기 뒤집히지 않음).
   - 닿는 해가 없으면 손목(q2)만 돌려 가운데만 맞춘다.
4. **부드럽게**: P 제어(kp) + 관절 속도 제한(vmax) + 데드존 + 명령이 실제보다 0.5 rad 이상 앞서지 않게.

## 시뮬레이션 결과 (tools/sim_servo.py, 2026-12-02)

| 구간 | 가운데 오차 | 거리(목표 0.30 m) | 평행 오차 |
|---|---|---|---|
| 정지 마커 (0~4 s) | 0.5초 안에 ±0.5° | 0.299~0.300 m | 약 1° |
| 옆으로 ±10 cm 왕복 + ±20° 회전 (4~14 s) | 최대 6.6° (따라가는 지연) | 0.296~0.306 m | 최대 34° (거리를 우선해 평행을 양보) |
| 깊이 6 cm 순간 이동 (14 s) | 1.5초 안에 0.2° | 1.5초 안에 0.297 m | 약 3° |
| 2초 가려짐 (18~20 s) | 제자리 유지, 다시 보이면 바로 추종 | | |

제어 1주기 계산 7 ms(최대 18 ms) — 10 Hz 에 충분.
