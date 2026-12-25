#!/usr/bin/env python3
"""비주얼 서보잉 제어 노드 (기구학·제어 담당).

구독: /robot_state (twolink_msgs/XYpos)  - 현재 관절각 (serial_node 가 10 Hz 로 발행)
      /marker_pose (geometry_msgs/Pose)  - 인식 노드가 주는 카메라 기준 마커 자세
                                            (11주차 aruco_detection_realsense.py 의 pose_pub 형식 그대로)
발행: /des_value   (twolink_msgs/CMD)    - 목표 관절각 q1des, q2des [rad]
      /servo/status (std_msgs/Float32MultiArray)
          [가운데 오차(도), 거리 오차(m), 평행 오차(도), 모드(0 정지/1 추종/2 조준만), 목표 q1, 목표 q2]
      /servo/marker_base (geometry_msgs/PointStamped, frame=base_link) - 바닥 기준 마커 위치 (RViz 용)

주의: 키보드 노드(command_node)와 동시에 켜지 말 것 (서로 목표를 덮어씀).
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PointStamped
from std_msgs.msg import Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from .core import ServoConfig, ServoCore
from .kinematics import PlanarArm, quat_to_normal


class ServoNode(Node):
    def __init__(self):
        super().__init__('twolink_servo')
        p = self.declare_parameter
        # 로봇 치수 (l1 은 도면 143 mm, l2 는 수업 저장소의 실제 로봇 응답으로 역산한 0.102 m)
        l1 = p('l1', 0.143).value
        l2 = p('l2', 0.102).value
        # 카메라 장착: link2 끝에서 카메라 렌즈까지 (link2 방향, 왼쪽 방향) [m], 보는 방향 차이 [rad]
        cam_dx = p('cam_dx', 0.0).value
        cam_dy = p('cam_dy', 0.0).value
        cam_yaw = p('cam_yaw', 0.0).value
        # 마커 z 축이 카메라 쪽을 향하면 +1 (OpenCV ArUco 기본). 반대로 나오면 -1
        self.normal_sign = p('normal_sign', 1.0).value

        d = ServoConfig()
        cfg = ServoConfig(
            distance=p('distance', d.distance).value,
            s_min=p('s_min', d.s_min).value,
            s_max=p('s_max', d.s_max).value,
            s_step=p('s_step', d.s_step).value,
            psi_samples=p('psi_samples', d.psi_samples).value,
            w_dist=1.0 / p('tol_dist', 0.03).value,
            w_par=1.0 / math.radians(p('tol_par_deg', 20.0).value),
            w_move=1.0 / p('tol_move', 1.0).value,
            q2_min=p('q2_min', d.q2_min).value,
            q2_max=p('q2_max', d.q2_max).value,
            kp=p('kp', d.kp).value,
            vmax=p('vmax', d.vmax).value,
            deadband=p('deadband', d.deadband).value,
            max_lead=p('max_lead', d.max_lead).value,
            filter_alpha=p('filter_alpha', d.filter_alpha).value,
            jump_thresh=p('jump_thresh', d.jump_thresh).value,
            marker_timeout=p('marker_timeout', d.marker_timeout).value,
        )
        self.core = ServoCore(PlanarArm(l1, l2, cam_dx, cam_dy, cam_yaw), cfg)
        rate = p('rate', 10.0).value
        self.dt = 1.0 / rate

        self.create_subscription(XYpos, 'robot_state', self.on_state, 10)
        self.create_subscription(Pose, p('marker_topic', 'marker_pose').value, self.on_marker, 10)
        self.pub_cmd = self.create_publisher(CMD, 'des_value', 10)
        self.pub_status = self.create_publisher(Float32MultiArray, 'servo/status', 10)
        self.pub_marker = self.create_publisher(PointStamped, 'servo/marker_base', 10)
        self.create_timer(self.dt, self.on_timer)
        self.create_timer(1.0, self.log_status)
        self.get_logger().info(
            f'twolink_servo 시작: l1={l1}, l2={l2}, 목표 거리={cfg.distance} m. '
            'robot_state 를 받으면 지금 자세를 유지하는 명령부터 보냅니다.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        self.core.on_robot_state(msg.qpos1, msg.qpos2)

    def on_marker(self, msg):
        tvec = (msg.position.x, msg.position.y, msg.position.z)
        o = msg.orientation
        n = quat_to_normal(o.x, o.y, o.z, o.w)
        n = tuple(self.normal_sign * v for v in n)
        if not all(math.isfinite(v) for v in tvec + n):
            return
        self.core.on_marker(tvec, n, self.now())

    def on_timer(self):
        q = self.core.step(self.now(), self.dt)
        if q is None:
            return
        cmd = CMD()
        cmd.xdes = 0.0
        cmd.ydes = 0.0
        cmd.q1des = float(q[0])
        cmd.q2des = float(q[1])
        self.pub_cmd.publish(cmd)

        c, dist, par = self.core.errors
        goal = self.core.q_goal or q
        st = Float32MultiArray()
        st.data = [float(math.degrees(c)), float(dist), float(math.degrees(par)),
                   float(self.core.mode), float(goal[0]), float(goal[1])]
        self.pub_status.publish(st)
        if self.core.m_f is not None:
            pt = PointStamped()
            pt.header.stamp = self.get_clock().now().to_msg()
            pt.header.frame_id = 'base_link'
            pt.point.x, pt.point.y = float(self.core.m_f[0]), float(self.core.m_f[1])
            self.pub_marker.publish(pt)

    def log_status(self):
        if self.core.q_meas is None:
            self.get_logger().warning('robot_state 를 아직 못 받음 (serial_node 실행·로봇 시작 버튼 확인)')
            return
        c, dist, par = self.core.errors
        mode = {0: '정지(마커 없음)', 1: '추종', 2: '조준만(닿는 자세 없음)'}[self.core.mode]
        self.get_logger().info(
            f'[{mode}] 가운데 {math.degrees(c):+.1f}°, 거리오차 {dist:+.3f} m, '
            f'평행 {math.degrees(par):+.1f}°, q_cmd=({self.core.q_cmd[0]:.3f}, {self.core.q_cmd[1]:.3f})')


def main(args=None):
    rclpy.init(args=args)
    node = ServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
