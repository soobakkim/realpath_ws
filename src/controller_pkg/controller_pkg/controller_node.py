#!/usr/bin/env python3  # 실행 스크립트로 사용
# -*- coding: utf-8 -*-  # 소스 인코딩

import rclpy  # ROS 2 Python 클라이언트 라이브러리
from rclpy.node import Node  # ROS 2 노드 베이스 클래스
from geometry_msgs.msg import Twist  # 속도 명령 메시지 타입
from nav_msgs.msg import Path, Odometry  # 경로/오돔 메시지 타입
import math  # 수학 함수
import numpy as np  # 배열/수치 연산
from scipy.spatial import KDTree  # 최근접점 탐색용 KD-트리
from rclpy.qos import qos_profile_sensor_data  # 센서용 QoS 프로파일
from typing import Optional  # 타입 힌트


def clamp(v, lo, hi):  # 값 v를 [lo, hi] 범위로 제한
    return lo if v < lo else hi if v > hi else v


class ControllerNode(Node):  # 제어 노드 정의
    def __init__(self):  # 생성자
        super().__init__('controller_node')  # 노드 이름 설정

        # --- 인터페이스 토픽/프레임 파라미터 ---
        self.declare_parameter('path_topic', '/global_path')  # 경로 토픽
        self.declare_parameter('odom_topic', '/odometry/filtered')  # 오돔 토픽
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')  # 속도 명령 토픽
        self.declare_parameter('expected_path_frame', 'odom')  # 경로 헤더 프레임 기본값
        self.declare_parameter('expected_odom_frame', 'odom')  # 오돔 헤더 프레임 기본값
        self.declare_parameter('expected_child_frame', 'base_link')  # child_frame_id 기본값

        # --- Stanley 조향 관련 파라미터 선언 ---
        self.declare_parameter('stanley_k_base', 0.6)  # 기본 이득
        self.declare_parameter('stanley_k_speed_factor', 0.1)  # 속도에 따른 이득 보정 분모 항
        self.declare_parameter('stanley_k_cte', 1.0)  # CTE(횡오차) 가중치
        self.declare_parameter('max_steer_angle_deg', 28.0)  # 최대 조향각(도)

        # --- 속도 상/하한 ---
        self.declare_parameter('v_max', 5.0/3.6)  # 최대 속도[m/s]
        self.declare_parameter('v_min', 0.0/3.6)  # 최소 속도[m/s]

        # --- 종/횡 가속 제약 ---
        self.declare_parameter('ay_max', 2.5)  # 허용 횡가속 최대값[m/s^2]
        self.declare_parameter('ax_max', 1.8)  # 가속 상한(전방향)
        self.declare_parameter('ax_min', -2.2)  # 감속(제동) 하한(음수)
        self.declare_parameter('kappa_eps', 1e-3)  # 곡률 0 분모보호

        # --- 미리보기/속도 LPF ---
        self.declare_parameter('preview_distance', 2.0)  # 미리보기 거리[m]
        self.declare_parameter('speed_lpf_alpha', 0.35)  # 속도 목표 저역통과 필터 계수(0~1)

        # --- 속도 제어(PI/PID) ---
        self.declare_parameter('pid_kp', 1.1)  # 비례 이득
        self.declare_parameter('pid_ki', 0.05)  # 적분 이득
        self.declare_parameter('pid_kd', 0.0)  # 미분 이득(미사용)
        self.declare_parameter('pid_i_limit', 3.0)  # 적분 포화 한계

        # --- 저속 단계 기준 ---
        self.declare_parameter('start_speed_threshold', 0.25)  # 이 값 미만이면 "출발 단계"

        # --- 오돔 타임아웃 ---
        self.declare_parameter('odom_timeout', 0.5)  # 새 오돔 미수신 시 정지까지 허용 시간[s]

        # --- 가속/감속 램프 및 저속 상한 ---
        self.declare_parameter('a_max_up', 1.6)  # 명령 속도 상승 최대 기울기[m/s^2]
        self.declare_parameter('a_max_down', 1.8)  # 명령 속도 하강 최대 기울기[m/s^2]
        self.declare_parameter('v_start_cap', 1.6)  # 출발 단계에서의 속도 상한[m/s]
        self.declare_parameter('steer_engage_deg', 20.5)  # 출발 단계 조향 제한(도)

        # --- 파라미터 로드(실제 값으로 읽기) ---
        self.k_base = float(self.get_parameter('stanley_k_base').value)
        self.k_speed_factor = float(self.get_parameter('stanley_k_speed_factor').value)
        self.k_cte = float(self.get_parameter('stanley_k_cte').value)
        self.max_steer_rad = math.radians(float(self.get_parameter('max_steer_angle_deg').value))  # 도→라디안

        self.v_max = float(self.get_parameter('v_max').value)
        self.v_min = float(self.get_parameter('v_min').value)
        self.ay_max = float(self.get_parameter('ay_max').value)
        self.ax_max = float(self.get_parameter('ax_max').value)
        self.ax_min = float(self.get_parameter('ax_min').value)
        self.kappa_eps = float(self.get_parameter('kappa_eps').value)

        self.preview_dist = float(self.get_parameter('preview_distance').value)
        self.speed_alpha = float(self.get_parameter('speed_lpf_alpha').value)

        self.vKp = float(self.get_parameter('pid_kp').value)
        self.vKi = float(self.get_parameter('pid_ki').value)
        self.vKd = float(self.get_parameter('pid_kd').value)
        self.vIlim = float(self.get_parameter('pid_i_limit').value)

        self.start_speed_threshold = float(self.get_parameter('start_speed_threshold').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout').value)

        self.a_max_up = float(self.get_parameter('a_max_up').value)
        self.a_max_down = float(self.get_parameter('a_max_down').value)
        self.v_start_cap = float(self.get_parameter('v_start_cap').value)
        self.steer_engage_deg = float(self.get_parameter('steer_engage_deg').value)

        def _get_str_param(name: str, default: str = "", keep_empty: bool = False) -> str:
            value = self.get_parameter(name).value
            if isinstance(value, str):
                stripped = value.strip()
                if stripped:
                    return stripped
                return '' if keep_empty else default
            if value is None:
                return '' if keep_empty else default
            return str(value)

        self.path_topic = _get_str_param('path_topic', '/global_path')
        self.odom_topic = _get_str_param('odom_topic', '/odometry/filtered')
        self.cmd_vel_topic = _get_str_param('cmd_vel_topic', '/cmd_vel')
        self.required_path_frame = _get_str_param('expected_path_frame', 'odom', keep_empty=True)
        self.required_odom_frame = _get_str_param('expected_odom_frame', 'odom', keep_empty=True)
        self.required_child_frame = _get_str_param('expected_child_frame', 'base_link', keep_empty=True)

        # --- ROS 인터페이스 설정 ---
        self.path_sub = self.create_subscription(Path, self.path_topic, self.path_callback, 10)  # 경로 구독
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_callback, qos_profile_sensor_data)  # 오돔 구독
        self.cmd_pub  = self.create_publisher(Twist, self.cmd_vel_topic, 10)  # 속도 명령 퍼블리셔

        # --- 경로/프로파일 저장 상태 ---
        self.waypoints_x, self.waypoints_y, self.waypoints_yaw = [], [], []  # 경로 좌표/방향
        self.path_s = []  # 경로 누적 거리 배열
        self.kappa = []  # 경로 곡률 배열
        self.v_profile = np.array([], dtype=float)  # 곡률 기반 속도 프로파일
        self.kdt: Optional[KDTree] = None  # 최근접점 탐색용 KD-트리
        self.path_frame = self.required_path_frame if self.required_path_frame else 'unknown'  # 경로 좌표 프레임명
        self._warned_path_frame = False
        self._warned_odom_frame = False
        self._warned_child_frame = False

        # --- 차량 상태(오돔) ---
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0  # 위치/자세
        self.v = 0.0  # 현재 속도[m/s]
        self.last_odom_time = self.get_clock().now()  # 마지막 오돔 수신 시각

        # --- 속도 제어 내부 상태 ---
        self.vel_i = 0.0  # 적분 상태
        self.vel_prev_err = 0.0  # 이전 오차
        self.v_target_lpf = 0.0  # LPF 적용된 목표 속도
        self.prev_v_cmd = 0.0  # 이전 주기 최종 명령 속도

        # --- 주기 타이머(제어 루프) ---
        self.last_ctrl_time = self.get_clock().now()  # 직전 제어 시각
        self.timer = self.create_timer(1.0/50.0, self._on_timer)  # 50 Hz 제어 타이머

        # --- 진단/로그 ---
        self._zero_reason = ""  # 0 명령 사유 문자열
        self._last_zero_log = self.get_clock().now()  # 마지막 0명령 로그 시각

        self.get_logger().info('Controller Node started (no start boost).')  # 시작 로그

    # ---------------- Path 수신 콜백 ----------------
    def path_callback(self, msg: Path):  # 경로 메시지 수신 시 호출
        try:
            if not msg.poses:  # 포즈가 없으면
                self.kdt = None  # KD-트리 비우고
                self.v_profile = np.array([], dtype=float)  # 프로파일 초기화
                self._zero_reason = "NO_PATH_POSES"  # 정지 사유 기록
                return  # 종료

            # 경로 헤더 프레임 일치 여부 확인
            incoming_frame = (msg.header.frame_id or '').strip()
            if not incoming_frame and self.required_path_frame:
                incoming_frame = self.required_path_frame
            if self.required_path_frame and incoming_frame and incoming_frame != self.required_path_frame:
                if not self._warned_path_frame:
                    self.get_logger().error(
                        f"경로 헤더 프레임 {incoming_frame} 이(가) 기대값 {self.required_path_frame} 과 다릅니다.",
                    )
                    self._warned_path_frame = True
                self.kdt = None
                self.v_profile = np.array([], dtype=float)
                self._zero_reason = 'PATH_FRAME_MISMATCH'
                return
            self.path_frame = incoming_frame if incoming_frame else (self.required_path_frame if self.required_path_frame else 'unknown')
            self._warned_path_frame = False
            self.waypoints_x = [p.pose.position.x for p in msg.poses]  # x 좌표 목록
            self.waypoints_y = [p.pose.position.y for p in msg.poses]  # y 좌표 목록

            # 각 세그먼트의 yaw와 누적거리 계산
            self.waypoints_yaw = []  # yaw 배열 초기화
            self.path_s = [0.0]  # 누적거리 시작 0
            for i in range(len(self.waypoints_x) - 1):  # 각 인접 쌍에 대해
                dx = self.waypoints_x[i+1] - self.waypoints_x[i]  # x 차이
                dy = self.waypoints_y[i+1] - self.waypoints_y[i]  # y 차이
                self.waypoints_yaw.append(math.atan2(dy, dx))  # 해당 구간의 진행방향 yaw
                self.path_s.append(self.path_s[-1] + math.hypot(dx, dy))  # 누적거리 업데이트
            if self.waypoints_yaw:  # yaw가 존재하면
                self.waypoints_yaw.append(self.waypoints_yaw[-1])  # 마지막 yaw 복제(길이 정합)

            if len(self.waypoints_x) < 2:  # 유효 포인트 부족
                self.kdt = None
                self.v_profile = np.array([], dtype=float)
                self._zero_reason = "PATH_TOO_SHORT"  # 너무 짧음
                return

            pts = np.column_stack([self.waypoints_x, self.waypoints_y])  # (N,2) 포인트 배열
            self.kdt = KDTree(pts)  # KD-트리 생성

            self.kappa = self._compute_curvature_array(pts)  # 곡률 배열 계산
            v_curve = np.sqrt(self.ay_max / (np.maximum(np.abs(self.kappa), self.kappa_eps)))  # 횡가속 제한 기반 속도
            v_curve = np.clip(v_curve, self.v_min, self.v_max)  # 속도 범위 제한
            self.v_profile = self._apply_longitudinal_limits(  # 종가속/감속 제한 전/후방 패스 적용
                v_curve, np.array(self.path_s), ax_max=self.ax_max, ax_min=self.ax_min
            )
            self.v_target_lpf = float(self.v_profile[0]) if getattr(self.v_profile, 'size', 0) > 0 else 0.0  # LPF 초기화
            self._zero_reason = ""  # 정지 사유 해제
        except Exception as e:  # 예외 처리
            self.kdt = None
            self.v_profile = np.array([], dtype=float)
            self._zero_reason = f"PATH_EXCEPTION:{type(e).__name__}"  # 예외명 기록
            self.get_logger().error(f'path_callback exception: {e}')  # 에러 로그

    # ---------------- Odom 수신 콜백 ----------------
    def odom_callback(self, msg: Odometry):  # 오돔 수신 시
        # 오돔 헤더/프레임 일치 여부 확인
        header_frame = (msg.header.frame_id or '').strip()
        child_frame = (msg.child_frame_id or '').strip()
        if self.required_odom_frame:
            if header_frame != self.required_odom_frame and not self._warned_odom_frame:
                display = header_frame if header_frame else '<empty>'
                self.get_logger().warn(f'오돔 헤더 프레임 {display} 이(가) 기대값 {self.required_odom_frame} 와 다릅니다.')
                self._warned_odom_frame = True
            elif header_frame == self.required_odom_frame:
                self._warned_odom_frame = False
        else:
            self._warned_odom_frame = False
        if self.required_child_frame:
            if child_frame != self.required_child_frame and not self._warned_child_frame:
                display = child_frame if child_frame else '<empty>'
                self.get_logger().warn(f'오돔 child_frame {display} 이(가) 기대값 {self.required_child_frame} 와 다릅니다.')
                self._warned_child_frame = True
            elif child_frame == self.required_child_frame:
                self._warned_child_frame = False
        else:
            self._warned_child_frame = False
        self.x = msg.pose.pose.position.x  # x 위치
        self.y = msg.pose.pose.position.y  # y 위치
        q = msg.pose.pose.orientation  # 자세 쿼터니언
        # yaw = atan2(2(wz + xy), 1-2(y^2+z^2))
        self.yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))  # yaw 산출
        self.v = msg.twist.twist.linear.x  # 전진 속도[m/s]
        self.last_odom_time = self.get_clock().now()  # 마지막 오돔 시각 업데이트

    # ---------------- 주기 제어 루프 ----------------
    def _on_timer(self):  # 50Hz 주기 호출
        now = self.get_clock().now()  # 현재 시각
        dt = (now - self.last_ctrl_time).nanoseconds * 1e-9  # 이전 제어부터의 경과시간[s]
        if dt <= 0.0:  # dt 보호
            dt = 1e-3
        self.last_ctrl_time = now  # 기준 시각 갱신

        # 오돔 타임아웃 검사(신선도)
        if (now - self.last_odom_time).nanoseconds * 1e-9 > self.odom_timeout:
            self._publish_zero("ODOM_TIMEOUT")  # 안전 정지
            return

        # 경로/프로파일 준비여부 검사
        if (self.kdt is None) or (getattr(self.v_profile, 'size', 0) == 0):
            reason = self._zero_reason if self._zero_reason else "NO_KDT_OR_VPROFILE"  # 사유 선택
            self._publish_zero(reason)  # 안전 정지
            return

        self.run_controller(dt)  # 실제 제어 수행

    # ---------------- 메인 제어 로직 ----------------
    def run_controller(self, dt: float):  # dt: 제어 주기
        # 프레임 일치: 경로가 base_link라면 차량의 경로 프레임 좌표는 (0,0,0)
        qx, qy, qyaw = self._get_pose_in_path_frame()

        _, idx = self.kdt.query([qx, qy])  # 경로상 최근접점 인덱스 검색
        if idx >= len(self.waypoints_x) - 1:  # 경로 끝 근처면
            self._publish_zero("IDX_AT_PATH_END")  # 정지
            return

        # --- 목표 속도 생성: 미리보기 + LPF ---
        s_now = self.path_s[idx]  # 현재 누적거리
        s_ref = s_now + self.preview_dist  # 미리보기 참조거리
        j = int(np.searchsorted(self.path_s, s_ref, side='right'))  # 참조 인덱스
        j = int(clamp(j, 0, len(self.v_profile) - 1))  # 범위 제한
        v_ref = float(self.v_profile[j])  # 이상적 참조 속도
        self.v_target_lpf = (1.0 - self.speed_alpha) * self.v_target_lpf + self.speed_alpha * v_ref  # LPF 업데이트
        v_target = float(clamp(self.v_target_lpf, self.v_min, self.v_max))  # 최종 목표 속도 제한

        # --- Stanley 조향 ---
        path_yaw = self.waypoints_yaw[idx]  # 경로 yaw
        heading_error = self._wrap(path_yaw - qyaw)  # 헤딩 오차 [-pi,pi]
        dx = self.waypoints_x[idx] - qx  # 위치 차이 x
        dy = self.waypoints_y[idx] - qy  # 위치 차이 y
        cte = -math.sin(qyaw) * dx + math.cos(qyaw) * dy  # 횡오차(차체 좌표)
        adj_k = self.k_base / (abs(self.v) + self.k_speed_factor)  # 속도에 따른 이득 조정
        adj_k = float(clamp(adj_k, 0.1, 2.0))  # 이득 범위 제한
        steer = heading_error + math.atan2(adj_k * (self.k_cte * cte), (abs(self.v) + 1e-3))  # 조향 산출
        steer = float(clamp(steer, -self.max_steer_rad, self.max_steer_rad))  # 조향 제한

        # --- 속도 PI 제어 ---
        err = v_target - self.v  # 속도 오차
        self.vel_i = clamp(self.vel_i + err * dt, -self.vIlim, self.vIlim)  # 적분 누적+포화
        d_err = (err - self.vel_prev_err) / dt if dt > 0.0 else 0.0  # 미분 오차(보호)
        self.vel_prev_err = err  # 이전 오차 갱신
        pid = self.vKp * err + self.vKi * self.vel_i + self.vKd * d_err  # PI(D) 합성
        v_cmd_raw = float(clamp(v_target + pid, 0.0, self.v_max))  # 원시 명령 속도(0~v_max)

        # --- 램프 제한(가감속 제한) 제거 ---
        # dv_up = self.a_max_up * dt  # 상승 허용폭
        # dv_dn = self.a_max_down * dt  # 하강 허용폭
        # v_cmd = v_cmd_raw
        # if v_cmd_raw > self.prev_v_cmd + dv_up:
        #     v_cmd = self.prev_v_cmd + dv_up
        # elif v_cmd_raw < self.prev_v_cmd - dv_dn:
        #     v_cmd = self.prev_v_cmd - dv_dn
        v_cmd = v_cmd_raw  # 제거: 램프 제한 없이 즉시 반영

        # --- 저속 구간 속도 상한 적용 제거 ---
        # if abs(self.v) < self.start_speed_threshold:
        #     v_cmd = min(v_cmd, self.v_start_cap)

        self.prev_v_cmd = v_cmd  # 다음 주기 비교를 위해 저장
        self.publish_control(v_cmd, steer)  # 최종 명령 퍼블리시

    # ---------------- 프레임 변환 헬퍼 ----------------
    def _get_pose_in_path_frame(self):
        if self.path_frame == 'base_link':  # 플래너가 base_link로 퍼블리시함
            return 0.0, 0.0, 0.0
        return self.x, self.y, self.yaw

    # ---------------- 유틸: 곡률 계산 ----------------
    def _compute_curvature_array(self, pts: np.ndarray) -> np.ndarray:  # 경로 곡률 추정
        n = pts.shape[0]
        kappa = np.zeros(n)
        for i in range(1, n - 1):  # 내부 포인트에 대해
            p1 = pts[i - 1]; p2 = pts[i]; p3 = pts[i + 1]  # 인접 3점
            area = 0.5 * abs(p1[0]*(p2[1]-p3[1]) + p2[0]*(p3[1]-p1[1]) + p3[0]*(p1[1]-p2[1]))  # 삼각형 넓이
            d12 = np.linalg.norm(p1 - p2); d23 = np.linalg.norm(p2 - p3); d31 = np.linalg.norm(p3 - p1)  # 변 길이
            if d12 * d23 * d31 > 1e-8:  # 분모 보호
                kappa[i] = 4.0 * area / (d12 * d23 * d31)  # 멩거 곡률 근사
            else:
                kappa[i] = 0.0  # 수치 보호
        kappa[0] = kappa[1]; kappa[-1] = kappa[-2]  # 양끝 보정
        return kappa

    # ---------------- 유틸: 종가속 제한 적용 ----------------
    def _apply_longitudinal_limits(self, v_curve: np.ndarray, s: np.ndarray, ax_max: float, ax_min: float) -> np.ndarray:
        n = len(v_curve)
        v = np.copy(v_curve)  # 사본
        # 전방 패스(가속 제한)
        for i in range(1, n):
            ds = max(s[i] - s[i - 1], 1e-6)  # 구간 길이 보호
            v_limit = math.sqrt(max(v[i - 1] ** 2 + 2.0 * ax_max * ds, 0.0))  # v^2 = v0^2 + 2 a ds
            v[i] = min(v[i], v_limit, self.v_max)  # 상한 적용
        # 후방 패스(감속 제한)
        for i in range(n - 2, -1, -1):
            ds = max(s[i + 1] - s[i], 1e-6)
            v_limit = math.sqrt(max(v[i + 1] ** 2 + 2.0 * abs(ax_min) * ds, 0.0))  # 제동 한계
            v[i] = min(v[i], v_limit, self.v_max)
        return np.clip(v, self.v_min, self.v_max)  # 전체 범위 제한

    # ---------------- 퍼블리시 ----------------
    def publish_control(self, v: float, w: float):  # cmd_vel 퍼블리시
        msg = Twist()  # 메시지 생성
        msg.linear.x = v  # 선속도
        msg.angular.z = w  # 각속도(조향에 비례)
        self.cmd_pub.publish(msg)  # 퍼블리시

    # ---------------- 안전 정지 퍼블리시 ----------------
    def _publish_zero(self, reason: str):  # 0,0 명령 + 로그
        self.publish_control(0.0, 0.0)  # 정지 명령
        now = self.get_clock().now()  # 현재 시각
        if (now - self._last_zero_log).nanoseconds * 1e-9 > 0.5:  # 로그 간격 제한
            self.get_logger().warn(f'CMD_ZERO due to {reason}')  # 경고 로그
            self._last_zero_log = now  # 로그 시각 갱신

    @staticmethod
    def _wrap(a: float) -> float:  # 각도를 [-pi, pi]로 래핑
        while a > math.pi:  # 상한 초과 시
            a -= 2.0 * math.pi
        while a < -math.pi:  # 하한 미만 시
            a += 2.0 * math.pi
        return a


def main(args=None):  # 엔트리 포인트
    rclpy.init(args=args)  # ROS 초기화
    node = ControllerNode()  # 노드 생성
    try:
        rclpy.spin(node)  # 콜백 루프 진입
    except KeyboardInterrupt:
        pass  # Ctrl-C 종료 허용
    node.destroy_node()  # 노드 파괴
    rclpy.shutdown()  # ROS 종료


if __name__ == '__main__':  # 직접 실행 시
    main()  # main 호출

