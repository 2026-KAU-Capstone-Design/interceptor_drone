# SB-gated revision: default enable_flight=False; no flight validation performed.
# Start: fresh RC source 1, SB up(-) -> down(+), valid PX4 inputs.
# Stop: SB not down, stale RC/PX4 inputs, failsafe, or pilot mode takeover.
# Stop is latched until process restart. No automatic ARM/mode retries.
# GROUND_READINESS_V2: PX4 final in-flight yaw alignment is not a ground gate.
# takeoff_height_m is relative to the position captured at mission start.
#!/usr/bin/env python3
"""
Interceptor Drone — original mission + proven SITL yaw-only closed-loop mode.

Default: OBSERVE ONLY (read-only, no flight commands).
SITL flight mode: python3 intercept.py --yaw-only --enable-flight --ros-args -p use_sim_time:=true
Legacy balloon-intercept mode: python3 intercept.py --legacy-mission --enable-flight
WARNING: legacy mode has NOT been converted to stamped TargetDetection/TargetDistance.
Physical hardware must not use the SITL yaw test mode.

The original legacy controller class and state transitions are retained.
"""

"""
Interceptor Drone — Mission 3: Balloon Intercept
=================================================

이륙 → 탐색(SEARCH) → 추적(TRACK) → 요격(INTERCEPT) → 착륙

YOLO 감지 토픽을 구독하여 풍선을 추적하고 요격합니다.
yolo_live_detect.py 또는 동등한 감지 노드와 병행 실행해야 합니다.

상태 머신:
  IDLE → PREFLIGHT → ARMING → TAKEOFF → SEARCH → TRACK → INTERCEPT → LANDING → DONE

  SEARCH   : 제자리 yaw 회전하며 풍선 탐색
  TRACK    : 이미지 오차(dx, dy) 기반 velocity 제어로 풍선 추적
             lock_on 확정 후 v_approach 속도로 접근
  INTERCEPT: near_2m + lock_on 조건에서 진입
             유효한 표적 검출 소실 시 제로 속도 명령 발행
             연속 미검출 시 SEARCH 복귀 (충돌 성공 여부 미확인)

제어 방식: velocity setpoint (이미지 기반 비주얼 서보잉, IBVS)
  - yaw_rate ∝ dx (픽셀 → 좌우 yaw 보정)
  - vz       ∝ dy (픽셀 → 상하 고도 보정, NED 기준)
  - vx, vy   = v_forward × (cos/sin yaw) (현재 기수 방향 전진)

구독 토픽 (/target/*):
  balloon_bbox (Float32MultiArray, 17개 필드)
    [0]  detected   (0|1)
    [1]  conf
    [2-5] x1 y1 x2 y2 (smoothed bbox, pixels)
    [6-7] cx cy       (bbox 중심, pixels)
    [8-9] dx dy       (cx/cy - 이미지 중심, pixels)
    [10-11] image_w image_h
    [12] red_ratio
    [13] distance_m   (-1 = 추정 불가)
    [14] near_2m      (0|1)
    [15] class_id  (-1: 미검출, 0: 풍선, 1: 고정익)
    [16] lock_on   (0 또는 1)
  제어 노드는 위 bbox 메시지 하나에서 검출 상태, 거리, 근접 여부,
  lock_on 정보를 함께 읽습니다.
  YOLO 노드의 개별 토픽 발행은 다른 노드와의 호환성을 위해 유지합니다.

파라미터:
  target_altitude        : 이륙 고도 (NED, 음수=위) [기본: -5.0]
  v_approach             : TRACK 접근 속도 (m/s)   [기본: 1.5]
  v_intercept            : INTERCEPT 속도 (m/s)    [기본: 4.0]
  Kp_yaw                 : yaw 제어 이득            [기본: 0.8]
  Kp_vz                  : 고도 제어 이득 (m/s/1)  [기본: 1.0]
  search_yaw_rate        : 탐색 yaw 속도 (rad/s)   [기본: 0.3]
  lock_miss_limit        : TRACK→SEARCH 복귀 미감지 횟수 [기본: 15]
  wind_speed_warn        : 풍속 경고 (m/s)          [기본: 8.0]
  wind_speed_critical    : 강풍 RTL (m/s)           [기본: 15.0]
  attitude_recovery_timeout : 자세 복원 타임아웃(s) [기본: 2.0]
  tilt_threshold_deg     : 기울기 비상착륙 한계 (°) [기본: 30.0]
  position_threshold     : 이륙 완료 판정 거리 (m)  [기본: 0.5]
  expected_target_class   : 허용 표적 클래스 (0=풍선, 1=고정익) [기본: 0]
내부 설정:
  detection_timeout_sec   : bbox 수신 유효기간 (초) [현재 내부 설정: 0.5]

사용법:
  ros2 run interceptor_control intercept
  ros2 run interceptor_control intercept --ros-args \\
      -p target_altitude:=-8.0 -p v_approach:=2.0
"""

import math
import argparse
import os
import time
from collections import OrderedDict
from enum import Enum, auto

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, Float32MultiArray
from interceptor_interfaces.msg import TargetDetection, TargetDistance
from interceptor_control.fixed_wing_lock import FixedWingLock

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    ManualControlSetpoint,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)

NAN = float('nan')


class FlightState(Enum):
    IDLE = auto()
    PREFLIGHT = auto()
    ARMING = auto()
    TAKEOFF = auto()
    SEARCH = auto()
    TRACK = auto()
    INTERCEPT = auto()
    RECOVERY_HOLD = auto()
    RTL = auto()
    LANDING = auto()
    DONE = auto()


PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class InterceptNode(Node):
    def __init__(self):
        super().__init__('intercept')

        # ── 파라미터 ──
        self.declare_parameter('target_altitude', -5.0)
        self.declare_parameter('min_tracking_altitude', 2.0)
        self.declare_parameter('max_tracking_altitude', 5.0)

        # 실행 전에 표적 종류를 선택
        # balloon: 실제 풍선 / BBox 거리 추정
        # fixed_wing: 시뮬레이션 고정익 / Depth 거리 측정
        self.declare_parameter('target_mode', 'balloon')
        self.declare_parameter('control_mode', 'yaw_only')
        self.fixed_image_width = int(self.declare_parameter('fixed_image_width', 1280).value)
        self.fixed_image_height = int(self.declare_parameter('fixed_image_height', 960).value)
        if self.fixed_image_width <= 0 or self.fixed_image_height <= 0:
            raise ValueError('fixed image dimensions must be positive')
        self.fixed_wing_lock = FixedWingLock(
            self.declare_parameter('fixed_wing_lock_required', 5).value,
            self.declare_parameter('fixed_wing_center_on_ratio', 0.10).value,
            self.declare_parameter('fixed_wing_center_off_ratio', 0.15).value,
            self.declare_parameter('fixed_wing_lock_min_distance', 3.0).value,
            self.declare_parameter('fixed_wing_lock_max_distance', 15.0).value,
        )

        # 기본값은 비행 비활성화
        # 명시적으로 허용한 경우에만 ARM 및 이륙 가능
        self.declare_parameter('enable_flight', False)
        self.mission_start_source = str(self.declare_parameter('mission_start_source', 'rc').value)
        if self.mission_start_source not in ('rc', 'sitl', 'sitl_topic'):
            raise ValueError('mission_start_source must be rc, sitl or sitl_topic')
        if self.mission_start_source == 'sitl' and not getattr(self, '_allow_sitl_start', False):
            raise ValueError('SITL start requires the explicit sitl_yaw executable')
        self.declare_parameter('sitl_hover_test', False)
        self.declare_parameter('sitl_hover_sec', 8.0)
        self.declare_parameter('sitl_takeoff_timeout_sec', 30.0)
        # SITL 저속 접근 시험
        self.declare_parameter('sitl_approach_test', False)
        self.declare_parameter('sitl_approach_sec', 30.0)
        self.declare_parameter('sitl_lock_wait_sec', 15.0)
        self.declare_parameter('sitl_approach_speed', 1.5)
        self.declare_parameter('sitl_approach_max_travel', 1.0)
        self.declare_parameter('sitl_approach_stop_dist', 3.0)

        self.declare_parameter('intercept_dry_run', True)
        self.declare_parameter('sitl_yaw_test', False)
        self.declare_parameter('sitl_yaw_test_sec', 20.0)

        # 기존 파라미터는 호환성을 위해 유지
        self.declare_parameter('expected_target_class', 0)
        self.declare_parameter('v_approach', 1.5)
        self.declare_parameter('v_intercept', 4.0)
        self.declare_parameter('Kp_yaw', 0.8)
        self.declare_parameter('Kp_vz', 1.0)
        self.declare_parameter('search_yaw_rate', 0.3)
        self.declare_parameter('lock_miss_limit', 15)
        self.declare_parameter('wind_speed_warn', 8.0)
        self.declare_parameter('wind_speed_critical', 15.0)
        self.declare_parameter('attitude_recovery_timeout', 2.0)
        self.declare_parameter('tilt_threshold_deg', 30.0)
        self.declare_parameter('position_threshold', 0.5)

        self.target_alt = self.get_parameter('target_altitude').value
        self.min_tracking_alt = float(
        self.get_parameter('min_tracking_altitude').value
        )

        self.max_tracking_alt = float(
            self.get_parameter('max_tracking_altitude').value
        )

        if not (
            math.isfinite(self.min_tracking_alt)
            and math.isfinite(self.max_tracking_alt)
            and 0.0 < self.min_tracking_alt < self.max_tracking_alt
        ):
            raise ValueError(
                '고도 제한 설정 오류: '
                '0 < min_tracking_altitude < max_tracking_altitude 필요'
            )

        # 이륙 위치의 NED 고도 기준값
        self.takeoff_z = None

        # 실행 전에 선택한 표적 모드
        self.target_mode = str(
            self.get_parameter('target_mode').value
        ).strip().lower()

        # 모드별 설정
        TARGET_MODES = {
            'balloon': {
                'class_id': 0,
                'distance_source': 'bbox',
            },
            'fixed_wing': {
                'class_id': 1,
                'distance_source': 'depth',
            },
        }

        # 지원하지 않는 모드는 실행하지 않음
        if self.target_mode not in TARGET_MODES:
            raise ValueError(
                f'지원하지 않는 target_mode: {self.target_mode}. '
                'balloon 또는 fixed_wing을 선택해야 합니다.'
            )

        # 선택한 모드에 따라 클래스와 거리 추정 방식 결정
        mode_config = TARGET_MODES[self.target_mode]

        self.expected_target_class = mode_config['class_id']
        self.distance_source = mode_config['distance_source']

        self.control_mode = str(
            self.get_parameter('control_mode').value
        ).strip().lower()

        if self.control_mode not in (
            'yaw_only',
            'yaw_altitude',
            'full_mission',
        ):
            raise ValueError(
                f'지원하지 않는 control_mode: {self.control_mode}'
            )

        # 비행 활성화 여부
        self.enable_flight = bool(
            self.get_parameter('enable_flight').value
        )

        self.sitl_hover_test = bool(
            self.get_parameter('sitl_hover_test').value
        )
        self.sitl_hover_sec = max(
            1.0, float(self.get_parameter('sitl_hover_sec').value)
        )
        self.sitl_takeoff_timeout_sec = max(
            5.0, float(self.get_parameter('sitl_takeoff_timeout_sec').value)
        )
        self.sitl_takeoff_t0 = None
        self.sitl_hover_t0 = None
        self.sitl_flight_confirmed = False
        self.sitl_yaw_test = bool(
        self.get_parameter('sitl_yaw_test').value
        )
        self.sitl_yaw_test_sec = max(
            1.0, float(self.get_parameter('sitl_yaw_test_sec').value)
        )
        self.sitl_approach_test = bool(
            self.get_parameter('sitl_approach_test').value
        )
        if self.mission_start_source == 'sitl_topic' and not (
            self.target_mode == 'fixed_wing'
            and (self.sitl_yaw_test or self.sitl_approach_test)
            and self.get_parameter('use_sim_time').value is True
            and os.getenv('ROS_DOMAIN_ID') == '81'
            and os.getenv('ROS_LOCALHOST_ONLY') == '1'
        ):
            raise ValueError(
                'sitl_topic requires fixed_wing, use_sim_time=true, a SITL trial, '
                'ROS_DOMAIN_ID=81 and ROS_LOCALHOST_ONLY=1')
        self.sitl_approach_sec = max(
            1.0,
            float(self.get_parameter('sitl_approach_sec').value)
        )
        self.sitl_lock_wait_sec = float(self.get_parameter('sitl_lock_wait_sec').value)
        if not math.isfinite(self.sitl_lock_wait_sec) or self.sitl_lock_wait_sec <= 0:
            raise ValueError('sitl_lock_wait_sec must be finite and > 0')
        self.sitl_approach_speed = max(
            0.0,
            min(
                1.5,
                float(
                    self.get_parameter('sitl_approach_speed').value
                )
            )
        )
        self.sitl_approach_max_travel = max(
            0.1,
            min(
                1.0,
                float(
                    self.get_parameter(
                        'sitl_approach_max_travel'
                    ).value
                )
            )
        )
        self.sitl_approach_stop_dist = max(
            0.0,
            float(
                self.get_parameter(
                    'sitl_approach_stop_dist'
                ).value
            )
        )

        self.sitl_approach_t0 = None
        self.sitl_lock_wait_t0 = None
        self.sitl_approach_start_xy = None
        self.sitl_approach_started = False

        self.intercept_dry_run = bool(self.get_parameter('intercept_dry_run').value)
        self.sitl_yaw_t0 = None

        self.get_logger().info(
            f'target_mode={self.target_mode}, '
            f'control_mode={self.control_mode}, '
            f'enable_flight={self.enable_flight}'
        )

        self.get_logger().info(
            f'Target mode: {self.target_mode} | '
            f'class_id={self.expected_target_class} | '
            f'distance_source={self.distance_source}'
        )

        # 고정익 Yaw 시험에서는 낮은 SITL 시험 고도 사용
        if self.target_mode == 'fixed_wing' and self.control_mode == 'yaw_only':
            self.target_alt = -1.5  # PX4 NED: 음수는 상승

        self.takeoff_height_m = float(self.declare_parameter(
            'takeoff_height_m', abs(float(self.target_alt))
        ).value)
        if not (math.isfinite(self.takeoff_height_m)
                and 0.5 <= self.takeoff_height_m <= 5.0):
            raise ValueError('takeoff_height_m must be within 0.5..5.0 metres')

        self.v_approach = self.get_parameter('v_approach').value
        self.v_intercept = self.get_parameter('v_intercept').value
        self.Kp_yaw = self.get_parameter('Kp_yaw').value
        self.Kp_vz = self.get_parameter('Kp_vz').value
        self.search_yaw_rate = self.get_parameter('search_yaw_rate').value
        self.lock_miss_limit = self.get_parameter('lock_miss_limit').value
        self.wind_warn = self.get_parameter('wind_speed_warn').value
        self.wind_critical = self.get_parameter('wind_speed_critical').value
        self.att_timeout = self.get_parameter('attitude_recovery_timeout').value
        self.tilt_threshold = self.get_parameter('tilt_threshold_deg').value
        self.pos_threshold = self.get_parameter('position_threshold').value

        # ── Publishers ──
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)

        # ── PX4 Subscribers ──
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._cb_local_pos, PX4_QOS)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self._cb_status, PX4_QOS)
        self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry',
            self._cb_odometry, PX4_QOS)
        self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack',
            self._cb_command_ack,
            PX4_QOS
        )

        # ── 인식 Subscribers ──
        if self.target_mode == 'balloon':
            # 실기체: 기존 BBox 기반 거리 추정 결과 사용
            self.create_subscription(
                Float32MultiArray,
                '/target/balloon_bbox',
                self._cb_bbox,
                10
            )

        elif self.target_mode == 'fixed_wing':
            # SITL: YOLO 검출 정보와 Depth 거리 정보 사용
            self.create_subscription(
                TargetDetection,
                '/target/detection',
                self._cb_target_detection,
                10
            )

            self.create_subscription(
                TargetDistance,
                '/target/distance_stamped',
                self._cb_target_distance,
                10
            )

        # ── 비행 상태 ──
        self.state = FlightState.IDLE
        self.local_pos = VehicleLocalPosition()
        self.vehicle_status = VehicleStatus()

        self.last_local_pos_time = None
        self.last_vehicle_status_time = None

        # PX4 위치 정보 최대 허용 수신 간격
        self.local_position_timeout_sec = 0.5

        # PX4 상태 메시지 수신 중단 감지 기준
        self.vehicle_status_loss_timeout_sec = 1.5

        # RTL/LAND 제어권 이양 확인용 상태 최신성 기준
        # 초기에는 같은 값을 사용하고, 향후 SITL 시험을 통해 별도 조정
        self.handover_status_timeout_sec = 1.5

        self.last_command_ack = None
        self.last_command_ack_time = None
        self.pending_command = None
        self.pending_command_sent_time = None
        self.handover_command_sent = False
        self.handover_failed = False
        self.vehicle_status_lost_reported = False
        self.setpoint_counter = 0
        self.takeoff_xy = [0.0, 0.0]

        # ── 인식 상태 ──
        self.detected = False
        self.target_class_id = -1  # -1: 없음, 0: 풍선, 1: 고정익
        self.bbox_dx = 0.0       # 이미지 중심 대비 픽셀 오차 (양수 = 오른쪽/아래)
        self.bbox_dy = 0.0
        self.image_w = 1280.0
        self.image_h = 960.0
        self.lock_on = False
        self.distance_m = -1.0
        self.near_2m = False
        self.miss_count = 0      # TRACK/INTERCEPT 연속 미감지 횟수

        # 최근 YOLO bbox 메시지 수신 시각
        self.last_bbox_time = None
        self.detection_timeout_sec = 0.5

        # ── 고정익 모드: YOLO–Depth 데이터 동기화 ──

        # 같은 촬영 시각을 가진 YOLO·Depth 메시지를 임시 보관
        self.target_pairs = OrderedDict()

        # 유효한 데이터 쌍을 마지막으로 수신한 시각
        self.last_target_pair_time = None

        # 영상 촬영 시각 기준 최대 허용 지연: 0.15초
        self.target_data_age_limit_ns = 150_000_000

        # 유효한 데이터가 0.3초 이상 없으면 표적 정보 무효화
        self.target_pair_timeout_sec = 0.30

        # 동기화된 데이터만 제어에 사용하기 위한 상태
        self.target_pair_valid = False
        self.last_accepted_target_stamp_ns = None

        # ── 자세/풍속 ──
        self.yaw_rad = 0.0
        self.tilt_deg = 0.0

        # PX4 Odometry 최신성 검사
        self.last_odometry_time = None
        self.odometry_timeout_sec = 0.5

        self.wind_speed_est = None  # 실제 풍속 정보 없음 (미측정)
        self.attitude_disturbed_since = None

        # Configuration is read once. A disabled process never sends flight commands.
        self._mission_active = False
        self._mission_stopped = False
        self._offboard_seen = False
        self._armed_seen = False
        self._arm_request_wall = None
        self._start_nav = None
        self._sb_rx_wall = None
        self._sb_sample = None
        self._sb_publication = None
        self._sb_down = False
        self._sb_saw_up = False
        self._sb_position = None
        self._sitl_topic_seen_false = False
        self._sitl_topic_level = False
        self._sitl_topic_last_rx = None
        self._sitl_topic_authorized = False
        self.sitl_topic_timeout_sec = 0.5
        self._status_rx_wall = None
        self._position_rx_wall = None
        self._odometry_rx_wall = None
        self._mission_yaw = 0.0
        self._start_position_resets = None
        switch_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=1,
        )
        self.create_subscription(
            ManualControlSetpoint, '/fmu/out/manual_control_setpoint',
            self._cb_mission_switch, switch_qos,
        )
        self.create_subscription(Bool, '/mission/start', self._cb_mission_start, 1)
        self.create_subscription(Bool, '/mission/stop', self._cb_mission_stop, 1)
        if self.mission_start_source == 'sitl_topic':
            self.create_subscription(
                Bool, '/sitl/mission_enable', self._cb_sitl_topic_enable, 10)
        self.switch_timer = self.create_timer(0.05, self._mission_guard)
        if self.mission_start_source == 'sitl_topic':
            self.get_logger().info(
                f'WAITING enable_flight={self.enable_flight}; '
                '/sitl/mission_enable false -> true, then 10 Hz heartbeat required')
        else:
            self.get_logger().info(
                f'WAITING enable_flight={self.enable_flight}; SB up -> down to request start')
        self.timer = self.create_timer(0.1, self._control_loop)

        # 비행 비활성화 상태에서 센서 입력 확인용 로그
        self.observe_timer = self.create_timer(
            1.0, self._observe_target
        )

        self.get_logger().info('=== Mission 3: Balloon Intercept ===')
        self.get_logger().info(f'  이륙 고도    : {self.takeoff_height_m:.1f}m')
        self.get_logger().info(f'  접근 속도    : {self.v_approach}m/s')
        self.get_logger().info(f'  요격 속도    : {self.v_intercept}m/s')
        self.get_logger().info(f'  탐색 yaw     : {math.degrees(self.search_yaw_rate):.1f}°/s')
        self.get_logger().info(f'  Kp_yaw={self.Kp_yaw}  Kp_vz={self.Kp_vz}')

    # =========================================================================
    # 인식 콜백
    # =========================================================================
    
    # ── 고정익: YOLO + Depth 동기화 콜백 ──

    def _sb_fresh(self):
        return (self._sb_rx_wall is not None
                and 0.0 <= time.monotonic() - self._sb_rx_wall < 0.5)

    def _cb_mission_switch(self, msg):
        if self.mission_start_source != 'rc':
            return
        if (not msg.valid or msg.data_source != 1
                or not math.isfinite(float(msg.aux1))):
            self._sb_rx_wall = None
            self._sb_down = False
            self._sb_saw_up = False
            self._mission_guard()
            return
        # RC_TIMESTAMP_V3: sample time can move slightly backwards after
        # DDS time-offset updates. Check publication progress and sample age
        # within this message instead of requiring globally increasing samples.
        published = int(msg.timestamp)
        sample = int(msg.timestamp_sample)
        age_us = published - sample
        if published <= 0 or sample <= 0 or not -1000 <= age_us < 500000:
            self._sb_rx_wall = None
            self._sb_down = False
            self._sb_saw_up = False
            if self._mission_active:
                self._stop_mission(f'RC sample age invalid: {age_us}us')
            return
        previous = self._sb_publication
        if previous is not None and published <= previous:
            # Duplicates/out-of-order publications do not refresh the watchdog.
            return
        self._sb_publication = published
        if not self._sb_fresh():
            self._sb_saw_up = False
        self._sb_sample = sample
        self._sb_rx_wall = time.monotonic()
        aux = float(msg.aux1)
        position = 'UP' if aux <= -0.7 else ('DOWN' if aux >= 0.7 else 'MIDDLE')
        self._sb_down = position == 'DOWN'
        if position != self._sb_position:
            self.get_logger().info(f'SB={position} aux1={aux:.3f}')
            self._sb_position = position
        if position == 'UP':
            self._sb_saw_up = True
        self._mission_guard()
        if self._sb_down and self._sb_saw_up:
            self._sb_saw_up = False
            self.get_logger().info('SB_DOWN: mission start requested')
            self._cb_mission_start(Bool(data=True))

    def _cb_mission_start(self, msg):
        if not msg.data:
            return
        reason = None
        if not self.enable_flight:
            reason = 'bench mode (enable_flight=False)'
        elif self._mission_stopped or self.state == FlightState.DONE:
            reason = 'mission stopped/finished; restart node to reset'
        elif self._mission_active or self.state != FlightState.IDLE:
            reason = 'mission already active'
        elif self.mission_start_source == 'sitl_topic' and not self._sitl_topic_authorized:
            reason = 'fresh false-to-true /sitl/mission_enable edge required'
        elif self.mission_start_source == 'rc' and (not self._sb_fresh() or not self._sb_down):
            reason = 'fresh SB DOWN input required'
        else:
            reason = self._mission_input_error()
            if reason is None and not self.vehicle_status.pre_flight_checks_pass:
                reason = 'PX4 preflight checks have not passed'
            if reason is None and self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
                reason = 'PX4 must be disarmed before start'
        if reason is not None:
            self.get_logger().warn(f'START_REJECTED: {reason}')
            return
        self._start_nav = self.vehicle_status.nav_state
        self.takeoff_xy = [float(self.local_pos.x), float(self.local_pos.y)]
        self._mission_yaw = float(self.local_pos.heading)
        self.takeoff_z = float(self.local_pos.z)
        self.target_alt = self.takeoff_z - self.takeoff_height_m
        self._start_position_resets = (
            int(getattr(self.local_pos, 'xy_reset_counter', 0)),
            int(getattr(self.local_pos, 'z_reset_counter', 0)),
        )
        self.get_logger().info(
            f'TAKEOFF_GOAL relative_up={self.takeoff_height_m:.2f}m '
            f'start_z={self.takeoff_z:.2f} target_z={self.target_alt:.2f} '
            f'hold_xy={self.takeoff_xy}'
        )
        self._mission_active = True
        self.setpoint_counter = 0
        self.state = FlightState.PREFLIGHT
        self.get_logger().info('START_ACCEPTED -> PREFLIGHT')

    def _cb_mission_stop(self, msg):
        if msg.data and self._mission_active:
            self._stop_mission('explicit stop request')

    def _cb_sitl_topic_enable(self, msg):
        if self.mission_start_source != 'sitl_topic':
            return
        now = time.monotonic()
        if not msg.data:
            if self._mission_active:
                self._log_sitl_topic_stop('FALSE_MESSAGE', msg.data, now)
            if self._mission_active and self.state in (
                FlightState.SEARCH, FlightState.TRACK, FlightState.INTERCEPT
            ):
                # While Offboard is still owned, replace any prior motion setpoint.
                self._publish_velocity_sp()
            self._sitl_topic_seen_false = True
            self._sitl_topic_level = False
            self._sitl_topic_last_rx = now
            if self._mission_active:
                self._stop_mission('SITL topic disabled')
            return
        rising = self._sitl_topic_seen_false and not self._sitl_topic_level
        self._sitl_topic_level = True
        self._sitl_topic_last_rx = now
        if rising and not self._mission_stopped:
            self._sitl_topic_authorized = True
            try:
                self._cb_mission_start(msg)
            finally:
                self._sitl_topic_authorized = False

    def _log_sitl_topic_stop(self, cause, raw_data, now):
        age_ms = (None if self._sitl_topic_last_rx is None else
                  (now - self._sitl_topic_last_rx) * 1000.0)
        self.get_logger().warning(
            f'SITL_TOPIC_STOP cause={cause} raw_data={raw_data!r} '
            f'heartbeat_age_ms={age_ms} state={self.state.name} '
            f'clock=monotonic')

    def _stop_mission(self, reason):
        if self._mission_stopped:
            return
        self._mission_active = False
        self._mission_stopped = True
        self._sb_saw_up = False
        self.state = FlightState.DONE
        self.get_logger().warn(f'ABORTED: {reason}; outputs stopped; restart required')

    def _mission_input_error(self):
        now = time.monotonic()
        for name, received, limit in (
            ('status', self._status_rx_wall, 1.5),
            ('position', self._position_rx_wall, 0.5),
            ('odometry', self._odometry_rx_wall, 0.5),
        ):
            if received is None or not 0.0 <= now - received < limit:
                return f'PX4 {name} missing/stale'
        if self.vehicle_status.failsafe:
            return 'PX4 failsafe active'
        pos = self.local_pos
        # PX4 v1.16.1 heading_good_for_control uses final in-flight mag
        # alignment, so requiring it before ARM creates a circular condition.
        # Keep PX4 preflight approval at start/ARM, valid finite position/yaw,
        # fresh odometry, failsafe checks, and PX4's own command acceptance.
        if (not pos.xy_valid or not pos.z_valid
                or not all(math.isfinite(float(v)) for v in
                           (pos.x, pos.y, pos.z, pos.heading))):
            return 'PX4 local position/heading invalid'
        return None

    def _mission_guard(self):
        if not self._sb_fresh():
            self._sb_saw_up = False
        if not self._mission_active:
            return False
        if self.mission_start_source == 'sitl_topic':
            now = time.monotonic()
            age = (None if self._sitl_topic_last_rx is None else
                   now - self._sitl_topic_last_rx)
            if not self._sitl_topic_level:
                self._log_sitl_topic_stop('INTERNAL_DISABLED', False, now)
                self._stop_mission('SITL topic internally disabled')
                return False
            if age is None or not 0.0 <= age < self.sitl_topic_timeout_sec:
                self._log_sitl_topic_stop('HEARTBEAT_TIMEOUT', self._sitl_topic_level, now)
                self._stop_mission('SITL topic heartbeat timed out')
                return False
        if self.mission_start_source == 'rc' and (not self._sb_fresh() or not self._sb_down):
            self._stop_mission('SB released or RC input stale/invalid')
            return False
        reason = self._mission_input_error()
        if reason is not None:
            self._stop_mission(reason)
            return False
        resets = (
            int(getattr(self.local_pos, 'xy_reset_counter', 0)),
            int(getattr(self.local_pos, 'z_reset_counter', 0)),
        )
        if resets != self._start_position_resets:
            self._stop_mission('PX4 position frame reset after start')
            return False
        if self.state in (FlightState.PREFLIGHT, FlightState.ARMING):
            pos = self.local_pos
            moved = math.hypot(float(pos.x) - self.takeoff_xy[0],
                               float(pos.y) - self.takeoff_xy[1])
            if moved > 0.75 or abs(float(pos.z) - self.takeoff_z) > 0.75:
                self._stop_mission('position moved/drifted during ground preparation')
                return False
        status = self.vehicle_status
        nav = status.nav_state
        if nav == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self._offboard_seen = True
        else:
            expected_handover = (
                self.pending_command == VehicleCommand.VEHICLE_CMD_NAV_LAND
                and self.state == FlightState.LANDING
                and nav == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            ) or (
                self.pending_command == VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
                and self.state == FlightState.RTL
                and nav == VehicleStatus.NAVIGATION_STATE_AUTO_RTL
            )
            if expected_handover:
                # PX4 owns the landing/return now; never reclaim Offboard.
                self._stop_mission('PX4 accepted requested LAND/RTL handover')
                return False
            if self._offboard_seen or nav != self._start_nav:
                self._stop_mission('PX4 changed mode; relinquishing control')
                return False
        armed = status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if armed:
            if self._arm_request_wall is None:
                self._stop_mission('vehicle armed before mission ARM request')
                return False
            self._armed_seen = True
        elif self._armed_seen:
            self._stop_mission('PX4 disarmed')
            return False
        if (self._arm_request_wall is not None
                and time.monotonic() - self._arm_request_wall >= 5.0
                and not (armed and nav == VehicleStatus.NAVIGATION_STATE_OFFBOARD)):
            self._stop_mission('ARM/Offboard confirmation timeout; no retry')
            return False
        return True

    def _cb_target_detection(self, msg: TargetDetection):
        self._store_target_pair('detection', msg)

    def _cb_target_distance(self, msg: TargetDistance):
        self._store_target_pair('distance', msg)

    def _update_fixed_wing_lock(self, valid, reason='INVALID_DATA'):
        previous_count = self.fixed_wing_lock.count
        changed, release_reason = self.fixed_wing_lock.update(
            valid, self.distance_m, self.bbox_dx, self.bbox_dy,
            self.fixed_image_width, self.fixed_image_height, reason)
        self.lock_on = self.fixed_wing_lock.locked
        if not changed and previous_count > 0 and self.fixed_wing_lock.count == 0:
            self.get_logger().info(
                f'LOCK_STREAK_RESET reason={release_reason} previous_count={previous_count} '
                f'distance={self.distance_m:.3f} bbox_dx={self.bbox_dx:.1f} '
                f'bbox_dy={self.bbox_dy:.1f}')
        if changed:
            event = 'LOCK_ACQUIRED' if self.lock_on else 'LOCK_RELEASED'
            detail = '' if self.lock_on else f' reason={release_reason}'
            self.get_logger().info(
                f'{event}{detail} distance={self.distance_m:.3f} '
                f'bbox_dx={self.bbox_dx:.1f} bbox_dy={self.bbox_dy:.1f} '
                f'consecutive={self.fixed_wing_lock.count}')

    def _store_target_pair(self, kind, msg):
        # ROS Header의 촬영 시각을 나노초로 변환
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

        if stamp_ns <= 0:
            self._update_fixed_wing_lock(False)
            self.target_pair_valid = False
            self.detected = False
            self.distance_m = -1.0
            self.last_bbox_time = None
            return

        # 같은 촬영 시각을 가진 메시지를 하나로 묶음
        entry = self.target_pairs.setdefault(stamp_ns, {})
        entry[kind] = msg

        # 아직 두 메시지가 모두 도착하지 않았다면 대기
        if 'detection' not in entry or 'distance' not in entry:
            while len(self.target_pairs) > 30:
                self.target_pairs.popitem(last=False)
            return

        detection = entry['detection']
        distance = entry['distance']
        self.target_pairs.pop(stamp_ns, None)

        # 현재 ROS 시간과 촬영 시각 차이
        now_ns = self.get_clock().now().nanoseconds
        age_ns = now_ns - stamp_ns

        box = (
            detection.x1,
            detection.y1,
            detection.x2,
            detection.y2,
        )

        # YOLO 클래스, 거리값, 동기화 상태 검사
        valid = (
            detection.detected
            and detection.class_id == self.expected_target_class
            and distance.valid
            and detection.header.frame_id == distance.header.frame_id
            and 0 <= age_ns <= self.target_data_age_limit_ns
            and (self.last_accepted_target_stamp_ns is None or stamp_ns > self.last_accepted_target_stamp_ns)
            and math.isfinite(distance.distance_m)
            and 0.3 < distance.distance_m < 20.0
            and math.isfinite(distance.sync_diff_ms)
            and abs(distance.sync_diff_ms) <= 20.0
            and all(math.isfinite(v) for v in box)
            and 0 <= detection.x1 < detection.x2 <= self.fixed_image_width
            and 0 <= detection.y1 < detection.y2 <= self.fixed_image_height
        )

        if not valid:
            self._update_fixed_wing_lock(False)
            self.target_pair_valid = False
            self.detected = False
            self.distance_m = -1.0
            self.last_bbox_time = None
            return

        # 유효한 데이터만 기존 IBVS 변수에 반영
        self.image_w = float(self.fixed_image_width)
        self.image_h = float(self.fixed_image_height)

        self.bbox_dx = (
            (detection.x1 + detection.x2) / 2.0
            - self.image_w / 2.0
        )
        self.bbox_dy = (
            (detection.y1 + detection.y2) / 2.0
            - self.image_h / 2.0
        )

        self.detected = True
        self.target_class_id = detection.class_id
        self.distance_m = float(distance.distance_m)
        self.near_2m = self.distance_m <= 2.0

        self.target_pair_valid = True
        self.last_accepted_target_stamp_ns = stamp_ns
        self._update_fixed_wing_lock(True)
        self.get_logger().info(
            f'TARGET_INPUT_ACCEPTED stamp={stamp_ns} class={detection.class_id} '
            f'distance={distance.distance_m:.3f} age_ms={age_ns / 1e6:.2f} '
            f'sync_ms={distance.sync_diff_ms:.2f} target_pair_valid=True '
            f'lock_count={self.fixed_wing_lock.count} lock_on={self.lock_on}',
            throttle_duration_sec=1.0)
        self.last_target_pair_time = self.get_clock().now()
        self.last_bbox_time = self.last_target_pair_time

    def _observe_target(self):
        # 비행 중에는 관측 로그를 출력하지 않음
        if self.enable_flight:
            return

        # 현재 수신한 정보의 유효성 확인
        valid = self._has_valid_detection()

        self.get_logger().info(
            f'[OBSERVE] '
            f'mode={self.target_mode} '
            f'valid={valid} '
            f'target_pair_valid={self.target_pair_valid if self.target_mode == "fixed_wing" else "n/a"} '
            f'class={self.target_class_id} '
            f'dx={self.bbox_dx:.1f}px '
            f'dy={self.bbox_dy:.1f}px '
            f'dist={self.distance_m:.2f}m '
            f'near_2m={self.near_2m} '
            f'lock_on={self.lock_on}'
        )

    def _cb_bbox(self, msg: Float32MultiArray):
        d = msg.data

        # 17개 필드가 없거나 제어에 필요한 숫자가 비정상이면 거부
        required_indices = (0, 8, 9, 10, 11, 13, 14, 15, 16)

        invalid_message = (
            len(d) != 17
            or any(
                not math.isfinite(float(d[i]))
                for i in required_indices
            )
        )

        if not invalid_message:
            invalid_message = (
                d[0] > 0.5
                and (
                    d[10] <= 0.0
                    or d[11] <= 0.0
                )
            )

            # 검출 성공 시 클래스 ID는 정확히 0 또는 1이어야 함
        if not invalid_message and d[0] > 0.5:
            if d[15] not in (0.0, 1.0):
                invalid_message = True

        # 풍선 거리와 근접 플래그의 일관성 확인
        if not invalid_message and d[0] > 0.5:
            distance_m = float(d[13])
            near_2m = d[14] > 0.5
            class_id = int(d[15])

            if class_id == 0:
                # 거리 추정 불가 또는 0 이하이면 검출 정보 무효화
                if distance_m <= 0.0:
                    invalid_message = True

                # 현재 YOLO의 근접 기준은 2.0m
                elif near_2m != (distance_m <= 2.0):
                    invalid_message = True

            elif class_id == 1:
                # 고정익에는 아직 거리 추정을 적용하지 않음
                if distance_m != -1.0 or near_2m:
                    invalid_message = True

        if invalid_message:
            self.detected = False
            self.target_class_id = -1
            self.bbox_dx = 0.0
            self.bbox_dy = 0.0
            self.lock_on = False
            self.distance_m = -1.0
            self.near_2m = False
            self.last_bbox_time = None
            return

        # 정상 형식의 메시지를 받은 시각
        self.last_bbox_time = self.get_clock().now()

        # 표적 검출 여부 및 클래스
        self.detected = d[0] > 0.5
        self.target_class_id = int(d[15]) if self.detected else -1

        # 영상 중심 오차
        self.bbox_dx = float(d[8])
        self.bbox_dy = float(d[9])

        # 영상 크기
        if d[10] > 0:
            self.image_w = float(d[10])

        if d[11] > 0:
            self.image_h = float(d[11])

        # 같은 YOLO 메시지에서 나머지 정보 수신
        if self.detected:
            self.distance_m = float(d[13])
            self.near_2m = d[14] > 0.5
            self.lock_on = d[16] > 0.5
        else:
            self.bbox_dx = 0.0
            self.bbox_dy = 0.0
            self.distance_m = -1.0
            self.near_2m = False
            self.lock_on = False

    def _is_detection_fresh(self) -> bool:
        """최근 bbox 메시지가 수신되었는지 확인한다."""
        if self.last_bbox_time is None:
            return False

        elapsed = (
            self.get_clock().now() - self.last_bbox_time
        ).nanoseconds / 1e9

        return 0.0 <= elapsed <= self.detection_timeout_sec

    def _has_valid_detection(self) -> bool:
        """표적 모드에 따라 최신 검출 데이터의 유효성을 확인한다."""

        # 모든 모드에 공통으로 적용하는 조건
        basic_valid = (
            self._is_detection_fresh()
            and self.detected
            and self.target_class_id == self.expected_target_class
        )

        if not basic_valid:
            if self.target_mode == 'fixed_wing':
                self._update_fixed_wing_lock(False, 'DATA_TIMEOUT' if not self._is_detection_fresh() else 'INVALID_DATA')
            return False

        # 풍선 모드: 기존 BBox 기반 검출 및 거리 추정 사용
        if self.target_mode == 'balloon':
            return (
                math.isfinite(self.distance_m)
                and self.distance_m > 0.0
            )

        # 고정익 모드: 동기화된 YOLO + Depth 데이터만 사용
        if self.target_mode == 'fixed_wing':
            if not self.target_pair_valid:
                self._update_fixed_wing_lock(False)
                return False

            if self.last_target_pair_time is None:
                self._update_fixed_wing_lock(False, 'DATA_TIMEOUT')
                return False

            elapsed = (
                self.get_clock().now() - self.last_target_pair_time
            ).nanoseconds / 1e9

            fresh = (
                0.0 <= elapsed <= self.target_pair_timeout_sec
                and math.isfinite(self.distance_m)
                and 0.3 < self.distance_m < 20.0
            )
            if not fresh:
                self._update_fixed_wing_lock(False, 'DATA_TIMEOUT' if not 0.0 <= elapsed <= self.target_pair_timeout_sec else 'INVALID_DATA')
            return fresh

        return False

    # =========================================================================
    # PX4 콜백
    # =========================================================================


    def _is_local_position_ready(self) -> bool:
        """PX4 위치 정보가 최신이며 자동 이륙에 사용 가능한지 확인."""

        if self.last_local_pos_time is None:
            return False

        elapsed_sec = (
            self.get_clock().now() - self.last_local_pos_time
        ).nanoseconds / 1e9

        if not (0.0 <= elapsed_sec < self.local_position_timeout_sec):
            return False

        pos = self.local_pos

        # 공통 위치 추정 검사 (SITL / 실기체 동일)
        # 수평 위치와 고도 추정이 유효해야 함
        if not (pos.xy_valid and pos.z_valid):
            return False

        # 위치와 Heading 값이 정상적인 숫자인지 확인
        if not all(
            math.isfinite(float(v))
            for v in (pos.x, pos.y, pos.z, pos.heading)
        ):
            return False

        return True


    def _cb_local_pos(self, msg):
        """PX4 위치 및 지면 기준 속도 정보를 저장한다."""
        self.local_pos = msg
        self._position_rx_wall = time.monotonic()
        self.last_local_pos_time = self.get_clock().now()

        # msg.vx, msg.vy는 기체의 지면 기준 속도이며
        # 실제 풍속이 아니므로 wind_speed_est에 대입하지 않는다.

    def _cb_status(self, msg):
        """PX4 비행 상태와 ROS 2 수신 시각 저장."""
        self.vehicle_status = msg
        self.last_vehicle_status_time = self.get_clock().now()
        self._status_rx_wall = time.monotonic()
        self._mission_guard()

    def _cb_command_ack(self, msg):
        """현재 대기 중인 RTL/LAND 명령의 ACK만 저장."""
        if self.pending_command is None:
            return

        if msg.command != self.pending_command:
            return

        self.last_command_ack = msg
        self.last_command_ack_time = self.get_clock().now()

    def _is_pending_command_accepted(self) -> bool:
        """현재 대기 중인 명령에 대한 ACCEPTED 응답인지 검사."""
        if self.pending_command is None:
            return False

        if self.pending_command_sent_time is None:
            return False

        if self.last_command_ack is None:
            return False

        if self.last_command_ack_time is None:
            return False

        # 다른 명령에 대한 ACK는 인정하지 않음
        if self.last_command_ack.command != self.pending_command:
            return False

        # 수락된 명령만 인정
        if (
            self.last_command_ack.result
            != VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
        ):
            return False

        # 요청 이전에 저장된 ACK는 인정하지 않음
        if (
            self.last_command_ack_time.nanoseconds
            < self.pending_command_sent_time.nanoseconds
        ):
            return False

        return True

    def _is_pending_command_rejected(self) -> bool:
        """현재 종료 명령에 대한 명시적인 거부·실패 ACK인지 확인."""

        if self.pending_command is None:
            return False

        if self.pending_command_sent_time is None:
            return False

        if self.last_command_ack is None:
            return False

        if self.last_command_ack_time is None:
            return False

        # 다른 명령에 대한 ACK는 무시
        if self.last_command_ack.command != self.pending_command:
            return False

        # 요청 이전에 수신한 ACK는 무시
        if (
            self.last_command_ack_time.nanoseconds
            < self.pending_command_sent_time.nanoseconds
        ):
            return False

        # 명시적으로 거부되거나 실패한 경우만 True
        return self.last_command_ack.result in (
            VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED,
            VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED,
            VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED,
        )

    def _is_handover_timed_out(self, timeout_sec: float = 3.0) -> bool:
        """종료 명령 전송 후 지정된 대기 시간이 지났는지 확인."""

        if self.pending_command is None:
            return False

        if self.pending_command_sent_time is None:
            return False

        elapsed_sec = (
            self.get_clock().now()
            - self.pending_command_sent_time
        ).nanoseconds / 1e9

        # 시간이 역행한 경우에는 시간 초과로 판단하지 않음
        if elapsed_sec < 0:
            return False

        return elapsed_sec >= timeout_sec

    def _is_vehicle_status_fresh(self, timeout_sec=None) -> bool:
        """지정된 시간 이내에 PX4 상태 메시지를 수신했는지 확인."""

        if self.last_vehicle_status_time is None:
            return False

        # 별도 기준을 지정하지 않으면 통신 감시 기준 사용
        if timeout_sec is None:
            timeout_sec = self.vehicle_status_loss_timeout_sec

        now = self.get_clock().now()

        elapsed_sec = (
            now - self.last_vehicle_status_time
        ).nanoseconds / 1e9

        return 0.0 <= elapsed_sec <= timeout_sec

    def _is_odometry_fresh(self) -> bool:
        """PX4 Odometry가 최근에 정상 수신되었는지 확인."""

        # 아직 정상 Odometry를 한 번도 받지 않은 경우
        if self.last_odometry_time is None:
            return False

        # 마지막 수신 이후 경과 시간 계산
        elapsed_sec = (
            self.get_clock().now() - self.last_odometry_time
        ).nanoseconds / 1e9

        # 시간이 역행했거나 허용 시간을 초과한 경우
        if elapsed_sec < 0:
            return False

        if elapsed_sec >= self.odometry_timeout_sec:
            return False

        return True

    def _is_vehicle_status_lost(self) -> bool:
        """한 번 이상 수신했던 PX4 상태 정보가 오래되었는지 확인."""

        # 상태 메시지를 한 번도 받지 않은 경우와
        # 수신하다가 끊긴 경우를 구분한다.
        if self.last_vehicle_status_time is None:
            return False

        return not self._is_vehicle_status_fresh()

    def _monitor_vehicle_status(self):
        """PX4 상태 메시지 수신 중단과 복구를 기록한다."""

        # PX4 상태 메시지를 수신하다가 끊긴 경우
        if self._is_vehicle_status_lost():
            if not self.vehicle_status_lost_reported:
                self.vehicle_status_lost_reported = True
                self.get_logger().error(
                    '[PX4 STATUS LOST] 상태 메시지 수신 중단 '
                    '(제어권 상태 확인 불가)'
                )

            # 추적 중 통신이 끊기면 안전 대기 상태로 전환
            if self.state in (
                FlightState.SEARCH,
                FlightState.TRACK,
                FlightState.INTERCEPT,
            ):
                self.state = FlightState.RECOVERY_HOLD
                self.get_logger().warning(
                    '→ RECOVERY_HOLD (PX4 상태 통신 단절)'
                )

        # 이전에 끊겼던 상태 메시지가 다시 수신된 경우
        elif (
            self.vehicle_status_lost_reported
            and self._is_vehicle_status_fresh()
        ):
            self.vehicle_status_lost_reported = False
            self.get_logger().info(
                '[PX4 STATUS RECOVERED] 상태 메시지 수신 복구'
            )

    def _is_pending_mode_active(self) -> bool:
        """최신 PX4 상태가 요청한 종료 비행 모드인지 확인."""

        if self.pending_command is None:
            return False

        # 제어권 이양 확인용 최신성 기준 적용
        if not self._is_vehicle_status_fresh(
            self.handover_status_timeout_sec
        ):
            return False

        # 종료 명령을 요청한 시각이 없으면 판단 불가
        if self.pending_command_sent_time is None:
            return False

        # 종료 명령 이전에 수신한 상태는 인정하지 않음
        if (
            self.last_vehicle_status_time.nanoseconds
            < self.pending_command_sent_time.nanoseconds
        ):
            return False

        nav_state = self.vehicle_status.nav_state

        # RTL 요청 → PX4가 실제 RTL 모드인지 확인
        if (
            self.pending_command
            == VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
        ):
            return (
                nav_state
                == VehicleStatus.NAVIGATION_STATE_AUTO_RTL
            )

        # 착륙 요청 → PX4가 실제 자동 착륙 모드인지 확인
        if (
            self.pending_command
            == VehicleCommand.VEHICLE_CMD_NAV_LAND
        ):
            return (
                nav_state
                == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            )

        return False

    def _is_handover_confirmed(self) -> bool:
        """PX4가 종료 명령을 수락하고 해당 비행 모드로 전환했는지 확인."""

        # 1. 현재 종료 명령에 대한 ACK 수락 여부
        if not self._is_pending_command_accepted():
            return False

        # 2. PX4의 실제 RTL/LAND 모드 전환 여부
        if not self._is_pending_mode_active():
            return False

        return True

    def _cb_odometry(self, msg):
        q = msg.q  # [w, x, y, z]

        # 쿼터니언 데이터가 부족하면 무시
        if len(q) < 4:
            return

        # NaN 또는 무한대 값이 있으면 무시
        if not all(math.isfinite(float(v)) for v in q[:4]):
            return

        # 크기가 0에 가까운 잘못된 쿼터니언은 무시
        norm = math.sqrt(sum(float(v) ** 2 for v in q[:4]))
        if norm < 1e-6:
            return

        # 쿼터니언 정규화
        w, x, y, z = (float(v) / norm for v in q[:4])

        siny = 2.0 * (w * z + x * y)
        cosy = 1.0 - 2.0 * (y ** 2 + z ** 2)
        self.yaw_rad = float(math.atan2(siny, cosy))

        # 정상 Odometry 수신 시각 저장
        self.last_odometry_time = self.get_clock().now()
        self._odometry_rx_wall = time.monotonic()

        # Roll 계산 (정규화된 쿼터니언 사용)
        sinr = 2.0 * (w * x + y * z)
        cosr = 1.0 - 2.0 * (x ** 2 + y ** 2)
        roll = math.atan2(sinr, cosr)

        # Pitch 계산 (정규화된 쿼터니언 사용)
        sinp = 2.0 * (w * y - z * x)
        sinp = max(-1.0, min(1.0, sinp))
        pitch = math.asin(sinp)

        # 기울기 계산 및 기존 안전 검사 유지
        self.tilt_deg = float(
            math.degrees(math.sqrt(roll ** 2 + pitch ** 2))
        )
        self._check_attitude_safety()

    # =========================================================================
    # 안전 모니터
    # =========================================================================

    def _enter_handover_state(self, new_state: FlightState):
        """RTL 또는 LANDING 진입 시 종료 명령 관련 상태를 초기화한다."""

        if not self._mission_active or self._mission_stopped:
            return
        if new_state not in (FlightState.RTL, FlightState.LANDING):
            raise ValueError("RTL 또는 LANDING 상태만 허용합니다.")

        # 동일한 상태로 다시 진입하면 초기화하지 않음
        if self.state == new_state:
            return

        self.handover_command_sent = False
        self.handover_failed = False
        self.pending_command = None
        self.pending_command_sent_time = None
        self.last_command_ack = None
        self.last_command_ack_time = None

        self.state = new_state

    def _check_wind_safety(self) -> bool:
        if self.state not in (
            FlightState.SEARCH,
            FlightState.TRACK,
            FlightState.INTERCEPT,
        ):
            return True

        # 신뢰할 수 있는 풍속 정보가 없는 경우
        if self.wind_speed_est is None:
            return True

        if self.wind_speed_est >= self.wind_critical:
            self.get_logger().error(
                f'[WIND CRITICAL] {self.wind_speed_est:.1f}m/s '
                f'≥ {self.wind_critical}m/s → RTL'
            )
            self._enter_handover_state(FlightState.RTL)
            return False

        if self.wind_speed_est >= self.wind_warn:
            self.get_logger().warn(
                f'[WIND WARNING] {self.wind_speed_est:.1f}m/s'
            )

        return True

    def _check_attitude_safety(self):
        if self.state in (FlightState.IDLE, FlightState.PREFLIGHT, FlightState.DONE):
            return
        if self.tilt_deg > self.tilt_threshold:
            now = self.get_clock().now()
            if self.attitude_disturbed_since is None:
                self.attitude_disturbed_since = now
                self.get_logger().warn(
                    f'[ATTITUDE] 기울기 {self.tilt_deg:.1f}° > {self.tilt_threshold}° — 복원 대기')
            else:
                elapsed = (now - self.attitude_disturbed_since).nanoseconds / 1e9
                if elapsed > self.att_timeout:
                    self.get_logger().error(
                        f'[ATTITUDE CRITICAL] {elapsed:.1f}초 내 복원 실패 → 비상 착륙')
                    self._enter_handover_state(FlightState.LANDING)
        else:
            if self.attitude_disturbed_since is not None:
                elapsed = (self.get_clock().now() - self.attitude_disturbed_since).nanoseconds / 1e9
                self.get_logger().info(f'[ATTITUDE] 자세 복원 완료 ({elapsed:.2f}초)')
                self.attitude_disturbed_since = None

    # =========================================================================
    # PX4 명령 헬퍼
    # =========================================================================

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _publish_offboard_mode(self, *, position: bool):
        if not self._mission_guard():
            return
        msg = OffboardControlMode()
        msg.position = position
        msg.velocity = not position
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.offboard_pub.publish(msg)

    def _publish_position_sp(self, x=None, y=None, z=None, yaw=None):
        if not self._mission_guard():
            return
        x = self.takeoff_xy[0] if x is None else x
        y = self.takeoff_xy[1] if y is None else y
        z = self.target_alt if z is None else z
        yaw = self._mission_yaw if yaw is None else yaw
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [NAN, NAN, NAN]
        msg.acceleration = [NAN, NAN, NAN]
        msg.yaw = float(yaw)
        msg.yawspeed = NAN
        msg.timestamp = self._now_us()
        self.setpoint_pub.publish(msg)

    def _limit_vertical_velocity(self, vz: float) -> float:
        """
        이륙 지점 기준 상대 고도를 이용해 수직 속도 제한.

        NED 좌표계:
          vz < 0 : 상승
          vz > 0 : 하강

        위치 정보가 유효하지 않으면 수직 이동을 차단.
        """

        # 아직 이륙 기준 고도가 저장되지 않은 경우
        if self.takeoff_z is None:
            return 0.0

        # 위치 추정이 유효하지 않으면 수직 이동 금지
        if not self._is_local_position_ready():
            return 0.0

        # 이륙 위치 기준 상대 고도 계산
        current_alt = self.takeoff_z - float(self.local_pos.z)

        # 비정상적인 고도값 차단
        if not math.isfinite(current_alt):
            return 0.0

        # 경계 접근 시 감속하기 위한 여유 거리
        margin = 0.5

        # 경계를 넘는 방향의 속도 명령 차단
        if vz < 0.0:
            remaining = self.max_tracking_alt - current_alt

            if remaining <= 0.0:
                return 0.0

            # 상한에 가까워질수록 상승 속도 감소
            scale = min(1.0, remaining / margin)
            return vz * scale

        if vz > 0.0:
            remaining = current_alt - self.min_tracking_alt

            if remaining <= 0.0:
                return 0.0

            # 하한에 가까워질수록 하강 속도 감소
            scale = min(1.0, remaining / margin)
            return vz * scale

        return 0.0

    def _publish_velocity_sp(self, vx=0.0, vy=0.0, vz=0.0, yawspeed=0.0):
        if not self._mission_guard():
            return

        # 풍선 탐색·추적·접근 중에만 고도 제한 적용
        if self.state in (
            FlightState.SEARCH,
            FlightState.TRACK,
            FlightState.INTERCEPT,
        ):
            requested_vz = float(vz)
            vz = self._limit_vertical_velocity(requested_vz)

            if (
                self.control_mode == 'yaw_altitude'
                and abs(requested_vz - vz) > 0.001
            ):
                self.get_logger().info(
                    f'[ALT_LIMIT] requested_vz={requested_vz:.3f} '
                    f'limited_vz={vz:.3f} '
                    f'z={self.local_pos.z:.2f}'
                )

        msg = TrajectorySetpoint()
        msg.position = [NAN, NAN, NAN]
        msg.velocity = [float(vx), float(vy), float(vz)]
        msg.acceleration = [NAN, NAN, NAN]
        msg.yaw = NAN
        msg.yawspeed = float(yawspeed)
        msg.timestamp = self._now_us()
        self.setpoint_pub.publish(msg)

        # 실제 PX4에 발행한 속도 목표를 기록
        self._record_ibvs_log(
            msg.velocity[0],
            msg.velocity[1],
            msg.velocity[2],
            msg.yawspeed,
        )

    def _record_ibvs_log(self, vx, vy, vz, yaw_rate):
        """비행 중 실제 발행한 속도 명령을 CSV용으로 기록."""
        if not self.enable_flight:
            return

        import time
        from pathlib import Path

        if not hasattr(self, "_ibvs_logger"):
            from interceptor_control.ibvs_test_logger import IBVSTestLogger

            repo_root = Path(__file__).resolve().parents[4]
            result_dir = repo_root / "build" / "results" / "ibvs"

            test_name = (
                f"{self.target_mode}_{self.control_mode}"
            )

            self._ibvs_logger = IBVSTestLogger(
                result_dir,
                test_name,
            )
            self._ibvs_log_t0 = time.monotonic()
            self._ibvs_log_saved = False

            self.get_logger().info(
                f"[IBVS/LOG] 기록 시작: {result_dir}"
            )

        state_name = getattr(
            self.state, "name", str(self.state)
        )

        # PX4 VehicleLocalPosition의 위치/속도 추정값
        pos = getattr(self, "local_pos", None)

        def valid_value(field):
            if pos is None:
                return None
            value = getattr(pos, field, None)
            try:
                value = float(value)
                return value if math.isfinite(value) else None
            except (TypeError, ValueError):
                return None

        actual_x = valid_value("x")
        actual_y = valid_value("y")

        track_travel = None
        if self.state == FlightState.TRACK:
            if actual_x is not None and actual_y is not None:
                if not hasattr(self, "_ibvs_track_start_xy"):
                    self._ibvs_track_start_xy = (actual_x, actual_y)

                start_x, start_y = self._ibvs_track_start_xy
                track_travel = math.hypot(
                    actual_x - start_x,
                    actual_y - start_y
                )

        self._ibvs_logger.add(
            elapsed=time.monotonic() - self._ibvs_log_t0,
            state=state_name,
            dx=getattr(self, "bbox_dx", 0.0),
            dy=getattr(self, "bbox_dy", 0.0),
            distance=getattr(self, "distance_m", -1.0),
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_rate=yaw_rate,
            lock_on=getattr(self, "lock_on", False),
            vx_actual=valid_value("vx"),
            vy_actual=valid_value("vy"),
            vz_actual=valid_value("vz"),
            x=actual_x,
            y=actual_y,
            z=valid_value("z"),
            track_travel=track_travel,
        )

    def _save_ibvs_log(self):
        """수집한 비행 데이터를 한 번만 저장."""
        logger = getattr(self, "_ibvs_logger", None)

        if logger is None:
            return

        if getattr(self, "_ibvs_log_saved", False):
            return

        reason = (
            "IBVS 제어 데이터 기록 완료. "
            "표적 접촉 및 요격 성공은 별도 검증 필요."
        )

        if getattr(self, "sitl_approach_test", False):
            end_reason = getattr(
                self, "_ibvs_approach_end_reason", "NOT_RECORDED"
            )
            start_xy = getattr(
                self, "sitl_approach_start_xy", None
            )
            end_xy = getattr(
                self, "_ibvs_approach_end_xy", None
            )

            details = [
                f"Approach end reason: {end_reason}",
                f"Approach start XY (NED): {start_xy}",
                f"Approach end XY (NED): {end_xy}",
            ]

            if start_xy is not None and end_xy is not None:
                travel = math.hypot(
                    end_xy[0] - start_xy[0],
                    end_xy[1] - start_xy[1],
                )
                details.append(
                    f"Approach end displacement: {travel:.3f} m"
                )

            reason += " | " + " | ".join(details)

        csv_path, report_path = logger.save(
            outcome="UNVERIFIED",
            reason=reason,
        )

        self._ibvs_log_saved = True

        self.get_logger().info(
            f"[IBVS/LOG] CSV 저장: {csv_path}"
        )
        self.get_logger().info(
            f"[IBVS/LOG] 보고서 저장: {report_path}"
        )

    def _send_command(self, command, param1=0.0, param2=0.0, param7=0.0):
        if not self._mission_guard():
            return
        # RTL/LAND 요청만 종료 명령 대기 상태로 등록
        if command in (
            VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH,
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
        ):
            self.pending_command = command
            self.pending_command_sent_time = self.get_clock().now()

            # 새 종료 명령에 이전 ACK를 사용하지 않도록 초기화
            self.last_command_ack = None
            self.last_command_ack_time = None

        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param7 = float(param7)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.command_pub.publish(msg)

    def arm(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('[CMD] ARM')

    def engage_offboard(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('[CMD] OFFBOARD')

    def land(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info('[CMD] LAND')

    def return_to_launch(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
        self.get_logger().info('[CMD] RTL')

    # =========================================================================
    # 비주얼 서보잉 (IBVS)
    # =========================================================================

    def _compute_velocity_cmd(self, v_forward: float):
        """
        이미지 중심 오차 → NED 속도 명령 변환

        yaw_only:
            Yaw 정렬만 수행
            전진속도 = 0
            수직속도 = 0

        full_mission:
            기존 IBVS 이동 제어 유지
        """

        # 이미지 중심 기준 정규화 오차
        ex = self.bbox_dx / (self.image_w / 2.0)
        ey = self.bbox_dy / (self.image_h / 2.0)

        if self.control_mode == 'yaw_only':
            # 기존 SITL 시험에서 검증한 Yaw 제어 설정
            yaw_rate = float(np.clip(0.4 * ex, -0.15, 0.15))

            # Yaw 이외 이동 명령 차단
            return 0.0, 0.0, 0.0, yaw_rate

        # ── Yaw + 고도 정렬 모드 ──
        if self.control_mode == 'yaw_altitude':
            # 수평 오차 → Yaw 속도
            yaw_rate = float(np.clip(
                0.4 * ex, -0.15, 0.15
            ))

            # 수직 오차 → NED 수직 속도
            # dy < 0: 풍선이 화면 위쪽 → 상승(vz < 0)
            # dy > 0: 풍선이 화면 아래쪽 → 하강(vz > 0)
            vz = float(np.clip(
                0.4 * ey, -0.3, 0.3
            ))

            # 화면 중심 근처에서는 불필요한 상하 이동 방지
            vertical_deadband_px = 30.0
            if abs(self.bbox_dy) <= vertical_deadband_px:
                vz = 0.0

            # 수평 이동 없이 Yaw 및 수직 정렬만 수행
            return 0.0, 0.0, vz, yaw_rate

        # SITL 접근 시험: 검증된 2축 제어 제한 사용
        if self.sitl_approach_test:
            yaw_rate = float(
                np.clip(0.4 * ex, -0.15, 0.15)
            )
            vz = float(
                np.clip(0.4 * ey, -0.3, 0.3)
            )
            if abs(self.bbox_dy) <= 30.0:
                vz = 0.0
        else:
            # 기존 full_mission IBVS 알고리즘
            yaw_rate = float(
                np.clip(self.Kp_yaw * ex, -1.0, 1.0)
            )
            vz = float(
                np.clip(self.Kp_vz * ey, -2.0, 2.0)
            )

        vx_ned = v_forward * math.cos(self.yaw_rad)
        vy_ned = v_forward * math.sin(self.yaw_rad)

        return vx_ned, vy_ned, vz, yaw_rate

    def _fixed_wing_lock_wait_expired(self):
        """Stop a fixed-wing trial that never reaches its first Lock-on."""
        if not (
            self.target_mode == 'fixed_wing'
            and self.sitl_approach_test
            and not self.sitl_approach_started
            and self.sitl_lock_wait_t0 is not None
            and self.state in (FlightState.SEARCH, FlightState.TRACK)
            and time.monotonic() - self.sitl_lock_wait_t0 >= self.sitl_lock_wait_sec
        ):
            return False
        self._ibvs_approach_end_reason = 'LOCK_WAIT_TIMEOUT'
        self._ibvs_approach_end_xy = None
        self.get_logger().info('[SITL/APPROACH] Lock-on 대기 시간 종료 → RTL')
        self._publish_velocity_sp()
        self.state = FlightState.RTL
        self.handover_command_sent = False
        return True

    # =========================================================================
    # 제어 루프 (10 Hz)
    # =========================================================================

    def _control_loop(self):
        # ── 비행 활성화 안전장치 ──
        # 기본값 False: PX4 제어 명령을 발행하지 않음
        if not self.enable_flight:
            return
        if not self._mission_guard():
            return

        # 종료 상태에서는 새로운 Offboard 명령을 발행하지 않음
        if self.state == FlightState.DONE:
            self._save_ibvs_log()
            return

        # PX4 상태 메시지 수신 중단 및 복구 감시
        self._monitor_vehicle_status()

        # SITL 접근 시험: SEARCH/TRACK 공통 변위 감시
        if (
            self.sitl_approach_test
            and self.sitl_approach_started
            and self.state in (
                FlightState.SEARCH,
                FlightState.TRACK,
            )
        ):
            # 위치 추정이 오래되면 접근을 지속하지 않음
            if not self._is_odometry_fresh():
                self._ibvs_approach_end_reason = "ODOMETRY_STALE"
                self._ibvs_approach_end_xy = None
                self.get_logger().warning(
                    '[SITL/APPROACH_GUARD] 위치 추정 중단 → RTL'
                )
                self._publish_velocity_sp()
                self.state = FlightState.RTL
                self.handover_command_sent = False
                return

            if (
                self.local_pos is not None
                and self.sitl_approach_start_xy is not None
            ):
                sx, sy = self.sitl_approach_start_xy
                cx = float(self.local_pos.x)
                cy = float(self.local_pos.y)

                travel = math.hypot(cx - sx, cy - sy)

                if travel >= self.sitl_approach_max_travel:
                    self._ibvs_approach_end_reason = "TRAVEL_LIMIT"
                    self._ibvs_approach_end_xy = (cx, cy)

                    self.get_logger().warning(
                        '[SITL/APPROACH_GUARD] '
                        f'접근 변위 {travel:.3f}m '
                        f'>= 제한 {self.sitl_approach_max_travel:.3f}m '
                        '→ RTL'
                    )

                    self._publish_velocity_sp()
                    self.state = FlightState.RTL
                    self.handover_command_sent = False
                    return

        if self._fixed_wing_lock_wait_expired():
            return

        # SITL 접근 시험: 실제 접근을 시작한 후의 시간 초과 시 RTL
        if (
            self.sitl_approach_test
            and self.sitl_approach_t0 is not None
            and self.state in (
                FlightState.SEARCH,
                FlightState.TRACK,
                FlightState.INTERCEPT,
            )
            and (
                time.monotonic() - self.sitl_approach_t0
                >= self.sitl_approach_sec
            )
        ):
            self._ibvs_approach_end_reason = "TIME_LIMIT"
            self._ibvs_approach_end_xy = (
                (float(self.local_pos.x), float(self.local_pos.y))
                if self.local_pos is not None else None
            )
            self.get_logger().info(
                '[SITL/APPROACH] 시간 종료 → RTL'
            )
            self._publish_velocity_sp()
            self.state = FlightState.RTL
            self.handover_command_sent = False

        # SITL Yaw 추적 시험 시간 제한
        # 일반 임무에서는 적용하지 않음
        if (
            self.sitl_yaw_test
            and self.sitl_yaw_t0 is not None
            and self.state in (FlightState.SEARCH, FlightState.TRACK)
            and time.monotonic() - self.sitl_yaw_t0
                >= self.sitl_yaw_test_sec
        ):
            self.get_logger().info(
                '[SITL/YAW] 시험 시간 종료 → RTL'
            )
            self.state = FlightState.RTL
            self.handover_command_sent = False

        # 안전 대기 중 PX4가 RTL, LAND 또는 POSCTL 모드라면
        # 새로운 Offboard 제어 신호 및 속도 목표를 발행하지 않음
        if (
            self.state == FlightState.RECOVERY_HOLD
            and self._is_vehicle_status_fresh()
            and self.vehicle_status.nav_state in (
                VehicleStatus.NAVIGATION_STATE_AUTO_RTL,
                VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
                VehicleStatus.NAVIGATION_STATE_POSCTL,
                VehicleStatus.NAVIGATION_STATE_ALTCTL,
            )
        ):
            return

        use_position = self.state in (
            FlightState.IDLE, FlightState.PREFLIGHT,
            FlightState.ARMING, FlightState.TAKEOFF,
        )
        self._publish_offboard_mode(position=use_position)

        if self.state == FlightState.IDLE:
            self._publish_position_sp(z=self.target_alt)
            self.setpoint_counter = 0
            self.state = FlightState.PREFLIGHT
            self.get_logger().info('→ PREFLIGHT')

        elif self.state == FlightState.PREFLIGHT:
            self._publish_position_sp(z=self.target_alt)

            # 비행 상태, 위치 추정, 자세 정보가 모두 준비되어야 진행
            if not (
                self._is_vehicle_status_fresh()
                and self._is_local_position_ready()
                and self._is_odometry_fresh()
            ):
                self.setpoint_counter = 0
                return

            self.setpoint_counter += 1

            # 준비 조건을 연속 5초간 만족하면 ARM 단계로 이동
            if self.setpoint_counter >= 50:
                self.state = FlightState.ARMING
                self.get_logger().info(
                    '→ ARMING (PX4 상태·위치·자세 확인 완료)'
                )

        elif self.state == FlightState.ARMING:
            if (not self.vehicle_status.pre_flight_checks_pass
                    or self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_DISARMED):
                self._stop_mission('arming conditions changed before request')
                return
            self._arm_request_wall = time.monotonic()
            # Preserve the same origin/goal captured before preflight streaming.
            # The guard aborts if that origin resets or the ground estimate drifts.

            self.setpoint_counter = 0

            # 현재 수평 위치를 유지하며 목표 고도 지정
            self._publish_position_sp(
                x=self.takeoff_xy[0],
                y=self.takeoff_xy[1],
                z=self.target_alt
            )

            self.engage_offboard()
            self.arm()

            if self.sitl_hover_test or self.sitl_yaw_test:
                self.sitl_takeoff_t0 = time.monotonic()
                self.sitl_hover_t0 = None
                self.sitl_flight_confirmed = False

            self.state = FlightState.TAKEOFF
            self.get_logger().info(
                '→ TAKEOFF (ARM/Offboard 확인 대기, '
                f'목표 {self.takeoff_height_m:.1f}m)'
            )

        elif self.state == FlightState.TAKEOFF:
            # 이륙 지점의 X, Y 좌표를 계속 유지
            self._publish_position_sp(
                x=self.takeoff_xy[0],
                y=self.takeoff_xy[1],
                z=self.target_alt
            )

            # 최신 PX4 상태 정보가 없으면 판단 보류
            if not self._is_vehicle_status_fresh():
                return

            armed = (
                self.vehicle_status.arming_state
                == VehicleStatus.ARMING_STATE_ARMED
            )

            offboard_active = (
                self.vehicle_status.nav_state
                == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            )

            if self.sitl_hover_test or self.sitl_yaw_test:
                now = time.monotonic()

                if armed and offboard_active:
                    self.sitl_flight_confirmed = True
                elif self.sitl_flight_confirmed:
                    self.get_logger().error(
                        '[SITL] ARM/Offboard 상태 이탈: '
                        'Offboard 명령 중단, PX4 상태 확인 필요'
                    )
                    self.state = FlightState.DONE
                    return

                if (
                    self.sitl_hover_t0 is None
                    and self.sitl_takeoff_t0 is not None
                    and now - self.sitl_takeoff_t0
                    >= self.sitl_takeoff_timeout_sec
                ):
                    if armed and offboard_active:
                        self.state = FlightState.RTL
                        self.get_logger().warning(
                            '[SITL] 이륙 시간 초과 → RTL 요청 예정'
                        )
                    else:
                        self.state = FlightState.DONE
                        self.get_logger().error(
                            '[SITL] 이륙 준비 시간 초과: '
                            '명령 중단, QGC에서 상태 확인'
                        )
                    return

            # ARM과 Offboard 모두 확인되어야 이륙 진행
            if not (armed and offboard_active):
                self.setpoint_counter += 1

                # A single ARM/Offboard request only; guard enforces timeout.
                return

            # 위치 추정이 유효해야 고도 도달 판단
            if not self._is_local_position_ready():
                return

            if self.sitl_hover_test:
                if self.sitl_hover_t0 is None:
                    if abs(
                        self.local_pos.z - self.target_alt
                    ) < self.pos_threshold:
                        self.sitl_hover_t0 = time.monotonic()
                        self.get_logger().info(
                            '[SITL] 목표 고도 도달 → 위치 유지 시작'
                        )
                elif (
                    time.monotonic() - self.sitl_hover_t0
                    >= self.sitl_hover_sec
                ):
                    self.state = FlightState.RTL
                    self.get_logger().info(
                        '[SITL] 호버링 종료 → RTL 요청 예정'
                    )
                return

            if abs(
                self.local_pos.z - self.target_alt
            ) < self.pos_threshold:
                self.miss_count = 0

                # SITL Yaw 시험은 목표 고도 도달 시점부터 시간 측정
                if self.sitl_yaw_test:
                    self.sitl_yaw_t0 = time.monotonic()
                    self.get_logger().info(
                        f'[SITL/YAW] 추적 시험 시작 '
                        f'({self.sitl_yaw_test_sec:.1f}초)'
                    )

                if self.sitl_approach_test:
                    if self.target_mode == 'fixed_wing':
                        self.sitl_lock_wait_t0 = time.monotonic()
                        self.sitl_approach_t0 = None
                    else:
                        self.sitl_approach_t0 = time.monotonic()
                    self.sitl_approach_start_xy = None
                    self.sitl_approach_started = False
                    self.get_logger().info(
                        '[SITL/APPROACH] Lock-on 대기 시작 '
                        f'({self.sitl_lock_wait_sec:.1f}초)'
                        if self.target_mode == 'fixed_wing' else
                        '[SITL/APPROACH] 접근 시험 시작 '
                        f'({self.sitl_approach_sec:.1f}초)'
                    )

                self.state = FlightState.SEARCH
                self.get_logger().info(
                    '→ SEARCH (목표 고도 도달, 풍선 탐색 시작)'
                )

        elif self.state == FlightState.SEARCH:
            if not self._check_wind_safety():
                return

            # PX4 상태 정보가 유효하지 않으면 탐색 회전 명령 차단
            if not self._is_vehicle_status_fresh():
                self._publish_velocity_sp()
                return

            # PX4 자세 정보가 오래되면 탐색 회전 명령 차단
            if not self._is_odometry_fresh():
                self._publish_velocity_sp()
                return

            if self._has_valid_detection():
                self.miss_count = 0
                self.state = FlightState.TRACK
                self.get_logger().info(
                    f'→ TRACK (풍선 발견 dx={self.bbox_dx:.0f} dy={self.bbox_dy:.0f}px)')
            else:
                # 표적을 찾기 위한 제자리 Yaw 탐색
                if self.control_mode == 'yaw_only':
                    search_rate = float(
                        np.clip(self.search_yaw_rate, -0.15, 0.15)
                    )
                else:
                    search_rate = self.search_yaw_rate

                # 전진 및 수직 이동 없이 회전
                self._publish_velocity_sp(
                    vx=0.0,
                    vy=0.0,
                    vz=0.0,
                    yawspeed=search_rate
                )

        elif self.state == FlightState.TRACK:
            if not self._check_wind_safety():
                return

            # PX4 상태 정보가 오래되면 이동 명령 차단
            if not self._is_vehicle_status_fresh():
                self._publish_velocity_sp()
                return

            # PX4 위치·자세 정보가 오래되면 이동 명령 차단
            if not self._is_odometry_fresh():
                self._publish_velocity_sp()
                return

            if not self._has_valid_detection():
                # 검출 데이터가 유효하지 않으면 우선 정지 명령 발행
                self._publish_velocity_sp()

                self.miss_count += 1

                if self.miss_count >= self.lock_miss_limit:
                    self.miss_count = 0
                    self.state = FlightState.SEARCH
                    self.get_logger().info(
                        f'→ SEARCH ({self.lock_miss_limit}제어 주기 동안 유효 검출 없음)')

                return

            self.miss_count = 0

            # ── Yaw / Yaw + 고도 정렬 시험 ──
            if self.control_mode in ('yaw_only', 'yaw_altitude'):
                vx, vy, vz, yaw_rate = self._compute_velocity_cmd(0.0)

                # SITL Yaw 전용 시험: 영상 수직 정렬 대신 이륙 목표 고도 유지
                if self.control_mode == 'yaw_only' and self.sitl_yaw_test:
                    target_z = float(self.takeoff_z) + float(self.target_alt)
                    current_z = float(self.local_pos.z)
                    error_z = target_z - current_z

                    if not math.isfinite(error_z):
                        self._publish_velocity_sp()
                        return

                    vz = float(np.clip(
                        0.4 * error_z, -0.2, 0.2
                    ))

                    if abs(error_z) < 0.08:
                        vz = 0.0

                    self.get_logger().info(
                        f'[SITL/YAW_ALT_HOLD] '
                        f'target_z={target_z:.2f} '
                        f'current_z={current_z:.2f} '
                        f'error_z={error_z:.2f} '
                        f'vz={vz:.3f}'
                    )

                self._publish_velocity_sp(vx, vy, vz, yaw_rate)

                self.get_logger().info(
                    f'[TRACK/{self.control_mode.upper()}] '
                    f'target={self.target_mode} '
                    f'dist={self.distance_m:.2f}m '
                    f'dx={self.bbox_dx:.0f}px '
                    f'dy={self.bbox_dy:.0f}px '
                    f'vx={vx:.2f} vy={vy:.2f} vz={vz:.2f} '
                    f'yaw={yaw_rate:.3f}rad/s'
                )
                return

            # lock_on = YOLO 10프레임 확신(7/10) + 중앙 오차 100px 이내
            # → 표적 확인 + 중앙 정렬 동시 달성 시 True

            # 2m 이내 + lock_on → INTERCEPT 돌진
            if (
                not self.sitl_approach_test
                and self.near_2m
                and self.lock_on
            ):
                # 상태 전환 시 이전 접근 속도 명령을 갱신
                self._publish_velocity_sp()
                if self.intercept_dry_run:
                    self._publish_velocity_sp()
                    self.get_logger().warning(
                        '[SITL/INTERCEPT] 진입 조건 충족 '
                        '→ 전진 차단 → RTL (접촉 미확인)'
                    )
                    self.state = FlightState.RTL
                    self.handover_command_sent = False
                    return

                self.state = FlightState.INTERCEPT
                self.get_logger().info(
                    f'→ INTERCEPT (2m + lock_on err=({self.bbox_dx:.0f},{self.bbox_dy:.0f})px)')
                return

            # SITL 접근 시험 전용 종료 조건
            if self.sitl_approach_test:
                if self.sitl_approach_started:
                    # 추적 시작 위치로부터 수평 이동 거리 계산
                    if (
                        self.sitl_approach_start_xy is not None
                        and self.local_pos is not None
                    ):
                        sx, sy = self.sitl_approach_start_xy
                        travel = math.hypot(
                            self.local_pos.x - sx,
                            self.local_pos.y - sy
                        )

                        if (
                            travel
                            >= self.sitl_approach_max_travel
                        ):
                            self.get_logger().info(
                                '[SITL/APPROACH] '
                                f'이동 거리 {travel:.2f}m '
                                '→ RTL'
                            )
                            self._publish_velocity_sp()
                            self.state = FlightState.RTL
                            self.handover_command_sent = False
                            return

                # 추정 거리가 정지 기준 이내면 종료
                if (
                    self.distance_m > 0.0
                    and self.distance_m
                    <= self.sitl_approach_stop_dist
                ):
                    self._ibvs_approach_end_reason = "DISTANCE_ESTIMATE"
                    self._ibvs_approach_end_xy = (
                        (float(self.local_pos.x), float(self.local_pos.y))
                        if self.local_pos is not None else None
                    )
                    self.get_logger().info(
                        '[SITL/APPROACH] '
                        f'추정 거리 {self.distance_m:.2f}m '
                        '→ RTL'
                    )
                    self._publish_velocity_sp()
                    self.state = FlightState.RTL
                    self.handover_command_sent = False
                    return

                # 첫 접근 시점의 위치 저장
                if (
                    self.lock_on
                    and not self.sitl_approach_started
                ):
                    if self.local_pos is None:
                        self._publish_velocity_sp()
                        return

                    self.sitl_approach_start_xy = (
                        self.local_pos.x,
                        self.local_pos.y
                    )
                    self.sitl_approach_started = True
                    if self.target_mode == 'fixed_wing':
                        self.sitl_approach_t0 = time.monotonic()

                    self.get_logger().info(
                        '[SITL/APPROACH] '
                        '전진 접근 시작 '
                        f'(최대 {self.sitl_approach_speed:.1f}m/s)'
                    )

            # lock_on이면 전진 접근, 아니면 제자리에서 중앙 정렬만
            if self.lock_on:
                v_fwd = (
                    self.sitl_approach_speed
                    if self.sitl_approach_test
                    else self.v_approach
                )
                phase = "접근"
            else:
                v_fwd = 0.0
                phase = "정렬"

            vx, vy, vz, yaw_rate = self._compute_velocity_cmd(v_fwd)
            self._publish_velocity_sp(vx, vy, vz, yaw_rate)

            self.get_logger().info(
                f'[TRACK/{phase}] lock={self.lock_on} dist={self.distance_m:.2f}m '
                f'err=({self.bbox_dx:.0f},{self.bbox_dy:.0f})px '
                f'vfwd={v_fwd:.1f} yaw={yaw_rate:.2f}')

        elif self.state == FlightState.INTERCEPT:
            # PX4 상태 정보가 오래되면 새로운 이동 명령 차단
            if not self._is_vehicle_status_fresh():
                self._publish_velocity_sp()
                return

            # PX4 Odometry가 오래되면 새로운 이동 명령 차단
            if not self._is_odometry_fresh():
                self._publish_velocity_sp()
                return

            if not self._has_valid_detection():
                self._publish_velocity_sp()

                self.miss_count += 1

                if self.miss_count >= self.lock_miss_limit:
                    self.miss_count = 0
                    self.state = FlightState.SEARCH
                    self.get_logger().warning(
                        '→ SEARCH (INTERCEPT 중 표적 정보 소실 — 결과 미확인)'
                    )

                return

            self.miss_count = 0

            vx, vy, vz, yaw_rate = self._compute_velocity_cmd(self.v_intercept)
            self._publish_velocity_sp(vx, vy, vz, yaw_rate)
            self.get_logger().info(
                f'[INTERCEPT] dist={self.distance_m:.2f}m '
                f'vfwd={self.v_intercept}m/s yaw={yaw_rate:.2f}')

        elif self.state == FlightState.RECOVERY_HOLD:
            # 통신 복구 후에도 자동으로 추적을 재개하지 않음
            # 임시 안전 대기: 이동 및 회전 목표를 0으로 설정
            self._publish_velocity_sp()


        elif self.state == FlightState.RTL:
            # PX4가 아직 OFFBOARD이면 제로 속도 목표 발행
            if (
                self._is_vehicle_status_fresh(
                    self.handover_status_timeout_sec
                )
                and self.vehicle_status.nav_state
                == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ):
                self._publish_velocity_sp()

            if not self.handover_command_sent:
                self.return_to_launch()
                self.handover_command_sent = True
                self.get_logger().info(
                    '→ RTL 요청 전송, PX4 응답 대기'
                )

            elif self._is_handover_confirmed():
                self.state = FlightState.DONE
                self.get_logger().info(
                    '→ DONE (PX4 RTL 모드 전환 확인)'
                )


            elif not self.handover_failed:
                rtl_rejected = self._is_pending_command_rejected()
                rtl_timeout = self._is_handover_timed_out()

                if rtl_rejected or rtl_timeout:
                    reason = (
                        'RTL 명령 거부'
                        if rtl_rejected
                        else 'RTL 응답 시간 초과'
                    )

                    self.get_logger().error(
                        f'[SITL] {reason} → LAND 요청으로 전환'
                    )

                    # 이전 RTL 요청의 대기 상태 초기화
                    self.pending_command = None
                    self.pending_command_sent_time = None
                    self.last_command_ack = None
                    self.last_command_ack_time = None

                    # LANDING에서 새로운 착륙 명령을 보내도록 준비
                    self.handover_command_sent = False
                    self.handover_failed = False
                    self.state = FlightState.LANDING
                    return


        elif self.state == FlightState.LANDING:
            # PX4가 아직 OFFBOARD라면 제로 속도 목표 발행
            if (
                self._is_vehicle_status_fresh(
                    self.handover_status_timeout_sec
                )
                and self.vehicle_status.nav_state
                == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ):
                self._publish_velocity_sp()

            if not self.handover_command_sent:
                # 착륙 명령 최초 한 번 전송
                self.land()
                self.handover_command_sent = True
                self.get_logger().info(
                    '→ LAND 요청 전송, PX4 응답 대기'
                )

            elif self._is_handover_confirmed():
                # ACK 수락 및 AUTO_LAND 모드 확인
                self.state = FlightState.DONE
                self.get_logger().info(
                    '→ DONE (PX4 LAND 모드 전환 확인)'
                )

            elif not self.handover_failed:
                if self._is_pending_command_rejected():
                    self.handover_failed = True
                    self.get_logger().error(
                        'LAND 명령 거부/실패: PX4 제어권 이양 미확인'
                    )

                elif self._is_handover_timed_out():
                    self.handover_failed = True
                    self.get_logger().error(
                        'LAND 응답 시간 초과: PX4 제어권 이양 미확인'
                    )



    # =========================================================================
    # 통계
    # =========================================================================

    def _print_stats(self):
        dx = self.local_pos.x - self.takeoff_xy[0]
        dy = self.local_pos.y - self.takeoff_xy[1]
        err = math.hypot(dx, dy)
        self.get_logger().info('──── 요격 결과 ────')
        self.get_logger().info(
            f'  이륙 지점    : ({self.takeoff_xy[0]:.3f}, {self.takeoff_xy[1]:.3f})')
        self.get_logger().info(
            f'  착륙 지점    : ({self.local_pos.x:.3f}, {self.local_pos.y:.3f})')
        self.get_logger().info(f'  수평 이탈거리 : {err:.3f}m')
        self.get_logger().info(f'  최종 표적 거리: {self.distance_m:.2f}m')



# ---------------- validated yaw-only SITL controller (isolated) ----------------
def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


class YawClosedLoopSITL(Node):
    def __init__(self, enable_flight=False):
        super().__init__('yaw_closed_loop_sitl')
        self.enable_flight = enable_flight
        self.state = 'PREFLIGHT' if enable_flight else 'OBSERVE'
        self.state_since = time.monotonic()
        self.last_status_wall = None
        self.last_pos_wall = None
        self.status = None
        self.pos = None
        self.home = None
        self.pairs = OrderedDict()
        self.valid_pair = None
        self.last_pair_wall = None
        self.cmd_yaw = 0.0
        self.last_log_wall = 0.0
        self.goal_z = -1.5
        self.max_yaw_rate = 0.15   # rad/s
        self.gain_yaw = 0.4
        self.data_age_limit_ns = 150_000_000
        self.pair_timeout_wall = 0.30
        self.takeoff_started = None
        self.yaw_started = None
        self.land_requested = False
        self.create_subscription(TargetDetection, '/target/detection', self.on_detection, 10)
        self.create_subscription(TargetDistance, '/target/distance_stamped', self.on_distance, 10)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, PX4_QOS)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.on_pos, PX4_QOS)
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)
        self.create_timer(0.1, self.tick)
        self.get_logger().warning(f'SITL YAW TEST; flight_enabled={enable_flight}; no forward, vertical or intercept movement')

    def now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def set_state(self, value):
        if self.state != value:
            self.state = value
            self.state_since = time.monotonic()
            self.get_logger().warning(f'STATE={value}')

    def on_status(self, msg):
        self.status = msg
        self.last_status_wall = time.monotonic()

    def on_pos(self, msg):
        self.pos = msg
        self.last_pos_wall = time.monotonic()

    def on_detection(self, msg):
        self.remember('det', msg)

    def on_distance(self, msg):
        self.remember('dist', msg)

    def remember(self, kind, msg):
        key = stamp_ns(msg.header)
        if key <= 0:
            return
        entry = self.pairs.setdefault(key, {})
        entry[kind] = msg
        entry['rx_wall'] = time.monotonic()
        if 'det' in entry and 'dist' in entry:
            self.validate_pair(key, entry['det'], entry['dist'])
            self.pairs.pop(key, None)
        while len(self.pairs) > 30:
            self.pairs.popitem(last=False)

    def validate_pair(self, key, det, dist):
        now = self.get_clock().now().nanoseconds
        age_ns = now - key
        box = (det.x1, det.y1, det.x2, det.y2)
        valid = (
            det.detected and det.class_id == 1 and dist.valid
            and det.header.frame_id == dist.header.frame_id
            and 0 <= age_ns <= self.data_age_limit_ns
            and math.isfinite(dist.distance_m) and 0.3 < dist.distance_m < 20
            and math.isfinite(dist.sync_diff_ms) and abs(dist.sync_diff_ms) <= 20
            and all(math.isfinite(v) for v in box)
            and 0 <= det.x1 < det.x2 <= 1280
            and 0 <= det.y1 < det.y2 <= 960
        )
        if not valid:
            self.valid_pair = None
            return
        # Current simulation RGB image: 1280 x 960. Right of center -> positive NED yaw.
        dx = ((det.x1 + det.x2) * 0.5 - 640.0) / 640.0
        self.valid_pair = (dx, dist.distance_m)
        self.last_pair_wall = time.monotonic()

    def px4_ready(self):
        now = time.monotonic()
        return (
            self.status is not None and self.pos is not None
            and self.last_status_wall is not None and self.last_pos_wall is not None
            and now - self.last_status_wall < 1.0 and now - self.last_pos_wall < 1.0
            and self.pos.xy_valid and self.pos.z_valid
        )

    def pub_mode(self, position):
        msg = OffboardControlMode()
        msg.position = position
        msg.velocity = not position
        msg.timestamp = self.now_us()
        self.mode_pub.publish(msg)

    def pub_position(self):
        msg = TrajectorySetpoint()
        x, y, z = self.home
        msg.position = [float(x), float(y), float(z + self.goal_z)]
        msg.velocity = [NAN, NAN, NAN]
        msg.acceleration = [NAN, NAN, NAN]
        msg.yaw = 0.0
        msg.yawspeed = NAN
        msg.timestamp = self.now_us()
        self.sp_pub.publish(msg)

    def pub_yaw(self, yaw_rate):
        msg = TrajectorySetpoint()
        msg.position = [NAN, NAN, NAN]
        msg.velocity = [0.0, 0.0, 0.0]
        msg.acceleration = [NAN, NAN, NAN]
        msg.yaw = NAN
        msg.yawspeed = float(yaw_rate)
        msg.timestamp = self.now_us()
        self.sp_pub.publish(msg)

    def command(self, command_id, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = command_id
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def request_land(self, reason):
        if self.land_requested:
            return
        self.land_requested = True
        self.get_logger().error(f'LAND REQUEST: {reason}')
        self.pub_yaw(0.0)
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.set_state('LAND_REQUESTED')

    def tick(self):
        now = time.monotonic()
        if self.valid_pair is None or self.last_pair_wall is None or now - self.last_pair_wall > self.pair_timeout_wall:
            self.cmd_yaw = 0.0
            current_pair = None
        else:
            current_pair = self.valid_pair
            self.cmd_yaw = max(-self.max_yaw_rate, min(self.max_yaw_rate, self.gain_yaw * current_pair[0]))

        if now - self.last_log_wall > 1.0:
            d = current_pair[1] if current_pair else float('nan')
            e = current_pair[0] if current_pair else float('nan')
            self.get_logger().info(
                f'state={self.state} ready={self.px4_ready()} ex={e:.3f} dist={d:.2f} yaw_cmd={self.cmd_yaw:.3f} rad/s'
            )
            self.last_log_wall = now

        if self.state in ('OBSERVE', 'LAND_REQUESTED'):
            return
        if not self.px4_ready():
            if self.state in ('TAKEOFF', 'YAW_CONTROL'):
                self.request_land('PX4 status or local position stale/invalid')
            return
        if self.state == 'PREFLIGHT':
            if self.home is None:
                self.home = (self.pos.x, self.pos.y, self.pos.z)
                self.state_since = now
                self.get_logger().info(f'home={self.home}, target relative altitude=1.5m')
            self.pub_mode(position=True)
            self.pub_position()
            if now - self.state_since >= 3.0:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.takeoff_started = now
                self.set_state('TAKEOFF')
            return
        if self.state == 'TAKEOFF':
            self.pub_mode(position=True)
            self.pub_position()
            if now - self.takeoff_started > 12.0:
                self.request_land('TAKEOFF timeout')
                return
            if (self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                and abs(self.pos.z - (self.home[2] + self.goal_z)) < 0.35):
                self.yaw_started = now
                self.set_state('YAW_CONTROL')
            return
        if self.state == 'YAW_CONTROL':
            if now - self.yaw_started > 15.0:
                self.request_land('15-second yaw test complete')
                return
            if (self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED
                or self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD):
                self.request_land('PX4 left armed Offboard state')
                return
            # Zero velocity axes; only bounded yaw rate can change.
            self.pub_mode(position=False)
            self.pub_yaw(self.cmd_yaw)



def main():
    """통합 IBVS 제어기 실행. 기본값은 비행 비활성화."""

    parser = argparse.ArgumentParser(
        description='Unified IBVS Interceptor Controller'
    )

    # 기존 Yaw 시험 제어기는 비교 및 백업용으로 유지
    parser.add_argument(
        '--old-yaw-test',
        action='store_true',
        help='이전 YawClosedLoopSITL 제어기 실행'
    )

    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = None

    try:
        if args.old_yaw_test:
            # 기존 검증된 Yaw 제어기: 관측 전용으로 실행
            node = YawClosedLoopSITL(enable_flight=False)
        else:
            # 새 통합 제어기
            node = InterceptNode()

        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        if isinstance(node, InterceptNode):
            # Never send a late LAND command after pilot takeover.
            node._stop_mission('process stopping')
            print('STOPPED: no shutdown flight commands', flush=True)

        elif isinstance(node, YawClosedLoopSITL):
            if node.enable_flight and node.state in (
                'TAKEOFF', 'YAW_CONTROL'
            ):
                node.request_land('Ctrl+C')
                time.sleep(0.25)

    finally:
        if isinstance(node, InterceptNode):
            try:
                node._save_ibvs_log()
            except Exception as e:
                node.get_logger().error(
                    f"[IBVS/LOG] 저장 실패: {e}"
                )

        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
