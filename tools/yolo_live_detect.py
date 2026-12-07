#!/usr/bin/env python3

import argparse
import math
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Float32MultiArray
from ultralytics import YOLO
from interceptor_interfaces.msg import TargetDetection


class YoloLiveDetector(Node):
    def __init__(self, args):
        super().__init__("yolo_live_detector")

        self.topic = args.topic
        self.model_path = args.model
        self.conf = args.conf
        self.show = args.show
        self.frame_skip = args.frame_skip
        self.target_class = args.target_class

        # Filtering parameters
        self.min_red_ratio = args.min_red_ratio
        self.min_box_area = args.min_box_area
        self.max_box_area_ratio = args.max_box_area_ratio
        self.min_aspect_ratio = args.min_aspect_ratio
        self.max_aspect_ratio = args.max_aspect_ratio
        self.max_jump_px = args.max_jump_px

        # Smoothing
        self.smooth_alpha = args.smooth_alpha
        self.smoothed_cx = None
        self.smoothed_cy = None
        self.smoothed_w = None
        self.smoothed_h = None

        # Lock-on parameters
        self.lock_window = args.lock_window
        self.lock_required_on = args.lock_required_on
        self.lock_required_off = args.lock_required_off
        self.center_tolerance_on = args.center_tolerance_on
        self.center_tolerance_off = args.center_tolerance_off
        self.lock_on_state = False

        # Distance estimation parameters
        self.balloon_diameter_m = args.balloon_diameter_m
        self.camera_hfov_rad = args.camera_hfov_rad
        self.bbox_bias_px = args.bbox_bias_px
        self.near_distance_m = args.near_distance_m

        self.detect_history = deque(maxlen=self.lock_window)

        self.model = YOLO(self.model_path)

        self.frame_count = 0
        self.last_time = time.time()
        self.fps_count = 0

        self.miss_count = 0
        self.reset_after_misses = args.reset_after_misses

        # Optional ground monitoring. Disabled by default; no effect on control.
        self.monitor_state = None
        self.monitor_sender = None
        self.monitor_server = None
        self.monitor_stats = None
        self.monitor_error_reported = False
        self.monitor_disabled = False
        self.monitor_infer_times = deque(maxlen=30)
        if args.monitor_dest:
            try:
                from jetson_monitor import (
                    MonitorState, VideoSender, start_status_server,
                    start_tegrastats,
                )
                self.monitor_state = MonitorState()
                self.monitor_server = start_status_server(self.monitor_state)
                self.monitor_stats = start_tegrastats(self.monitor_state)
                self.monitor_sender = VideoSender(
                    dest_ip=args.monitor_dest,
                    state=self.monitor_state,
                    fps=args.monitor_fps,
                    bitrate_k=args.monitor_bitrate,
                )
                self.get_logger().info(
                    f'Ground monitor enabled: udp://{args.monitor_dest}:5600, '
                    'HTTP status on :8765'
                )
            except Exception as exc:
                self.monitor_disabled = True
                self.get_logger().error(
                    f'Ground monitor unavailable (YOLO continues): {exc}'
                )


        rgb_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.sub = self.create_subscription(
            Image,
            self.topic,
            self.image_callback,
            rgb_qos,
        )

        self.bbox_pub = self.create_publisher(Float32MultiArray, "/target/balloon_bbox", 10)
        self.detection_pub = self.create_publisher(TargetDetection, "/target/detection", 10)
        self.lock_pub = self.create_publisher(Bool, "/target/lock_on", 10)
        self.distance_pub = self.create_publisher(Float32, "/target/distance_m", 10)
        self.near_pub = self.create_publisher(Bool, "/target/near_2m", 10)

        self.get_logger().info("=== YOLO Live Detector with Stabilization ===")
        self.get_logger().info(f"topic: {self.topic}")
        self.get_logger().info(f"model: {self.model_path}")
        self.get_logger().info(f"conf: {self.conf}")
        self.get_logger().info(f"min_red_ratio: {self.min_red_ratio}")
        self.get_logger().info(f"max_jump_px: {self.max_jump_px}")
        self.get_logger().info(f"smooth_alpha: {self.smooth_alpha}")
        self.get_logger().info("publishing: /target/balloon_bbox")
        self.get_logger().info("publishing: /target/lock_on")
        self.get_logger().info("publishing: /target/distance_m")
        self.get_logger().info("publishing: /target/near_2m")

    def publish_monitor_frame(self, frame, count, label, inference_ms):
        """Best-effort video/status path; isolate monitor errors from YOLO."""
        if self.monitor_state is None or self.monitor_disabled:
            return
        try:
            timestamp = time.monotonic()
            self.monitor_infer_times.append(timestamp)
            samples = self.monitor_infer_times
            measured_fps = (
                (len(samples) - 1) / (samples[-1] - samples[0])
                if len(samples) >= 2 and samples[-1] > samples[0]
                else 0.0
            )
            self.monitor_state.update_stats({'yolo_fps': round(measured_fps, 1)})
            self.monitor_state.update_detection(
                count=count, label=label, inference_ms=inference_ms
            )
            if self.monitor_sender is not None:
                self.monitor_sender.send(frame)
        except Exception as exc:
            # Monitoring must never crash YOLO or change drone control messages.
            self.monitor_disabled = True
            if not self.monitor_error_reported:
                self.monitor_error_reported = True
                self.get_logger().error(
                    f'Ground video monitor disabled after error: {exc}'
                )

    def close_monitor(self):
        if self.monitor_sender is not None:
            try:
                self.monitor_sender.close()
            except Exception as exc:
                self.get_logger().warning(f'Monitor sender cleanup: {exc}')
        if self.monitor_server is not None:
            try:
                self.monitor_server.shutdown()
                self.monitor_server.server_close()
            except Exception as exc:
                self.get_logger().warning(f'Monitor HTTP cleanup: {exc}')
        if self.monitor_stats is not None:
            try:
                self.monitor_stats.terminate()
                self.monitor_stats.wait(timeout=2)
            except Exception:
                pass

    def ros_image_to_bgr(self, msg: Image):
        height = msg.height
        width = msg.width
        encoding = msg.encoding.lower()

        if encoding == "rgb8":
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, msg.step)
            image = image[:, :width * 3].reshape(height, width, 3)
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

        if encoding == "bgr8":
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, msg.step)
            image = image[:, :width * 3].reshape(height, width, 3)
            return image.copy()

        if encoding == "rgba8":
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, msg.step)
            image = image[:, :width * 4].reshape(height, width, 4)
            return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)

        if encoding == "bgra8":
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, msg.step)
            image = image[:, :width * 4].reshape(height, width, 4)
            return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

        raise ValueError(f"Unsupported image encoding: {msg.encoding}")

    def compute_red_ratio(self, frame, x1, y1, x2, y2):
        h, w = frame.shape[:2]

        x1 = max(0, min(w - 1, int(x1)))
        x2 = max(0, min(w - 1, int(x2)))
        y1 = max(0, min(h - 1, int(y1)))
        y2 = max(0, min(h - 1, int(y2)))

        if x2 <= x1 or y2 <= y1:
            return 0.0

        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return 0.0

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        lower_red1 = np.array([0, 25, 10])
        upper_red1 = np.array([20, 255, 255])
        lower_red2 = np.array([160, 25, 10])
        upper_red2 = np.array([179, 255, 255])

        mask_hsv1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask_hsv2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask_hsv = cv2.bitwise_or(mask_hsv1, mask_hsv2)

        b = roi[:, :, 0].astype(np.int16)
        g = roi[:, :, 1].astype(np.int16)
        r = roi[:, :, 2].astype(np.int16)

        mask_bgr = ((r > 35) & (r > g + 15) & (r > b + 15)).astype(np.uint8) * 255
        mask = cv2.bitwise_or(mask_hsv, mask_bgr)

        red_pixels = np.count_nonzero(mask)
        total_pixels = roi.shape[0] * roi.shape[1]

        return red_pixels / max(total_pixels, 1)

    def pass_geometry_filter(self, cls_id, x1, y1, x2, y2, image_w, image_h):
        box_w = max(1, x2 - x1)
        box_h = max(1, y2 - y1)
        area = box_w * box_h
        image_area = image_w * image_h

        if area < self.min_box_area:
            return False, f"area too small: {area}"

        if area / image_area > self.max_box_area_ratio:
            return False, f"area too large: {area / image_area:.3f}"

        aspect = box_w / box_h

        # class 0: balloon
        # 풍선은 대체로 둥근 물체이므로 기존 aspect ratio 기준 사용
        if cls_id == 0:
            if aspect < self.min_aspect_ratio or aspect > self.max_aspect_ratio:
                return False, f"balloon bad aspect: {aspect:.2f}"

        # class 1: fixed_wing_uav
        # 고정익은 정면에서 가로로 길고 세로로 얇게 보일 수 있으므로 더 넓게 허용
        elif cls_id == 1:
            if aspect < 0.08 or aspect > 20.0:
                return False, f"fixed_wing_uav bad aspect: {aspect:.2f}"

        return True, "ok"

    def pass_jump_filter(self, cx, cy):
        if self.smoothed_cx is None or self.smoothed_cy is None:
            return True, "first detection"

        dist = math.hypot(cx - self.smoothed_cx, cy - self.smoothed_cy)

        if dist > self.max_jump_px:
            return False, f"jump too large: {dist:.1f}px"

        return True, "ok"

    def update_smoothing(self, cx, cy, box_w, box_h):
        alpha = self.smooth_alpha

        if self.smoothed_cx is None:
            self.smoothed_cx = cx
            self.smoothed_cy = cy
            self.smoothed_w = box_w
            self.smoothed_h = box_h
        else:
            self.smoothed_cx = alpha * self.smoothed_cx + (1.0 - alpha) * cx
            self.smoothed_cy = alpha * self.smoothed_cy + (1.0 - alpha) * cy
            self.smoothed_w = alpha * self.smoothed_w + (1.0 - alpha) * box_w
            self.smoothed_h = alpha * self.smoothed_h + (1.0 - alpha) * box_h

        sx1 = self.smoothed_cx - self.smoothed_w / 2.0
        sy1 = self.smoothed_cy - self.smoothed_h / 2.0
        sx2 = self.smoothed_cx + self.smoothed_w / 2.0
        sy2 = self.smoothed_cy + self.smoothed_h / 2.0

        return sx1, sy1, sx2, sy2, self.smoothed_cx, self.smoothed_cy

    def reset_tracking_state(self):
        self.smoothed_cx = None
        self.smoothed_cy = None
        self.smoothed_w = None
        self.smoothed_h = None

    def update_lock_on(self, detected, dx, dy):
        self.detect_history.append(bool(detected))
        detect_count = sum(self.detect_history)

        abs_dx = abs(dx)
        abs_dy = abs(dy)

        if not self.lock_on_state:
            centered = abs_dx < self.center_tolerance_on and abs_dy < self.center_tolerance_on

            if (
                len(self.detect_history) >= self.lock_window
                and detect_count >= self.lock_required_on
                and centered
            ):
                self.lock_on_state = True

        else:
            too_far = abs_dx > self.center_tolerance_off or abs_dy > self.center_tolerance_off

            if detect_count <= self.lock_required_off or too_far:
                self.lock_on_state = False

        return self.lock_on_state

    def estimate_distance_m(self, bbox_width_px, image_width_px):
        corrected_width = bbox_width_px - self.bbox_bias_px

        if not math.isfinite(corrected_width) or corrected_width <= 1.0:
            return -1.0

        fx = image_width_px / (2.0 * math.tan(self.camera_hfov_rad / 2.0))
        distance_m = self.balloon_diameter_m * fx / corrected_width

        return float(distance_m)

    def image_callback(self, msg: Image):
        # 콜백 시작 간격 및 전체 실행 시간 진단
        diag_start = time.perf_counter()
        prev_start = getattr(self, "_diag_prev_start", None)
        self._diag_prev_start = diag_start

        try:
            return self._image_callback_impl(msg)
        finally:
            diag_end = time.perf_counter()
            total_ms = (diag_end - diag_start) * 1000.0

            if prev_start is not None:
                interval_ms = (diag_start - prev_start) * 1000.0
            else:
                interval_ms = -1.0

            self._diag_callback_count = (
                getattr(self, "_diag_callback_count", 0) + 1
            )

            self._diag_total_sum = (
                getattr(self, "_diag_total_sum", 0.0) + total_ms
            )

            if interval_ms >= 0.0:
                self._diag_interval_sum = (
                    getattr(self, "_diag_interval_sum", 0.0)
                    + interval_ms
                )
                self._diag_interval_count = (
                    getattr(self, "_diag_interval_count", 0) + 1
                )

            last_log = getattr(self, "_diag_last_log", diag_start)

            if diag_end - last_log >= 2.0:
                n = self._diag_callback_count
                interval_n = getattr(
                    self, "_diag_interval_count", 0
                )

                avg_total = self._diag_total_sum / max(n, 1)
                avg_interval = (
                    getattr(self, "_diag_interval_sum", 0.0)
                    / max(interval_n, 1)
                )

                self.get_logger().info(
                    f"CALLBACK_STATS "
                    f"count={n} "
                    f"CALLBACK_INTERVAL_MS={avg_interval:.2f} "
                    f"CALLBACK_TOTAL_MS={avg_total:.2f} "
                    f"CALLBACK_MAX_MS="
                    f"{getattr(self, '_diag_max_total', 0.0):.2f}"
                )

                self._diag_callback_count = 0
                self._diag_total_sum = 0.0
                self._diag_interval_sum = 0.0
                self._diag_interval_count = 0
                self._diag_max_total = 0.0
                self._diag_last_log = diag_end
            else:
                self._diag_last_log = last_log

            self._diag_max_total = max(
                getattr(self, "_diag_max_total", 0.0),
                total_ms,
            )

    def _image_callback_impl(self, msg: Image):
        self.frame_count += 1

        if self.frame_count % self.frame_skip != 0:
            return

        # RGB 변환 및 YOLO 추론 처리 시간 측정
        diag_t0 = time.perf_counter()

        try:
            frame = self.ros_image_to_bgr(msg)
        except Exception as e:
            self.get_logger().warn(f"image conversion failed: {e}")
            return

        diag_t1 = time.perf_counter()

        image_h, image_w = frame.shape[:2]
        image_cx = image_w / 2.0
        image_cy = image_h / 2.0

        results = self.model.predict(
            source=frame,
            conf=self.conf,
            imgsz=640,
            verbose=False,
            device=0,
        )

        diag_t2 = time.perf_counter()

        self.get_logger().info(
            f"YOLO_TIMING "
            f"RGB_CONVERT_MS={(diag_t1 - diag_t0) * 1000:.2f} "
            f"YOLO_PREDICT_MS={(diag_t2 - diag_t1) * 1000:.2f} "
            f"PREPROCESS_INFER_MS={(diag_t2 - diag_t0) * 1000:.2f}",
            throttle_duration_sec=1.0,
        )

        result = results[0]
        boxes = result.boxes

        candidates = []

        if boxes is not None and len(boxes) > 0:
            for box in boxes:
                cls_id = int(box.cls[0].item())

                # 실행 시 지정한 표적 클래스만 선택
                if self.target_class != -1 and cls_id != self.target_class:
                    continue

                class_name = self.model.names.get(cls_id, str(cls_id))
                conf = float(box.conf[0].item())
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)

                box_w = x2 - x1
                box_h = y2 - y1
                cx = (x1 + x2) / 2.0
                cy = (y1 + y2) / 2.0

                ok_geom, reason_geom = self.pass_geometry_filter(cls_id, x1, y1, x2, y2, image_w, image_h)
                if not ok_geom:
                    self.get_logger().debug(f"reject geometry: {reason_geom}")
                    continue

                red_ratio = self.compute_red_ratio(frame, x1, y1, x2, y2)

                # class 0: balloon
                # class 1: fixed_wing_uav
                # red_ratio 필터는 빨간 풍선에만 적용한다.
                if cls_id == 0:
                    if red_ratio < self.min_red_ratio:
                        self.get_logger().info(
                            f"reject balloon red_ratio={red_ratio:.3f} conf={conf:.3f} bbox=({x1},{y1},{x2},{y2})"
                        )
                        continue

                # Jump filter
                # balloon은 기존처럼 적용
                # fixed_wing_uav는 정면/측면 전환 시 bbox 중심이 크게 튈 수 있으므로 skip
                if cls_id == 0:
                    ok_jump, reason_jump = self.pass_jump_filter(cx, cy)
                    if not ok_jump:
                        self.get_logger().info(
                            f"reject jump: {reason_jump} class={class_name} conf={conf:.3f} bbox=({x1},{y1},{x2},{y2})"
                        )
                        continue
                else:
                    ok_jump = True

                candidates.append({
                    "cls_id": cls_id,
                    "class_name": class_name,
                    "conf": conf,
                    "x1": x1,
                    "y1": y1,
                    "x2": x2,
                    "y2": y2,
                    "cx": cx,
                    "cy": cy,
                    "box_w": box_w,
                    "box_h": box_h,
                    "red_ratio": red_ratio,
                })

        if not candidates:
            self.miss_count += 1

            if self.miss_count >= self.reset_after_misses:
                self.reset_tracking_state()

            self.publish_no_detection(image_w, image_h)

            # 원본 RGB 촬영 시각을 포함한 검출 실패 메시지
            detection = TargetDetection()
            detection.header = msg.header
            detection.detected = False
            detection.confidence = 0.0
            detection.class_id = -1
            self.detection_pub.publish(detection)

            lock_on = self.update_lock_on(False, 9999.0, 9999.0)
            self.publish_lock(lock_on)
            self.publish_distance(-1.0)
            self.publish_near(False)

            # Keep the original image visible even when the target was rejected.
            self.publish_monitor_frame(
                frame, 0, 'NO_VALID_TARGET', (diag_t2 - diag_t1) * 1000.0
            )
            if self.show:
                cv2.imshow("YOLOv8 Balloon Detection", frame)
                cv2.waitKey(1)

            return

        # 가장 신뢰도 높은 후보 1개 선택
        best = max(candidates, key=lambda c: c["conf"])
        self.miss_count = 0

        sx1, sy1, sx2, sy2, scx, scy = self.update_smoothing(
            best["cx"],
            best["cy"],
            best["box_w"],
            best["box_h"],
        )

        dx = scx - image_cx
        dy = scy - image_cy

        lock_on = self.update_lock_on(True, dx, dy)

        smoothed_box_w = max(1.0, sx2 - sx1)

        # 풍선(class 0)에만 실제 크기 기반 거리 추정 적용
        if best["cls_id"] == 0:
            distance_m = self.estimate_distance_m(smoothed_box_w, image_w)
            near_2m = 0.0 < distance_m <= self.near_distance_m

        # 고정익(class 1)은 풍선 크기로 거리 추정하지 않음
        else:
            distance_m = -1.0
            near_2m = False

        self.publish_bbox(
            detected=1.0,
            conf=best["conf"],
            x1=sx1,
            y1=sy1,
            x2=sx2,
            y2=sy2,
            cx=scx,
            cy=scy,
            dx=dx,
            dy=dy,
            image_w=image_w,
            image_h=image_h,
            red_ratio=best["red_ratio"],
            distance_m=distance_m,
            near_2m=1.0 if near_2m else 0.0,
            class_id=best["cls_id"],
            lock_on=1.0 if lock_on else 0.0,
        )
        self.publish_lock(lock_on)
        self.publish_distance(distance_m)
        self.publish_near(near_2m)

        # 원본 RGB 영상의 촬영 시각을 보존한 검출 결과
        detection = TargetDetection()
        detection.header = msg.header
        detection.detected = True
        detection.confidence = float(best["conf"])
        detection.class_id = int(best["cls_id"])
        detection.x1 = float(sx1)
        detection.y1 = float(sy1)
        detection.x2 = float(sx2)
        detection.y2 = float(sy2)
        self.detection_pub.publish(detection)

        self.get_logger().info(
            f"bbox conf={best['conf']:.3f} red={best['red_ratio']:.3f} "
            f"center=({scx:.1f},{scy:.1f}) error=({dx:.1f},{dy:.1f}) lock_on={lock_on}"
            f"distance={distance_m:.2f}m near_2m={near_2m} lock_on={lock_on}"
        )

        annotated = frame.copy()

        # YOLO raw bbox
        cv2.rectangle(
            annotated,
            (int(best["x1"]), int(best["y1"])),
            (int(best["x2"]), int(best["y2"])),
            (255, 0, 0),
            2,
        )

        # Smoothed bbox
        cv2.rectangle(
            annotated,
            (int(sx1), int(sy1)),
            (int(sx2), int(sy2)),
            (0, 255, 0),
            2,
        )

        label = f"{best['class_name']} {best['conf']:.2f} {distance_m:.2f}m red {best['red_ratio']:.2f}"
        cv2.putText(
            annotated,
            label,
            (int(sx1), max(20, int(sy1) - 5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )

        # 화면 중심점
        cv2.circle(annotated, (int(image_cx), int(image_cy)), 5, (255, 255, 255), -1)

        # 표적 중심점
        cv2.circle(annotated, (int(scx), int(scy)), 5, (0, 255, 255), -1)

        # 중심 오차선
        cv2.line(
            annotated,
            (int(image_cx), int(image_cy)),
            (int(scx), int(scy)),
            (0, 255, 255),
            2,
        )

        if lock_on:
            cv2.putText(
                annotated,
                "LOCK ON",
                (30, 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.2,
                (0, 0, 255),
                3,
            )

        if near_2m:
            cv2.putText(
                annotated,
                "NEAR 2m",
                (30, 100),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.2,
                (0, 0, 255),
                3,
            )

        self.fps_count += 1
        now = time.time()
        if now - self.last_time >= 1.0:
            self.get_logger().info(f"inference fps={self.fps_count}")
            self.fps_count = 0
            self.last_time = now

        self.publish_monitor_frame(
            annotated, 1, best["class_name"], (diag_t2 - diag_t1) * 1000.0
        )
        if self.show:
            cv2.imshow("YOLOv8 Balloon Detection", annotated)
            cv2.waitKey(1)

    def publish_bbox(
        self,
        detected,
        conf,
        x1,
        y1,
        x2,
        y2,
        cx,
        cy,
        dx,
        dy,
        image_w,
        image_h,
        red_ratio,
        distance_m,
        near_2m,
        class_id,
        lock_on,
    ):
        msg = Float32MultiArray()
        msg.data = [
            float(detected),
            float(conf),
            float(x1),
            float(y1),
            float(x2),
            float(y2),
            float(cx),
            float(cy),
            float(dx),
            float(dy),
            float(image_w),
            float(image_h),
            float(red_ratio),
            float(distance_m),
            float(near_2m),
            float(class_id),  # [15] class_id
            float(lock_on),   # [16] lock_on
        ]
        self.bbox_pub.publish(msg)

    def publish_no_detection(self, image_w, image_h):
        msg = Float32MultiArray()
        msg.data = [
            0.0,  # detected
            0.0,  # confidence
            0.0,  # x1
            0.0,  # y1
            0.0,  # x2
            0.0,  # y2
            0.0,  # cx
            0.0,  # cy
            0.0,  # dx
            0.0,  # dy
            float(image_w),
            float(image_h),
            0.0,  # red_ratio
            -1.0,  # distance_m, unavailable
            0.0,   # near_2m
            -1.0,  # class_id, no detection
            0.0,   # lock_on, no detection
        ]
        self.bbox_pub.publish(msg)

    def publish_distance(self, distance_m: float):
        msg = Float32()
        msg.data = float(distance_m)
        self.distance_pub.publish(msg)

    def publish_near(self, near: bool):
        msg = Bool()
        msg.data = bool(near)
        self.near_pub.publish(msg)

    def publish_lock(self, lock_on: bool):
        msg = Bool()
        msg.data = bool(lock_on)
        self.lock_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/camera/image")
    parser.add_argument("--model", required=True)
    parser.add_argument("--conf", type=float, default=0.5)
    parser.add_argument("--show", action="store_true")
    # Optional local Wi-Fi video/health monitor (not a flight control channel)
    parser.add_argument("--monitor-dest", default="", help="Ground laptop IPv4")
    parser.add_argument("--monitor-fps", type=int, default=10)
    parser.add_argument("--monitor-bitrate", type=int, default=1200)
    parser.add_argument("--frame-skip", type=int, default=1)
    parser.add_argument(
        "--target-class",
        type=int,
        choices=[-1, 0, 1],
        default=0,
        help="-1: all classes, 0: balloon, 1: fixed_wing_uav",
    )

    # Filtering options
    parser.add_argument("--min-red-ratio", type=float, default=0.08)
    parser.add_argument("--min-box-area", type=float, default=100.0)
    parser.add_argument("--max-box-area-ratio", type=float, default=0.85)
    parser.add_argument("--min-aspect-ratio", type=float, default=0.2)
    parser.add_argument("--max-aspect-ratio", type=float, default=5.0)
    parser.add_argument("--max-jump-px", type=float, default=600.0)
    parser.add_argument("--reset-after-misses", type=int, default=5)

    # Smoothing option
    parser.add_argument("--smooth-alpha", type=float, default=0.7)

    # Lock-on options
    parser.add_argument("--lock-window", type=int, default=10)
    parser.add_argument("--lock-required-on", type=int, default=7)
    parser.add_argument("--lock-required-off", type=int, default=4)
    parser.add_argument("--center-tolerance-on", type=float, default=100.0)
    parser.add_argument("--center-tolerance-off", type=float, default=180.0)

    # Distance estimation options
    # ELP AR0234, 3.6mm lens, nominal horizontal FOV 87 degrees
    # Balloon diameter: 0.9m
    parser.add_argument("--balloon-diameter-m", type=float, default=0.9)
    parser.add_argument(
        "--camera-hfov-rad",
        type=float,
        default=math.radians(87.0)
    )
    parser.add_argument("--bbox-bias-px", type=float, default=0.0)
    parser.add_argument("--near-distance-m", type=float, default=2.0)

    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = YoloLiveDetector(args)

    try:
        rclpy.spin(node)
    # YOLO_SHUTDOWN_FIX
    except Exception as exc:
        expected = (
            type(exc).__name__ == 'ExternalShutdownException'
            or (
                type(exc).__name__ == 'RCLError'
                and (
                    'context is invalid' in str(exc)
                    or 'already called' in str(exc)
                )
            )
        )
        if rclpy.ok() or not expected:
            raise
        print('STOPPED: YOLO ROS shutdown', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_monitor()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
