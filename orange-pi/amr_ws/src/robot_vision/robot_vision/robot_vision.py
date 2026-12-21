"""Camera + A733 NPU YOLO publisher for AMR source-pallet identification.

Only /vision/detections authorizes Task Manager to observe pallet / goods boxes.
This node never calculates camera-based distance, marker poses, LiDAR openings,
or movement authorization. Task Manager alone maintains source identity & LiDAR.
"""

import json
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .npu_detector import VpmDetector


class VisionNode(Node):
    def __init__(self):
        super().__init__('robot_vision')
        defaults = {
            'camera_device': 0,
            'image_width': 640,
            'image_height': 480,
            'image_hz': 10.0,
            'inference_hz': 0.0,  # Existing behavior: latest frame, unlimited NPU FPS.
            'camera_capture_fps': 30.0,
            'camera_brightness': 10,
            'camera_gamma': 420,
            'camera_auto_exposure': 3,
            'camera_exposure_dynamic_framerate': 0,
            'camera_power_line_frequency': 1,
            'model_path': '/home/orangepi/amr_ws/models/amr_best_6_pcq_a733.nb',
            'confidence': 0.25,
            'nms_iou': 0.45,
            'vpm_timeout_s': 30.0,
            'camera_stale_s': 1.0,
            'result_stale_s': 2.0,
            'jpeg_quality': 75,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)

        def p(name):
            return self.get_parameter(name).value

        self.camera_stale_s = max(0.1, float(p('camera_stale_s')))
        self.result_stale_s = max(0.1, float(p('result_stale_s')))
        self.inference_hz = float(p('inference_hz'))
        self.jpeg_quality = max(40, min(95, int(p('jpeg_quality'))))

        # Contract used by SurveyAccumulator and YOLO Lock #2: UNMODIFIED
        # NPU pallet + goods bounding boxes and acquisition image_stamp.
        self.pub_detections = self.create_publisher(String, '/vision/detections', 10)
        self.pub_status = self.create_publisher(String, '/vision/status', 10)

        # Diagnostics only; no image conversion/overlay unless subscribed.
        self.pub_raw = self.create_publisher(
            Image, '/vision/image_raw', qos_profile_sensor_data)
        self.pub_annotated = self.create_publisher(
            Image, '/vision/image_annotated', qos_profile_sensor_data)
        self.pub_jpeg = self.create_publisher(
            CompressedImage, '/vision/image_annotated/compressed',
            qos_profile_sensor_data)

        self.frame_cond = threading.Condition()
        self.latest_frame = None
        self.latest_stamp = None
        self.latest_mono = 0.0
        self.latest_seq = 0
        self.stop_event = threading.Event()
        self.visual_lock = threading.Lock()
        self.visual_data = None
        self.visual_seq = 0
        self.visual_sent_seq = 0
        self.last_output_mono = 0.0
        self.last_error_mono = 0.0
        self.measured_fps = 0.0

        device = int(p('camera_device'))
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'Khong mo duoc /dev/video{device}')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(p('image_width')))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(p('image_height')))
        self.cap.set(cv2.CAP_PROP_FPS, float(p('camera_capture_fps')))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Preserve the exact working V4L2 settings from the original node.
        try:
            subprocess.run([
                'v4l2-ctl', '-d', f'/dev/video{device}',
                '--set-ctrl='
                f"exposure_dynamic_framerate={int(p('camera_exposure_dynamic_framerate'))},"
                f"brightness={int(p('camera_brightness'))},"
                f"gamma={int(p('camera_gamma'))}",
            ], check=True, timeout=5)
            subprocess.run([
                'v4l2-ctl', '-d', f'/dev/video{device}',
                f"--set-ctrl=auto_exposure={int(p('camera_auto_exposure'))}",
            ], check=True, timeout=5)
            subprocess.run([
                'v4l2-ctl', '-d', f'/dev/video{device}',
                f"--set-ctrl=power_line_frequency={int(p('camera_power_line_frequency'))}",
            ], check=True, timeout=5)
            self.detector = VpmDetector(
                p('model_path'), p('confidence'),
                p('nms_iou'), p('vpm_timeout_s'))
        except Exception:
            self.cap.release()
            raise

        self.camera_thread = threading.Thread(
            target=self.camera_loop, daemon=True)
        self.inference_thread = threading.Thread(
            target=self.inference_loop, daemon=True)
        self.camera_thread.start()
        self.inference_thread.start()
        image_period = 1.0 / max(0.2, float(p('image_hz')))
        self.create_timer(image_period, self.publish_raw)
        self.create_timer(image_period, self.publish_visual)
        self.create_timer(0.5, self.check_health)
        self.get_logger().info(
            'VISION_YOLO_LIDAR_ONLY: pallet/hang_a/hang_b; '
            'NO marker HSV, camera metric pose, LiDAR subscriber, or motion authority')

    @staticmethod
    def json_msg(data):
        msg = String()
        msg.data = json.dumps(data, ensure_ascii=True, allow_nan=False)
        return msg

    @staticmethod
    def stamp_dict(stamp):
        return {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)}

    @staticmethod
    def image_msg(frame, stamp):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_optical_frame'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = np.ascontiguousarray(frame).tobytes()
        return msg

    def camera_loop(self):
        while not self.stop_event.is_set():
            ok, frame = self.cap.read()
            if not ok or frame is None:
                self.stop_event.wait(0.05)
                continue
            stamp = self.get_clock().now().to_msg()
            with self.frame_cond:
                self.latest_frame = frame
                self.latest_stamp = stamp
                self.latest_mono = time.monotonic()
                self.latest_seq += 1
                self.frame_cond.notify_all()

    def copy_latest(self):
        with self.frame_cond:
            if self.latest_frame is None:
                return None, None, 0.0
            return (self.latest_frame.copy(), self.latest_stamp,
                    self.latest_mono)

    def publish_raw(self):
        if not self.pub_raw.get_subscription_count():
            return
        frame, stamp, at = self.copy_latest()
        if frame is None or time.monotonic() - at > self.camera_stale_s:
            return
        self.pub_raw.publish(self.image_msg(frame, stamp))

    def publish_invalid(self, state, detail=''):
        # No cached YOLO result is replayed; Task Manager times out fresh frames.
        self.pub_status.publish(self.json_msg({
            'state': state,
            'detail': str(detail)[:200],
            'npu': 'UNKNOWN',
            'allow_motion': False,
        }))

    def check_health(self):
        if self.stop_event.is_set():
            return
        now = time.monotonic()
        with self.frame_cond:
            captured = self.latest_mono
        if captured == 0 or now - captured > self.camera_stale_s:
            state = 'CAMERA_STALE'
        elif (self.last_output_mono == 0 or
              now - self.last_output_mono > max(self.result_stale_s, 1.0)):
            state = 'WAITING_FOR_NPU'
        else:
            return
        if now - self.last_error_mono > 1.0:
            self.publish_invalid(state)
            self.last_error_mono = now

    def inference_loop(self):
        previous_seq = 0
        next_inference = 0.0
        previous_done = 0.0
        while not self.stop_event.is_set():
            if self.inference_hz > 0:
                delay = next_inference - time.monotonic()
                if delay > 0 and self.stop_event.wait(delay):
                    break
            with self.frame_cond:
                while (self.latest_seq == previous_seq and
                       not self.stop_event.is_set()):
                    self.frame_cond.wait(timeout=0.2)
                if self.stop_event.is_set():
                    break
                if self.latest_frame is None:
                    continue
                frame = self.latest_frame.copy()
                stamp = self.latest_stamp
                captured = self.latest_mono
                previous_seq = self.latest_seq

            if time.monotonic() - captured > self.camera_stale_s:
                continue
            if self.inference_hz > 0:
                next_inference = time.monotonic() + 1.0 / self.inference_hz

            try:
                # Inference is unchanged: model still has four output classes.
                # npu_detector suppresses marker-red in postprocessing ONLY.
                detections, pipeline_ms = self.detector.detect(frame)
                now = time.monotonic()
                image_age = now - captured
                if image_age > self.result_stale_s:
                    self.publish_invalid('STALE_INFERENCE')
                    continue
                if previous_done > 0:
                    current_fps = 1.0 / max(now - previous_done, 1e-6)
                    self.measured_fps = (current_fps if not self.measured_fps
                                         else 0.7 * self.measured_fps
                                         + 0.3 * current_fps)
                previous_done = now
                height, width = frame.shape[:2]
                # Same key names, same raw bbox coordinates and acquisition
                # timestamp as the original /vision/detections contract.
                self.pub_detections.publish(self.json_msg({
                    'image_stamp': self.stamp_dict(stamp),
                    'image_width': width,
                    'image_height': height,
                    'detections': detections,
                    'pipeline_ms': pipeline_ms,
                    'inference_fps': round(self.measured_fps, 2),
                }))
                if (self.pub_annotated.get_subscription_count() or
                        self.pub_jpeg.get_subscription_count()):
                    with self.visual_lock:
                        self.visual_data = (
                            frame, stamp, captured, detections, pipeline_ms)
                        self.visual_seq += 1
                self.pub_status.publish(self.json_msg({
                    'state': 'RUNNING', 'npu': 'PASS',
                    'count': len(detections),
                    'inference_fps': round(self.measured_fps, 2),
                    'image_age_s': round(image_age, 3),
                    'allow_motion': False,
                }))
                self.last_output_mono = time.monotonic()
            except Exception as exc:
                self.get_logger().error(f'Loi Vision/NPU: {exc}')
                self.publish_invalid('INFERENCE_ERROR', str(exc))
                self.stop_event.wait(0.1)

    def publish_visual(self):
        want_raw = bool(self.pub_annotated.get_subscription_count())
        want_jpeg = bool(self.pub_jpeg.get_subscription_count())
        if not (want_raw or want_jpeg):
            return
        with self.visual_lock:
            if (self.visual_data is None or
                    self.visual_seq == self.visual_sent_seq):
                return
            frame, stamp, captured, detections, pipeline_ms = self.visual_data
            self.visual_sent_seq = self.visual_seq
        if time.monotonic() - captured > self.result_stale_s:
            return
        # Draw only YOLO bbox. No marker inspection, geometry, or stabilization.
        annotated = frame.copy()
        for detection in detections:
            try:
                x1, y1, x2, y2 = (
                    int(v) for v in detection['bbox_xyxy'])
                label = str(detection['label'])
                conf = float(detection['confidence'])
            except (KeyError, ValueError, TypeError):
                continue
            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 220, 255), 2)
            cv2.putText(annotated, f'{label} {conf:.2f}',
                        (x1, max(16, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.50, (0, 220, 255), 1, cv2.LINE_AA)
        if want_raw:
            self.pub_annotated.publish(self.image_msg(annotated, stamp))
        if want_jpeg:
            ok, encoded = cv2.imencode(
                '.jpg', annotated,
                [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                jpeg = CompressedImage()
                jpeg.header.stamp = stamp
                jpeg.header.frame_id = 'camera_optical_frame'
                jpeg.format = 'jpeg'
                jpeg.data = encoded.tobytes()
                self.pub_jpeg.publish(jpeg)

    def close(self):
        self.stop_event.set()
        with self.frame_cond:
            self.frame_cond.notify_all()
        self.camera_thread.join(timeout=3.0)
        self.cap.release()
        self.inference_thread.join(timeout=self.detector.timeout + 2.0)
        if not self.inference_thread.is_alive():
            self.detector.close()
        else:
            self.get_logger().warn('NPU thread still running; preserving temp work files')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
