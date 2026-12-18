#!/usr/bin/env python3
# gate_approacher.py
# While switched on by the behaviour tree (/activate_gate_approacher), slide sideways
# (/cmd/sway) so the gate's box sits in the middle of the image.
#
# CONTROL uses only /vision/detections (fractions 0..1) -> needs no camera frame.
# DISPLAY is optional (ROS param show_window, default off): opens the RTSP stream
# just to draw; if the picture breaks, only the drawing stops, steering continues.
import os
# Force RTSP over TCP (OpenCV's FFmpeg backend defaults to UDP and times out).
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp"

import rclpy
from rclpy.node import Node

from vision_msgs.msg import Detection2DArray
from std_msgs.msg import Bool, Int16

import threading

import cv2

RTSP_URL = "rtsp://localhost:2000/image_rtsp"   # make camera_zed (display only)

# ---- sway pid gains (hardcoded, change here) -------------------------------
# error is now a fraction of the image width (-0.5 .. +0.5), not pixels.
# 640 here == the old 0.5 per pixel on a 1280-wide image.
SWAY_KP = 640.0
SWAY_KI = 0.0
SWAY_KD = 0.0
SWAY_SIGN = 1.0        # flip to -1.0 if it sways the wrong way
# ---------------------------------------------------------------------------

DT = 0.03              # control loop period (matches the timer)
STALE_S = 0.5          # detections older than this are ignored (sway 1500)
CENTRE_X = 0.5         # image centre, as a fraction of the width

PWM_NEUTRAL = 1500
PWM_MIN = 1350
PWM_MAX = 1650


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class LatestFrameGrabber:
    """Background reader that always keeps only the newest frame,
    so slow consumers never fall behind on a buffered backlog."""

    def __init__(self, url):
        self.cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # keep OpenCV's own buffer tiny
        self.frame = None
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while self.running:
            ret, frame = self.cap.read()
            if not ret:
                continue
            with self.lock:
                self.frame = frame

    def read(self):
        with self.lock:
            if self.frame is None:
                return False, None
            return True, self.frame.copy()

    def release(self):
        self.running = False
        self.thread.join(timeout=1)
        self.cap.release()


class GateApproacher(Node):
    def __init__(self):
        super().__init__('gate_approacher')

        # display is optional: ros2 run ... --ros-args -p show_window:=true
        self.show_window = self.declare_parameter('show_window', False).value
        self.cap = LatestFrameGrabber(RTSP_URL) if self.show_window else None

        # on/off switch, driven by the behaviour tree (like the pid activations)
        self.active = False

        # sway pid state
        self.sway_integral = 0.0
        self.sway_prev_error = 0.0

        self.detections = []       # latest detections from vision_boundingbox
        self.det_time = None       # when they arrived (to ignore stale ones)
        self.new_det = False       # a detection message arrived since the last print

        self.win = 'gate_approacher'
        self.window_shown = False   # is the cv2 window currently open

        # publisher: sway command into the control node
        self.sway_pub = self.create_publisher(Int16, '/cmd/sway', 10)

        # subscribers
        self.create_subscription(Bool, '/activate_gate_approacher', self.activate_cb, 10)
        self.create_subscription(Detection2DArray, '/vision/detections', self.detections_cb, 10)

        self.timer = self.create_timer(DT, self.control_loop)

    # ---- callbacks ---------------------------------------------------------
    def activate_cb(self, msg):
        self.active = msg.data
        # reset pid memory whenever it is toggled
        self.sway_integral = 0.0
        self.sway_prev_error = 0.0
        self.get_logger().info(f"activate_gate_approacher: {self.active}")
        # switched off -> release sway once, so control_node doesn't keep our last push latched
        if not self.active:
            self.publish_sway(PWM_NEUTRAL)

    def detections_cb(self, msg):
        self.detections = msg.detections
        self.det_time = self.get_clock().now()
        self.new_det = True        # print one status line for this detection message

    # ---- sway pid ----------------------------------------------------------
    def sway_pid(self, signed_error):
        self.sway_integral += signed_error * DT
        deriv = (signed_error - self.sway_prev_error) / DT
        self.sway_prev_error = signed_error
        out = (SWAY_KP * signed_error
               + SWAY_KI * self.sway_integral
               + SWAY_KD * deriv)
        pwm = PWM_NEUTRAL + SWAY_SIGN * out
        return int(clamp(pwm, PWM_MIN, PWM_MAX))

    def publish_sway(self, pwm):
        msg = Int16()
        msg.data = int(pwm)
        self.sway_pub.publish(msg)

    def detections_fresh(self):
        if self.det_time is None:
            return False
        age = (self.get_clock().now() - self.det_time).nanoseconds / 1e9
        return age < STALE_S

    # ---- main loop: control (always) + display (optional) ------------------
    def control_loop(self):
        gate = None               # the gate detection we steer on (for drawing)
        signed_error = None

        # the error is worked out always (also when switched off) so it can be printed;
        # only fresh detections, only fractions -> no camera frame needed
        if self.detections_fresh():
            gates = [d for d in self.detections
                     if d.results and d.results[0].hypothesis.class_id == "gate"]
            if gates:
                # several gates in one frame (e.g. a reflection): steer on the most confident one
                gate = max(gates, key=lambda d: d.results[0].hypothesis.score)
                # + means gate is right of centre, - means left (range -0.5 .. +0.5)
                signed_error = gate.bbox.center.position.x - CENTRE_X

        sway_cmd = None           # None = switched off, nothing published
        if self.active:           # only steer when activated by the behaviour tree
            if signed_error is not None:
                sway_cmd = self.sway_pid(signed_error)
            else:
                # no fresh gate: keep sway neutral and forget the pid memory
                sway_cmd = PWM_NEUTRAL
                self.sway_integral = 0.0
                self.sway_prev_error = 0.0
            self.publish_sway(sway_cmd)
        elif self.window_shown:   # switched off: close the window so it doesn't freeze unpumped
            cv2.destroyWindow(self.win)
            cv2.waitKey(1)
            self.window_shown = False

        if self.new_det:          # one terminal line per detection message (~4 Hz)
            self.new_det = False
            self.print_status(gate, signed_error, sway_cmd)

        if self.active and self.show_window:
            self.draw(gate, signed_error, sway_cmd)

    def print_status(self, gate, signed_error, sway_cmd):
        if signed_error is None:
            what = "no gate"
        else:
            side = "RIGHT" if signed_error > 0 else "LEFT"
            score = gate.results[0].hypothesis.score
            what = f"gate {side} of centre (score {score:.2f}), err {signed_error:+.3f} -> move AUV {side}"
        sway = f"sway {sway_cmd}" if sway_cmd is not None else "sway not published (inactive)"
        self.get_logger().info(f"{what} | {sway}")

    # ---- display only (never affects control) ------------------------------
    def draw(self, gate, signed_error, sway_cmd):
        ret, frame = self.cap.read()
        if not ret:
            return
        h, w = frame.shape[:2]

        cx_line = int(CENTRE_X * w)                       # green centre line
        cv2.line(frame, (cx_line, 0), (cx_line, h), (0, 255, 0), 2)

        for det in self.detections:                        # all boxes, fractions -> pixels
            cx, cy = det.bbox.center.position.x * w, det.bbox.center.position.y * h
            bw, bh = det.bbox.size_x * w, det.bbox.size_y * h
            p1 = (int(cx - bw / 2), int(cy - bh / 2))
            p2 = (int(cx + bw / 2), int(cy + bh / 2))
            cv2.rectangle(frame, p1, p2, (0, 0, 255), 2)
            if det.results:
                hyp = det.results[0].hypothesis
                cv2.putText(frame, f"{hyp.class_id} {hyp.score:.2f}", (p1[0], p1[1] - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        if gate is not None:                               # centre dot + error line
            dot = (int(gate.bbox.center.position.x * w), int(gate.bbox.center.position.y * h))
            cv2.circle(frame, dot, 4, (0, 0, 255), -1)
            cv2.line(frame, (cx_line, dot[1]), dot, (0, 255, 255), 2)
            cv2.putText(frame, f"{signed_error:+.2f}", ((cx_line + dot[0]) // 2, dot[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        cv2.putText(frame, f"sway: {sway_cmd}", (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(self.win, frame)
        cv2.waitKey(1)
        self.window_shown = True


def main():
    rclpy.init()
    node = GateApproacher()
    rclpy.spin(node)
    if node.cap is not None:
        node.cap.release()
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
