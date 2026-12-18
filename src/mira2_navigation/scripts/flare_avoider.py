#!/usr/bin/env python3
# flare_avoider.py
# While switched on by the behaviour tree (/activate_flare_avoider), slide sideways
# (/cmd/sway) so the orange flare leaves the "danger zone" in the middle of the image.
#
# Danger zone = between two fence lines at 20% and 80% of the image width.
#   case 1: flare inside the zone         -> push it out through the nearest fence
#   case 2: flare outside, small (far)     -> pull it back onto the nearest fence (don't over-dodge)
#   case 3: flare outside, big (close)     -> it is passing beside us, leave it (sway 1500)
#
# CONTROL uses only /vision/detections (fractions 0..1) -> needs no camera frame.
# DISPLAY is optional (ROS param show_window, default off).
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
# error is now a fraction of the image width, not pixels.
# 640 here == the old 0.5 per pixel on a 1280-wide image.
SWAY_KP = 640.0
SWAY_KI = 0.0
SWAY_KD = 0.0
SWAY_SIGN = 1.0        # flip to -1.0 if it sways the wrong way
# ---------------------------------------------------------------------------

DT = 0.03              # control loop period (matches the timer)
STALE_S = 0.5          # detections older than this are ignored (sway 1500)

FENCE_LEFT = 0.2       # left fence line, fraction of the width (was w // 5)
FENCE_RIGHT = 0.8      # right fence line (was 4 * w // 5)
CLOSE_WIDTH = 70 / 1280  # box width (fraction) above which the flare is "close" (was 70 px)
CENTRE_X = 0.5         # image centre (only used to print which side the flare is on)

PWM_NEUTRAL = 1500
PWM_MIN = 1100
PWM_MAX = 1900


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


class FlareAvoider(Node):
    def __init__(self):
        super().__init__('flare_avoider')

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

        self.win = 'flare_avoider'
        self.window_shown = False   # is the cv2 window currently open

        # publisher: sway command into the control node
        self.sway_pub = self.create_publisher(Int16, '/cmd/sway', 10)

        # subscribers
        self.create_subscription(Bool, '/activate_flare_avoider', self.activate_cb, 10)
        self.create_subscription(Detection2DArray, '/vision/detections', self.detections_cb, 10)

        self.timer = self.create_timer(DT, self.control_loop)

    # ---- callbacks ---------------------------------------------------------
    def activate_cb(self, msg):
        self.active = msg.data
        # reset pid memory whenever it is toggled
        self.sway_integral = 0.0
        self.sway_prev_error = 0.0
        self.get_logger().info(f"activate_flare_avoider: {self.active}")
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

    # ---- the avoidance decision (fractions only) ---------------------------
    def flare_error(self, cx, bw):
        """Return (signed_error or None, status text, fence used for drawing or None)."""
        if cx < FENCE_LEFT or cx > FENCE_RIGHT:
            # outside the danger zone
            if bw <= CLOSE_WIDTH:
                # case 2: still small/far -> pull it back onto the nearest fence
                nearest = FENCE_LEFT if cx < FENCE_LEFT else FENCE_RIGHT
                err = cx - nearest
                return err, ("sway pid right" if err > 0 else "sway pid left"), nearest
            # case 3: big/close and outside -> it is passing beside us, leave it
            return None, "flare avoided", None

        # case 1: inside the danger zone -> push it out through the nearest fence
        dist_left = cx - FENCE_LEFT
        dist_right = FENCE_RIGHT - cx
        if dist_left < dist_right - 1e-9:   # tiny margin: float rounding must not decide a tie
            return +dist_left, "sway pid right", FENCE_LEFT     # nearer left fence -> sway right
        return -dist_right, "sway pid left", FENCE_RIGHT        # nearer right fence (or tie) -> sway left

    # ---- main loop: control (always) + display (optional) ------------------
    def control_loop(self):
        flare = None              # the flare detection we react to (for drawing)
        signed_error, status, fence = None, "", None

        # the error is worked out always (also when switched off) so it can be printed;
        # only fresh detections, only fractions -> no camera frame needed
        if self.detections_fresh():
            flares = [d for d in self.detections
                      if d.results and d.results[0].hypothesis.class_id == "orange_flare"]
            if flares:
                # several flares in one frame (e.g. a reflection): react to the most confident one
                flare = max(flares, key=lambda d: d.results[0].hypothesis.score)
                signed_error, status, fence = self.flare_error(
                    flare.bbox.center.position.x, flare.bbox.size_x)

        sway_cmd = None           # None = switched off, nothing published
        if self.active:           # only steer when activated by the behaviour tree
            if signed_error is not None:
                sway_cmd = self.sway_pid(signed_error)
            else:
                # nothing to correct: keep sway neutral and forget the pid memory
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
            self.print_status(flare, signed_error, status, sway_cmd)

        if self.active and self.show_window:
            self.draw(flare, signed_error, status, fence, sway_cmd)

    def print_status(self, flare, signed_error, status, sway_cmd):
        if flare is None:
            what = "no flare"
        else:
            cx, bw = flare.bbox.center.position.x, flare.bbox.size_x
            score = flare.results[0].hypothesis.score
            side = "RIGHT" if cx > CENTRE_X else "LEFT"
            where = f"flare {side} of centre (cx {cx:.2f}, width {bw:.3f}, score {score:.2f})"
            if signed_error is None:          # case 3: close and outside the fences
                what = f"{where}, avoided (passing beside us) -> hold"
            else:
                move = "RIGHT" if "right" in status else "LEFT"
                what = f"{where}, err {signed_error:+.3f} -> move AUV {move}"
        sway = f"sway {sway_cmd}" if sway_cmd is not None else "sway not published (inactive)"
        self.get_logger().info(f"{what} | {sway}")

    # ---- display only (never affects control) ------------------------------
    def draw(self, flare, signed_error, status, fence, sway_cmd):
        ret, frame = self.cap.read()
        if not ret:
            return
        h, w = frame.shape[:2]

        for fx in (FENCE_LEFT, FENCE_RIGHT):               # the two green fence lines
            cv2.line(frame, (int(fx * w), 0), (int(fx * w), h), (0, 255, 0), 2)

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

        if flare is not None:                              # centre dot + line to the fence used
            dot = (int(flare.bbox.center.position.x * w), int(flare.bbox.center.position.y * h))
            cv2.circle(frame, dot, 4, (0, 0, 255), -1)
            if fence is not None:
                cv2.line(frame, (int(fence * w), dot[1]), dot, (0, 255, 255), 2)
                cv2.putText(frame, f"{signed_error:+.2f}", ((int(fence * w) + dot[0]) // 2, dot[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            cv2.putText(frame, f"width= {flare.bbox.size_x:.3f}", (20, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        if status:
            cv2.putText(frame, status, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.putText(frame, f"sway: {sway_cmd}", (20, 80),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(self.win, frame)
        cv2.waitKey(1)
        self.window_shown = True


def main():
    rclpy.init()
    node = FlareAvoider()
    rclpy.spin(node)
    if node.cap is not None:
        node.cap.release()
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
