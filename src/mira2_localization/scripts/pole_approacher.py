#!/usr/bin/env python3
# pole_approacher.py
# Switched on by the behaviour tree on /activate_pole_approacher (std_msgs/Int8):
#   0 = off, 1 = yellow pole, 2 = blue pole, 3 = red pole
# While on:
#   1. yaw (/cmd/yaw) until the pole's box is in the middle of the image, forward 1500
#   2. once centred, surge at approach_forward (/cmd/forward) and keep yaw-centring
# The tree decides when to stop (box wide enough, or pole lost) and sends 0.
# When switched off: yaw 1500 and forward 1500 once.
#
# Uses only /vision/detections (fractions 0..1). If the pole is missing from a
# message, it keeps steering on the last box it saw (the tree handles "lost").
#
# Run:  python3 src/mira2_localization/scripts/pole_approacher.py
#       optional: --ros-args -p approach_forward:=1550 -p centre_tol:=0.05

import rclpy
from rclpy.node import Node

from vision_msgs.msg import Detection2DArray
from std_msgs.msg import Int8, Int16

# ---- yaw gains (hardcoded, change here) ------------------------------------
# error = pole cx - 0.5 (fraction of image width, -0.5 .. +0.5)
YAW_KP = 200.0         # PWM per unit error (error 0.25 -> 50)
YAW_SIGN = 1.0         # flip to -1.0 if it turns the wrong way
YAW_MIN_PUSH = 30      # thrusters ignore ~±25 around 1500: push at least this much
YAW_MAX_PUSH = 60      # never more than 1500 ± this (slow, no overshoot)
# ---------------------------------------------------------------------------

DT = 0.03              # control loop period
CENTRE_X = 0.5         # image centre, as a fraction of the width
PWM_NEUTRAL = 1500

POLE_NAMES = {1: "yellow_pole", 2: "blue_pole", 3: "red_pole"}


class PoleApproacher(Node):
    def __init__(self):
        super().__init__('pole_approacher')

        self.approach_forward = self.declare_parameter('approach_forward', 1700).value
        self.centre_tol = self.declare_parameter('centre_tol', 0.05).value

        self.target = 0            # 0 = off, else pole id 1..3
        self.pole_cx = None        # last seen cx of the target (None = not seen since switched on)
        self.pole_score = 0.0
        self.surging = False       # becomes True once centred, stays True until switched off
        self.forward_sent = None   # last forward value published (publish only on change)
        self.new_det = False       # a detection message arrived since the last print
        self.seen_in_msg = False   # was the target in that message

        self.yaw_pub = self.create_publisher(Int16, '/cmd/yaw', 10)
        self.forward_pub = self.create_publisher(Int16, '/cmd/forward', 10)

        self.create_subscription(Int8, '/activate_pole_approacher', self.activate_cb, 10)
        self.create_subscription(Detection2DArray, '/vision/detections', self.detections_cb, 10)

        self.create_timer(DT, self.control_loop)

    # ---- callbacks ---------------------------------------------------------
    def activate_cb(self, msg):
        target = int(msg.data)
        if target not in (0, 1, 2, 3):
            self.get_logger().error(f"activate_pole_approacher: bad value {target}")
            return
        self.target = target
        self.pole_cx = None
        self.surging = False
        if target == 0:
            self.get_logger().info("activate_pole_approacher: off")
            self.publish(self.yaw_pub, PWM_NEUTRAL)
            self.publish_forward(PWM_NEUTRAL)
        else:
            self.get_logger().info(f"activate_pole_approacher: {POLE_NAMES[target]}")
            self.publish_forward(PWM_NEUTRAL)       # centre first, no surge yet

    def detections_cb(self, msg):
        self.new_det = True
        self.seen_in_msg = False
        if self.target == 0:
            return
        # highest-score box of the target colour in this message
        best = None
        for det in msg.detections:
            if not det.results:
                continue
            hyp = det.results[0].hypothesis
            if hyp.class_id == POLE_NAMES[self.target]:
                if best is None or hyp.score > best.results[0].hypothesis.score:
                    best = det
        if best is not None:
            self.pole_cx = best.bbox.center.position.x
            self.pole_score = best.results[0].hypothesis.score
            self.seen_in_msg = True

    # ---- helpers -----------------------------------------------------------
    def publish(self, pub, pwm):
        msg = Int16()
        msg.data = int(pwm)
        pub.publish(msg)

    def publish_forward(self, pwm):
        # only on change, so control_node's log isn't flooded
        if pwm != self.forward_sent:
            self.publish(self.forward_pub, pwm)
            self.forward_sent = pwm

    def yaw_cmd(self, err):
        if abs(err) <= self.centre_tol:
            return PWM_NEUTRAL                       # centred: hold heading
        push = min(max(abs(YAW_KP * err), YAW_MIN_PUSH), YAW_MAX_PUSH)
        direction = 1.0 if err > 0 else -1.0         # pole right of centre -> yaw right
        return int(PWM_NEUTRAL + YAW_SIGN * direction * push)

    # ---- main loop ---------------------------------------------------------
    def control_loop(self):
        if self.target == 0:
            if self.new_det:
                self.new_det = False
            return

        if self.pole_cx is None:                     # not seen yet since switched on: wait
            yaw = PWM_NEUTRAL
            err = None
        else:
            err = self.pole_cx - CENTRE_X
            yaw = self.yaw_cmd(err)
            if not self.surging and abs(err) <= self.centre_tol:
                self.surging = True                  # centred once: start surging
                self.get_logger().info(f"centred -> surge {self.approach_forward}")

        self.publish(self.yaw_pub, yaw)
        self.publish_forward(self.approach_forward if self.surging else PWM_NEUTRAL)

        if self.new_det:                             # one line per detection message
            self.new_det = False
            self.print_status(err, yaw)

    def print_status(self, err, yaw):
        name = POLE_NAMES[self.target]
        if err is None:
            what = f"{name} not seen yet"
        else:
            side = "RIGHT" if err > 0 else "LEFT"
            seen = "" if self.seen_in_msg else " (last box)"
            what = f"{name} {side} of centre (score {self.pole_score:.2f}), err {err:+.3f}{seen}"
        fwd = self.approach_forward if self.surging else PWM_NEUTRAL
        self.get_logger().info(f"{what} | yaw {yaw} | forward {fwd}")


def main():
    rclpy.init()
    node = PoleApproacher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
