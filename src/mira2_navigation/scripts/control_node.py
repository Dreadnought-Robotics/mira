import rclpy                                    # ROS2 python library
from rclpy.node import Node                      # base class for a node
from rclpy.signals import SignalHandlerOptions   # to control ctrl-c handling
from custom_msgs.msg import Commands             # the command message type
from custom_msgs.msg import Telemetry            # telemetry from alt_master
from std_msgs.msg import Bool                    # message type for arm / activate
from std_msgs.msg import Int16                   # message type for forward
from std_msgs.msg import Float32                 # message type for setpoints

# ---- tuning knobs (change on hardware) -------------------------------------
RATE_HZ = 20.0                                   # publish rate
DT = 1.0 / RATE_HZ                               # seconds per tick

# dive step: sink at a constant thrust, send 1500 just before the target,
# then ArduSub ALT_HOLD holds that depth by itself (no heave pid)
DIVE_THRUST = 1400                               # thrust while sinking (<1500 = down)
STOP_EARLY_M = 0.15                              # send 1500 this many metres early (it coasts a bit)
DIVE_TIMEOUT_S = 30.0                            # give up sinking after this long
MBAR_PER_M = 98.1                                # fresh water: 1 m deeper = +98.1 mbar

PWM_NEUTRAL = 1500                               # thruster stop
# ---------------------------------------------------------------------------


class ControlNodeAdarsh(Node):                   # our node class
    def __init__(self):                          # constructor
        super().__init__('control_node_adarsh')  # name the node

        # publisher that sends Commands on /master/commands
        self.pub = self.create_publisher(Commands, '/master/commands', 10)

        # latched values (what we keep publishing)
        self.arm = False                         # disarmed
        self.forward = 1500                       # surge neutral
        self.lateral = 1500                       # sway neutral
        self.thrust = 1500                        # heave neutral
        self.pitch = 1500                         # pitch neutral
        self.roll = 1500                          # roll neutral
        self.yaw = 1500                           # yaw neutral (no yaw pid: ArduSub holds heading)
        self.servo1 = 1500                        # servo1 neutral
        self.servo2 = 1500                        # servo2 neutral

        # latest telemetry values
        self.pressure = None                     # external pressure (None until first msg)

        # dive step state
        self.diving = False                      # True while sinking toward a target
        self.surface_pressure = None             # pressure when the dive started (= 0 m)
        self.stop_pressure = None                # pressure at which we send 1500
        self.dive_start = None                   # when the dive started (for the timeout)

        # subscriber: telemetry from alt_master
        self.create_subscription(Telemetry, '/master/telemetry', self.telem_cb, 10)

        # subscriber: latch arm value
        self.create_subscription(Bool, '/cmd/arm', self.arm_cb, 10)
        # subscriber: latch forward value
        self.create_subscription(Int16, '/cmd/forward', self.forward_cb, 10)

        self.create_subscription(Int16, '/cmd/thrust', self.thrust_cb, 10)
        # subscriber: latch sway (lateral) value
        self.create_subscription(Int16, '/cmd/sway', self.sway_cb, 10)
        # subscriber: latch yaw value (localization search / pole approacher; 1500 = hold heading)
        self.create_subscription(Int16, '/cmd/yaw', self.yaw_cb, 10)
        
        
        
        
        # dive step: target depth in metres in, "done" (true/false) out to the BT
        self.create_subscription(Float32, '/cmd/dive_to', self.dive_to_cb, 10)
        self.dive_done_pub = self.create_publisher(Bool, '/dive_done', 10)

        # timer that fires 20 times a second
        self.create_timer(DT, self.publish_commands)

    # ---- callbacks ---------------------------------------------------------
    def telem_cb(self, msg):                      # runs on every telemetry msg
        self.pressure = msg.external_pressure     # store latest pressure
    def arm_cb(self, msg):                        # /cmd/arm
        self.arm = msg.data                       # latch arm
        self.get_logger().info("Arm command recieved from BT")

    def forward_cb(self, msg):                    # /cmd/forward
        self.forward = msg.data                   # latch forward
        self.get_logger().info("Forward value command recieved from BT")

    def thrust_cb(self, msg):                     # /cmd/thrust
        self.thrust = msg.data                    # latch thrust
        self.get_logger().info("Thrust value command recieved from BT")
        if self.diving:                           # a manual thrust always wins over a dive
            self.diving = False
            self.get_logger().info("manual thrust received: dive cancelled")

    def yaw_cb(self, msg):                        # /cmd/yaw
        self.yaw = msg.data                       # latch yaw (no log: sent every loop)

    def sway_cb(self, msg):                       # /cmd/sway
        prev = self.lateral                       # remember previous sway
        self.lateral = msg.data                   # latch sway (lateral)

        # only log on a transition in/out of neutral, not every message
        if prev == PWM_NEUTRAL and msg.data != PWM_NEUTRAL:
            self.get_logger().info("activate sway value command recieved from BT")
        elif prev != PWM_NEUTRAL and msg.data == PWM_NEUTRAL:
            self.get_logger().info("deactivate sway value command recieved from BT")

    def dive_to_cb(self, msg):                    # /cmd/dive_to (metres below where we are now)
        if self.pressure is None:                 # no depth reading yet -> can't dive safely
            self.get_logger().error("dive_to: no telemetry yet, not diving")
            self.publish_dive_done(False)
            return
        self.surface_pressure = self.pressure     # where we are now counts as 0 m
        stop_depth = max(0.0, msg.data - STOP_EARLY_M)
        self.stop_pressure = self.surface_pressure + stop_depth * MBAR_PER_M
        self.dive_start = self.get_clock().now()
        self.diving = True
        self.get_logger().info(
            f"dive to {msg.data:.2f} m: thrust {DIVE_THRUST} until {self.stop_pressure:.1f} mbar "
            f"(surface {self.surface_pressure:.1f} mbar)")

    # ---- dive step ---------------------------------------------------------
    def dive_step(self):                          # runs every tick while diving
        elapsed = (self.get_clock().now() - self.dive_start).nanoseconds / 1e9
        if self.pressure >= self.stop_pressure:   # deep enough: stop pushing, ALT_HOLD holds
            self.thrust = PWM_NEUTRAL
            self.diving = False
            self.get_logger().info(f"dive done at {self.pressure:.1f} mbar")
            self.publish_dive_done(True)
        elif elapsed > DIVE_TIMEOUT_S:            # took too long: stop and report failure
            self.thrust = PWM_NEUTRAL
            self.diving = False
            self.get_logger().error(f"dive timed out after {DIVE_TIMEOUT_S:.0f} s")
            self.publish_dive_done(False)
        else:
            self.thrust = DIVE_THRUST             # keep sinking

    def publish_dive_done(self, ok):              # tell the BT how the dive ended
        msg = Bool()
        msg.data = ok
        self.dive_done_pub.publish(msg)

    # ---- main loop ---------------------------------------------------------
    def publish_commands(self):                  # runs every timer tick
        if self.diving:                           # dive step may change self.thrust
            self.dive_step()

        msg = Commands()                         # make an empty message
        msg.arm = self.arm                       # set arm flag
        msg.mode = 'ALT_HOLD'                    # depth hold: thrust 1500 = hold, <1500 = sink
        msg.forward = self.forward               # set surge
        msg.lateral = self.lateral               # set sway
        msg.thrust = self.thrust                 # set heave (dive step or latched)
        msg.pitch = self.pitch                   # set pitch
        msg.roll = self.roll                     # set roll
        msg.yaw = self.yaw                       # 1500: ArduSub ALT_HOLD holds heading itself
        msg.servo1 = self.servo1                 # set servo1
        msg.servo2 = self.servo2                 # set servo2
        self.pub.publish(msg)                    # send it out

    def safe_stop(self):                         # send one disarmed neutral message
        msg = Commands()                         # empty message
        msg.arm = False                          # disarm
        msg.mode = 'MANUAL'                   # valid mode
        msg.forward = 1500                       # neutral
        msg.lateral = 1500                       # neutral
        msg.thrust = 1500                        # neutral
        msg.pitch = 1500                         # neutral
        msg.roll = 1500                          # neutral
        msg.yaw = 1500                           # neutral
        msg.servo1 = 1500                        # neutral
        msg.servo2 = 1500                        # neutral
        self.pub.publish(msg)                    # send the stop command


def main():                                      # entry point
    # start ROS2 but DON'T let rclpy kill the context on ctrl-c
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ControlNodeAdarsh()                   # make the node
    node.get_logger().info("Control node started")          # log to console
    try:                                         # run until ctrl-c
        rclpy.spin(node)                         # keep it running
    except KeyboardInterrupt:                    # ctrl-c pressed
        pass                                     # fall through to stop
    node.safe_stop()                             # publish disarmed neutral (context still alive)
    node.destroy_node()                          # cleanup on exit
    rclpy.shutdown()                             # stop ROS2


if __name__ == '__main__':                       # if run directly
    main()                                       # call main
