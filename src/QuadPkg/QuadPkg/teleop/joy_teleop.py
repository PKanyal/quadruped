"""
joy_teleop.py -- ROS 2 node "joy_teleop": drive the quadruped with an Xbox gamepad (USB dongle).

    gamepad --2.4 GHz dongle--> /dev/input/js0 --> joy_node (ROS package `joy`) --/joy-->
    joy_teleop --> /cmd_vel  /quad/mode  /quad/enable      (exactly what the keyboard teleop sends)

Started automatically by   ros2 launch QuadPkg robot.launch.py   (joy:=false to switch it off),
or by hand:   ros2 run joy joy_node   +   ros2 run QuadPkg joy_teleop

Default buttons (config/joystick.yaml, Xbox layout with the Linux xpad driver):
    START          motors ON  (park the robot in start_pose first!)
    BACK / XBOX    motors OFF (limp -- hold the robot)
    A  stand       B  sit       RB  stop (also stops a hello early)
    Y  hello with the front-RIGHT leg       X  hello with the front-LEFT leg
    hold LB + left stick :  up/down = walk forward/back,  left/right = turn
    D-pad up / down      :  speed 100 % / 75 % / 50 % / 25 %

Other pad? `ros2 topic echo /joy`, press a button, see which index turns 1, edit joystick.yaml.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from QuadPkg.teleop.joy_mapping import parse_axis_map, parse_button_map, stick_to_twist

COMMANDS = ("stand", "sit", "stop", "shake", "hello", "hello_fl", "hello_fr", "motors_on", "motors_off",
            "faster", "slower")
SPEEDS = (0.25, 0.5, 0.75, 1.0)


class JoyTeleop(Node):
    def __init__(self):
        super().__init__("joy_teleop")
        d = self.declare_parameter
        d("axis_linear", 1)            # left stick up/down   (up = +1)
        d("axis_angular", 0)           # left stick left/right (left = +1 = turn left)
        d("scale_linear", 0.055)       # m/s at full stick (controller clips to max_vx anyway)
        d("scale_angular", 0.25)       # rad/s at full stick (controller clips to max_wz)
        d("deadzone", 0.15)
        d("deadman_button", 4)         # LB must be held to walk; -1 = no deadman (not recommended)
        d("joy_timeout", 0.5)          # no /joy for this long (dongle out, pad off) -> stop
        d("start_speed", 1.0)          # 0.25 / 0.5 / 0.75 / 1.0 of the stick scale
        d("button_commands", ["7:motors_on", "6:motors_off", "8:motors_off", "0:stand", "1:sit",
                              "5:stop", "3:hello_fr", "2:hello_fl"])
        d("axis_commands", ["7:+:faster", "7:-:slower"])
        self.P = lambda n: self.get_parameter(n).value  # noqa: E731
        self.buttons = parse_button_map(self.P("button_commands"))
        self.axes = parse_axis_map(self.P("axis_commands"))
        for name in list(self.buttons.values()) + list(self.axes.values()):
            if name not in COMMANDS:
                self.get_logger().warn(f"unknown command '{name}' in joystick.yaml (known: {', '.join(COMMANDS)})")
        sp = float(self.P("start_speed"))
        self.speed_i = min(range(len(SPEEDS)), key=lambda i: abs(SPEEDS[i] - sp))

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.mode_pub = self.create_publisher(String, "/quad/mode", 10)
        self.enable_pub = self.create_publisher(Bool, "/quad/enable", 10)   # real robot only
        self.create_subscription(Joy, "/joy", self.on_joy, 10)

        self.prev_buttons = []
        self.prev_axes = {}
        self.twist = None              # what we are currently sending (None = not driving)
        self.last_joy = None
        self.warned_no_joy = False
        self.create_timer(0.1, self.tick)    # 10 Hz: keeps the controller's cmd_timeout happy
        self.t0 = self.get_clock().now()
        self.get_logger().info(
            f"gamepad ready: hold button {self.P('deadman_button')} (LB) + left stick to walk; "
            f"buttons {self.buttons}; speed {int(SPEEDS[self.speed_i] * 100)} %")

    # ------------------------------------------------------------------ input
    def on_joy(self, msg):
        if self.last_joy is None:
            self.get_logger().info("gamepad connected (/joy is arriving)")
        self.last_joy = self.get_clock().now()
        # buttons: act on the press only (rising edge)
        for i, pressed in enumerate(msg.buttons):
            was = self.prev_buttons[i] if i < len(self.prev_buttons) else 0
            if pressed and not was and i in self.buttons:
                self.run(self.buttons[i])
        self.prev_buttons = list(msg.buttons)
        # d-pad (an axis on Linux): act when it is pushed to +1 / -1
        for (i, sign), name in self.axes.items():
            v = msg.axes[i] if i < len(msg.axes) else 0.0
            on = v * sign > 0.5
            if on and not self.prev_axes.get((i, sign), False):
                self.run(name)
            self.prev_axes[(i, sign)] = on
        # stick: only while the deadman (LB) is held
        dm = int(self.P("deadman_button"))
        held = dm < 0 or (0 <= dm < len(msg.buttons) and msg.buttons[dm])
        if held:
            k = SPEEDS[self.speed_i]
            vx, wz = stick_to_twist(msg.axes, int(self.P("axis_linear")), int(self.P("axis_angular")),
                                    float(self.P("scale_linear")) * k, float(self.P("scale_angular")) * k,
                                    float(self.P("deadzone")))
            self.twist = (vx, wz)
        elif self.twist is not None:
            self.stop_walking()

    def run(self, name):
        self.get_logger().info(f"button -> {name}")
        if name == "motors_on":
            self.enable_pub.publish(Bool(data=True))
            self.get_logger().info("motors ON: legs jump to the parked start pose (robot must be parked!)")
        elif name == "motors_off":
            self.stop_walking()
            self.enable_pub.publish(Bool(data=False))
            self.get_logger().warn("motors OFF: the robot goes limp -- hold it")
        elif name in ("stand", "sit", "stop", "shake") or name.startswith("hello"):
            if name != "stand":
                self.stop_walking()
            self.mode_pub.publish(String(data=name))
        elif name in ("faster", "slower"):
            self.speed_i = max(0, min(len(SPEEDS) - 1, self.speed_i + (1 if name == "faster" else -1)))
            self.get_logger().info(f"speed {int(SPEEDS[self.speed_i] * 100)} %")

    def stop_walking(self):
        self.twist = None
        self.cmd_pub.publish(Twist())

    # ------------------------------------------------------------------ 10 Hz
    def tick(self):
        now = self.get_clock().now()
        if self.last_joy is None:
            if not self.warned_no_joy and (now - self.t0).nanoseconds > 5e9:
                self.get_logger().warn("no /joy messages yet: is joy_node running and the dongle in? "
                                       "(ls /dev/input/js*)")
                self.warned_no_joy = True
            return
        if (now - self.last_joy).nanoseconds * 1e-9 > float(self.P("joy_timeout")):
            if self.twist is not None:
                self.get_logger().warn("gamepad silent -> stop")
                self.stop_walking()
            return
        if self.twist is not None:
            t = Twist()
            t.linear.x, t.angular.z = self.twist
            self.cmd_pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
