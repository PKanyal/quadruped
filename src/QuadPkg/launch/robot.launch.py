"""Real robot: run on the Jetson (or on your laptop with the ESP32 plugged into it).

    ros2 launch QuadPkg robot.launch.py                          # bridge + controller
    ros2 launch QuadPkg robot.launch.py port:=/dev/ttyACM0       # other USB port
    ros2 launch QuadPkg robot.launch.py gait:=test               # + config/quad_params_test_gait.yaml

The Xbox gamepad (USB dongle) starts with it: START = motors on, A = stand, hold LB + left stick = walk,
Y / X = hello, right-stick click = shake hand, B = sit, BACK = limp (config/joystick.yaml).   joy:=false = no gamepad.

Keyboard instead (still works, also together with the gamepad), in a second terminal:
    ros2 run QuadPkg teleop          # M = motors on, T = stand, G = sit, W/X/Q/E = walk/turn, H = shake, J/U = hello, K = limp

The ESP32 runs firmware/esp32_pwm_bridge (8 servos on 8 GPIO pins, NO feedback).
PARK THE ROBOT IN start_pose (hardware.yaml, default: crouch) BEFORE PRESSING M.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory("QuadPkg")  # noqa: F841
    from QuadPkg.description.robot_description import config_path   # src/ config if found: no rebuild needed
    overrides = {}
    port = LaunchConfiguration("port").perform(context)
    if port:
        overrides["port"] = port
    if LaunchConfiguration("auto_enable").perform(context).lower() == "true":
        overrides["auto_enable"] = True
    payload = LaunchConfiguration("payload_file").perform(context)
    controller_params = [config_path("quad_params.yaml")]
    gait = LaunchConfiguration("gait").perform(context).strip()
    if gait:
        # opt-in gait profile on top of quad_params.yaml (e.g. gait:=test -> quad_params_test_gait.yaml)
        controller_params.append(config_path(f"quad_params_{gait}_gait.yaml"))
    controller_params.append({"use_sim_time": False})
    if payload:
        controller_params.append({"payload_file": payload})
    nodes = [
        Node(
            package="QuadPkg",
            executable="hardware_bridge",
            name="hardware_bridge",
            output="screen",
            parameters=[config_path("hardware.yaml"), overrides],
        ),
        Node(
            package="QuadPkg",
            executable="controller",
            name="quad_controller",
            output="screen",
            parameters=controller_params,
        ),
    ]
    nodes += joystick_nodes(context)
    return nodes


def joystick_nodes(context):
    """joy_node (ROS package `joy`) + our joy_teleop, unless joy:=false. Missing package -> warning only."""
    from launch.actions import LogInfo
    if LaunchConfiguration("joy").perform(context).lower() != "true":
        return []
    try:
        get_package_share_directory("joy")
    except Exception:  # noqa: BLE001
        return [LogInfo(msg="[joystick] ROS package 'joy' not installed -> no gamepad. "
                            "Install: sudo apt install ros-humble-joy")]
    from QuadPkg.description.robot_description import config_path
    cfg = config_path("joystick.yaml")
    dev = LaunchConfiguration("joy_dev").perform(context)
    joy_over = {"device_id": int(dev)} if dev else {}
    return [
        Node(package="joy", executable="joy_node", name="joy_node", output="screen",
             parameters=[cfg, joy_over]),
        Node(package="QuadPkg", executable="joy_teleop", name="joy_teleop", output="screen",
             parameters=[cfg]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="",
                              description="ESP32 serial port; empty = use config/hardware.yaml"),
        DeclareLaunchArgument("auto_enable", default_value="false",
                              description="switch servo torque on automatically"),
        DeclareLaunchArgument("gait", default_value="",
                              description="extra gait profile: test -> config/quad_params_test_gait.yaml; "
                                          "empty = quad_params.yaml only"),
        DeclareLaunchArgument("payload_file", default_value="",
                              description="payload yaml; empty = installed config/payload.yaml"),
        DeclareLaunchArgument("joy", default_value="true",
                              description="start the Xbox gamepad (joy_node + joy_teleop)"),
        DeclareLaunchArgument("joy_dev", default_value="",
                              description="gamepad number (0 = /dev/input/js0); empty = joystick.yaml"),
        OpaqueFunction(function=_nodes),
    ])
