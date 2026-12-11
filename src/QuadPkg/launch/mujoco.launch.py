"""MuJoCo simulation: the controller drives a simulated robot instead of the ESP32.

    ros2 launch QuadPkg mujoco.launch.py              # opens the MuJoCo viewer
    ros2 launch QuadPkg mujoco.launch.py headless:=true
    ros2 launch QuadPkg mujoco.launch.py gait:=test      # preview the real-robot TEST gait
    ros2 launch QuadPkg mujoco.launch.py gait:=real      # the real robot's current gait, unchanged
    ros2 launch QuadPkg mujoco.launch.py joy:=true       # drive the sim with the Xbox gamepad
                                                         # (only if the real robot is NOT using the pad)
then, in a second terminal:
    ros2 run QuadPkg teleop        (T stand, W forward, Q/E turn, G sit -- M/K not needed in sim)

Same controller + same config/quad_params.yaml as robot.launch.py, so what you tune here
is what the real robot runs. Do NOT run this at the same time as robot.launch.py.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from QuadPkg.description.robot_description import config_path   # src/ config if found: no rebuild needed


def _controller(context):
    gait = LaunchConfiguration("gait").perform(context).strip() or "real"
    params = [config_path("quad_params.yaml")]
    if gait == "sim":
        params.append(config_path("quad_params_sim.yaml"))           # sim-only tuning
    elif gait != "real":
        params.append(config_path(f"quad_params_{gait}_gait.yaml"))  # e.g. test
    return [Node(
        package="QuadPkg",
        executable="controller",
        name="quad_controller",
        output="screen",
        # sim spawns the robot in joint zero = standing
        parameters=params + [{"use_sim_time": True, "start_mode": "stand"}],
    )]


def _joystick(context):
    """Gamepad for the sim: off by default, so one pad never drives the sim and the real robot at once."""
    if LaunchConfiguration("joy").perform(context).lower() != "true":
        return []
    cfg = config_path("joystick.yaml")
    sim_time = {"use_sim_time": True}
    return [
        Node(package="joy", executable="joy_node", name="joy_node", output="screen", parameters=[cfg]),
        Node(package="QuadPkg", executable="joy_teleop", name="joy_teleop", output="screen",
             parameters=[cfg, sim_time]),
    ]


def generate_launch_description():
    get_package_share_directory("QuadPkg")
    headless = LaunchConfiguration("headless")
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="true = no viewer window"),
        DeclareLaunchArgument("gait", default_value="sim",
                              description="sim = quad_params + quad_params_sim.yaml, test = + quad_params_test_gait.yaml, "
                                          "real = quad_params.yaml only"),
        Node(
            package="QuadPkg",
            executable="mujoco_sim",
            name="mujoco_sim",
            output="screen",
            parameters=[{"headless": headless, "use_sim_time": False}],
            # sim refused to start (another sim running) or was closed -> stop the controller too
            on_exit=Shutdown(reason="mujoco_sim exited"),
        ),
        DeclareLaunchArgument("joy", default_value="false",
                              description="true = Xbox gamepad drives the sim (joy_node + joy_teleop)"),
        OpaqueFunction(function=_controller),
        OpaqueFunction(function=_joystick),
    ])
