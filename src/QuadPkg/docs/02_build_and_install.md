# 02 · Build and install

Same on the laptop and the Jetson. Needs ROS 2 (Humble or newer).

## One-time system setup

```bash
sudo apt install python3-serial python3-numpy python3-yaml ros-$ROS_DISTRO-diagnostic-msgs
```
> **Breakdown**
> - `python3-serial`: talks to the ESP32. `numpy`/`yaml`: maths and config. `diagnostic-msgs`: the debug topics.

```bash
sudo usermod -aG dialout $USER
```
> **Breakdown**
> - Lets your user open `/dev/ttyUSB0` without sudo. **Log out and back in** afterwards.

Optional, only for tools that rebuild generated files (`tools/make_calib_template.py`, `tools/cad/add_feet.py`):
`pip3 install trimesh matplotlib scipy`.

## Unpack over the old workspace

```bash
mv ~/quadruped_ws_v03 ~/quadruped_ws_v03_old && cd ~ && unzip quadruped_ws_v03.zip
```
> **Breakdown**
> - Keeps your current folder as a backup (`_old`). The zip unpacks into a fresh `~/quadruped_ws_v03`.

## Build (clean, the first time)

```bash
cd ~/quadruped_ws_v03 && rm -rf build install log && colcon build --packages-select QuadPkg && source install/setup.bash
```
> **Breakdown**
> - `rm -rf build install log`: drop the old install (the old URDF/meshes would otherwise linger in `install/`).
> - Afterwards, a plain `colcon build --packages-select QuadPkg && source install/setup.bash` after every edit.
>   Nodes read the **installed** copy of `config/*.yaml`, so rebuild after editing them.

## Check

```bash
ros2 pkg executables QuadPkg
```
> Expect: `check_robot controller diagnose export_urdf gait hardware_bridge make_sim_urdf servo_monitor servo_tool teleop`.

```bash
cd ~/quadruped_ws_v03/src/QuadPkg && python3 -m pytest test/test_kinematics_and_gait.py test/test_hardware.py test/test_debug_tools.py test/test_link_emulated.py -v
```
> **Breakdown**
> - 35 tests, no ROS or hardware needed: linkage vs CAD, IK/FK, sim URDF up to date, gait, protocol, servo map,
>   yaml editing, and `servo_tool` against an emulated ESP32.

## Two machines

Jetson on the robot, laptop for teleop/monitor: same `ROS_DOMAIN_ID` on both, same network.
```bash
export ROS_DOMAIN_ID=7
```
