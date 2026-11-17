# quadruped_ws

ROS 2 workspace for the 8-servo, linkage-knee quadruped (v0.3). Everything lives in
[`src/QuadPkg`](src/QuadPkg/README.md); documentation is in [`src/QuadPkg/docs`](src/QuadPkg/docs/README.md).
**Bring-up and servo zeroing: [`docs/05`](src/QuadPkg/docs/05_real_robot_bringup.md).**

```bash
cd ~/quadruped_ws_v03 && rm -rf build install log && colcon build --packages-select QuadPkg && source install/setup.bash
```
