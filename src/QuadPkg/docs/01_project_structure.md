# 01 · Project structure

```
src/QuadPkg/
├── urdf/
│   ├── quadruped_cad.urdf        THE robot: CAD export + knee linkage (as <!-- LOOP --> comments) + foot frames
│   ├── quadruped_sim.urdf        GENERATED serial copy for Isaac/RViz (make_sim_urdf). Don't edit.
│   └── meshes/{visual,collision}/*.stl
├── config/
│   ├── quad_params.yaml          gait / controller (sim + real)
│   ├── hardware.yaml             pins, servo type, calibration, start pose (real robot)
│   └── payload.yaml              battery, Jetson, ... added to the CAD mass
├── QuadPkg/
│   ├── kinematics/linkage.py     knee linkage: knee angle <-> drive-servo angle, lock-up check, torques
│   ├── kinematics/leg_kinematics.py   2-DOF leg FK/IK, joint limits, centre of mass with every linkage part
│   ├── gait/controller.py        trot, sit/stand, velocity ramps (no ROS)
│   ├── gait/gait.py              ROS node quad_controller
│   ├── hardware/bridge.py        ROS node hardware_bridge (joint -> servo -> pulse, safety, estimate)
│   ├── hardware/servo_map.py     servo angle <-> pulse width, joint <-> servo, yaml editing
│   ├── hardware/servo_tool.py    centre / trim / jog / travel / limp (no ROS)
│   ├── hardware/esp32_link.py    serial link + background reader
│   ├── hardware/protocol.py      frame format (matches the firmware)
│   ├── description/              payload merging, export_urdf, sim_urdf generator
│   ├── debug/                    check_robot, servo_monitor, diagnose
│   └── teleop/keyboard_teleop.py
├── firmware/esp32_pwm_bridge/    ESP32 code: 8 GPIO PWM outputs, watchdog
├── isaac/scripts/setup_isaac_scene.py
├── launch/robot.launch.py, sim.launch.py
├── tools/make_calib_template.py  makes docs/calibration_template.pdf
├── tools/cad/                    STEP -> URDF export scripts, add_feet.py
├── test/                         pytest, no ROS needed (incl. an emulated ESP32)
└── legacy/v0.2_st3215/           everything from the 12-servo ST3215 robot
```

## What changed from v0.2 (ST3215) to v0.3 (PWM, linkage knee)

| Area | Change |
|---|---|
| Robot | 12 → **8 servos**; no hip roll; knee driven through crank/coupler/bellcrank/conrod; 150/150 mm legs; ~10.4 kg |
| Frames | base_link is now **x forward, y left, z up** (was x right, y forward) — same as `/cmd_vel` |
| Joint names | `fl_hip, fl_knee, fr_hip, …, rr_knee` (was `FL_HipRoll/ThighP/KneeP`, `BL/BR` → `rl/rr`) |
| Servo names | `fl_hip, fl_drive, …` — the **drive** servo's angle is not the knee angle |
| Zero | reference pose: thigh 48° back, knee 96°, foot under the hip (was: the old CAD's re-zeroed stand) |
| Gait | no sideways walking (`max_vy: 0`), tank-style turning, starts in the crouch |
| Hardware | ESP32 drives 8 GPIO PWM pins (protocol v2); **no feedback** → `/joint_states` is an estimate |
| Calibration | horn at 1500 µs + `offset_us` trim (`servo_tool center` / `calib`) instead of servo "middle" registers |
| Removed | `lag_meter` (needs feedback), servo load/temperature/voltage per servo, `servo_tool scan/setid/middle` |
| Isaac | new scene: import `export_urdf` output, run the new `setup_isaac_scene.py` (old USDs are in legacy) |
