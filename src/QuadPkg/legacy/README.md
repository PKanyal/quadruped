# legacy/

Old material kept for reference. Nothing here is installed or used by the package.

* `v0.2_st3215/` — the 12-servo robot with Waveshare ST3215 bus servos (Oct 2026): its URDFs and meshes,
  bus-servo ESP32 firmware (`firmware/`, protocol v1), Isaac scene/USD, `lag_meter` (needed servo feedback),
  `mujoco_check.py`, `rezero_urdf.py`, `servo_log.txt` and the old docs.
* `isaac/`, `pinocchio_ik/` — older experiments (pre v0.2).

## pre-v0.2


Nothing in here is installed by `colcon build` and no node uses it.
It is the first version of the kinematics, before the closed-form solver
(`QuadPkg/kinematics/leg_kinematics.py`) replaced it.

| Folder / file | What it was |
|---|---|
| `pinocchio_ik/fk.py`, `ik.py` | Numeric FK/IK using Pinocchio (heavy, seed-dependent) |
| `pinocchio_ik/parser.py` | URDF → `robot_descriptor.yaml` (needs `pinocchio`) |
| `pinocchio_ik/robot_descriptor.yaml` | Output of the parser. **Its `urdf_path` points to the CAD-zero URDF on the old machine (`/home/nikunj/...`)** — edit it to `../../urdf/v0.2_st3215/QuadURDFcad4_0_cadzero.urdf` before running anything here |
| `pinocchio_ik/test_fk.py`, `test_ik.py`, `verify_ik_sim.py` | Old manual checks of the above |
| `isaac/verify_fk.py` | Isaac Script Editor snippet that printed a foot position |
| `isaac/quad4_test_setup.usd` | Old scene. It references a robot USD from a previous folder layout, so it will open with a missing robot |

Safe to delete once you no longer need it.
