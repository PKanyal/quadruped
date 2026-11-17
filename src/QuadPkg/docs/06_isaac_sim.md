# 06 · Isaac Sim

Isaac can't simulate closed loops from a URDF, so it gets **`urdf/quadruped_sim.urdf`**: the same robot,
with the knee linkage replaced by a directly driven knee joint (and the linkage parts' mass kept). Joint
names and angles are exactly what the controller publishes (`fl_hip`, `fl_knee`, …, 0 = standing).
The real robot's linkage maths only runs in `hardware_bridge`.

## Build the scene (one time, and after payload/URDF changes)

```bash
ros2 run QuadPkg export_urdf ~/quadruped_with_payload.urdf
```
> **Breakdown**
> - Writes the sim robot + `payload.yaml` boxes with absolute mesh paths. Prints total mass and COM.

1. Isaac Sim → *File → New*. *Create → Physics → Ground Plane*.
2. *File → Import* → `~/quadruped_with_payload.urdf`. Set the prim name to **`quadruped`**,
   **Fix Base Link off**, joint drive type **Position**, **Merge fixed joints off** (keeps the foot links).
3. *Window → Script Editor → File → Open* → `src/QuadPkg/isaac/scripts/setup_isaac_scene.py` → **Run**.
   Read the report: 8 joint drives (Kp 200 Nm/rad, Kd 4, 15 Nm hip / 20 Nm knee), spawn height,
   200 Hz physics, friction, and an Action Graph with `/joint_command` → articulation controller,
   `/joint_states` and `/clock` publishers.
4. *File → Save As* → `src/QuadPkg/isaac/scenes/quadruped.usd`.

## Run

1. Open the scene, press **Play**.
2. `ros2 launch QuadPkg sim.launch.py` — controller only, on sim time, starting in STAND.
3. `ros2 run QuadPkg teleop` — **M/K** do nothing in sim.
4. Optional: `ros2 run QuadPkg servo_monitor` (ctrl vs Isaac's measured angles, `err°` column),
   `ros2 run QuadPkg diagnose` (/clock rate, tracking error).

## Sim vs real

| | Isaac | Real robot |
|---|---|---|
| Knee | driven directly | driven by the drive servo through the linkage (bridge converts) |
| `/joint_states` | measured by physics | **estimate** (what the bridge sent) |
| Torque limit | 15 Nm hip, 20 Nm knee | 160 kg·cm servos ≈ 15.7 Nm stall each; knee ≈ 1.4 × drive torque |
| Lock-up protection | joint limits only | bridge also refuses poses near linkage lock-up |

| Symptom in sim | Likely cause |
|---|---|
| stuck in `STARTUP` | no `/clock`: re-run the setup script, or `use_sim_time:=false` |
| `8 joint drives` not in the report | prim not called `quadruped`, or you imported `quadruped_cad.urdf` (import the export_urdf output) |
| robot explodes on Play | imported with Fix Base Link, or spawned inside the ground: check `SPAWN_Z` in the script |
| knees buckle | drive torque/stiffness too low for the payload — raise `KP_NM_PER_RAD` / `MAX_TORQUE_NM` |
| walks on the spot | friction: re-run the script (binds the rubber material to all colliders) |
