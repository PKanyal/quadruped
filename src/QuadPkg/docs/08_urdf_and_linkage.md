# 08 · URDF, knee linkage and weight

## The two robot files

| File | Who uses it | What it is |
|---|---|---|
| `urdf/quadruped_cad.urdf` | controller, bridge, check_robot | Export of `chasis_asm.stp` (Creo). Every link at the pose stored in the STEP, all joint `rpy = 0`. The two closed loops per leg are **comments**: `<!-- LOOP fl_loop_conrod_shin: ... -->`. Plus 4 `{leg}_foot` links added by `tools/cad/add_feet.py` |
| `urdf/quadruped_sim.urdf` | Isaac / RViz (via `export_urdf`) | **Generated.** base + 4 × (thigh, shin, foot). Knee = actuated joint. Zero = reference pose, axes `0 -1 0` |

## The leg

```
              hip axis = bellcrank pivot          drive servo axis (38 mm fwd, 30 mm below the hip)
                   ●──────── bellcrank arm ─── coupler ─── crank ── ● (drive servo)
                  /  \
          thigh  /    \ conrod (150 mm)
        150 mm  /      \
               ● knee ──● conrod pin on the shin, 40 mm behind the knee
                \
          shin   \ 150 mm
                  ○ foot ball, r = 11 mm
```

* **Hip servo** turns the thigh directly.
* **Drive servo** → crank (35 mm) → coupler (49 mm) → **bellcrank** (turns on the hip axis, arms 34 / 28 mm)
  → conrod (150 mm) → shin lever (40 mm behind the knee).
* Because the bellcrank sits on the **hip** axis and not on the thigh, the knee angle depends on **both**
  servos. Move only the hip servo and the knee changes too. The bridge accounts for this.
* The crank turns ~1.4° per knee degree around the standing pose (so the drive servo needs ~1/1.4 of
  the knee torque).
* Knee range: the coupler/bellcrank loop straightens (locks up) at ~47–52° and the conrod/shin loop can't
  close beyond ~134°. Software range: **52…130°** plus a transmission-angle check (≥ 15° from straight).

`kinematics/linkage.py` reads all of this from the CAD URDF. It was checked against the CAD itself: the STEP
has the legs in two different poses, and FL's linkage predicts FR/RR's crank angle within 0.03°
(`test_linkage_predicts_the_other_legs_cad_pose`).

## Angles

| Name | Zero | Positive |
|---|---|---|
| `{leg}_hip` (joint and servo) | thigh 48° back from vertical | leg swings **forward** |
| `{leg}_knee` (joint) | knee bent 96° | knee bends **more** |
| `{leg}_drive` (servo) | crank where it is in the reference pose | knee bends more |

Reference pose: foot centre exactly under the hip axis, 200.7 mm below it. In base_link (x forward, y left,
z up) the hips are at x = +0.165 (front) / −0.203 (rear), y = ±0.157, z = 0.060.

## After a CAD change

```bash
cd ~/quadruped_ws_v03/src/QuadPkg
python3 -I tools/cad/step_to_urdf.py chasis_asm.stp /tmp/out       # your export script (needs cadquery-ocp)
cp /tmp/out/quadruped.urdf urdf/quadruped_cad.urdf && cp -r /tmp/out/meshes urdf/
python3 -I tools/cad/add_feet.py urdf/quadruped_cad.urdf          # foot frames (needs trimesh, scipy)
python3 -m QuadPkg.description.sim_urdf                            # regenerate quadruped_sim.urdf
python3 tools/make_calib_template.py                               # new printable template
python3 -m pytest test/ -q && cd ~/quadruped_ws_v03 && colcon build --packages-select QuadPkg
```
> **Breakdown**
> - `add_feet.py` fits a circle to the shin tip and adds `{leg}_foot`. It edits the file as text, so the LOOP comments survive.
> - If the linkage itself changed shape (another joint on the bellcrank, etc.) `linkage.py` raises an error instead of guessing.
> - A real CAD change can move the reference pose's servo angles: **re-do the calibration** (doc 05 steps 4–6).

## Weight

The bare CAD robot is **8.38 kg**, assuming solid PLA (density 1.24) and 0.165 kg per servo. With
`payload.yaml` (battery, Jetson, wiring) it's **10.38 kg**. Real printed parts with infill are lighter, and
160 kg·cm servos may be heavier than 0.165 kg. Weigh the robot and correct `payload.yaml`
(`servo_mass_correction` item), then `ros2 run QuadPkg check_robot`.
