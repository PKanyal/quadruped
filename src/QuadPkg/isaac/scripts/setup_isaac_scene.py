"""
setup_isaac_scene.py -- run ONCE inside Isaac Sim after importing the robot, then save the scene.

HOW TO USE (docs/06_isaac_sim.md has the full click-by-click version)
  1. New stage. Create -> Physics -> Ground Plane.
  2. `ros2 run QuadPkg export_urdf ~/quadruped_with_payload.urdf`, then File -> Import that URDF:
     "Fix Base Link" OFF, joint drive type POSITION, "Merge fixed joints" OFF. (The robot may land at
     /quadruped or /World/quadruped -- the script finds it either way.)
  3. Window -> Script Editor -> File -> Open -> this file -> Run (Ctrl+Enter). Read the report.
  4. File -> Save As -> src/QuadPkg/isaac/scenes/quadruped.usd

WHAT IT DOES
  * Joint drives: hips Kp 200 Nm/rad / Kd 4, knees the same, torque limit 15 Nm (hip) / 20 Nm (knee).
    (The robot is ~10 kg; one knee holds ~7 Nm at stand. The knee limit is the drive servo's 15.7 Nm
    times the linkage gain ~1.4 -- the sim has no linkage, its knee is driven directly.)
  * Joint positions start at 0 = the standing pose; spawn height so the feet touch the ground.
  * Physics 200 Hz, solver iterations up, rubber-like friction on feet and ground.
  * Action Graph /World/ActionGraph: /joint_command subscriber -> articulation controller,
    /joint_states + /clock publishers. Safe to run again.
"""
import omni.graph.core as og
import omni.usd
from pxr import Gf, PhysxSchema, Sdf, UsdPhysics, UsdShade

ROBOT = None              # found automatically below (/World/quadruped, /quadruped, ...)
ARTICULATION_ROOT = None
GRAPH = "/World/ActionGraph"
JOINT_NAMES = [f"{leg}_{j}" for leg in ("fl", "fr", "rl", "rr") for j in ("hip", "knee")]

KP_NM_PER_RAD = 200.0
KD_NM_S_PER_RAD = 4.0
MAX_TORQUE_NM = {"hip": 15.0, "knee": 20.0}
PHYSICS_HZ = 200
SPAWN_Z = 0.16          # base_link origin height at the standing pose: 0.1407 + 0.011 foot radius + margin

DEG = 3.141592653589793 / 180.0   # USD angular drives use DEGREES: (Nm/rad) * (rad/deg)

stage = omni.usd.get_context().get_stage()
report = []

# ---------------------------------------------------------------- 0. find the robot
# Newer Isaac importers put the robot at the stage root (/quadruped), older ones under /World.
_joints = {p.GetName(): p for p in stage.Traverse()
           if p.IsA(UsdPhysics.RevoluteJoint) and p.GetName() in JOINT_NAMES}
_roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
_base = [p for p in stage.Traverse() if p.GetName() == "base_link" and not str(p.GetPath()).startswith(GRAPH)]
if _roots:
    ARTICULATION_ROOT = str(_roots[0].GetPath())
elif _base:
    ARTICULATION_ROOT = str(_base[0].GetPath())
if _base:
    # robot root = the top-level prim that contains base_link (e.g. /quadruped or /World/quadruped)
    _parts = str(_base[0].GetPath()).split("/")
    ROBOT = "/".join(_parts[:3]) if _parts[1] == "World" else "/" + _parts[1]
report.append(f"robot prim: {ROBOT}, articulation root: {ARTICULATION_ROOT}, "
              f"found {len(_joints)}/8 joints {sorted(_joints) if len(_joints) < 8 else ''}")
if ROBOT is None or ARTICULATION_ROOT is None:
    report.append("ERROR: no base_link in the stage -- import ~/quadruped_with_payload.urdf first")
    ROBOT = ARTICULATION_ROOT = "/__none__"

# ---------------------------------------------------------------- 1. physics rate
for prim in stage.Traverse():
    if prim.IsA(UsdPhysics.Scene):
        api = PhysxSchema.PhysxSceneAPI.Apply(prim)
        api.CreateTimeStepsPerSecondAttr().Set(PHYSICS_HZ)
        report.append(f"physics scene {prim.GetPath()}: {PHYSICS_HZ} Hz")

# ---------------------------------------------------------------- 2. joint drives
n_joints = 0
for prim in _joints.values():
    kind = "knee" if prim.GetName().endswith("_knee") else "hip"
    drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
    drive.CreateTypeAttr().Set("force")
    drive.CreateStiffnessAttr().Set(KP_NM_PER_RAD * DEG)
    drive.CreateDampingAttr().Set(KD_NM_S_PER_RAD * DEG)
    drive.CreateMaxForceAttr().Set(MAX_TORQUE_NM[kind])
    drive.CreateTargetPositionAttr().Set(0.0)
    n_joints += 1
report.append(f"{n_joints} joint drives (expect 8): Kp={KP_NM_PER_RAD} Nm/rad, Kd={KD_NM_S_PER_RAD} Nm*s/rad, "
              f"max {MAX_TORQUE_NM} Nm")
if n_joints != 8:
    report.append("WARNING: expected the 8 joints fl_hip, fl_knee, ... rr_knee -- wrong URDF imported? "
                  "(import the file from `ros2 run QuadPkg export_urdf`, NOT quadruped_cad.urdf)")

# ---------------------------------------------------------------- 3. spawn height
from pxr import UsdGeom  # noqa: E402
robot_prim = stage.GetPrimAtPath(ROBOT)
if robot_prim.IsValid():
    xf = UsdGeom.XformCommonAPI(robot_prim)
    xf.SetTranslate(Gf.Vec3d(0.0, 0.0, SPAWN_Z))
    report.append(f"robot placed at z = {SPAWN_Z} m (feet just above the ground in the standing pose)")
else:
    report.append(f"WARNING: no robot prim found ({ROBOT})")

art = stage.GetPrimAtPath(ARTICULATION_ROOT)
if art.IsValid():
    a = PhysxSchema.PhysxArticulationAPI.Apply(art)
    a.CreateSolverPositionIterationCountAttr().Set(32)
    a.CreateSolverVelocityIterationCountAttr().Set(4)

# ---------------------------------------------------------------- 4. friction
mat_path = Sdf.Path("/World/PhysicsMaterials/rubber")
material = UsdShade.Material.Define(stage, mat_path)
pm = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
pm.CreateStaticFrictionAttr().Set(1.0)
pm.CreateDynamicFrictionAttr().Set(0.9)
pm.CreateRestitutionAttr().Set(0.0)
n_bound = 0
for prim in stage.Traverse():
    p = str(prim.GetPath())
    is_robot_collider = p.startswith(ROBOT) and prim.GetName() == "collisions"
    is_ground = p.startswith("/World/GroundPlane") and prim.HasAPI(UsdPhysics.CollisionAPI)
    is_robot_collider = is_robot_collider or (p.startswith(ROBOT) and prim.HasAPI(UsdPhysics.CollisionAPI))
    if is_robot_collider or is_ground:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            material, UsdShade.Tokens.strongerThanDescendants, "physics")
        n_bound += 1
report.append(f"friction material bound to {n_bound} colliders")

# ---------------------------------------------------------------- 5. action graph
# Each step is done separately and wrapped in try/except so that ONE failure
# (e.g. a node type renamed in a new Isaac version) is reported clearly instead
# of stopping the whole script. Safe to run as many times as you like.
try:  # make sure the node libraries are loaded (names differ between Isaac versions; missing ones are skipped)
    import omni.kit.app
    _em = omni.kit.app.get_app().get_extension_manager()
    for _ext in ("omni.graph.action", "omni.graph.action_nodes", "isaacsim.ros2.bridge", "isaacsim.core.nodes"):
        try:
            _em.set_extension_enabled_immediate(_ext, True)
        except Exception:  # noqa: BLE001
            pass
except Exception:  # noqa: BLE001
    pass

GRAPH_NODES = {
    # our node name     : candidate type names (newest Isaac first)
    "on_playback_tick": ["omni.graph.action.OnPlaybackTick", "omni.graph.action_nodes.OnPlaybackTick",
                         "omni.graph.action.OnTick"],
    "ros2_subscribe_joint_state": ["isaacsim.ros2.bridge.ROS2SubscribeJointState",
                                   "omni.isaac.ros2_bridge.ROS2SubscribeJointState"],
    "articulation_controller": ["isaacsim.core.nodes.IsaacArticulationController",
                                "omni.isaac.core_nodes.IsaacArticulationController"],
    "read_sim_time": ["isaacsim.core.nodes.IsaacReadSimulationTime",
                      "omni.isaac.core_nodes.IsaacReadSimulationTime"],
    "publish_clock": ["isaacsim.ros2.bridge.ROS2PublishClock",
                      "omni.isaac.ros2_bridge.ROS2PublishClock"],
    "publish_joint_state": ["isaacsim.ros2.bridge.ROS2PublishJointState",
                            "omni.isaac.ros2_bridge.ROS2PublishJointState"],
}
GRAPH_LINKS = [
    ("on_playback_tick.outputs:tick", "ros2_subscribe_joint_state.inputs:execIn"),
    ("on_playback_tick.outputs:tick", "articulation_controller.inputs:execIn"),
    ("ros2_subscribe_joint_state.outputs:jointNames", "articulation_controller.inputs:jointNames"),
    ("ros2_subscribe_joint_state.outputs:positionCommand", "articulation_controller.inputs:positionCommand"),
    ("on_playback_tick.outputs:tick", "publish_clock.inputs:execIn"),
    ("read_sim_time.outputs:simulationTime", "publish_clock.inputs:timeStamp"),
    ("on_playback_tick.outputs:tick", "publish_joint_state.inputs:execIn"),
    ("read_sim_time.outputs:simulationTime", "publish_joint_state.inputs:timeStamp"),
]


def _node(name):
    try:
        n = og.Controller.node(f"{GRAPH}/{name}")
        return n if n and n.is_valid() else None
    except Exception:  # noqa: BLE001
        return None


def _attr_names(node):
    return sorted(a.get_name() for a in node.get_attributes())


# create the graph itself if this is a fresh stage
if not stage.GetPrimAtPath(GRAPH).IsValid():
    try:
        og.Controller.edit({"graph_path": GRAPH, "evaluator_name": "execution"}, {})
        report.append(f"created action graph {GRAPH}")
    except Exception as exc:  # noqa: BLE001
        report.append(f"ERROR creating {GRAPH}: {exc}")

for name, types in GRAPH_NODES.items():
    node = _node(name)
    # A node whose type failed to load has no "inputs:execIn"/outputs -> delete and recreate it
    if node is not None and not any(a.startswith(("inputs:", "outputs:")) for a in _attr_names(node)):
        og.Controller.edit(GRAPH, {og.Controller.Keys.DELETE_NODES: [name]})
        node = None
    if node is not None:
        report.append(f"graph node '{name}' already exists ({node.get_type_name()})")
        continue
    for t in types:
        try:
            og.Controller.edit(GRAPH, {og.Controller.Keys.CREATE_NODES: [(name, t)]})
            node = _node(name)
            # a correctly loaded node has inputs: OR outputs: (the tick node has outputs only!)
            if node is not None and any(a.startswith(("inputs:", "outputs:")) for a in _attr_names(node)):
                report.append(f"graph node '{name}' created as {t}")
                break
            og.Controller.edit(GRAPH, {og.Controller.Keys.DELETE_NODES: [name]})
        except Exception as exc:  # noqa: BLE001
            report.append(f"could not create {name} as {t}: {exc}")
    else:
        report.append(f"ERROR: no working node type for '{name}' -- is the ROS 2 bridge extension enabled?")

for src, dst in GRAPH_LINKS:
    src_node, dst_node = _node(src.split(".")[0]), _node(dst.split(".")[0])
    if src_node is None or dst_node is None:
        report.append(f"skip link {src} -> {dst} (node missing)")
        continue
    try:
        og.Controller.connect(f"{GRAPH}/{src}", f"{GRAPH}/{dst}")
        report.append(f"linked {src} -> {dst}")
    except Exception as exc:  # noqa: BLE001
        # Already connected counts as success; otherwise show what the node really offers
        dst_attr = dst.split(".", 1)[1]
        src_attr = src.split(".", 1)[1]
        report.append(f"LINK FAILED {src} -> {dst}: {str(exc).splitlines()[0]}")
        report.append(f"   {src.split('.')[0]} attributes: {[a for a in _attr_names(src_node) if 'outputs' in a]}")
        report.append(f"   {dst.split('.')[0]} attributes: {[a for a in _attr_names(dst_node) if 'inputs' in a]}")
        report.append(f"   (looked for {src_attr} -> {dst_attr})")

def _set(node, attr, value):
    """Set a graph node input; OmniGraph API first, plain USD attribute as fallback."""
    full = f"{GRAPH}/{node}.{attr}"
    try:
        og.Controller.set(og.Controller.attribute(full), value)
        return "ok"
    except Exception:  # noqa: BLE001
        prim = stage.GetPrimAtPath(f"{GRAPH}/{node}")
        a = prim.GetAttribute(attr) if prim.IsValid() else None
        if a:
            a.Set(value)
            return "ok (USD)"
        return "FAILED"


report.append("subscriber topic /joint_command: " + _set("ros2_subscribe_joint_state", "inputs:topicName", "joint_command"))
report.append("joint_states topic: " + _set("publish_joint_state", "inputs:topicName", "joint_states"))

# targetPrim is a relationship on the node prim: plain USD works in every Isaac version
for _tn in ("articulation_controller", "publish_joint_state"):
    _p = stage.GetPrimAtPath(f"{GRAPH}/{_tn}")
    if not _p.IsValid():
        continue
    _rel = _p.GetRelationship("inputs:targetPrim") or _p.CreateRelationship("inputs:targetPrim", custom=True)
    _rel.SetTargets([Sdf.Path(ARTICULATION_ROOT)])
    report.append(f"{_tn} target = {ARTICULATION_ROOT}")

print("\n==== setup_isaac_scene.py report ====")
for line in report:
    print("  *", line)
print("Now press Ctrl+S to save the scene.\n")
