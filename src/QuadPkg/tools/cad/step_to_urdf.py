#!/usr/bin/env python3
"""STEP assembly (Creo, mm) -> URDF for the quadruped chassis + 4 planar linkage legs.

Usage: python3 -I step_to_urdf.py chasis_asm.stp <out_dir>
Needs: cadquery-ocp, numpy, trimesh.  Edit the CONFIG block to change masses.

Frames
  CAD (Creo): X = up, Y = long axis (LIDFRONT at +Y), Z = lateral.
  URDF      : x = forward (= CAD +Y), y = left (= CAD +Z), z = up (= CAD +X).
  v_urdf = (Y, Z, X) of v_cad  (cyclic permutation, proper rotation).
Zero pose of every joint = the pose stored in the STEP file.
"""
import sys, os, math, itertools
import numpy as np, trimesh
from collections import defaultdict
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stepload import load
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

# ------------------------------- CONFIG --------------------------------------
DENSITY = {            # g/cm^3 -- ASSUMPTIONS, not in the STEP file
    "printed": 1.24,   # PLA, treated as solid. Lower this for real infill.
    "aluminium": 2.70, # servo discs, horn, metal plate
    "steel": 7.85,     # shafts
}
SERVO_MASS_KG = 0.165  # DS5160 60 kg digital servo, per unit (spread over its sub-bodies)
ACTIVE = dict(effort=5.88, velocity=6.0, lower=-1.5708, upper=1.5708)   # 60 kgf.cm; limits/speed are placeholders
PASSIVE = dict(effort=0.0, velocity=10.0, lower=-3.1416, upper=3.1416)
LIN_DEFL_MM = 0.1; ANG_DEFL = 0.3
# -----------------------------------------------------------------------------

LEGS = {"LEG_LEFT_AF1_ASM": "fl", "LEG_RIGHT_ASS_AF1_ASM": "fr",
        "LEG_LEFT_AF0_ASM": "rl", "LEG_RIGHT_ASS_AF0_ASM": "rr"}
ROLE = {  # part name prefix -> (link role, material)
    "THIGH": ("thigh", "printed"), "SERVO_DISC": ("thigh", "aluminium"),
    "SERVODISC_EXTRA": ("thigh", "aluminium"), "SHAFT_LEG_30_THIGH": ("thigh", "steel"),
    "SHIN": ("shin", "printed"), "SHAFT_27_CONNECTINGROD": ("shin", "steel"),
    "CONNECTINGROD_": ("conrod", "printed"),
    "BELLCRANK": ("bellcrank", "printed"), "SHAFT_BELL_CRANK": ("bellcrank", "steel"),
    "18T_HORN": ("crank", "aluminium"), "METAL_PLATE_EXTEND": ("crank", "aluminium"),
    "COUPLER": ("coupler", "printed"),
}
R = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float)   # CAD -> URDF

def role_of(name):
    for k, v in ROLE.items():
        if name.startswith(k): return v
    raise KeyError(name)

def tessellate(shape):
    BRepMesh_IncrementalMesh(shape, LIN_DEFL_MM, False, ANG_DEFL, True)
    V, F = [], []; off = 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); ex.Next()
        loc = TopLoc_Location(); tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None: continue
        tr = loc.Transformation(); rev = f.Orientation() == TopAbs_REVERSED
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr); V.append((p.X(), p.Y(), p.Z()))
        for i in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(i).Get()
            F.append((off + a - 1, off + (c if rev else b) - 1, off + (b if rev else c) - 1))
        off += tri.NbNodes()
    return np.array(V), np.array(F, int)

def mass_props(shape):
    p = GProp_GProps(); BRepGProp.VolumeProperties_s(shape, p)
    m = p.MatrixOfInertia(); c = p.CentreOfMass()
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return p.Mass(), np.array([c.X(), c.Y(), c.Z()]), I      # mm^3, mm, mm^5 (unit density, about COM)

def zcyls(shape):
    res = []; ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); ex.Next()
        s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Cylinder:
            c = s.Cylinder(); d = c.Axis().Direction(); p = c.Location()
            if abs(d.Z()) > 0.999: res.append((p.X(), p.Y(), c.Radius()))
    return res

def common(a, b, tol=0.4):
    out = []
    for x, y, _ in a:
        for u, v, _ in b:
            if math.hypot(x - u, y - v) < tol:
                q = np.array([(x + u) / 2, (y + v) / 2])
                if not any(np.linalg.norm(q - o) < 0.2 for o in out): out.append(q)
    return out

def one(lst, what, exclude=()):
    lst = [q for q in lst if all(np.linalg.norm(q - e) > 1.0 for e in exclude)]
    assert len(lst) == 1, f"{what}: expected 1 pivot, got {lst}"
    return np.round(lst[0], 2)

def main(stp, out):
    parts = load(stp)
    os.makedirs(f"{out}/meshes/visual", exist_ok=True); os.makedirs(f"{out}/meshes/collision", exist_ok=True)
    # servo density so that one DS5160 assembly weighs SERVO_MASS_KG
    servo_vol = sum(mass_props(s)[0] for p, n, s in parts if n.startswith("DS5160")) / 8.0
    DENSITY["servo"] = SERVO_MASS_KG * 1e6 / servo_vol          # g/cm^3 so that servo_vol mm^3 weighs SERVO_MASS_KG
    # ---- group parts into links
    groups = defaultdict(list)       # link -> [(name, shape, material)]
    legparts = defaultdict(dict)
    for path, name, shp in parts:
        leg = next((LEGS[p] for p in path if p in LEGS), None)
        if name.startswith("DS5160"): groups["base_link"].append((name, shp, "servo")); continue
        if leg is None: groups["base_link"].append((name, shp, "printed")); continue
        role, mat = role_of(name)
        groups[f"{leg}_{role}"].append((name, shp, mat)); legparts[leg][name] = shp
    # ---- pivots per leg (CAD mm, XY plane)
    piv = {}
    for leg, d in legparts.items():
        cy = {n: zcyls(s) for n, s in d.items()}
        shin = next(n for n in cy if n.startswith("SHIN")); bell = next(n for n in cy if n.startswith("BELLCRANK"))
        hub = [c for c in cy["SERVO_DISC"] if abs(c[2] - 15.0) < 0.05]
        hip = one(common(hub, cy["THIGH"]), leg + " hip")
        horn = [c for c in cy["18T_HORN"] if abs(c[2] - 6.9) < 0.05]   # servo B output hub
        P = dict(hip=hip,
                 knee=one(common(cy["THIGH"], cy[shin]), leg + " knee", [hip]),
                 conrod_shin=one(common(cy[shin], cy["CONNECTINGROD_"]), leg + " conrod/shin"),
                 conrod_bell=one(common(cy[bell], cy["CONNECTINGROD_"]), leg + " conrod/bell"),
                 bell_coupler=one(common(cy[bell], cy["COUPLER"]), leg + " bell/coupler"),
                 coupler_crank=one(common(cy["COUPLER"], cy["METAL_PLATE_EXTEND"]), leg + " coupler/crank"),
                 servo_b=one(common(horn, horn), leg + " servo B"))
        # rigid-link sanity: thigh, conrod, bellcrank arm lengths must match across legs (design intent)
        piv[leg] = P
    for leg, P in piv.items():
        print(leg, "thigh %.2f  conrod %.2f" % (np.linalg.norm(P["hip"] - P["knee"]), np.linalg.norm(P["conrod_bell"] - P["conrod_shin"])))
    # ---- link frame origins (CAD mm): pivot XY + link z-centre
    pivot_of = {}
    for leg, P in piv.items():
        pivot_of.update({f"{leg}_thigh": P["hip"], f"{leg}_shin": P["knee"], f"{leg}_conrod": P["conrod_bell"],
                         f"{leg}_bellcrank": P["hip"], f"{leg}_crank": P["servo_b"], f"{leg}_coupler": P["coupler_crank"]})
    meshes = {}
    for link, items in groups.items():
        Vs, Fs, o = [], [], 0
        for name, shp, mat in items:
            V, F = tessellate(shp); Vs.append(V); Fs.append(F + o); o += len(V)
        meshes[link] = trimesh.Trimesh(np.vstack(Vs), np.vstack(Fs), process=False)
    origin_c = {"base_link": np.zeros(3)}
    for link, xy in pivot_of.items():
        b = meshes[link].bounds
        origin_c[link] = np.array([xy[0], xy[1], round((b[0][2] + b[1][2]) / 2, 2)])
    # ---- inertials, exported meshes
    info = {}
    for link, items in groups.items():
        M = 0.0; Cm = np.zeros(3); parts_I = []
        for name, shp, mat in items:
            vol, com, I = mass_props(shp)
            m = DENSITY[mat] * vol * 1e-6                       # kg
            parts_I.append((m, com, I * DENSITY[mat] * 1e-12))  # kg m^2 about part COM (CAD axes)
            M += m; Cm += m * com
        Cm /= M
        Iu = np.zeros((3, 3))
        for m, com, I in parts_I:
            d = (com - Cm) * 1e-3
            Iu += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        Iu = R @ Iu @ R.T
        com_local = R @ (Cm - origin_c[link]) * 1e-3
        info[link] = dict(mass=M, com=com_local, I=Iu)
        mesh = meshes[link].copy()
        mesh.vertices = ((mesh.vertices - origin_c[link]) @ R.T) * 1e-3          # link frame, metres
        mesh.export(f"{out}/meshes/visual/{link}.stl")
        mesh.convex_hull.export(f"{out}/meshes/collision/{link}.stl")
        info[link]["vol_mesh"] = mesh.volume
    # ---- URDF
    order = ["base_link"] + [f"{p}_{r}" for p in ("fl", "fr", "rl", "rr") for r in ("thigh", "shin", "bellcrank", "conrod", "crank", "coupler")]
    col = {"base_link": "0.55 0.58 0.62 1", "thigh": "0.90 0.45 0.10 1", "shin": "0.15 0.45 0.85 1",
           "bellcrank": "0.20 0.70 0.35 1", "conrod": "0.75 0.20 0.20 1", "crank": "0.80 0.80 0.80 1", "coupler": "0.60 0.35 0.75 1"}
    L = ['<?xml version="1.0"?>', '<robot name="quadruped">',
         '  <!-- Generated from chasis_asm.stp (Creo, mm). Frame: x forward (+Y CAD), y left (+Z CAD), z up (+X CAD). Zero pose = pose in STEP.',
         '       Mass/inertia: ASSUMED densities (printed 1.24, Al 2.70, steel 7.85 g/cc; servo 0.165 kg each). Inertia is about the COM, in the link frame.',
         '       Joint limits/velocity are PLACEHOLDERS. Each leg contains 2 closed kinematic loops that URDF cannot express; see the LOOP comments near each leg. -->']
    f6 = lambda v: " ".join(f"{x:.6g}" for x in v)
    for link in order:
        k = info[link]; I = k["I"]; r = link.split("_", 1)[-1] if link != "base_link" else "base_link"
        L += [f'  <link name="{link}">', '    <inertial>', f'      <origin xyz="{f6(k["com"])}" rpy="0 0 0"/>', f'      <mass value="{k["mass"]:.6g}"/>',
              f'      <inertia ixx="{I[0,0]:.6g}" ixy="{I[0,1]:.6g}" ixz="{I[0,2]:.6g}" iyy="{I[1,1]:.6g}" iyz="{I[1,2]:.6g}" izz="{I[2,2]:.6g}"/>', '    </inertial>']
        for tag in ("visual", "collision"):
            L += [f'    <{tag}>', '      <origin xyz="0 0 0" rpy="0 0 0"/>', f'      <geometry><mesh filename="meshes/{tag}/{link}.stl"/></geometry>']
            if tag == "visual": L += [f'      <material name="{link}_mat"><color rgba="{col[r]}"/></material>']
            L += [f'    </{tag}>']
        L += ['  </link>']
    def joint(name, parent, child, kind):
        o = R @ (origin_c[child] - origin_c[parent]) * 1e-3; lim = ACTIVE if kind == "active" else PASSIVE
        return [f'  <joint name="{name}" type="revolute">', f'    <parent link="{parent}"/>', f'    <child link="{child}"/>',
                f'    <origin xyz="{f6(np.round(o, 6))}" rpy="0 0 0"/>', '    <axis xyz="0 1 0"/>',
                f'    <limit lower="{lim["lower"]}" upper="{lim["upper"]}" effort="{lim["effort"]}" velocity="{lim["velocity"]}"/>', '  </joint>']
    loops = {}
    for p in ("fl", "fr", "rl", "rr"):
        L += [f'  <!-- ===== leg {p} ===== -->']
        L += joint(f"{p}_hip", "base_link", f"{p}_thigh", "active")
        L += joint(f"{p}_knee", f"{p}_thigh", f"{p}_shin", "passive")
        L += joint(f"{p}_drive", "base_link", f"{p}_crank", "active")
        L += joint(f"{p}_bellcrank_pivot", "base_link", f"{p}_bellcrank", "passive")
        L += joint(f"{p}_conrod_pin", f"{p}_bellcrank", f"{p}_conrod", "passive")
        L += joint(f"{p}_coupler_pin", f"{p}_crank", f"{p}_coupler", "passive")
        P = piv[p]
        for nm, a, b, key in ((f"{p}_loop_coupler_bellcrank", f"{p}_coupler", f"{p}_bellcrank", "bell_coupler"),
                              (f"{p}_loop_conrod_shin", f"{p}_conrod", f"{p}_shin", "conrod_shin")):
            za = origin_c[a][2]
            pa = R @ (np.array([*P[key], za]) - origin_c[a]) * 1e-3; pb = R @ (np.array([*P[key], za]) - origin_c[b]) * 1e-3   # same world point, so pins coincide at zero pose
            L += [f'  <!-- LOOP {nm}: revolute about y joining link {a} at xyz="{f6(np.round(pa,6))}" and link {b} at xyz="{f6(np.round(pb,6))}" (not representable in URDF) -->']
    L += ['</robot>']
    open(f"{out}/quadruped.urdf", "w").write("\n".join(L) + "\n")
    tot = sum(v["mass"] for v in info.values())
    print("links", len(order), "total mass %.3f kg" % tot)
    for l in order[:8]: print(f"  {l:18s} {info[l]['mass']:.4f} kg  mesh vol {info[l]['vol_mesh']*1e9:.0f} mm3")

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
