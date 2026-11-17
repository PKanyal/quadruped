#!/usr/bin/env python3
"""add_feet.py -- add a `<leg>_foot` frame to every shin of the CAD URDF (run once per CAD export).

    python3 -I tools/cad/add_feet.py urdf/quadruped_cad.urdf

The STEP export has no foot frame. The foot is the rounded tip of the shin: this script fits a
circle to the outer outline of the shin tip (in the shin's x-z plane) and adds a fixed joint
`<leg>_foot_fixed` + link `<leg>_foot` at the circle centre. The circle radius is written in the
link's <collision> sphere. Needs numpy, scipy, trimesh (pip install trimesh scipy).
The result for the Oct 2026 CAD: knee -> foot centre = 150.0 mm, foot radius = 11.0 mm (all legs).
"""
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull


def fit_foot(stl):
    v = trimesh.load(stl).vertices
    xz = v[:, [0, 2]]
    d = np.linalg.norm(xz, axis=1)              # distance from the knee axis (= shin frame origin)
    tip = xz[d > d.max() - 0.015]               # last 15 mm of the shin
    pts = tip[ConvexHull(tip).vertices]         # outline only
    s = least_squares(lambda p: np.linalg.norm(pts - p[:2], axis=1) - p[2], [*pts.mean(0), 0.01])
    return s.x[:2], s.x[2]


def main(path):
    # plain text edit: ElementTree would drop the <!-- LOOP ... --> comments the linkage needs
    text = open(path, encoding="utf-8").read()
    root = ET.fromstring(text)
    add = []
    base = path.rsplit("/", 1)[0] if "/" in path else "."
    for leg in ("fl", "fr", "rl", "rr"):
        if root.find(f"link[@name='{leg}_foot']") is not None:
            print(f"{leg}_foot already present, skipped")
            continue
        (x, z), r = fit_foot(f"{base}/meshes/visual/{leg}_shin.stl")
        add.append(
            f'  <!-- foot = centre of the rounded shin tip (tools/cad/add_feet.py) -->\n'
            f'  <link name="{leg}_foot">\n'
            f'    <inertial><mass value="0.001"/>'
            f'<inertia ixx="1e-8" ixy="0" ixz="0" iyy="1e-8" iyz="0" izz="1e-8"/></inertial>\n'
            f'    <collision><geometry><sphere radius="{r:.4f}"/></geometry></collision>\n'
            f'  </link>\n'
            f'  <joint name="{leg}_foot_fixed" type="fixed">\n'
            f'    <parent link="{leg}_shin"/>\n    <child link="{leg}_foot"/>\n'
            f'    <origin xyz="{x:.5f} 0 {z:.5f}" rpy="0 0 0"/>\n  </joint>\n')
        print(f"{leg}: foot centre ({x * 1000:.2f}, {z * 1000:.2f}) mm in shin frame, radius {r * 1000:.1f} mm")
    if add:
        i = text.rindex("</robot>")
        text = text[:i] + "".join(add) + text[i:]
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)


if __name__ == "__main__":
    main(sys.argv[1])
