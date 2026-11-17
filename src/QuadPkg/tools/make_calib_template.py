#!/usr/bin/env python3
"""make_calib_template.py -- print-at-100% template for zeroing the servos (docs/calibration_template.pdf).

    cd src/QuadPkg && python3 tools/make_calib_template.py          # needs: matplotlib, trimesh

One A4 portrait page per side, true 1:1 scale (check the 100 mm bars after printing!):
  page 1  RIGHT legs (fr, rr) seen from the robot's RIGHT side  -> nose points RIGHT on the paper
  page 2  LEFT  legs (fl, rl) seen from the robot's LEFT side   -> nose points LEFT on the paper
Drawn: the leg in the REFERENCE pose (all servos at their calibrated centre) from the CAD meshes,
the hip axis, drive-servo axis, knee axis, foot ball, the plumb line, and the start (crouch) pose dashed.
Hold the paper against the leg with the HIP and DRIVE axis crosses on the two body shafts.
"""
import math
import os
import sys

import matplotlib
import numpy as np
import trimesh

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, ROOT)
from QuadPkg.description.robot_description import load_robot_xml  # noqa: E402
from QuadPkg.hardware.servo_map import start_pose_joints  # noqa: E402
from QuadPkg.kinematics.leg_kinematics import QuadKinematics  # noqa: E402
from QuadPkg.kinematics.linkage import REF_KNEE, REF_THIGH  # noqa: E402

PAGE_W, PAGE_H = 210.0, 297.0           # mm, A4 portrait
ORIGIN = (148.0, 252.0)                 # where the hip axis sits on the page (mm from bottom-left)
COLORS = {"thigh": "#f3c79a", "shin": "#a9c8ee", "crank": "#cccccc", "coupler": "#d6bde6",
          "bellcrank": "#b4e0c0", "conrod": "#f0b0b0"}


def leg_polys(kin, leg, phi_t, k):
    L = kin.legs[leg]
    rots = L.linkage.link_rotations(phi_t, k)
    out = []
    for part in ("bellcrank", "crank", "coupler", "conrod", "thigh", "shin"):
        mesh = trimesh.load(os.path.join(ROOT, "urdf", "meshes", "visual", f"{leg}_{part}.stl"))
        rot, o2 = rots[part]
        v = mesh.vertices
        c, sn = math.cos(rot), math.sin(rot)
        xz = v[:, [0, 2]] @ np.array([[c, sn], [-sn, c]]) + o2           # rotate ccw, rel. hip, metres
        tris = xz[mesh.faces] * 1000.0
        out.append((part, tris))
    return out


def draw_page(pdf, kin, leg, mirror, title):
    fig = plt.figure(figsize=(PAGE_W / 25.4, PAGE_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, PAGE_W)
    ax.set_ylim(0, PAGE_H)
    ax.set_aspect("equal")
    ax.axis("off")
    sx = -1.0 if mirror else 1.0
    ox, oy = ORIGIN if not mirror else (PAGE_W - ORIGIN[0], ORIGIN[1])

    def P(p):  # metres rel. hip (x fwd, z up) -> page mm
        return ox + sx * p[0] * 1000.0, oy + p[1] * 1000.0

    # 1) leg in the reference pose, from the meshes
    for part, tris in leg_polys(kin, leg, REF_THIGH, REF_KNEE):
        t = tris.copy()
        t[:, :, 0] = ox + sx * t[:, :, 0]
        t[:, :, 1] = oy + t[:, :, 1]
        ax.add_collection(PolyCollection(t, facecolors=COLORS[part], edgecolors="none", alpha=0.85, zorder=1))

    L = kin.legs[leg]
    pts = L.linkage.points(REF_THIGH, REF_KNEE)
    H, D, K, F = np.zeros(2), pts["D"], pts["K"], pts["F"]
    fr = L.geo.foot_radius

    def cross(p, label, size=6, dx=4, dy=4, inward=False):
        x, y = P(p)
        ax.plot([x - size, x + size], [y, y], "k-", lw=0.6, zorder=5)
        ax.plot([x, x], [y - size, y + size], "k-", lw=0.6, zorder=5)
        ax.add_patch(plt.Circle((x, y), 2.0, fill=False, lw=0.6, zorder=5))
        d = -sx if inward else sx
        ax.text(x + d * dx, y + dy, label, fontsize=7, ha="left" if d > 0 else "right", zorder=6)

    cross(H, "HIP axis (hip servo)")
    cross(D, "DRIVE servo axis", dy=-10, inward=True)
    cross(K, "knee", dx=4, dy=5)
    fx, fy = P(F)
    ax.add_patch(plt.Circle((fx, fy), fr * 1000, fill=False, lw=0.9, zorder=5))
    ax.plot([fx - 3, fx + 3], [fy, fy], "k-", lw=0.5)
    ax.plot([fx, fx], [fy - 3, fy + 3], "k-", lw=0.5)
    # plumb line + thigh/shin centre lines
    hx, hy = P(H)
    ax.plot([hx, hx], [hy + 15, fy - fr * 1000 - 6], "r--", lw=0.6, zorder=4)
    ax.text(hx + sx * 15, fy, "foot centre ON this line", color="r", fontsize=6.5,
            ha="left" if sx > 0 else "right", va="center")
    kx, ky = P(K)
    ax.plot([hx, kx, fx], [hy, ky, fy], "k-", lw=0.5, zorder=4)
    ax.text((hx + kx) / 2 - sx * 4, (hy + ky) / 2 + 3, "thigh 48°\nback", fontsize=6.5,
            ha="right" if sx > 0 else "left")
    ax.text(kx - sx * 6, ky - 3, "knee 96°", fontsize=6.5, ha="right" if sx > 0 else "left", va="top")
    ax.annotate("", xy=(hx - sx * 25, fy), xytext=(hx - sx * 25, hy),
                arrowprops=dict(arrowstyle="<->", lw=0.6))
    ax.text(hx - sx * 27, (hy + fy) / 2, f"{(H[1] - F[1]) * 1000:.1f} mm\nhip axis →\nfoot centre",
            fontsize=6.5, ha="right" if sx > 0 else "left", va="center", rotation=0)
    ground = fy - fr * 1000
    ax.plot([hx - 70, hx + 70], [ground, ground], color="0.4", lw=0.6)
    ax.text(hx + sx * 3, ground + 1.5, "floor (robot standing in the reference pose)", fontsize=6,
            color="0.4", ha="left" if sx > 0 else "right", va="bottom")

    # 2) start (crouch) pose, dashed centre lines
    q = start_pose_joints(kin, "sit")
    i = list(kin.legs).index(leg)
    phi_s, k_s = L.absolute(q[2 * i:2 * i + 2])
    sp = L.linkage.points(phi_s, k_s)
    sx_, sy_ = zip(*[P(p) for p in (H, sp["K"], sp["F"])])
    ax.plot(sx_, sy_, "b--", lw=0.8, zorder=4)
    ax.add_patch(plt.Circle(P(sp["F"]), fr * 1000, fill=False, ls="--", ec="b", lw=0.7, zorder=4))
    ax.text(*P(sp["F"] + np.array([0, -0.016])), f"START pose (crouch, dashed):\nthigh {-math.degrees(phi_s):.0f}° back,"
            f" knee {math.degrees(k_s):.0f}°", color="b", fontsize=6.5, ha="center", va="top")

    # 3) nose arrow, scale bars, title, instructions
    ax.annotate("", xy=(ox + sx * 52, oy + 22), xytext=(ox + sx * 22, oy + 22),
                arrowprops=dict(arrowstyle="->", lw=1.2))
    ax.text(ox + sx * 37, oy + 24.5, "NOSE (front)", ha="center", fontsize=8)
    x0 = 15 if not mirror else 95
    ax.plot([x0, x0 + 100], [27, 27], "k-", lw=1.2)
    for x in (x0, x0 + 100):
        ax.plot([x, x], [24, 30], "k-", lw=1.2)
    ax.text(x0 + 50, 30.5, "100 mm -- measure it! (print at 100 %, no 'fit to page')", ha="center", fontsize=7)
    vx = 203 if not mirror else 7
    ax.plot([vx, vx], [70, 170], "k-", lw=1.2)
    for y in (70, 170):
        ax.plot([vx - 3, vx + 3], [y, y], "k-", lw=1.2)
    ax.text(vx - 2 if not mirror else vx + 2, 120, "100 mm", rotation=90,
            ha="right" if not mirror else "left", va="center", fontsize=7)
    ax.text(PAGE_W / 2, PAGE_H - 8, title, ha="center", fontsize=11, weight="bold")
    ax.text(PAGE_W / 2, PAGE_H - 14,
            "REFERENCE pose = all servos at their CENTRE pulse (after calibration). Same for front and rear legs.",
            ha="center", fontsize=7.5)
    instr = ("1. Robot on a box, feet free.  2. Put the HIP and DRIVE crosses on the two shaft centres of the body.\n"
             "3. servo_tool center: mount horn/leg at the spline tooth that gets closest to the coloured leg.\n"
             "4. servo_tool calib: trim hip first (knee cross on the knee pin), then drive (foot ball in the circle).")
    ax.text(8, 8, instr, fontsize=6.6, va="bottom", family="monospace")
    pdf.savefig(fig)
    fig.savefig(os.path.join(ROOT, "docs", f"calibration_template_{'left' if mirror else 'right'}.svg"))
    plt.close(fig)


def main():
    kin = QuadKinematics(load_robot_xml(os.path.join(ROOT, "urdf", "quadruped_cad.urdf"), ""))
    out = os.path.join(ROOT, "docs", "calibration_template.pdf")
    with PdfPages(out) as pdf:
        draw_page(pdf, kin, "fr", False, "RIGHT legs (fr, rr) -- seen from the robot's RIGHT side")
        draw_page(pdf, kin, "fl", True, "LEFT legs (fl, rl) -- seen from the robot's LEFT side")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
