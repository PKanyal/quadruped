"""Tiny generic URDF forward kinematics (serial chains, rpy + axis), used by the tests only."""
import math
import xml.etree.ElementTree as ET

import numpy as np


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _axis_angle(axis, a):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


class Urdf:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.j, self.by_child, self.inertial = {}, {}, {}
        for j in root.findall("joint"):
            o = j.find("origin")
            ax = j.find("axis")
            self.j[j.get("name")] = dict(
                type=j.get("type"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                xyz=np.array([float(v) for v in o.get("xyz").split()]),
                R=_rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()]),
                axis=[float(v) for v in ax.get("xyz").split()] if ax is not None else [1, 0, 0])
            self.by_child[j.find("child").get("link")] = j.get("name")
        for l in root.findall("link"):
            i = l.find("inertial")
            if i is not None:
                o = i.find("origin")
                self.inertial[l.get("name")] = (float(i.find("mass").get("value")),
                                                 np.array([float(v) for v in o.get("xyz").split()]))

    def pose(self, link, q):
        chain = []
        while link in self.by_child:
            chain.append(self.by_child[link])
            link = self.j[chain[-1]]["parent"]
        R, p = np.eye(3), np.zeros(3)
        for name in reversed(chain):
            j = self.j[name]
            p = p + R @ j["xyz"]
            R = R @ j["R"]
            if j["type"] == "revolute":
                R = R @ _axis_angle(j["axis"], q.get(name, 0.0))
        return R, p

    def com(self, q):
        tot, w = 0.0, np.zeros(3)
        for link, (m, c) in self.inertial.items():
            R, p = self.pose(link, q)
            w += m * (p + R @ c)
            tot += m
        return w / tot, tot
