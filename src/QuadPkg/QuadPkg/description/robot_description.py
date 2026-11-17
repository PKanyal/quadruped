"""
robot_description.py -- ONE place that builds "the robot as it really is":

    CAD URDF (body + legs + knee linkage)  +  config/payload.yaml (battery, Jetson, ...)

Two robot files live in urdf/:
    quadruped_cad.urdf  the real machine incl. the knee linkage (closed loops written as
                        <!-- LOOP --> comments). The controller and the hardware bridge use this.
    quadruped_sim.urdf  generated serial copy for Isaac Sim / RViz (`ros2 run QuadPkg make_sim_urdf`).

Every node calls `load_robot_xml()` and gets the same answer, so the controller,
the hardware bridge and the Isaac export can never disagree about the robot.

Each payload item becomes a small link rigidly attached to base_link with a
fixed joint. A fixed joint adds mass but no motion -- exactly like a battery
held by velcro.
"""
import os
import xml.etree.ElementTree as ET

import yaml


CAD_URDF = "quadruped_cad.urdf"
SIM_URDF = "quadruped_sim.urdf"


def share_dir():
    """Installed package share dir, or the source tree when running without ROS (tests, tools)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("QuadPkg")
    except Exception:  # noqa: BLE001  -- no ROS / package not installed
        return os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))


def config_path(name):
    """config/<name>: the SOURCE file (<ws>/src/QuadPkg/config/<name>) if it can be found, else the
    installed copy. So edits / servo_tool saves take effect WITHOUT rebuilding."""
    share = share_dir()
    cands = [os.path.join(share, "config", name)]
    parts = os.path.normpath(share).split(os.sep)
    ws = None
    if parts[-4:] == ["install", "QuadPkg", "share", "QuadPkg"]:      # <ws>/install/QuadPkg/share/QuadPkg
        ws = parts[:-4]
    elif parts[-3:] == ["install", "share", "QuadPkg"]:               # colcon --merge-install
        ws = parts[:-3]
    if ws is not None:
        cands.insert(0, os.path.join(os.sep.join(ws) or os.sep, "src", "QuadPkg", "config", name))
    for c in cands:
        if os.path.exists(c):
            return c
    return cands[-1]


def default_paths(sim=False):
    """(urdf, payload) inside the installed package share dir."""
    share = share_dir()
    return (os.path.join(share, "urdf", SIM_URDF if sim else CAD_URDF),
            config_path("payload.yaml"))


def _parse_keep_comments(path):
    """The CAD URDF's <!-- LOOP --> comments ARE data (the knee linkage); plain ET.parse drops them."""
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    return ET.parse(path, parser=parser)


def load_payload(payload_path):
    """Read payload.yaml -> list of dicts (only the enabled items)."""
    if not payload_path:
        return []
    with open(payload_path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    items = []
    for it in data.get("payload") or []:
        if not it.get("enabled", True):
            continue
        name = str(it["name"])
        mass = float(it["mass"])
        xyz = [float(v) for v in it.get("xyz", [0.0, 0.0, 0.0])]
        size = [float(v) for v in it.get("size", [0.05, 0.05, 0.05])]
        if mass <= 0.0 or len(xyz) != 3 or len(size) != 3:
            raise ValueError(f"payload item '{name}': need mass > 0, xyz[3], size[3]")
        items.append({"name": name, "mass": mass, "xyz": xyz, "size": size})
    return items


def box_inertia(mass, size):
    """Solid box: Ixx = m/12 (y^2 + z^2), etc."""
    x, y, z = size
    return (mass / 12.0 * (y * y + z * z),
            mass / 12.0 * (x * x + z * z),
            mass / 12.0 * (x * x + y * y))


def _fmt(v):
    return " ".join(f"{float(a):.6g}" for a in v)


def add_payload(root, items, parent="base_link"):
    """Append payload links + fixed joints to a parsed URDF <robot> element."""
    for it in items:
        link_name = f"payload_{it['name']}"
        link = ET.SubElement(root, "link", name=link_name)
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(inertial, "mass", value=f"{it['mass']:.6g}")
        ixx, iyy, izz = box_inertia(it["mass"], it["size"])
        ET.SubElement(inertial, "inertia", ixx=f"{ixx:.6g}", ixy="0", ixz="0",
                      iyy=f"{iyy:.6g}", iyz="0", izz=f"{izz:.6g}")
        visual = ET.SubElement(link, "visual")
        ET.SubElement(visual, "origin", xyz="0 0 0", rpy="0 0 0")
        geom = ET.SubElement(visual, "geometry")
        ET.SubElement(geom, "box", size=_fmt(it["size"]))
        mat = ET.SubElement(visual, "material", name=f"{link_name}_grey")
        ET.SubElement(mat, "color", rgba="0.3 0.3 0.3 1")
        # no <collision>: the payload lives INSIDE the body shell

        joint = ET.SubElement(root, "joint", name=f"{link_name}_fixed", type="fixed")
        ET.SubElement(joint, "origin", xyz=_fmt(it["xyz"]), rpy="0 0 0")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=link_name)
    return root


def load_robot_xml(urdf_path=None, payload_path=None, absolute_meshes=False, sim=False):
    """URDF text with the payload merged in.

    urdf_path / payload_path = None -> use the installed package files (CAD URDF, or sim=True).
    payload_path = ""                -> no payload (bare robot).
    absolute_meshes=True             -> mesh paths become absolute (for Isaac export).
    """
    if urdf_path is None or payload_path is None:
        d_urdf, d_payload = default_paths(sim)
        urdf_path = urdf_path if urdf_path is not None else d_urdf
        payload_path = payload_path if payload_path is not None else d_payload
    tree = _parse_keep_comments(urdf_path)
    root = tree.getroot()
    add_payload(root, load_payload(payload_path))
    if absolute_meshes:
        base = os.path.dirname(os.path.abspath(urdf_path))
        for mesh in root.iter("mesh"):
            fn = mesh.get("filename", "")
            if fn and "://" not in fn and not os.path.isabs(fn):
                mesh.set("filename", os.path.normpath(os.path.join(base, fn)))
    if hasattr(ET, "indent"):          # Python >= 3.9 only; just cosmetic
        ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")


def mass_report(kin):
    """Short text: total mass and COM at the zero (= standing reference) pose."""
    com, total = kin.center_of_mass({})
    mm = com * 1000.0
    return f"total mass {total:.3f} kg, COM at zero pose = ({mm[0]:+.1f}, {mm[1]:+.1f}, {mm[2]:+.1f}) mm"
