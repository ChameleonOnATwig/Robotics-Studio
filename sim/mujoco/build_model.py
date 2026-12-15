"""Build the MuJoCo model of DigiRunner (BMO Junior): writes digirunner.xml (and _battery.xml).

    ~/.venvs/mujoco/bin/python build_model.py

Source: digirunner.urdf, the PyBullet model from the robot-simulation assignment (geometry from
the STEP files, 1.2 kg measured). It has the hip "yaw" servo as what it physically is: a roll
about the forward axis. MuJoCo converts the URDF; this script then adds what a URDF can't hold:
a floating base, floor, LX-16A position servos, an IMU, and the battery as its own body so the
two cases on the real robot can be compared:
    digirunner.xml          battery OFF the robot (as on 2026-12-14, powered by a lead)
    digirunner_battery.xml  battery on the back
Frames: X forward, Y left, Z up. Units: m, kg, rad, N*m.
"""
import functools
import pathlib
import xml.etree.ElementTree as ET

import mujoco

HERE = pathlib.Path(__file__).resolve().parent

# --- numbers to check against the real robot (weigh the battery!) ---
BATTERY_MASS = 0.15                 # kg, 3S LiPo (estimate: weigh it)
BATTERY_POS = (-0.035, 0.0, 0.07)   # m in base_link: on the back of the body
BATTERY_SIZE = (0.025, 0.07, 0.035) # m, half sizes of the box (approx. pack)
BASE_MASS_WITH_BATTERY = 0.742      # kg, base_link in the URDF (includes the battery)
SERVO_TORQUE = 1.5                  # N*m, LX-16A stall ~17 kg*cm at 7.4 V; more at 11 V, keep conservative
SERVO_KP, SERVO_KV = 8.0, 0.15      # position servo stiffness (N*m/rad) and damping (N*m*s/rad)
FLOOR_FRICTION = "0.9 0.005 0.0001" # sliding, torsional, rolling
# Calibration: fitted to the real robot's tests (2026-12-14) by calibrate.py; see README for how
# well it matches. The STEP-based masses put the centre of mass too far forward.
CAL = {
    "com_x": -0.0575,     # m, base_link centre of mass moved back from the STEP estimate
    "com_z": -0.02,       # m, ... and down
    "sole_radius": None,  # flat sole (domed soles, radius 4-14 cm, could not stand)
    "kp": 2.0,            # N*m/rad, soft: the real servos give under load
    "friction": 0.35,     # foot-floor sliding friction (smooth floor: the robot shuffles)
}
SOLE_HALF_WIDTH = 0.03    # m, the sole is a 60 mm round pad
SOLE_BOTTOM_Z = -0.0968   # m, lowest point of the sole in the calf frame


@functools.lru_cache(maxsize=1)
def convert_urdf_text():
    """URDF -> MJCF text with MuJoCo's own importer (visual meshes kept, no collisions)."""
    src = (HERE / "digirunner.urdf").read_text()
    head = '<robot name="bmo_junior">'
    assert head in src, "unexpected URDF header"
    src = src.replace(head, head + f'\n  <mujoco><compiler meshdir="{HERE / "meshes"}" discardvisual="false" '
                      'balanceinertia="true" fusestatic="false"/></mujoco>', 1)
    src = src.replace('filename="meshes/', 'filename="')
    tmp = HERE / ".convert_tmp.urdf"
    tmp.write_text(src)
    try:
        m = mujoco.MjModel.from_xml_path(str(tmp))
        out = HERE / ".convert_tmp.xml"
        mujoco.mj_saveLastXML(str(out), m)
        text = out.read_text()
        out.unlink()
    finally:
        tmp.unlink()
    return text


def make_xml(battery_on, cal=None):
    """The MJCF text for one variant. cal: calibration values (default CAL)."""
    cal = {**CAL, **(cal or {})}
    root = ET.fromstring(convert_urdf_text())
    root.set("model", "digirunner" + ("_battery" if battery_on else ""))
    comp = root.find("compiler")
    comp.set("meshdir", "meshes")
    for mesh in root.iter("mesh"):                       # relative mesh paths, so the repo moves freely
        mesh.set("file", pathlib.Path(mesh.get("file")).name)

    ET.SubElement(root, "option", timestep="0.002", integrator="implicitfast")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="1280", offheight="720")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", width="512", height="512",
                  rgb1="0.82 0.84 0.86", rgb2="0.72 0.74 0.76")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8", reflectance="0.05")

    world = root.find("worldbody")
    ET.SubElement(world, "light", pos="0 0 2", dir="0 0 -1", diffuse="0.8 0.8 0.8")
    floor = ET.Element("geom", name="floor", type="plane", size="3 3 0.05", material="grid",
                       friction=FLOOR_FRICTION, condim="4")
    world.insert(0, floor)

    base = world.find("body[@name='base_link']")
    base.set("pos", "0 0 0.30")
    base.insert(0, ET.Element("freejoint", name="root"))
    inertial = base.find("inertial")
    # base_link without the battery: remove its mass and shift the centre of mass forward
    m0 = BASE_MASS_WITH_BATTERY
    c0 = [float(v) for v in inertial.get("pos").split()]
    mb = BATTERY_MASS
    m1 = m0 - mb
    c1 = [(m0 * c0[k] - mb * BATTERY_POS[k]) / m1 for k in range(3)]
    c1[0] += cal["com_x"]
    c1[2] += cal["com_z"]
    inertial.set("mass", f"{m1:.4f}")
    inertial.set("pos", " ".join(f"{v:.4f}" for v in c1))
    if battery_on:
        b = ET.SubElement(base, "body", name="battery", pos=" ".join(map(str, BATTERY_POS)))
        ET.SubElement(b, "geom", name="battery", type="box", size=" ".join(map(str, BATTERY_SIZE)),
                      mass=str(BATTERY_MASS), rgba="0.9 0.6 0.1 1", contype="0", conaffinity="0", group="1")
    ET.SubElement(base, "site", name="imu", pos="0 0 0.06", size="0.008", rgba="1 0 0 1")

    if cal["sole_radius"]:                               # rounded sole: a dome under each calf
        a = SOLE_HALF_WIDTH
        c = a * a / cal["sole_radius"]                   # ellipsoid whose bottom curvature radius is sole_radius
        for body in root.iter("body"):
            for geom in list(body.findall("geom")):
                if geom.get("mesh") == "foot_collision" and geom.get("contype") != "0":
                    body.remove(geom)
                    body.append(ET.Element("geom", name=body.get("name").replace("_calf_link", "_sole_contact"),
                                           type="ellipsoid", size=f"{a} {a} {c:.5f}",
                                           pos=f"0 0 {SOLE_BOTTOM_Z + c:.5f}", rgba="0.2 0.2 0.2 0.4", mass="0"))
    friction = f"{cal['friction']} 0.005 0.0001"            # sliding, torsional, rolling
    floor.set("friction", friction)
    for geom in root.iter("geom"):                       # contact: the soles on the floor
        if geom.get("contype") != "0" and geom.get("name") != "floor":
            geom.set("friction", friction)
            geom.set("condim", "4")

    act = ET.SubElement(root, "actuator")
    for j in root.iter("joint"):
        name = j.get("name")
        ET.SubElement(act, "position", name=name, joint=name, kp=str(cal["kp"]), kv=str(SERVO_KV),
                      forcerange=f"{-SERVO_TORQUE} {SERVO_TORQUE}", ctrlrange=j.get("range"), ctrllimited="true")

    sens = ET.SubElement(root, "sensor")
    ET.SubElement(sens, "framequat", name="body_quat", objtype="site", objname="imu")
    ET.SubElement(sens, "gyro", name="gyro", site="imu")
    ET.SubElement(sens, "accelerometer", name="accel", site="imu")

    ET.indent(root)
    return ("<!-- Generated by build_model.py from digirunner.urdf. Edit build_model.py, not this file. -->\n"
            + ET.tostring(root, encoding="unicode") + "\n")


def load(battery_on, cal=None):
    """Compile a variant in memory (used by calibrate.py), with the meshes from meshes/."""
    xml = make_xml(battery_on, cal)
    assets = {f.name: f.read_bytes() for f in (HERE / "meshes").glob("*.stl")}
    return mujoco.MjModel.from_xml_string(xml, assets)


def build(battery_on):
    name = "digirunner_battery.xml" if battery_on else "digirunner.xml"
    path = HERE / name
    path.write_text(make_xml(battery_on))
    m = mujoco.MjModel.from_xml_path(str(path))         # check it compiles
    print(f"{name}: {m.nbody} bodies, {m.njnt} joints, {m.nu} servos, mass {sum(m.body_mass):.3f} kg")


if __name__ == "__main__":
    build(battery_on=False)
    build(battery_on=True)
