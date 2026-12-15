"""Build the MuJoCo model of DigiRunner (BMO Junior): writes digirunner.xml (and _battery.xml).

    ~/.venvs/mujoco/bin/python build_model.py

Source: digirunner.urdf, the PyBullet model from the robot-simulation assignment (geometry from
the STEP files, 1.2 kg measured). It has the hip "yaw" servo as what it physically is: a roll
about the forward axis. MuJoCo converts the URDF; this script then adds what a URDF can't hold:
a floating base, floor, HTD-35H position servos, an IMU, and the battery as its own body so the
two cases on the real robot can be compared:
    digirunner.xml          battery OFF the robot (as on 2026-12-14, powered by a lead)
    digirunner_battery.xml  battery on the back
Frames: X forward, Y left, Z up. Units: m, kg, rad, N*m.
"""
import functools
import os
import pathlib
import xml.etree.ElementTree as ET

import mujoco

HERE = pathlib.Path(__file__).resolve().parent

# --- numbers to check against the real robot (weigh the battery!) ---
BATTERY_MASS = 0.15                 # kg, the big Ovonic 3S 2200 mAh (listed at 138-168 g)
# Also on the robot (part of base_link's mass): Raspberry Pi 4B (~46 g), Hosyond 5" touchscreen
# (~120 g), Ovonic 3S 650 mAh (54-59 g), BusLinker, buck converter, GY-521 IMU, and the two hip
# yaw servos (HTD-35H, 64 g each).
BATTERY_POS = (-0.035, 0.0, 0.07)   # m in base_link: on the back of the body
BATTERY_SIZE = (0.025, 0.07, 0.035) # m, half sizes of the box (approx. pack)
# Mass properties from the SolidWorks CAD (Max's URDF on feature/12-urdf-rviz), moved into this
# model's frames (each centre of mass measured from the same joint as in the CAD). The CAD adds up
# to 1.29 kg; the robot weighed 1.2 kg with the batteries, so base_link takes the difference.
TOTAL_MASS = 1.20                   # kg, measured, battery on the back
CAD_LEG = {                         # kg, centre of mass (m) in this model's link frame
    "hip_roll_link": (0.0570, (0.0144, 0.0, -0.0383)),
    "thigh_link": (0.0703, (0.0, 0.0, -0.0662)),
    "calf_link": (0.1485, (0.0, 0.0, -0.0633)),   # calf + foot + knee servo: twice the old estimate
}
CAD_BASE_COM = (-0.0344, 0.0017, 0.0505)  # m: 3.4 cm behind the hip pitch axis, 10.2 cm above it
BASE_MASS_WITH_BATTERY = TOTAL_MASS - 2 * sum(mass for mass, _ in CAD_LEG.values())
SERVO_TORQUE = 3.4                  # N*m, Hiwonder HTD-35H: 35 kg*cm at 11.1 V, 64 g, 0.18 s/60 deg
SERVO_KP, SERVO_KV = 8.0, 0.15      # position servo stiffness (N*m/rad) and damping (N*m*s/rad)
FLOOR_FRICTION = "0.9 0.005 0.0001" # sliding, torsional, rolling
# Calibration: small corrections on top of the CAD, fitted to the real robot's tests (2026-12-14)
# by calibrate.py; see README for how well it matches.
CAL = {
    "com_x": -0.04,       # m, base_link centre of mass correction (+ forward) on top of the CAD
    "com_z": -0.02,       # m, ... (+ up). Together: 7.4 cm behind the hip pitch axis, 8.2 cm above
    "sole_radius": None,  # flat sole (domed soles, radius 4-14 cm, could not stand)
    "sole_inward": 0.0,   # m: if > 0, a flat sole that reaches this much further in under the body (design test)
    "ankle": False,       # design test: a sideways (roll) ankle servo in each foot
    "kp": 3.0,            # N*m/rad, soft: the real servos give under load
    "friction": 0.35,     # foot-floor sliding friction (smooth floor: the robot shuffles)
}
SOLE_HALF_WIDTH = 0.03    # m, the sole is a 60 mm round pad
SOLE_BOTTOM_Z = -0.0968   # m, lowest point of the sole in the calf frame
ANKLE_HEIGHT = 0.03       # m, design test: ankle axis above the sole
ANKLE_SERVO_MASS = 0.064  # kg, one more HTD-35H per foot
FOOT_MASS = 0.03          # kg, sole part below the ankle


@functools.lru_cache(maxsize=1)
def convert_urdf_text():
    """URDF -> MJCF text with MuJoCo's own importer (visual meshes kept, no collisions)."""
    src = (HERE / "digirunner.urdf").read_text()
    head = '<robot name="bmo_junior">'
    assert head in src, "unexpected URDF header"
    src = src.replace(head, head + f'\n  <mujoco><compiler meshdir="{HERE / "meshes"}" discardvisual="false" '
                      'balanceinertia="true" fusestatic="false"/></mujoco>', 1)
    src = src.replace('filename="meshes/', 'filename="')
    tmp = HERE / f".convert_tmp_{os.getpid()}.urdf"      # one per process: calibrate.py runs in parallel
    tmp.write_text(src)
    try:
        m = mujoco.MjModel.from_xml_path(str(tmp))
        out = HERE / f".convert_tmp_{os.getpid()}.xml"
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
    for body in root.iter("body"):                       # CAD leg masses and centres of mass
        for part, (mass, com) in CAD_LEG.items():
            if body.get("name", "").endswith(part):
                inr = body.find("inertial")
                scale = mass / float(inr.get("mass"))
                inr.set("mass", f"{mass:.4f}")
                inr.set("pos", " ".join(f"{v:.4f}" for v in com))
                if inr.get("diaginertia"):
                    inr.set("diaginertia", " ".join(f"{float(v) * scale:.4e}" for v in inr.get("diaginertia").split()))
    inertial = base.find("inertial")
    # base_link without the battery: remove its mass and shift the centre of mass forward
    m0 = BASE_MASS_WITH_BATTERY
    scale = m0 / float(inertial.get("mass"))
    if inertial.get("diaginertia"):
        inertial.set("diaginertia", " ".join(f"{float(v) * scale:.4e}" for v in inertial.get("diaginertia").split()))
    c0 = list(CAD_BASE_COM)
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
    if cal.get("sole_inward"):                           # design test: soles extended inward, under the body
        e = cal["sole_inward"]
        for body in root.iter("body"):
            name = body.get("name", "")
            if not name.endswith("_calf_link"):
                continue
            for geom in list(body.findall("geom")):
                if geom.get("mesh") == "foot_collision" and geom.get("contype") != "0":
                    body.remove(geom)
            inward = -1 if name.startswith("left") else 1          # left foot: inward is -y
            body.append(ET.Element("geom", name=name.replace("_calf_link", "_sole_wide"), type="box",
                                   size=f"{SOLE_HALF_WIDTH} {SOLE_HALF_WIDTH + e / 2:.4f} 0.004",
                                   pos=f"0 {inward * e / 2:.4f} {SOLE_BOTTOM_Z + 0.004:.4f}",
                                   rgba="0.2 0.6 0.9 0.5", mass="0"))
    for geom in root.iter("geom"):                       # contact: the soles on the floor
        if geom.get("contype") != "0" and geom.get("name") != "floor":
            geom.set("friction", friction)
            geom.set("condim", "4")

    for j in root.iter("joint"):                          # the URDF's 1.5 N*m effort would cap the servos
        if j.get("actuatorfrcrange"):
            j.set("actuatorfrcrange", f"{-SERVO_TORQUE} {SERVO_TORQUE}")
    if cal.get("ankle"):                                 # design test: roll ankle between calf and sole
        for body in list(root.iter("body")):
            name = body.get("name", "")
            if not name.endswith("_calf_link"):
                continue
            side = name.split("_")[0]
            za = SOLE_BOTTOM_Z + ANKLE_HEIGHT
            foot = ET.SubElement(body, "body", name=f"{side}_foot", pos=f"0 0 {za:.4f}")
            ET.SubElement(foot, "inertial", pos="0 0 -0.02", mass=f"{ANKLE_SERVO_MASS + FOOT_MASS:.3f}",
                          diaginertia="4e-5 4e-5 4e-5")
            ET.SubElement(foot, "joint", name=f"{side}_ankle_roll", axis="1 0 0", range="-0.6 0.6",
                          damping="0.02", frictionloss="0.01", actuatorfrcrange=f"{-SERVO_TORQUE} {SERVO_TORQUE}")
            for geom in list(body.findall("geom")):       # the sole moves into the foot
                if geom.get("contype") != "0" and (geom.get("mesh") == "foot_collision" or "_sole" in geom.get("name", "")):
                    body.remove(geom)
                    pos = [float(v) for v in geom.get("pos", "0 0 0").split()]
                    pos[2] -= za
                    geom.set("pos", " ".join(f"{v:.5f}" for v in pos))
                    foot.append(geom)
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
