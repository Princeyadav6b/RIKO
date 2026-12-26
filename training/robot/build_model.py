"""humanoid_v3_mujoco.xml (CAD ke mass/inertia) + robot_params.yaml -> humanoid_v3.xml, humanoid_v3_scene.xml, humanoid_v3.urdf

CAD frame (X = left, -Y = aage) ko ROS/RL frame (x = aage, y = left) mein badalta hai.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from params import JOINTS, P

HERE = Path(__file__).resolve().parent
SRC = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "cad_mass_model.xml"
R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
BASE = np.array([0, 0.03, 0.87])          # naya pelvis origin: dono hip ke beech (CAD mein)
BYCAD = {j.cad: j for j in JOINTS}
ORDER = {j.cad: i for i, j in enumerate(JOINTS)}
f = lambda v: " ".join(f"{x:.6g}" for x in np.asarray(v, float).ravel())
vec = lambda s: np.array([float(x) for x in s.split()])


def link(cad):
    if cad == "pelvis": return "pelvis"
    if cad == "torso": return "torso_link"
    return BYCAD[cad].name.replace("_joint", "_link")


class Body:
    def __init__(self, el, parent=None):
        self.cad, self.kids = el.get("name"), []
        pos = vec(el.get("pos"))
        self.pos = R @ (pos - BASE if parent == "pelvis" else pos)
        i = el.find("inertial"); a = vec(i.get("fullinertia"))
        c = vec(i.get("pos")) - (BASE if self.cad == "pelvis" else 0)
        self.m, self.c = float(i.get("mass")), R @ c
        I = np.array([[a[0], a[3], a[4]], [a[3], a[1], a[5]], [a[4], a[5], a[2]]])
        self.I = R @ I @ R.T
        for k in el.findall("body"):
            b = Body(k, self.cad)
            if b.cad == "jaw": self.fuse(b)
            else: self.kids.append(b)
        # MJCF ka joint order = params.JOINTS ka order
        first = lambda b: min([ORDER[b.cad]] + [first(k) for k in b.kids])
        self.kids.sort(key=first)

    def fuse(self, b):
        c2 = b.pos + b.c; m = self.m + b.m; c = (self.m * self.c + b.m * c2) / m
        sh = lambda M, d: M * (d @ d * np.eye(3) - np.outer(d, d))
        self.I = self.I + sh(self.m, self.c - c) + b.I + sh(b.m, c2 - c); self.m, self.c = m, c


root = Body(ET.parse(SRC).getroot().find("worldbody").find("body"))

# takkar ke liye saade aakar: (type, size, centre) link frame mein, m. capsule: (radius, z1, z2)
COL = {
    "pelvis": ("box", (.067, .158, .045), (0, 0, .122)), "torso": ("box", (.108, .135, .185), (.004, 0, .192)),
    "head": ("capsule", (.085, .11, .20), (.003, 0)), "thigh": ("capsule", (.054, -.10, -.36), (0, 0)),
    "shin": ("capsule", (.054, -.04, -.32), (0, 0)), "foot": ("box", (.128, .047, .005), (.047, 0, -.075)),
    "uarm": ("capsule", (.040, -.13, -.25), (0, 0)), "farm": ("capsule", (.042, 0, -.20), (0, 0)),
    "hand": ("box", (.032, .022, .080), (.008, 0, -.095)),
}
IMU = R @ (np.array([0, .0704, .986]) - BASE)
MESH = {p.stem for p in (HERE / "meshes").glob("*.stl")}


def mj_body(b, ind=2):
    s = "  " * ind; n = link(b.cad); base = b.cad.split("_L")[0].split("_R")[0]
    x = f'{s}<body name="{n}" pos="{f(b.pos if b is not root else (0, 0, 0))}">\n'
    x += f'{s}  <inertial pos="{f(b.c)}" mass="{b.m:.6g}" fullinertia="{f([b.I[0,0], b.I[1,1], b.I[2,2], b.I[0,1], b.I[0,2], b.I[1,2]])}"/>\n'
    if b is root:
        x += f'{s}  <freejoint name="floating_base_joint"/>\n{s}  <site name="imu_in_pelvis" pos="{f(IMU)}" size="0.01"/>\n'
    else:
        j = BYCAD[b.cad]
        x += (f'{s}  <joint name="{j.name}" axis="{f(j.axis)}" range="{j.lo:.4f} {j.hi:.4f}" armature="{j.armature:.4g}" '
              f'damping="{j.damping:.4g}" frictionloss="{j.friction:.4g}" actuatorfrcrange="{-j.peak:.4g} {j.peak:.4g}"/>\n')
    if b.cad in MESH: x += f'{s}  <geom class="visual" mesh="{b.cad}"/>\n'
    if b.cad + "_dark" in MESH: x += f'{s}  <geom class="visual" mesh="{b.cad}_dark" rgba="0.05 0.052 0.058 1"/>\n'
    if b.cad == "head": x += "".join(f'{s}  <geom class="visual" type="capsule" size="0.0055" fromto="0.0971 {y} 0.1670 0.0971 {y} 0.1810" rgba="0.75 0.93 1 1"/>\n' for y in (.0185, -.0185))      # screen ki aankhein
    if base in COL:
        t, sz, c = COL[base]; g = n.replace("_link", "") + "_collision"
        if base == "foot": g = n.split("_")[0] + "_foot_collision"
        if t == "box": x += f'{s}  <geom name="{g}" class="collision" type="box" size="{f(sz)}" pos="{f(c)}"/>\n'
        else: x += f'{s}  <geom name="{g}" class="collision" type="capsule" size="{sz[0]}" fromto="{f((*c, sz[1], *c, sz[2]))}"/>\n'
    if base == "foot": x += f'{s}  <site name="{n.split("_")[0]}_foot" pos="0.047 0 -0.08" size="0.01"/>\n'
    if base == "hand": x += f'{s}  <site name="{n.split("_")[0]}_palm" pos="0.012 0 -0.115" size="0.01"/>\n'
    return x + "".join(mj_body(k, ind + 1) for k in b.kids) + f"{s}</body>\n"


assets = "".join(f'    <mesh name="{m}" file="{m}.stl"/>\n' for m in sorted(MESH))
excl = "".join(f'    <exclude body1="{a}" body2="{b}"/>\n' for s in ("left", "right") for a, b in (
    ("pelvis", f"{s}_hip_pitch_link"), (f"{s}_knee_link", f"{s}_ankle_roll_link"), (f"{s}_elbow_link", f"{s}_wrist_yaw_link")))
excl += '    <exclude body1="torso_link" body2="neck_pitch_link"/>\n'
MJ = f'''<!-- build_model.py se bana hai. Haath se na badlein, robot_params.yaml badlein. -->
<mujoco model="humanoid_v3">
  <compiler angle="radian" meshdir="meshes" autolimits="true" balanceinertia="true"/>
  <default>
    <default class="visual"><geom type="mesh" group="2" contype="0" conaffinity="0" density="0" rgba="0.90 0.90 0.89 1"/></default>
    <default class="collision"><geom group="3" condim="3" friction="0.8 0.005 0.0001" rgba="0.2 0.6 0.9 0.4"/></default>
    <site group="5" rgba="1 0 0 1"/>
  </default>
  <asset>
{assets}  </asset>
  <worldbody>
{mj_body(root)}  </worldbody>
  <contact>
{excl}  </contact>
  <sensor>
    <gyro name="imu_ang_vel" site="imu_in_pelvis"/>
    <velocimeter name="imu_lin_vel" site="imu_in_pelvis"/>
    <accelerometer name="imu_lin_acc" site="imu_in_pelvis"/>
    <framequat name="imu_quat" objtype="site" objname="imu_in_pelvis"/>
    <subtreeangmom name="root_angmom" body="pelvis"/>
  </sensor>
</mujoco>
'''
(HERE / "humanoid_v3.xml").write_text(MJ)

# scene = robot + farsh + motor model. <dcmotor> = motor ke andar ka PD + torque-speed had
act = "".join(f'    <dcmotor name="{j.name}" joint="{j.name}" input="pos" nominal="48 {j.stall:.5g} {j.noload * 48 / P["battery_v"]:.5g}" '
              f'saturation="{j.effort:g} 0 0" controller="{j.kp:g} 0 {j.kd:g} 0 0 {P["battery_v"]}"/>\n' for j in JOINTS)
import math
qk = {j.name: j.q0 for j in JOINTS}
hz = .395 * math.cos(qk["left_hip_pitch_joint"]) + .395 * math.cos(qk["left_hip_pitch_joint"] + qk["left_knee_joint"]) + .08
order = []
def walk(b):
    if b is not root: order.append(BYCAD[b.cad])
    for k in b.kids: walk(k)
walk(root)
(HERE / "humanoid_v3_scene.xml").write_text(f'''<!-- build_model.py se bana hai. Sim2sim aur viewer ke liye: robot + farsh + motor model. -->
<mujoco model="humanoid_v3_scene">
  <include file="humanoid_v3.xml"/>
  <option timestep="{P["sim_dt"]}" integrator="implicitfast" iterations="10" ls_iterations="20"/>
  <visual><headlight ambient="0.4 0.4 0.4" diffuse="0.5 0.5 0.5"/><global offwidth="1280" offheight="960" azimuth="130" elevation="-12"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.93 0.95 0.97" rgb2="0.75 0.80 0.86" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.86 0.87 0.88" rgb2="0.78 0.79 0.81" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="1 1" texuniform="true"/>
  </asset>
  <worldbody>
    <light pos="0 0 4" dir="0.3 0.3 -1" directional="true" castshadow="true"/>
    <geom name="floor" type="plane" size="0 0 0.05" material="grid" condim="3" friction="0.8 0.005 0.0001"/>
  </worldbody>
  <actuator>
{act}  </actuator>
  <keyframe><key name="home" qpos="0 0 {hz:.4f} 1 0 0 0 {f([j.q0 for j in order])}" ctrl="{f([j.q0 for j in JOINTS])}"/></keyframe>
</mujoco>
''')


# ---- URDF ----
def geom_urdf(base):
    t, s, c = COL[base]
    if t == "box": return [(f'<box size="{f([2 * v for v in s])}"/>', c)]
    r, a, b = s; return [(f'<cylinder radius="{r}" length="{abs(a - b):.4f}"/>', (*c, (a + b) / 2)), (f'<sphere radius="{r}"/>', (*c, a)), (f'<sphere radius="{r}"/>', (*c, b))]   # URDF 1.0 mein capsule nahi hota


def ur(b, parent=None):
    n = link(b.cad); base = b.cad.split("_L")[0].split("_R")[0]
    x = f'  <link name="{n}">\n    <inertial><origin xyz="{f(b.c)}"/><mass value="{b.m:.6g}"/><inertia ixx="{b.I[0,0]:.6g}" iyy="{b.I[1,1]:.6g}" izz="{b.I[2,2]:.6g}" ixy="{b.I[0,1]:.6g}" ixz="{b.I[0,2]:.6g}" iyz="{b.I[1,2]:.6g}"/></inertial>\n'
    for e, mat in ("", "grey"), ("_dark", "dark"):
        if b.cad + e in MESH: x += f'    <visual><geometry><mesh filename="MESHDIR/{b.cad}{e}.stl"/></geometry><material name="{mat}"/></visual>\n'
    for g, c in (geom_urdf(base) if base in COL else []): x += f'    <collision><origin xyz="{f(c)}"/><geometry>{g}</geometry></collision>\n'
    x += "  </link>\n"
    if parent:
        j = BYCAD[b.cad]
        x += (f'  <joint name="{j.name}" type="revolute"><origin xyz="{f(b.pos)}"/><parent link="{parent}"/><child link="{n}"/><axis xyz="{f(j.axis)}"/>'
              f'<limit lower="{j.lo:.4f}" upper="{j.hi:.4f}" effort="{j.peak:.4g}" velocity="{j.noload:.4g}"/><dynamics damping="{j.damping:.4g}" friction="{j.friction:.4g}"/></joint>\n')
    return x + "".join(ur(k, n) for k in b.kids)


fixed = f'  <link name="imu_link"/>\n  <joint name="imu_joint" type="fixed"><origin xyz="{f(IMU)}"/><parent link="pelvis"/><child link="imu_link"/></joint>\n'
cam = R @ np.array([0, -.062, 1.6775 - 1.438])             # sir ki depth camera (Gemini 335), gardan pitch ke joint se
fixed += f'  <link name="head_camera_link"/>\n  <joint name="head_camera_joint" type="fixed"><origin xyz="{f(cam)}"/><parent link="neck_pitch_link"/><child link="head_camera_link"/></joint>\n'
U = f'<?xml version="1.0"?>\n<!-- build_model.py se bana hai -->\n<robot name="humanoid_v3">\n  <material name="grey"><color rgba="0.90 0.90 0.89 1"/></material>\n  <material name="dark"><color rgba="0.05 0.052 0.058 1"/></material>\n{ur(root)}{fixed}</robot>\n'
(HERE / "humanoid_v3.urdf").write_text(U.replace("MESHDIR", "meshes"))
ros = HERE.parent / "ros2_ws/src/humanoid_v3_description/urdf"
if ros.exists(): (ros / "humanoid_v3.urdf").write_text(U.replace("MESHDIR", "package://humanoid_v3_description/meshes"))
print("bana:", "humanoid_v3.xml", "humanoid_v3_scene.xml", "humanoid_v3.urdf", "| khade hone par pelvis z =", round(hz, 4))
