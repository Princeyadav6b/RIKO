"""robot_params.yaml padh kar joint list banata hai (dono taraf ke joints, sahi sign ke saath)."""
from dataclasses import dataclass
from pathlib import Path
import yaml

HERE = Path(__file__).resolve().parent
P = yaml.safe_load((HERE / "robot_params.yaml").read_text())
GEAR_AXIS = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}


@dataclass
class Joint:
    name: str          # left_knee_joint
    cad: str           # shin_L
    motor: str
    gear: float        # motor speed / joint speed (takhna: linkage ka J)
    n_motors: int
    axis: tuple
    lo: float
    hi: float
    effort: float      # training ki torque had, joint par
    peak: float        # motor + gear jitna de sakte hain, joint par
    cont: float        # lagataar, joint par
    noload: float      # rad/s, joint par, battery_v par
    corner: float      # rad/s, yahan tak peak torque milta hai
    vel_fb_max: float  # rad/s, feedback frame isse upar nahi dikhata
    kp: float
    kd: float
    armature: float
    damping: float
    friction: float
    q0: float
    policy: bool

    @property
    def stall(self):
        """Seedhi torque-speed line ka zero-speed torque: line (corner, peak) aur (noload, 0) se jaati hai."""
        return self.peak / (1 - self.corner / self.noload)


def _make(name, d, side):
    m = P["motors"][d["motor"]]
    v = P["battery_v"] / 48.0
    n, eff = 1, 1.0
    if d["gear"] == "ankle":
        g, n = (P["ankle"]["Jp"] if "pitch" in name else P["ankle"]["Jr"]), 2
    else:
        g = float(d["gear"])
        eff = P["gear_eff"] if g > 1 else 1.0
    s = -1 if (side == "right" and d.get("mirror")) else 1
    lo, hi = d["range"] if s > 0 else (-d["range"][1], -d["range"][0])
    cad = d["cad"] + ({"left": "_L", "right": "_R"}[side] if side else "")
    return Joint(
        name=(f"{side}_" if side else "") + name + "_joint", cad=cad, motor=d["motor"], gear=g, n_motors=n,
        axis=GEAR_AXIS[d["axis"]], lo=lo, hi=hi, effort=d["effort"], peak=m["peak"] * g * n * eff,
        cont=m["cont"] * g * n * eff, noload=m["noload"] * v / g, corner=m["corner"] * v / g, vel_fb_max=m["vel_range"] / g,
        kp=d["kp"], kd=d["kd"], armature=m["armature"] * g * g * n, damping=m["damping"] * g * g * n,
        friction=m["friction"] * g * n, q0=s * d["q0"], policy=d["policy"])


LEG = ["hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll"]
ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
# Yehi order MJCF, policy aur ROS 2 mein hai
JOINTS = ([_make(n, P["joints"][n], s) for s in ("left", "right") for n in LEG]
          + [_make(n, P["centre_joints"][n], "") for n in ("waist_yaw", "neck_yaw", "neck_pitch")]
          + [_make(n, P["joints"][n], s) for s in ("left", "right") for n in ARM])
BY_NAME = {j.name: j for j in JOINTS}
POLICY_JOINTS = [j.name for j in JOINTS if j.policy]
HELD_JOINTS = [j.name for j in JOINTS if not j.policy]
ACTION_SCALE = P["action_scale"]

if __name__ == "__main__":
    print(f"{'joint':28}{'motor':6}{'gear':>5}{'peak':>7}{'cont':>6}{'train':>6}{'noload':>8}{'corner':>7}{'kp':>5}{'kd':>5}{'armat':>7}  policy")
    for j in JOINTS:
        if not j.name.startswith("right"):
            print(f"{j.name:28}{j.motor:6}{j.gear:5.2f}{j.peak:7.0f}{j.cont:6.0f}{j.effort:6.0f}{j.noload:8.1f}{j.corner:7.1f}{j.kp:5.0f}{j.kd:5.1f}{j.armature:7.3f}  {j.policy}")
    print(len(JOINTS), "joints,", len(POLICY_JOINTS), "policy ke,", len(HELD_JOINTS), "PD se roke hue")
