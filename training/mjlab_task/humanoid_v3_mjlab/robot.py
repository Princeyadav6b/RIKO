"""Robot: humanoid_v3_training/robot/humanoid_v3.xml + har joint ka motor model (torque-speed had, armature, ragad, deri)."""
import os
import sys
from pathlib import Path
import mujoco

ROBOT = Path(os.environ.get("HUMANOID_ROBOT_DIR", Path(__file__).resolve().parents[2] / "robot"))
sys.path.insert(0, str(ROBOT))
import contract as C  # noqa: E402
import rewards as RW  # noqa: E402
from params import JOINTS, P  # noqa: E402
from mjlab.actuator import BuiltinDcMotorActuatorCfg, DcMotorDatasheetParams  # noqa: E402
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg  # noqa: E402


def _group():
    """baayan/daayan ek jaise motor ek hi group mein"""
    g = {}
    for j in JOINTS: g.setdefault((j.stall, j.noload, j.kp, j.kd, j.effort, j.armature, j.damping, j.friction), []).append(j.name)
    return g


def robot_cfg():
    v = P["battery_v"]
    acts = tuple(BuiltinDcMotorActuatorCfg(
        target_names_expr=tuple(n), motor_params=DcMotorDatasheetParams(48., st, nl * 48 / v), stiffness=kp, damping=kd, voltage_limit=v, effort_limit=ef,
        armature=ar, viscous_damping=da, frictionloss=fr, delay_min_lag=0, delay_max_lag=3, delay_update_period=2000)
        for (st, nl, kp, kd, ef, ar, da, fr), n in _group().items())
    z = float(mujoco.MjModel.from_xml_path(str(ROBOT / "humanoid_v3_scene.xml")).key_qpos[0, 2])
    return EntityCfg(spec_fn=lambda: mujoco.MjSpec.from_file(str(ROBOT / "humanoid_v3.xml")), sort_actuators=True,
                     init_state=EntityCfg.InitialStateCfg(pos=(0, 0, z), joint_pos={j.name: j.q0 for j in JOINTS}, joint_vel={".*": 0.}),
                     articulation=EntityArticulationInfoCfg(actuators=acts, soft_joint_pos_limit_factor=.95))
