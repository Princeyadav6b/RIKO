"""Robot: robot/humanoid_v3.xml -> USD (pehli baar khud ban jaata hai) + motor model."""
import os
import sys
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotor, DCMotorCfg, DelayedPDActuator, DelayedPDActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.utils import configclass

ROBOT = Path(os.environ.get("HUMANOID_ROBOT_DIR", Path(__file__).resolve().parents[2] / "robot"))
sys.path.insert(0, str(ROBOT))
import contract as C  # noqa: E402
import rewards as RW  # noqa: E402
from params import JOINTS  # noqa: E402

Z0 = 0.8454                                      # pelvis ki oonchai, home pose


class DelayedDCMotor(DelayedPDActuator, DCMotor):
    """motor ki torque-speed line (DCMotor) + command ki deri (DelayedPD). dono ek saath, jaisa asli RobStride hai"""


@configclass
class DelayedDCMotorCfg(DelayedPDActuatorCfg, DCMotorCfg):
    class_type: type = DelayedDCMotor


def _group():
    g = {}
    for j in JOINTS: g.setdefault((j.stall, j.noload, j.kp, j.kd, j.effort, j.armature, j.damping, j.friction), []).append(j)
    return g


def robot_cfg(prim_path="{ENV_REGEX_NS}/Robot"):
    acts = {}
    for (st, nl, kp, kd, ef, ar, da, fr), js in _group().items():
        acts[js[0].name.replace("left_", "").replace("_joint", "")] = DelayedDCMotorCfg(
            joint_names_expr=[j.name for j in js], actuator_effort_limit=ef, joint_effort_limit=js[0].peak, saturation_effort=st, actuator_velocity_limit=nl, joint_velocity_limit=100.,
            stiffness=kp, damping=kd, armature=ar, friction=fr, viscous_friction=da, min_delay=0, max_delay=3)
    return ArticulationCfg(
        prim_path=prim_path, soft_joint_pos_limit_factor=.95, actuators=acts,
        spawn=sim_utils.MjcfFileCfg(asset_path=str(ROBOT / "humanoid_v3.xml"), usd_dir=str(Path(__file__).resolve().parents[1] / "usd"), robot_type="Humanoid", self_collision=False, activate_contact_sensors=True),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0., 0., Z0), joint_pos={j.name: j.q0 for j in JOINTS}, joint_vel={".*": 0.}))
