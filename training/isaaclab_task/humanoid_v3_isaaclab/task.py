"""Samtal zameen par chalna, Isaac Lab 3.0. Observation, action, reward sab robot/contract.py aur robot/rewards.py se, bilkul mjlab wale task jaisa."""
import numpy as np
import torch
from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg, NewtonShapeCfg
from isaaclab_physx.physics import PhysxCfg

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction
from isaaclab.managers import EventTermCfg as Ev, ObservationGroupCfg as Grp, ObservationTermCfg as Ob, RewardTermCfg as Rw, SceneEntityCfg as SE, TerminationTermCfg as Tm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply
from isaaclab.utils.noise import UniformNoiseCfg as U
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from isaaclab_tasks.core.velocity.mdp import UniformVelocityCommandCfg
from isaaclab_tasks.utils import PresetCfg

from .robot import C, RW, robot_cfg

PJ = list(C.POLICY_JOINTS)
FEET = ["left_ankle_roll_link", "right_ankle_roll_link"]
SOLE = (0.047, 0.0, -0.08)


# ---------------- state ----------------
def _mem(env):
    if not hasattr(env, "_hv1"):
        t = lambda a: torch.as_tensor(np.asarray(a), dtype=torch.float32, device=env.device); r, cs = env.scene["robot"], env.scene["feet"]
        ix = lambda v: torch.as_tensor(v, device=env.device); z = lambda: torch.zeros(env.num_envs, C.NJ, device=env.device)
        env._hv1 = dict(ph0=torch.rand(env.num_envs, device=env.device), dqp=z(), bias=z(), a2=z(), a1=z(), step=-1, r=None, j=ix(r.find_joints(PJ, preserve_order=True)[0]), b=ix(r.find_bodies(FEET, preserve_order=True)[0]),
                        c=ix(cs.find_sensors(FEET, preserve_order=True)[0]), q0=t(C.Q0), vfb=t(C.VEL_FB), z=t([0, 0, 1.]), sole=t(SOLE), leg=ix(C.LEG))
    return env._hv1


def _D(env): return env.scene["robot"].data
def _phase(env):
    n = env.episode_length_buf if hasattr(env, "episode_length_buf") else 0; return (_mem(env)["ph0"] + n * env.step_dt / C.GAIT_T) % 1
def _cmd(env): c = env.command_manager.get_command("base_velocity")[:, :3]; return c * (c.norm(dim=-1, keepdim=True) > .1)
def _force(env): return env.scene["feet"].data.net_normal_forces_w.torch[:, _mem(env)["c"], 2].abs()


def _feet(env):
    m, d = _mem(env), _D(env); q = d.body_link_quat_w.torch[:, m["b"]]; r = quat_apply(q, m["sole"].expand(env.num_envs, 2, 3))
    p = d.body_link_pos_w.torch[:, m["b"]] + r; v = d.body_link_lin_vel_w.torch[:, m["b"]] + torch.linalg.cross(d.body_link_ang_vel_w.torch[:, m["b"]], r)
    return p[..., 2] - env.scene.env_origins[:, None, 2], v[..., :2], quat_apply(q, m["z"].expand(env.num_envs, 2, 3))[..., :2]


def _height(env): return _D(env).root_link_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
def _vel_heading(env):
    d = _D(env); y = d.heading_w.torch; v = d.root_link_lin_vel_w.torch; c, s = torch.cos(y), torch.sin(y)
    return torch.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], v[:, 2]], -1)


# ---------------- observation (contract.make_obs ka hi order) ----------------
def o_w(env): return _D(env).root_link_ang_vel_b.torch
def o_g(env): return _D(env).projected_gravity_b.torch
def o_cmd(env): return _cmd(env)
def o_phase(env):
    a = 2 * torch.pi * _phase(env); m = (_cmd(env).norm(dim=-1) > C.CMD_EPS).float(); return torch.stack([torch.sin(a) * m, torch.cos(a) * m], -1)
def o_q(env, biased=False): m = _mem(env); return _D(env).joint_pos.torch[:, m["j"]] - m["q0"] + (m["bias"] if biased else 0)
def o_dq(env): m = _mem(env); return _D(env).joint_vel.torch[:, m["j"]].clamp(-m["vfb"], m["vfb"])
def o_a(env): return env.action_manager.action
def o_priv(env): z, _, _ = _feet(env); return torch.cat([_D(env).root_link_lin_vel_b.torch, _force(env) / 600, z * 5, (_height(env)[:, None] - .8) * 5], -1)


# ---------------- action = contract.target() ----------------
def step_offset(env):
    m = _mem(env); p = torch.stack([_phase(env), (_phase(env) + .5) % 1], -1); sw = ((p - C.STANCE) / (1 - C.STANCE)).clamp(0, 1)
    a = C.LIFT * torch.sin(torch.pi * sw) * (_cmd(env).norm(dim=-1, keepdim=True) > C.CMD_EPS); o = torch.zeros(env.num_envs, C.NJ, device=env.device); o[:, m["leg"]] = torch.stack([-a, 2 * a, -a], -1).flatten(1); return o


class StepAction(JointPositionAction):
    def process_actions(self, actions): super().process_actions(actions); self._processed_actions = self._processed_actions + step_offset(self._env)


@configclass
class StepActionCfg(mdp.JointPositionActionCfg):
    class_type: type = StepAction


# ---------------- reward ----------------
def rew(env, name):
    m = _mem(env)
    if m["step"] != env.common_step_counter:
        d, A = _D(env), env.action_manager; z, v, n = _feet(env); dq = d.joint_vel.torch[:, m["j"]]
        m["r"] = RW.terms(dict(grav=d.projected_gravity_b.torch, vel=_vel_heading(env), w=d.root_link_ang_vel_b.torch, h=_height(env), q=d.joint_pos.torch[:, m["j"]], dq=dq, dq_prev=m["dqp"], tau=d.applied_torque.torch[:, m["j"]],
                              force=_force(env), foot_z=z, foot_v=v, foot_n=n, a=A.action, a1=m["a1"], a2=m["a2"], cmd=_cmd(env), phase=_phase(env), dt=env.step_dt))
        m["r"]["fall"] = env.termination_manager.terminated.float() / env.step_dt; m["dqp"] = dq.clone(); m["a2"] = m["a1"].clone(); m["a1"] = A.action.clone(); m["step"] = env.common_step_counter
    return m["r"][name] * (RW.penalty_scale(env.common_step_counter) if name in RW.SOFT else 1.)


def reset_mem(env, env_ids):
    m = _mem(env); i = slice(None) if env_ids is None else env_ids; m["ph0"][i] = torch.rand_like(m["ph0"][i])
    for k in ("dqp", "a1", "a2"): m[k][i] = 0
    m["bias"][i] = torch.rand_like(m["bias"][i]) * .03 - .015


def fallen(env): return (_height(env) < .55) | (_D(env).projected_gravity_b.torch[:, 2] > -.6)


# ---------------- config ----------------
@configclass
class PhysicsCfg(PresetCfg):
    newton_mjwarp = NewtonCfg(solver_cfg=MJWarpSolverCfg(njmax=200, nconmax=40, cone="pyramidal", impratio=1., integrator="implicitfast"), num_substeps=1, default_shape_cfg=NewtonShapeCfg(margin=0., ke=160000., kd=1100.))
    isaacsim_physx = PhysxCfg()
    default = newton_mjwarp


@configclass
class SceneCfg(InteractiveSceneCfg):
    terrain = TerrainImporterCfg(prim_path="/World/ground", terrain_type="plane", collision_group=-1, physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=1., dynamic_friction=1.))
    robot: ArticulationCfg = robot_cfg()
    feet = ContactSensorCfg(prim_path="{ENV_REGEX_NS}/Robot/Geometry/.*_ankle_roll_link")
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=1500.))


def u(s): return U(n_min=-s, n_max=s)


@configclass
class ActorCfg(Grp):
    ang_vel = Ob(func=o_w, noise=u(.2)); gravity = Ob(func=o_g, noise=u(.05)); command = Ob(func=o_cmd); phase = Ob(func=o_phase)
    joint_pos = Ob(func=o_q, params={"biased": True}, noise=u(.01)); joint_vel = Ob(func=o_dq, noise=u(.6)); actions = Ob(func=o_a)
    def __post_init__(self): self.enable_corruption, self.concatenate_terms = True, True


@configclass
class CriticCfg(Grp):
    ang_vel = Ob(func=o_w); gravity = Ob(func=o_g); command = Ob(func=o_cmd); phase = Ob(func=o_phase); joint_pos = Ob(func=o_q); joint_vel = Ob(func=o_dq); actions = Ob(func=o_a); privileged = Ob(func=o_priv)
    def __post_init__(self): self.enable_corruption, self.concatenate_terms = False, True


@configclass
class ObsCfg:
    policy: ActorCfg = ActorCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class ActCfg:
    joint_pos = StepActionCfg(asset_name="robot", joint_names=PJ, preserve_order=True, scale=.25, use_default_offset=True)


@configclass
class CmdCfg:
    base_velocity = UniformVelocityCommandCfg(asset_name="robot", resampling_time_range=(7., 7.), rel_standing_envs=.15, rel_heading_envs=0., heading_command=False, debug_vis=False,
                                              ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=C.CMD_MAX["vx"], lin_vel_y=C.CMD_MAX["vy"], ang_vel_z=C.CMD_MAX["wz"]))


@configclass
class EvCfg:
    base = Ev(func=mdp.reset_root_state_uniform, mode="reset", params=dict(pose_range=dict(x=(-.5, .5), y=(-.5, .5), z=(0, .01), yaw=(-3.14, 3.14)),
              velocity_range=dict(x=(-.25, .25), y=(-.25, .25), z=(-.25, .25), roll=(-.2, .2), pitch=(-.2, .2), yaw=(-.2, .2))))
    joints = Ev(func=mdp.reset_joints_by_offset, mode="reset", params=dict(position_range=(-.06, .06), velocity_range=(0., 0.)))
    mem = Ev(func=reset_mem, mode="reset")
    push = Ev(func=mdp.push_by_setting_velocity, mode="interval", interval_range_s=(3., 7.), params=dict(velocity_range=dict(x=(-.5, .5), y=(-.5, .5), roll=(-.3, .3), pitch=(-.3, .3), yaw=(-.3, .3))))
    friction = Ev(func=mdp.randomize_rigid_body_material, mode="startup", params=dict(asset_cfg=SE("robot", body_names=FEET), static_friction_range=(.3, 1.1), dynamic_friction_range=(.3, 1.1), restitution_range=(0., 0.), num_buckets=64, make_consistent=True))
    com = Ev(func=mdp.randomize_rigid_body_com, mode="startup", params=dict(asset_cfg=SE("robot", body_names="torso_link"), com_range=dict(x=(-.025, .025), y=(-.025, .025), z=(-.025, .025))))
    torso_mass = Ev(func=mdp.randomize_rigid_body_mass, mode="startup", params=dict(asset_cfg=SE("robot", body_names="torso_link"), mass_distribution_params=(-1., 4.), operation="add"))
    hand_load = Ev(func=mdp.randomize_rigid_body_mass, mode="startup", params=dict(asset_cfg=SE("robot", body_names=".*_wrist_yaw_link"), mass_distribution_params=(0., 1.), operation="add"))
    gains = Ev(func=mdp.randomize_actuator_gains, mode="startup", params=dict(asset_cfg=SE("robot", joint_names=".*"), stiffness_distribution_params=(.88, 1.12), damping_distribution_params=(.85, 1.15), operation="scale"))
    joint = Ev(func=mdp.randomize_joint_parameters, mode="startup", params=dict(asset_cfg=SE("robot", joint_names=".*"), friction_distribution_params=(.5, 2.), armature_distribution_params=(.75, 1.3), operation="scale"))


RewCfg = configclass(type("RewCfg", (), {k: Rw(func=rew, weight=w, params=dict(name=k)) for k, w in RW.WEIGHTS.items()}))


@configclass
class TermCfg:
    time_out = Tm(func=mdp.time_out, time_out=True)
    fallen = Tm(func=fallen)


@configclass
class HumanoidV3FlatEnvCfg(ManagerBasedRLEnvCfg):
    sim: SimulationCfg = SimulationCfg(dt=.005, render_interval=4, physics=PhysicsCfg(), use_newton_actuators=False)     # Newton ka apna motor model har robot ki alag deri nahi samajhta
    scene: SceneCfg = SceneCfg(num_envs=1024, env_spacing=2.5)
    observations: ObsCfg = ObsCfg()
    actions: ActCfg = ActCfg()
    commands: CmdCfg = CmdCfg()
    events: EvCfg = EvCfg()
    rewards: RewCfg = RewCfg()
    terminations: TermCfg = TermCfg()
    decimation: int = 4
    episode_length_s: float = 20.

    def play_mode(self):
        super().play_mode(); self.events.push = None


@configclass
class HumanoidV3PPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 6000
    save_interval = 200
    experiment_name = "humanoid_v3_flat"
    clip_actions = C.CLIP_A
    obs_groups = {"actor": ["policy"], "critic": ["critic"]}
    actor = RslRlMLPModelCfg(hidden_dims=[512, 256, 128], activation="elu", obs_normalization=True, distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=.8))
    critic = RslRlMLPModelCfg(hidden_dims=[512, 256, 128], activation="elu", obs_normalization=True)
    algorithm = RslRlPpoAlgorithmCfg(value_loss_coef=1., use_clipped_value_loss=True, clip_param=.2, entropy_coef=.005, num_learning_epochs=5, num_mini_batches=4, learning_rate=1e-3, schedule="adaptive", gamma=.99, lam=.95, desired_kl=.01, max_grad_norm=1.)
