"""Samtal aur dhalaan wali zameen par chalna. Observation, action, reward sab robot/contract.py aur robot/rewards.py se."""
from dataclasses import dataclass

import numpy as np
import torch
import warp as wp
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs import mdp
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.envs.mdp.actions.actions import JointPositionAction
from mjlab.managers.event_manager import EventTermCfg as Ev
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg as Ob
from mjlab.managers.reward_manager import RewardTermCfg as Rw
from mjlab.managers.scene_entity_config import SceneEntityCfg as SE
from mjlab.managers.termination_manager import TerminationTermCfg as Tm
from mjlab.rl import RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from mjlab.scene import SceneCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.tasks.velocity.mdp import UniformVelocityCommandCfg
from mjlab.terrains import TerrainEntityCfg
from mjlab.utils.lab_api.math import quat_apply
from mjlab.utils.noise import UniformNoiseCfg as U
from mjlab.viewer import ViewerConfig
from .robot import C, RW, robot_cfg

PJ = list(C.POLICY_JOINTS)
SLOPE_DEG, IMU_DEG, FLAT = 7., 2., .35            # dhalaan 0 se 7 deg har disha mein (35% robot samtal par), IMU 2 deg tak tedha laga ho sakta hai
FEET, FOOT_GEOM = ("left_foot", "right_foot"), ("left_foot_collision", "right_foot_collision")


# ---------------- state ----------------
def _mem(env):
    if not hasattr(env, "_hv1"):
        t = lambda a: torch.as_tensor(np.asarray(a), dtype=torch.float32, device=env.device); r = env.scene["robot"]
        env._hv1 = dict(ph0=torch.rand(env.num_envs, device=env.device), dqp=torch.zeros(env.num_envs, C.NJ, device=env.device), step=-1, r=None,
                        j=torch.as_tensor(r.find_joints(PJ, preserve_order=True)[0], device=env.device), s=torch.as_tensor(r.find_sites(FEET, preserve_order=True)[0], device=env.device),
                        q0=t(C.Q0), vfb=t(C.VEL_FB), z=t([0, 0, 1.]), leg=torch.as_tensor(C.LEG, device=env.device))
    return env._hv1


def _phase(env): return (_mem(env)["ph0"] + env.episode_length_buf * env.step_dt / C.GAIT_T) % 1
def _cmd(env):
    c = env.command_manager.get_command("twist"); return c * (c.norm(dim=-1, keepdim=True) > .1)


def _feet(env):
    m, d = _mem(env), env.scene["robot"].data; q = d.site_quat_w[:, m["s"]]
    return d.site_pos_w[:, m["s"], 2] - env.scene.env_origins[:, None, 2], d.site_lin_vel_w[:, m["s"], :2], quat_apply(q, m["z"].expand(env.num_envs, 2, 3))[..., :2]


def _force(env): return env.scene["feet"].data.force.reshape(env.num_envs, 2, 3)[..., 2].abs()


def _vel_heading(env):
    d = env.scene["robot"].data; y = d.heading_w; v = d.root_link_lin_vel_w; c, s = torch.cos(y), torch.sin(y)
    return torch.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1], v[:, 2]], -1)


# ---------------- observation (contract.make_obs ka hi order) ----------------
def o_w(env): return env.scene["robot"].data.root_link_ang_vel_b
def o_g(env, imu=False):
    g = env.scene["robot"].data.projected_gravity_b; t = getattr(env, "_hv1_imu", None); return g + torch.linalg.cross(t, g) if imu and t is not None else g
def o_cmd(env): return _cmd(env)
def o_phase(env):
    a = 2 * torch.pi * _phase(env); m = (_cmd(env).norm(dim=-1) > C.CMD_EPS).float(); return torch.stack([torch.sin(a) * m, torch.cos(a) * m], -1)
def o_q(env, biased=False):
    m, d = _mem(env), env.scene["robot"].data; return (d.joint_pos_biased if biased else d.joint_pos)[:, m["j"]] - m["q0"]
def o_dq(env): m = _mem(env); return env.scene["robot"].data.joint_vel[:, m["j"]].clamp(-m["vfb"], m["vfb"])
def o_a(env): return env.action_manager.action
def o_priv(env):
    d = env.scene["robot"].data; z, _, _ = _feet(env); return torch.cat([d.root_link_lin_vel_b, _force(env) / 600, z * 5, (d.root_link_pos_w[:, 2:3] - env.scene.env_origins[:, 2:3] - .8) * 5], -1)


# ---------------- action = contract.target() ----------------
def step_offset(env):
    m = _mem(env); p = torch.stack([_phase(env), (_phase(env) + .5) % 1], -1); sw = ((p - C.STANCE) / (1 - C.STANCE)).clamp(0, 1)
    a = C.LIFT * torch.sin(torch.pi * sw) * (_cmd(env).norm(dim=-1, keepdim=True) > C.CMD_EPS); o = torch.zeros(env.num_envs, C.NJ, device=env.device); o[:, m["leg"]] = torch.stack([-a, 2 * a, -a], -1).flatten(1); return o


class StepAction(JointPositionAction):
    def process_actions(self, actions): super().process_actions(actions); self._processed_actions = self._processed_actions + step_offset(self._env)


@dataclass(kw_only=True)
class StepActionCfg(JointPositionActionCfg):
    def build(self, env): return StepAction(self, env)


# ---------------- reward ----------------
def rew(env, name):
    m = _mem(env)
    if m["step"] != env.common_step_counter:
        d, A = env.scene["robot"].data, env.action_manager; z, v, n = _feet(env); dq = d.joint_vel[:, m["j"]]
        m["r"] = RW.terms(dict(grav=d.projected_gravity_b, vel=_vel_heading(env), w=d.root_link_ang_vel_b, h=d.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2], q=d.joint_pos[:, m["j"]], dq=dq, dq_prev=m["dqp"],
                              tau=d.qfrc_actuator[:, m["j"]], force=_force(env), foot_z=z, foot_v=v, foot_n=n, a=A.action, a1=A.prev_action, a2=A.prev_prev_action, cmd=_cmd(env), phase=_phase(env), dt=env.step_dt))
        m["r"]["fall"] = env.termination_manager.terminated.float() / env.step_dt; m["dqp"] = dq.clone(); m["step"] = env.common_step_counter
    return m["r"][name] * (RW.penalty_scale(env.common_step_counter) if name in RW.SOFT else 1.)


def reset_mem(env, env_ids):
    m = _mem(env); i = slice(None) if env_ids is None else env_ids; m["ph0"][i] = torch.rand_like(m["ph0"][i]); m["dqp"][i] = 0


# ---------------- dhalaan ----------------
# Zameen tedhi karne ke bajay gravity tedhi: samtal floor par dono ek hi baat hain, aur floor seedha rehne se pair ki unchai wale reward sahi rehte hain.
def _tilt(deg, az):
    a = torch.deg2rad(deg); return torch.stack([torch.sin(a) * torch.cos(az), torch.sin(a) * torch.sin(az), -torch.cos(a)], -1)


def slope_setup(env, env_ids):
    n, dev, sim = env.num_envs, env.device, env.sim; u = lambda *s: torch.rand(*s, device=dev)
    sim.wp_model.opt.gravity = wp.array(np.tile([0., 0., -9.81], (n, 1)).astype(np.float32), dtype=wp.vec3, device=sim.wp_device)   # har robot ki apni gravity
    sim.create_graph(); env._hv1_g = wp.to_torch(sim.wp_model.opt.gravity)
    # jaanch: kya physics sach mein har robot ki alag gravity maan rahi hai? (free joint par bias force = -mass * g)
    env._hv1_g[:] = 9.81 * _tilt(SLOPE_DEG * u(n), 6.2832 * u(n)); sim.forward(); f = sim.data.qfrc_bias[:, :3]; f = f / f.norm(dim=-1, keepdim=True); e = torch.rad2deg((f + env._hv1_g / 9.81).norm(dim=-1).max()).item()
    if not e < .2: raise RuntimeError(f"dhalaan physics tak nahi pahunchi (galti {e:.2f} deg). Ye message mujhe bhejein.")
    print(f"[dhalaan] {n} robot, 0-{SLOPE_DEG:g} deg, jaanch theek (galti {e:.3f} deg)")
    env._hv1_g[:] = torch.tensor([0., 0., -9.81], device=dev); sim.forward()
    env._hv1_imu = torch.deg2rad(torch.cat([IMU_DEG * (2 * u(n, 2) - 1), torch.zeros(n, 1, device=dev)], -1))


def slope_reset(env, env_ids):
    i = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids; k = len(i); u = lambda: torch.rand(k, device=env.device)
    ramp = min(1., env.common_step_counter / 48000)                                                  # naye robot ke liye 2000 iteration mein dheere-dheere
    t = _tilt(SLOPE_DEG * ramp * u() * (u() > FLAT), 6.2832 * u()); env._hv1_g[i] = 9.81 * t; env.scene["robot"].data.gravity_vec_w[i] = t


def fallen(env): d = env.scene["robot"].data; return (d.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2] < .55) | (d.projected_gravity_b[:, 2] > -.6)


def env_cfg(play=False) -> ManagerBasedRlEnvCfg:
    u = lambda s: U(n_min=-s, n_max=s); R = SE("robot"); torso = SE("robot", body_names=("torso_link",)); hands = SE("robot", body_names=("left_wrist_yaw_link", "right_wrist_yaw_link"))
    actor = dict(ang_vel=Ob(func=o_w, noise=u(.2)), gravity=Ob(func=o_g, params={"imu": True}, noise=u(.05)), command=Ob(func=o_cmd), phase=Ob(func=o_phase),
                 joint_pos=Ob(func=o_q, params={"biased": True}, noise=u(.01)), joint_vel=Ob(func=o_dq, noise=u(.6)), actions=Ob(func=o_a))
    critic = {k: Ob(func=v.func) for k, v in actor.items()} | {"privileged": Ob(func=o_priv)}
    ev = dict(
        base=Ev(func=mdp.reset_root_state_uniform, mode="reset", params=dict(pose_range=dict(x=(-.5, .5), y=(-.5, .5), z=(0, .01), yaw=(-3.14, 3.14)),
                velocity_range=dict(x=(-.25, .25), y=(-.25, .25), z=(-.25, .25), roll=(-.2, .2), pitch=(-.2, .2), yaw=(-.2, .2)))),
        joints=Ev(func=mdp.reset_joints_by_offset, mode="reset", params=dict(position_range=(-.06, .06), velocity_range=(0., 0.), asset_cfg=SE("robot", joint_names=(".*",)))),
        mem=Ev(func=reset_mem, mode="reset"),
        slope_setup=Ev(func=slope_setup, mode="startup"), slope=Ev(func=slope_reset, mode="reset"),
        push=Ev(func=mdp.push_by_setting_velocity, mode="interval", interval_range_s=(3., 7.), params=dict(velocity_range=dict(x=(-.5, .5), y=(-.5, .5), roll=(-.3, .3), pitch=(-.3, .3), yaw=(-.3, .3)))),
        # asli robot sim jaisa nahi hoga, isliye har env ka robot thoda alag
        friction=Ev(func=dr.geom_friction, mode="startup", params=dict(asset_cfg=SE("robot", geom_names=FOOT_GEOM), operation="abs", ranges=(.3, 1.1), shared_random=True)),
        bias=Ev(func=dr.encoder_bias, mode="startup", params=dict(asset_cfg=R, bias_range=(-.015, .015))),
        com=Ev(func=dr.body_com_offset, mode="startup", params=dict(asset_cfg=torso, operation="add", ranges={0: (-.025, .025), 1: (-.025, .025), 2: (-.025, .025)})),
        torso_mass=Ev(func=dr.pseudo_inertia, mode="startup", params=dict(asset_cfg=torso, alpha_range=(-.03, .06))),   # e^(2a): mass -6% se +13%
        hand_load=Ev(func=dr.body_mass, mode="startup", params=dict(asset_cfg=hands, operation="add", ranges=(0., 1.))),
        gains=Ev(func=dr.pd_gains, mode="startup", params=dict(kp_range=(.88, 1.12), kd_range=(.85, 1.15), asset_cfg=SE("robot", actuator_names=(".*",)))),
        armature=Ev(func=dr.joint_armature, mode="startup", params=dict(asset_cfg=SE("robot", joint_names=PJ), operation="scale", ranges=(.75, 1.3))),
        damping=Ev(func=dr.joint_damping, mode="startup", params=dict(asset_cfg=SE("robot", joint_names=PJ), operation="scale", ranges=(.5, 2.))),
        ragad=Ev(func=dr.joint_friction, mode="startup", params=dict(asset_cfg=SE("robot", joint_names=PJ), operation="scale", ranges=(.5, 2.))))
    if play: ev = {k: ev[k] for k in ("base", "joints", "mem")}; ev["base"].params["velocity_range"] = {}
    vx, vy, wz = (C.CMD_MAX[k] for k in ("vx", "vy", "wz"))
    return ManagerBasedRlEnvCfg(
        scene=SceneCfg(terrain=TerrainEntityCfg(terrain_type="plane"), num_envs=16 if play else 1024, env_spacing=2.5, entities={"robot": robot_cfg()}, extent=2.,
                       sensors=(ContactSensorCfg(name="feet", primary=ContactMatch(mode="subtree", pattern=r"^(left_ankle_roll_link|right_ankle_roll_link)$", entity="robot"),
                                                 secondary=ContactMatch(mode="body", pattern="terrain"), fields=("found", "force"), reduce="netforce", num_slots=1),)),
        observations=dict(actor=ObservationGroupCfg(terms=actor, enable_corruption=not play), critic=ObservationGroupCfg(terms=critic)),
        actions=dict(joint_pos=StepActionCfg(entity_name="robot", actuator_names=tuple(PJ), preserve_order=True, scale=.25)),
        commands=dict(twist=UniformVelocityCommandCfg(entity_name="robot", resampling_time_range=(7., 7.), rel_standing_envs=.15, rel_forward_envs=.25, rel_heading_envs=0., heading_command=False,
                                                      debug_vis=True, ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=vx, lin_vel_y=vy, ang_vel_z=wz))),
        events=ev, rewards={k: Rw(func=rew, weight=w, params=dict(name=k)) for k, w in RW.WEIGHTS.items()},
        terminations=dict(time_out=Tm(func=mdp.time_out, time_out=True), fallen=Tm(func=fallen), nan=Tm(func=mdp.nan_detection)),
        viewer=ViewerConfig(origin_type=ViewerConfig.OriginType.ASSET_BODY, entity_name="robot", body_name="torso_link", distance=3.5, elevation=-8., azimuth=130.),
        sim=SimulationCfg(nconmax=40, njmax=300, mujoco=MujocoCfg(timestep=.005, iterations=10, ls_iterations=20)), decimation=4, episode_length_s=1e6 if play else 20.)


def rl_cfg() -> RslRlOnPolicyRunnerCfg:
    net = dict(hidden_dims=(512, 256, 128), activation="elu", obs_normalization=True)
    return RslRlOnPolicyRunnerCfg(
        actor=RslRlModelCfg(**net, distribution_cfg={"class_name": "GaussianDistribution", "init_std": .8, "std_type": "scalar"}), critic=RslRlModelCfg(**net),
        algorithm=RslRlPpoAlgorithmCfg(entropy_coef=.005, num_learning_epochs=5, num_mini_batches=4, learning_rate=1e-3, schedule="adaptive", gamma=.99, lam=.95, desired_kl=.01),
        experiment_name="humanoid_v3_velocity", logger="tensorboard", save_interval=200, num_steps_per_env=24, max_iterations=6000, clip_actions=C.CLIP_A)
