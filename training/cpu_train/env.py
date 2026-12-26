"""Bina GPU wala trainer: MuJoCo (C) + rsl_rl PPO. Physics CPU ke saare core par chalti hai.

Reward robot/rewards.py se aata hai, wahi mjlab aur Isaac Lab mein bhi hai.
"""
import sys
from pathlib import Path
import mujoco, numpy as np, torch
from mujoco import rollout
from tensordict import TensorDict
from rsl_rl.env import VecEnv
ROBOT = Path(__file__).resolve().parent.parent / "robot"; sys.path.insert(0, str(ROBOT))
import contract as C
import rewards as RW
from params import JOINTS

W = RW.WEIGHTS

SUB = 4
FULL = mujoco.mjtState.mjSTATE_FULLPHYSICS


def build_spec():
    s = mujoco.MjSpec.from_file(str(ROBOT / "humanoid_v3_scene.xml"))
    for g in list(s.geoms):
        if g.classname and g.classname.name == "visual": s.delete(g)
    for m in list(s.meshes): s.delete(m)
    for side in ("left", "right"):
        b = s.body(f"{side}_ankle_roll_link")
        b.add_site(name=f"{side}_sole", type=mujoco.mjtGeom.mjGEOM_BOX, size=[.14, .06, .02], pos=[.047, 0, -.08])
        add = lambda n, t, o: s.add_sensor(name=f"{side}_{n}", type=t, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=o)
        add("touch", mujoco.mjtSensor.mjSENS_TOUCH, f"{side}_sole")
        add("fpos", mujoco.mjtSensor.mjSENS_FRAMEPOS, f"{side}_foot")
        add("fvel", mujoco.mjtSensor.mjSENS_FRAMELINVEL, f"{side}_foot")
        add("fz", mujoco.mjtSensor.mjSENS_FRAMEZAXIS, f"{side}_foot")
    for j in JOINTS:
        s.add_sensor(name="tau_" + j.name, type=mujoco.mjtSensor.mjSENS_ACTUATORFRC, objtype=mujoco.mjtObj.mjOBJ_ACTUATOR, objname=j.name)
    s.option.iterations, s.option.ls_iterations, s.option.tolerance = 4, 8, 1e-5          # tez: training mein thoda dheela solver, sim2sim poore solver par
    return s


def randomize(m, rng):
    """Asli robot sim jaisa nahi hoga: mass, COM, friction, motor sab thoda-thoda alag."""
    m = m.__copy__() if hasattr(m, "__copy__") else m
    u = rng.uniform
    mu = u(.4, 1.1); m.geom_friction[:, 0] = mu
    m.body_mass[1:] *= u(.93, 1.07); m.body_inertia[1:] *= u(.9, 1.1)
    t = m.body("torso_link").id; add = u(-1., 4.); m.body_inertia[t] *= 1 + add / m.body_mass[t]; m.body_mass[t] += add
    m.body_ipos[t] += u(-.025, .025, 3)
    for h in ("left_wrist_yaw_link", "right_wrist_yaw_link"): m.body_mass[m.body(h).id] += u(0, 1.0)
    m.dof_armature[6:] *= u(.75, 1.3, m.nv - 6); m.dof_damping[6:] = m.dof_damping[6:] * u(.5, 2., m.nv - 6) + m.dof_frictionloss[6:] * u(.2, 1.); m.dof_frictionloss[6:] = 0   # sookhi ragad ki jagah damping (1.35x tez)
    m.actuator_gainprm[:, 4] *= u(.88, 1.12, m.nu); m.actuator_gainprm[:, 6] *= u(.85, 1.15, m.nu)   # kp, kd
    m.actuator_gainprm[:, 7] *= u(.88, 1.06)                                                        # battery voltage 41 se 50 V
    a, z = np.radians(u(0, 7) * (u() > .35)), u(-np.pi, np.pi); m.opt.gravity[:] = 9.81 * np.array([np.sin(a) * np.cos(z), np.sin(a) * np.sin(z), -np.cos(a)])   # dhalaan 0 se 7 deg
    mujoco.mj_setConst(m, mujoco.MjData(m)); return m



class Env(VecEnv):
    def __init__(self, n=512, threads=2, variants=48, seed=0, cmd_max=None, push=.4, train=True, delay=(0, 3), pen0=.2):
        self.num_envs, self.num_actions, self.device, self.train = n, C.NJ, "cpu", train
        self.cfg = dict(reward=W); self.dt = SUB * .005; self.max_episode_length = int(20 / self.dt)
        self.episode_length_buf = torch.zeros(n, dtype=torch.long)
        self.rng = np.random.default_rng(seed); self.cmd_max = cmd_max or C.CMD_MAX; self.push, self.delay = push, delay; self.n_step, self.pen0 = 0, pen0
        spec = build_spec(); base = spec.compile(); self.m = base
        import copy
        V = [randomize(copy.copy(base), self.rng) for _ in range(variants)] if train else [base]
        self.models = [V[i % len(V)] for i in range(n)]; self.down = np.stack([m.opt.gravity / 9.81 for m in self.models])
        self.data = [mujoco.MjData(base) for _ in range(threads)]; self.pool = rollout.Rollout(nthread=threads)
        self.ns = mujoco.mj_stateSize(base, FULL); d = mujoco.MjData(base); mujoco.mj_resetDataKeyframe(base, d, 0)
        self.s0 = np.zeros(self.ns); mujoco.mj_getState(base, d, self.s0, FULL); self.S = np.tile(self.s0, (n, 1))
        self.iq, self.iv = slice(1, 1 + base.nq), slice(1 + base.nq, 1 + base.nq + base.nv)
        a = {base.sensor(i).name: slice(base.sensor(i).adr[0], base.sensor(i).adr[0] + base.sensor(i).dim[0]) for i in range(base.nsensor)}
        self.sn = a; self.tau = slice(a["tau_" + JOINTS[0].name].start, a["tau_" + JOINTS[-1].name].stop)
        self.cmd = np.zeros((n, 3)); self.phase = np.zeros(n); self.t = np.zeros(n, int)
        self.a = np.zeros((n, C.NJ), np.float32); self.a1 = self.a.copy(); self.ctrl_prev = np.tile(C.Q0_ALL, (n, 1)); self.lag = np.zeros(n, int); self.dqp = np.zeros((n, C.NJ))
        self.sd = np.zeros((n, base.nsensordata)); self.epr = {k: np.zeros(n) for k in W}; self.bias = np.zeros((n, C.NJ)); self.gbias = np.zeros((n, 3))
        self.reset(np.arange(n)); self._obs()

    def sample_cmd(self, i):
        c = np.stack([self.rng.uniform(*self.cmd_max[k], len(i)) for k in ("vx", "vy", "wz")], -1); r = self.rng.random(len(i))
        c[r < .15] = 0; c[(r >= .15) & (r < .4), 1:] = 0; c[np.linalg.norm(c, axis=1) < .1] = 0; self.cmd[i] = c

    def reset(self, i):
        if not len(i): return
        k = len(i); r = self.rng; self.S[i] = self.s0; q, v = self.S[:, self.iq], self.S[:, self.iv]
        if self.train:
            yaw = r.uniform(-np.pi, np.pi, k); q[i, 3], q[i, 6] = np.cos(yaw / 2), np.sin(yaw / 2); q[i, 4:6] = 0
            q[i, 2] += r.uniform(0, .01, k); q[i, 7:] += r.uniform(-.06, .06, (k, len(JOINTS))); v[i, :3] = r.uniform(-.25, .25, (k, 3)); v[i, 3:6] = r.uniform(-.2, .2, (k, 3))
        self.sample_cmd(i); self.phase[i] = r.random(k) if self.train else 0; self.t[i] = 0; self.a[i] = 0; self.a1[i] = 0; self.dqp[i] = 0
        self.ctrl_prev[i] = C.Q0_ALL; self.lag[i] = r.integers(self.delay[0], self.delay[1] + 1, k); self.episode_length_buf[torch.as_tensor(i)] = 0
        if self.train: self.bias[i] = r.uniform(-.015, .015, (k, C.NJ)); self.gbias[i] = r.uniform(-.03, .03, (k, 3))
        self.sd[i] = 0; self.sd[i, self.sn["imu_quat"].start: self.sn["imu_quat"].stop] = q[i, 3:7]

    def _obs(self):
        r = self.rng; n = self.num_envs; q = self.S[:, self.iq][:, 7:][:, C.IDX]; dq = self.S[:, self.iv][:, 6:][:, C.IDX]; quat = self.S[:, self.iq][:, 3:7]
        w = self.S[:, self.iv][:, 3:6]; g = C.quat_rot_inv(quat, self.down); self.grav = g
        true = C.make_obs(w, g, self.cmd, self.phase, q, dq, self.a)
        if self.train:
            u = lambda s, d: r.uniform(-s, s, (n, d))
            o = C.make_obs(w + u(.2, 3), g + self.gbias + u(.03, 3), self.cmd, self.phase, q + self.bias + u(.01, C.NJ), dq + u(.6, C.NJ), self.a)
        else: o = true
        lv = C.quat_rot_inv(quat, self.S[:, self.iv][:, :3]); F = self.F() / 600; fz = np.stack([self.sd[:, self.sn[s + "_fpos"]][:, 2] for s in ("left", "right")], -1)
        cr = np.concatenate([true, lv, F, fz * 5, (self.S[:, self.iq][:, 2:3] - .8) * 5], -1).astype(np.float32)
        self.obs = TensorDict(dict(actor=torch.from_numpy(o), critic=torch.from_numpy(cr)), batch_size=[n]); return self.obs

    def F(self): return np.concatenate([self.sd[:, self.sn["left_touch"]], self.sd[:, self.sn["right_touch"]]], -1)
    def get_observations(self): return self.obs

    def step(self, act):
        n = self.num_envs; a = np.clip(act.numpy(), -C.CLIP_A, C.CLIP_A); tgt = np.tile(C.Q0_ALL, (n, 1)); tgt[:, C.IDX] = C.target(self.phase, self.cmd, a)
        U = np.repeat(tgt[:, None], SUB, 1)
        for k in range(SUB): late = self.lag > k; U[late, k] = self.ctrl_prev[late]
        self.ctrl_prev = tgt; self.t += 1; self.episode_length_buf += 1
        if self.train and self.push:
            i = np.flatnonzero(self.rng.random(n) < self.dt / 5.); v = self.S[:, self.iv]; v[i, :2] += self.rng.uniform(-self.push, self.push, (len(i), 2)); v[i, 3:6] += self.rng.uniform(-.3, .3, (len(i), 3))
        S, sd = self.pool.rollout(self.models, self.data, self.S, U.astype(float)); self.S = np.array(S[:, -1]); self.sd = np.array(sd[:, -1]); self.Fsub = sd
        bad = ~np.isfinite(self.S).all(1); self.S[bad] = self.s0
        self.phase = (self.phase + self.dt / C.GAIT_T) % 1; rew = {k: x.numpy() for k, x in RW.terms(self.state(a)).items()}; q = self.S[:, self.iq]
        fall = (q[:, 2] < .55) | (self.grav_now[:, 2] > -.6) | bad; rew["fall"] = fall / self.dt; self.n_step += 1
        pen = RW.penalty_scale(self.n_step, self.pen0)
        w = {k: x * (pen if k in RW.SOFT else 1) for k, x in W.items()}; tot = sum(w[k] * v for k, v in rew.items()) * self.dt
        for k, v in rew.items(): self.epr[k] += w[k] * v * self.dt
        self.a1 = self.a; self.a = a.astype(np.float32); to = self.episode_length_buf.numpy() >= self.max_episode_length; done = fall | to
        ex = {"time_outs": torch.from_numpy(to & ~fall)}; i = np.flatnonzero(done)
        if len(i): ex["log"] = {"Rew/" + k: float(v[i].mean() / 20) for k, v in self.epr.items()}; ex["log"]["fall_frac"] = float(fall[i].mean()); [v.__setitem__(i, 0) for v in self.epr.values()]
        self.reset(i); j = np.flatnonzero((self.t % int(7 / self.dt) == 0) & (self.t > 0)); self.sample_cmd(j) if len(j) and self.train else None
        return self._obs(), torch.from_numpy(tot.astype(np.float32)), torch.from_numpy(done), ex

    def state(self, a):
        """reward ke liye state (rewards.py dekhein)"""
        q, v = self.S[:, self.iq], self.S[:, self.iv]; quat = q[:, 3:7]; self.grav_now = C.quat_rot_inv(quat, self.down); k = self.sn
        yaw = np.arctan2(2 * (quat[:, 0] * quat[:, 3] + quat[:, 1] * quat[:, 2]), 1 - 2 * (quat[:, 2] ** 2 + quat[:, 3] ** 2)); cy, sy = np.cos(yaw), np.sin(yaw)
        self.vb = np.stack([cy * v[:, 0] + sy * v[:, 1], -sy * v[:, 0] + cy * v[:, 1], v[:, 2]], -1); f = lambda n: np.stack([self.sd[:, k[f"{x}_{n}"]] for x in ("left", "right")], 1); dq = v[:, 6:][:, C.IDX]
        s = dict(grav=self.grav_now, vel=self.vb, w=v[:, 3:6], h=q[:, 2], q=q[:, 7:][:, C.IDX], dq=dq, dq_prev=self.dqp, tau=self.sd[:, self.tau][:, C.IDX], force=self.F(), foot_z=f("fpos")[..., 2],
                 foot_v=f("fvel")[..., :2], foot_n=f("fz")[..., :2], a=a, a1=self.a, a2=self.a1, cmd=self.cmd, phase=self.phase)
        self.dqp = dq.copy(); s = {n: torch.as_tensor(np.asarray(x), dtype=torch.float32) for n, x in s.items()}; s["dt"] = self.dt; return s


def mirror(env, obs=None, actions=None):
    """rsl_rl symmetry: har sample ka baayan-daayan ulta bhi seekho"""
    o = a = None
    if obs is not None:
        P, S = torch.as_tensor(C.OBS_PERM), torch.as_tensor(C.OBS_SIGN); A, Cr = obs["actor"], obs["critic"]; n = C.OBS_DIM
        x = Cr[:, n:]; xm = torch.stack([x[:, 0], -x[:, 1], x[:, 2], x[:, 4], x[:, 3], x[:, 6], x[:, 5], x[:, 7]], -1)
        o = TensorDict(dict(actor=torch.cat([A, A[:, P] * S]), critic=torch.cat([Cr, torch.cat([Cr[:, :n][:, P] * S, xm], -1)])), batch_size=[2 * len(A)])
    if actions is not None: a = torch.cat([actions, actions[:, torch.as_tensor(C.J_PERM)] * torch.as_tensor(C.J_SIGN)])
    return o, a
