"""Wahi policy.onnx Isaac Lab (Newton) ke andar chala kar dekho:  python check_isaaclab.py ../policy/walk.onnx --vx .4 [--device cuda:0]
Isaac Lab wale venv mein chalayein (onnxruntime bhi chahiye). Speed sim2sim.py ke aaspaas aani chahiye."""
import argparse
import humanoid_v3_isaaclab  # noqa: F401  (sabse pehle: USD plugin ka path)
import numpy as np, onnxruntime as ort, torch
from humanoid_v3_isaaclab import task as T
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_tasks.utils.hydra import resolve_presets

p = argparse.ArgumentParser(); p.add_argument("policy"); p.add_argument("--vx", type=float, default=.4); p.add_argument("--time", type=float, default=8.); p.add_argument("--device", default="cpu"); a = p.parse_args(); N = 2
c = T.HumanoidV3FlatEnvCfg(); c.scene.num_envs = N; c.sim.device = a.device; c = resolve_presets(c) or c; c.observations.policy.enable_corruption = False
r = c.commands.base_velocity; r.ranges.lin_vel_x = (a.vx, a.vx); r.ranges.lin_vel_y = r.ranges.ang_vel_z = (0., 0.); r.rel_standing_envs = 0.
for k in ("push", "friction", "com", "torso_mass", "hand_load", "gains", "joint"): setattr(c.events, k, None)
env = ManagerBasedRLEnv(c); s = ort.InferenceSession(a.policy); n = s.get_inputs()[0].name; o, _ = env.reset(); falls = 0; steps = int(a.time / env.step_dt); pos = lambda: T._D(env).root_link_pos_w.torch[:, :2].clone()
for i in range(steps):
    act = np.concatenate([s.run(None, {n: o["policy"][k:k + 1].cpu().numpy()})[0] for k in range(N)]); o, _, te, _, _ = env.step(torch.from_numpy(act).clamp(-T.C.CLIP_A, T.C.CLIP_A).to(env.device)); falls += int(te.sum())
    if i == 49: p0 = pos()
print(f"Isaac Lab: maanga {a.vx} m/s, mila {[round(x, 3) for x in ((pos() - p0).norm(dim=-1) / ((steps - 50) * env.step_dt)).tolist()]} m/s, gire {falls}")
