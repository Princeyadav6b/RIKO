"""Wahi policy.onnx mjlab (MuJoCo-Warp) ke andar:  python check_mjlab.py ../policy/walk.onnx --vx .4 [--device cuda:0]"""
import argparse
import humanoid_v3_mjlab  # noqa: F401
import numpy as np, onnxruntime as ort, torch
from humanoid_v3_mjlab import task as T
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

p = argparse.ArgumentParser(); p.add_argument("policy"); p.add_argument("--vx", type=float, default=.4); p.add_argument("--time", type=float, default=8.); p.add_argument("--device", default="cpu"); a = p.parse_args(); N = 2
c = load_env_cfg("Mjlab-Velocity-Flat-Humanoid-V3", play=True); c.scene.num_envs = N; [c.events.pop(k) for k in list(c.events) if "push" in k]
t = next(iter(c.commands.values())); t.ranges.lin_vel_x = (a.vx, a.vx); t.ranges.lin_vel_y = t.ranges.ang_vel_z = (0., 0.); t.rel_standing_envs = 0.
env = ManagerBasedRlEnv(c, device=a.device); s = ort.InferenceSession(a.policy); n = s.get_inputs()[0].name; o, _ = env.reset(); falls = 0; steps = int(a.time / env.step_dt); pos = lambda: env.scene["robot"].data.root_link_pos_w[:, :2].clone()
for i in range(steps):
    act = np.concatenate([s.run(None, {n: o["actor"][k:k + 1].cpu().numpy()})[0] for k in range(N)]); o, _, te, _, _ = env.step(torch.from_numpy(act).clamp(-T.C.CLIP_A, T.C.CLIP_A).to(a.device)); falls += int(te.sum())
    if i == 49: p0 = pos()
print(f"mjlab: maanga {a.vx} m/s, mila {[round(x, 3) for x in ((pos() - p0).norm(dim=-1) / ((steps - 50) * env.step_dt)).tolist()]} m/s, gire {falls}")
