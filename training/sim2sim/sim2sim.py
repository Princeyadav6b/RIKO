"""Trained policy ko poore MuJoCo model mein chalao: sookhi ragad, tight solver, 1 ms physics, CAN ki deri aur asli frame ki rounding.
Training wale code se koi cheez nahi li, sirf contract.py. Yahan gire to asli robot par bhi giregi.

  python sim2sim.py --policy ../policy/walk.onnx --vx 0.5                 # number print
  python sim2sim.py --policy ../policy/walk.onnx --view                   # window (screen chahiye)
  python sim2sim.py --policy ../policy/walk.onnx --video walk.mp4 --script demo
  python sim2sim.py --policy ../policy/walk.onnx --exam                   # poora test: speed, dhakka, bojh, kam friction
"""
import argparse, json
from pathlib import Path
import mujoco, numpy as np
from policy import Policy, C, DT
import joint_map as JM
from params import JOINTS, P

ROBOT = Path(__file__).resolve().parent.parent / "robot"
NAMES = [j.name for j in JOINTS]; EFF = np.array([j.effort for j in JOINTS])
CONT = {m: P["motors"][k]["cont"] for m, k in JM.MODEL.items()}
DEMO = [(0, (0, 0, 0)), (2, (.3, 0, 0)), (5, (.5, 0, 0)), (10, (.5, 0, .4)), (14, (0, .15, 0)), (17, (-.25, 0, 0)), (20, (0, 0, 0))]


def run(policy, T=10., cmd=(.5, 0, 0), script=None, h=.001, delay=.0045, mu=None, load=0., push=None, seed=0, noise=1., slope=0., side=0., imu=0., hook=None, volt=None, kp=1.):
    m = mujoco.MjModel.from_xml_path(str(ROBOT / "humanoid_v3_scene.xml")); m.opt.timestep = h; rng = np.random.default_rng(seed)
    if mu: m.geom_friction[:, 0] = mu
    if load: m.body_mass[m.body("torso_link").id] += load
    if slope or side: s, y = np.radians(slope), np.radians(side); G = np.array([-np.sin(s), np.sin(y), -np.cos(s) * np.cos(y)]); m.opt.gravity[:] = 9.81 * G / np.linalg.norm(G)     # slope + = chadhai, side + = baayin taraf dhalaan
    if volt: m.actuator_gainprm[:, 7] = volt
    m.actuator_gainprm[:, 4] *= kp
    d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0); mujoco.mj_forward(m, d); p = policy; p.reset(); n = round(DT / h); nd = round(delay / h)
    bias = noise * rng.uniform(-.01, .01, C.NJ); tgt = C.Q0_ALL.astype(float).copy(); buf = [tgt.copy()] * (nd + 1); rows, tm = [], []; base = m.body("pelvis").id; gb = noise * rng.uniform(-.02, .02, 3); gb[0] += np.sin(np.radians(imu)); down = m.opt.gravity / 9.81      # IMU hamesha asli gravity batata hai, zameen ki dhalaan nahi
    for k in range(int(T / DT)):
        t = k * DT; c = cmd if script is None else [v for s, v in script if s <= t][-1]
        quat = d.qpos[3:7].copy(); g = C.quat_rot_inv(quat[None], down)[0] + gb + noise * rng.normal(0, .01, 3); w = d.qvel[3:6] + noise * rng.normal(0, .05, 3)
        q = d.qpos[7:][C.IDX] + bias; dq = d.qvel[6:][C.IDX] + noise * rng.normal(0, .15, C.NJ)
        tgt = p.step(w, g, np.array(c, float), q, dq)
        if push and abs(t - push[0]) < DT / 2: d.qvel[:2] += push[1:3]
        for i in range(n):
            buf.append(tgt); d.ctrl[:] = buf[-1 - nd]; buf = buf[-nd - 2:]; mujoco.mj_step(m, d)
        tau = d.actuator_force.copy(); qj = dict(zip(NAMES, d.qpos[7:])); tm.append(JM.joint_tau_to_motor(qj, dict(zip(NAMES, tau))))
        yaw = np.arctan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]), 1 - 2 * (quat[2] ** 2 + quat[3] ** 2)); v = d.qvel[:2]
        rows.append([t, d.qpos[0], d.qpos[1], d.qpos[2], v[0] * np.cos(yaw) + v[1] * np.sin(yaw), -v[0] * np.sin(yaw) + v[1] * np.cos(yaw), d.qvel[5], *p.cmd, *tau, *d.qpos[7:], np.abs(d.actuator_force * d.qvel[6:]).sum()])
        if hook: hook(m, d, t, p)
        if d.qpos[2] < .5: break
    return np.array(rows), tm, d.qpos[2] >= .5


def report(R, tm, ok, skip=2.):
    a = R[R[:, 0] > skip] if len(R) * DT > skip + 1 else R; ms = {k: np.sqrt(np.mean([x[k] ** 2 for x in tm])) for k in tm[0]}
    hot = sorted(((ms[k] / CONT[k], k, ms[k]) for k in ms), reverse=True)[:4]
    return dict(ok=bool(ok), time=round(float(R[-1, 0]), 2), speed=[round(float(x), 3) for x in a[:, 4:7].mean(0)], command=[round(float(x), 3) for x in a[:, 7:10].mean(0)], pelvis_z=round(float(a[:, 3].mean()), 3),
                power_W=round(float(a[:, -1].mean())), hot={k: f"{v:.1f} N.m rms = {100 * r:.0f}% of continuous" for r, k, v in hot})


def exam(p, seeds=5):
    """har shart alag seed se. table print"""
    A = [("khade raho", dict(cmd=(0, 0, 0))), ("0.3 m/s", dict(cmd=(.3, 0, 0))), ("0.5 m/s", dict(cmd=(.5, 0, 0))), ("0.7 m/s", dict(cmd=(.7, 0, 0))), ("peeche 0.25", dict(cmd=(-.25, 0, 0))), ("side 0.15", dict(cmd=(0, .15, 0))),
         ("0.4 + mudo 0.4", dict(cmd=(.4, 0, .4))), ("dhakka side 0.4 m/s", dict(push=(5, 0, .4))), ("dhakka aage 0.5 m/s", dict(push=(5, .5, 0))), ("dhakka peeche 0.5 m/s", dict(push=(5, -.5, 0))), ("friction 0.4", dict(mu=.4)),
         ("4 kg bojh torso par", dict(load=4)), ("chadhai 3 deg", dict(slope=3)), ("chadhai 6 deg", dict(slope=6)), ("utraai 3 deg", dict(slope=-3)), ("utraai 6 deg", dict(slope=-6)), ("tirchhi zameen 5 deg", dict(side=5)), ("chadhai 6 par khada", dict(slope=6, cmd=(0, 0, 0))),
         ("IMU 2 deg aage tedha", dict(imu=2)), ("IMU 2 deg peeche tedha", dict(imu=-2)), ("deri 12 ms", dict(delay=.012)), ("battery 41 V", dict(volt=41.)), ("kp 15% kam", dict(kp=.85))]
    out = []
    for n, k in A:
        r = [report(*run(p, 10., seed=s, **k)) for s in range(seeds)]; good = sum(x["ok"] for x in r); v = np.mean([x["speed"] for x in r], 0); c = np.mean([x["command"] for x in r], 0); w = np.mean([x["power_W"] for x in r])
        out.append((n, good, seeds, *v, *c, w)); print(f"{n:24} {good}/{seeds} khada | command {c[0]:5.2f} {c[1]:5.2f} {c[2]:5.2f} | mila {v[0]:5.2f} {v[1]:5.2f} {v[2]:5.2f} | {w:4.0f} W", flush=True)
    return out


def video(p, path, T, script, cmd, size=(800, 600), fps=25):
    """frame seedhe file mein, RAM mein nahi. chahiye: pip install mediapy, aur ffmpeg"""
    import mediapy; st = {"n": 0}
    with mediapy.VideoWriter(path, (size[1], size[0]), fps=fps, qp=26) as w:
        def hook(m, d, t, pol):
            if "r" not in st:
                m.vis.global_.offwidth, m.vis.global_.offheight = size; st["r"] = mujoco.Renderer(m, size[1], size[0]); c = st["c"] = mujoco.MjvCamera(); c.distance, c.elevation, c.azimuth = 2.7, -8, 135; st["l"] = d.qpos[:3].copy(); m.light_dir[0] = np.array([-.2, .35, -1]) / 1.08
            st["l"] += .1 * (d.qpos[:3] - st["l"]); st["n"] += 1; m.light_pos[0] = [st["l"][0] + .5, st["l"][1] - 1, 3.5]     # light robot ke saath
            if (st["n"] - 1) % round(1 / DT / fps): return
            st["c"].lookat[:] = [st["l"][0], st["l"][1], .84]; st["r"].update_scene(d, st["c"]); w.add_image(st["r"].render())
        return run(p, T, cmd, script, hook=hook)


if __name__ == "__main__":
    a = argparse.ArgumentParser(); A = a.add_argument
    A("--policy", default=str(ROBOT.parent / "policy" / "walk.onnx")); A("--vx", type=float, default=.5); A("--vy", type=float, default=0); A("--wz", type=float, default=0); A("--time", type=float, default=10)
    A("--exam", action="store_true"); A("--seeds", type=int, default=5); A("--view", action="store_true"); A("--video"); A("--script", choices=["demo"]); A("--csv"); a = a.parse_args(); p = Policy(a.policy); sc = DEMO if a.script else None; T = 22. if a.script else a.time
    if a.exam: exam(p, a.seeds)
    elif a.video: print(json.dumps(report(*video(p, a.video, T, sc, (a.vx, a.vy, a.wz))), indent=1))
    elif a.view:
        import mujoco.viewer, time; v = {}
        def hook(m, d, t, pol):
            if not v: v["v"] = mujoco.viewer.launch_passive(m, d); v["t"] = time.time()
            v["v"].sync(); time.sleep(max(0, v["t"] + t - time.time()))
        run(p, T, (a.vx, a.vy, a.wz), sc, hook=hook)
    else:
        R, tm, ok = run(p, T, (a.vx, a.vy, a.wz), sc); print(json.dumps(report(R, tm, ok), indent=1))
        if a.csv: np.savetxt(a.csv, R, delimiter=",", header=",".join(["t", "x", "y", "z", "vx", "vy", "wz", "cmd_vx", "cmd_vy", "cmd_wz", *("tau_" + n for n in NAMES), *("q_" + n for n in NAMES), "power"]), comments="")
