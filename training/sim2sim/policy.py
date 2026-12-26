"""ONNX policy chalane wala chhota class. sim2sim, ROS 2 node, sab yahi use karte hain. (numpy + onnxruntime, torch nahi chahiye)"""
import sys
from pathlib import Path
import numpy as np
import onnxruntime as ort
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "robot"))
import contract as C  # noqa: E402

DT = 0.02


class Policy:
    def __init__(self, path):
        o = ort.SessionOptions(); o.intra_op_num_threads = 1
        self.s = ort.InferenceSession(str(path), o, providers=["CPUExecutionProvider"]); self.i = self.s.get_inputs()[0]
        assert self.i.shape[-1] == C.OBS_DIM, f"policy {self.i.shape[-1]} observation maangti hai, contract {C.OBS_DIM} deta hai"
        self.reset()

    def reset(self): self.phase, self.a, self.cmd = 0.0, np.zeros(C.NJ, np.float32), np.zeros(3)

    def step(self, ang_vel, gravity, cmd, q, dq):
        """q, dq: 21 policy joints. wapas: saare 29 joint ka target angle (rad)"""
        lim = np.array([C.CMD_MAX[k] for k in ("vx", "vy", "wz")]); c = np.clip(cmd, lim[:, 0], lim[:, 1])
        self.cmd += np.clip(c - self.cmd, -1.0 * DT, 1.0 * DT)                     # jhatka nahi: 1 m/s^2
        use = self.cmd if np.linalg.norm(self.cmd) > .1 else np.zeros(3)           # training jaisa: bahut chhota command = khade raho
        self.phase = (self.phase + DT / C.GAIT_T) % 1.0
        o = C.make_obs(ang_vel, gravity, use, self.phase, q, dq, self.a)[None]
        self.a = np.clip(self.s.run(None, {self.i.name: o})[0][0], -C.CLIP_A, C.CLIP_A).astype(np.float32)
        t = C.Q0_ALL.astype(float).copy(); t[C.IDX] = C.target(self.phase, use, self.a); return t
