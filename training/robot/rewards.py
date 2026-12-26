"""Ek hi reward teeno trainer ke liye (CPU, mjlab, Isaac Lab). Sab torch tensor, n = robot ki ginti.

s = dict(
  grav (n,3) gravity pelvis frame mein | vel (n,3) world speed, heading frame mein | w (n,3) angular velocity, body
  h (n) pelvis ki oonchai zameen se | q, dq, dq_prev (n,21) | tau (n,21) joint torque | force (n,2) pair par zameen ka bal, N
  foot_z (n,2) talwe ki oonchai | foot_v (n,2,2) talwe ki xy speed | foot_n (n,2,2) talwe ke normal ka xy hissa
  a, a1, a2 (n,21) abhi ka aur pichhle do action | cmd (n,3) | phase (n) | dt)
"""
import numpy as np
import torch
import contract as C
from params import JOINTS

WEIGHTS = dict(
    alive=.3, lin=3.0, ang=1.0,                                  # kaam: khade raho, command ki speed pakdo
    ref=1.5, gait=.6, swing=-60., slip=-.25, foot_flat=-.6, hard=-2e-3,   # chaal: ghadi ke hisaab se pair, 7 cm uthao, phislo mat, patko mat
    upright=-3., height=-15., vz=-.8, wxy=-.05,                   # shareer seedha aur sthir
    dq=-1e-3, ddq=-1.5e-7, act=-.01, act2=-.005, heat=-.02,       # naram chaal, motor thanda
    lim=-4., hip=-.8, arm=-.35, ankle_r=-.4, stand=-.5, fall=-4.)
# ye saza shuru mein kam, phir poori. warna robot jaldi girna seekh leta hai
SOFT = {"dq", "ddq", "act", "act2", "heat", "hip", "arm", "ankle_r", "foot_flat", "stand"}
WARMUP_STEPS = 20000

_J = [j for j in JOINTS if j.policy]
_N = [j.name for j in _J]
_ids = lambda *k: [i for i, x in enumerate(_N) if any(y in x for y in k)]
LEG = C.LEG.tolist()
HIP, ARM, AR = _ids("hip_yaw", "hip_roll"), _ids("shoulder", "elbow", "waist"), _ids("ankle_roll")
_mid, _h = np.array([(j.lo + j.hi) / 2 for j in _J]), np.array([(j.hi - j.lo) / 2 for j in _J])
_const = {}


def _c(dev):
    if dev not in _const:
        t = lambda a: torch.as_tensor(np.asarray(a), dtype=torch.float32, device=dev)
        _const[dev] = dict(q0=t(C.Q0), lo=t(_mid - .95 * _h), hi=t(_mid + .95 * _h), cont=t([j.cont / (2. if "ankle" in j.name else 1.) for j in _J])   # takhne ki motor chhoti hai (10P), uski garmi ka vazan 4 guna
                          )
    return _const[dev]


def penalty_scale(step, start=.2): return min(1.0, start + step / WARMUP_STEPS)


def feet_phase(phase, moving):
    """(n,2) stance? aur swing kitna poora hua 0..1"""
    p = torch.stack([phase, (phase + .5) % 1], -1)
    return (p < C.STANCE) | ~moving[:, None], ((p - C.STANCE) / (1 - C.STANCE)).clamp(0, 1)


def terms(s):
    c = _c(s["q"].device); sq = lambda x: x.square(); cmd, v, w, g, dv = s["cmd"], s["vel"], s["w"], s["grav"], s["q"] - c["q0"]
    mv = cmd.norm(dim=-1) > C.CMD_EPS; st, sw = feet_phase(s["phase"], mv); con = s["force"] > 5.; still = (~mv).float()
    lift = C.LIFT * torch.sin(torch.pi * sw) * ~st; ref = torch.stack([-lift, 2 * lift, -lift], -1).flatten(1)                 # contract.step_offset wala kadam
    r = dict(
        alive=torch.ones_like(s["h"]),
        lin=torch.exp(-(sq(v[:, 0] - cmd[:, 0]) + sq(v[:, 1] - cmd[:, 1])) / .06), ang=torch.exp(-sq(w[:, 2] - cmd[:, 2]) / .15),
        ref=torch.exp(-sq(dv[:, LEG] - ref).sum(1) / .3), gait=torch.where(con == st, .5, -1.).sum(1), swing=(sq(s["foot_z"] - .07 * torch.sin(torch.pi * sw)) * ~st).sum(1),
        slip=(s["foot_v"].norm(dim=-1) * con).sum(1), foot_flat=sq(s["foot_n"]).sum((1, 2)) * 5, hard=(s["force"] - 1100).clamp(0, 1500).sum(1),
        upright=sq(g[:, :2]).sum(1), height=sq((.83 - s["h"]).clamp(min=0)) + sq((s["h"] - .86).clamp(min=0)), vz=sq(v[:, 2]), wxy=sq(w[:, :2]).sum(1),
        dq=sq(s["dq"]).sum(1), ddq=sq((s["dq"] - s["dq_prev"]) / s["dt"]).sum(1), act=sq(s["a"] - s["a1"]).sum(1), act2=sq(s["a"] - 2 * s["a1"] + s["a2"]).sum(1),
        heat=sq(s["tau"] / c["cont"]).sum(1), lim=((c["lo"] - s["q"]).clamp(min=0) + (s["q"] - c["hi"]).clamp(min=0)).sum(1),
        hip=sq(dv[:, HIP]).sum(1) * 2, arm=sq(dv[:, ARM]).sum(1), ankle_r=sq(dv[:, AR]).sum(1),
        stand=(dv.abs().sum(1) * .3 + sq(s["dq"]).sum(1) * .02) * still)
    return r
