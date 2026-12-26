"""Joint <-> motor hisaab. Policy joint par sochti hai, CAN par motor hai.

  hip roll, hip pitch, ghutna : 2.5:1 planetary. q_motor = 2.5 q_joint, kp_motor = kp_joint / 2.5^2
  takhna                      : 2 motor crank + rod se. poori linkage yahan solve hoti hai
  baaki                       : seedha

  cmd = joint_to_motor(q_des, q, dq)     -> {motor: (q, dq, kp, kd, tau_ff)} RobStride "operation control" frame ke liye
  q, dq, tau = motor_to_joint(...)       -> feedback se joint
SIGN/ZERO: motor kis taraf mount hai aur uska zero kahan hai, ye asli robot par ek-ek joint hila kar bharna hai (SIGN, OFFSET).
"""
import math
import numpy as np
from params import JOINTS, P, BY_NAME

GEARED = {j.name: float(j.gear) for j in JOINTS if j.n_motors == 1}
MOTORS = list(P["can"])                                   # CAN ke naam: left_knee, left_ankle_A ...
SIGN = {m: 1.0 for m in MOTORS}                            # asli robot par bharein
OFFSET = {m: 0.0 for m in MOTORS}                          # rad, motor side
MODEL = {m: BY_NAME[(m.replace("_A", "_pitch").replace("_B", "_roll") if "ankle" in m else m) + "_joint"].motor for m in MOTORS}                              # RS04, 10P ...
LIM = {m: P["motors"][k]["peak"] for m, k in MODEL.items()}

# ---- takhna linkage (CAD se, mm). frame: x aage, y bahar ki taraf (dono pair ke liye), z upar, origin takhne par ----
CR = 36.0                                                  # crank
MOTOR = {"A": (-6.0, 294.0), "B": (-6.0, 234.0)}           # motor centre (x, z)
YROD = {"A": 55.7, "B": -57.6}                             # rod ka upar wala sira (crank) kitna bahar / andar
YFOOT = {"A": 33.0, "B": -33.0}                            # rod ka neeche wala sira (pair)
BALL = (-42.0, -18.0)                                      # pair par ball joint (x, z)


def _crank(k, p, r):
    """crank angle (rad) jab takhna pitch p, roll r (bahar ki taraf +) par ho"""
    y, yf = YROD[k], YFOOT[k]; bx, bz = BALL; mx, mz = MOTOR[k]
    ax0, az0 = mx - CR, mz                                  # shuruaati crank sira: peeche ki taraf
    L2 = (ax0 - bx) ** 2 + (az0 - bz) ** 2 + (y - yf) ** 2
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    y1, z1 = cr * yf - sr * bz, sr * yf + cr * bz             # pehle roll (x axis), phir pitch (y axis)
    x2, z2 = cp * bx + sp * z1, -sp * bx + cp * z1
    dx, dz, dy = x2 - mx, z2 - mz, y1 - y
    # crank sira = m + CR(-cos t, sin t) ; |sira - ball| = L
    C = (CR * CR + dx * dx + dz * dz + dy * dy - L2) / (2 * CR)
    # -dx cos t + dz sin t = C
    h = math.hypot(dx, dz); ph = math.atan2(dz, -dx); c = max(-1.0, min(1.0, C / h))
    t = min((ph + math.acos(c), ph - math.acos(c)), key=lambda v: abs((v + math.pi) % (2 * math.pi) - math.pi))
    return (t + math.pi) % (2 * math.pi) - math.pi


def ankle_ik(p, r): return np.array([_crank("A", p, r), _crank("B", p, r)])


def ankle_jac(p, r, h=1e-4):
    return np.stack([(ankle_ik(p + h, r) - ankle_ik(p - h, r)) / (2 * h), (ankle_ik(p, r + h) - ankle_ik(p, r - h)) / (2 * h)], 1)


def ankle_fk(m, guess=(0.0, 0.0)):
    x = np.array(guess, float)
    for _ in range(12):
        e = ankle_ik(*x) - m
        if np.abs(e).max() < 1e-7: break
        x -= np.linalg.solve(ankle_jac(*x), e)
    return x


def _side(s): return 1.0 if s == "left" else -1.0           # roll: robot ka +x axis -> "bahar ki taraf"


def joint_to_motor(q_des, q, kp=None, kd=None, tau_ff=None):
    """dicts (joint naam) -> {motor: (q, dq, kp, kd, tau)}; torque had bhi yahin nahi, motor ke limit_torque parameter mein lagayein"""
    kp = kp or {j.name: j.kp for j in JOINTS}; kd = kd or {j.name: j.kd for j in JOINTS}; ff = tau_ff or {}; out = {}
    for n, g in GEARED.items():
        m = n.replace("_joint", ""); s = SIGN[m]
        out[m] = (s * q_des[n] * g + OFFSET[m], 0.0, kp[n] / g ** 2, kd[n] / g ** 2, s * ff.get(n, 0.0) / g)
    for side in ("left", "right"):
        s = _side(side); a, b = f"{side}_ankle_pitch_joint", f"{side}_ankle_roll_joint"
        t = ankle_ik(q_des[a], s * q_des[b]); J = ankle_jac(q[a], s * q[b]); f = np.linalg.solve(J.T, [ff.get(a, 0.0), s * ff.get(b, 0.0)])
        for i, k in enumerate("AB"):
            m = f"{side}_ankle_{k}"; out[m] = (SIGN[m] * t[i] + OFFSET[m], 0.0, P["ankle"]["motor_kp"], P["ankle"]["motor_kd"], SIGN[m] * f[i])
    return out


def motor_to_joint(fb, guess=None):
    """fb: {motor: (q, dq, tau)} -> (q, dq, tau) dicts, joint par"""
    q, dq, tau = {}, {}, {}
    for n, g in GEARED.items():
        m = n.replace("_joint", ""); a, b, c = fb[m]; s = SIGN[m]; q[n], dq[n], tau[n] = s * (a - OFFSET[m]) / g, s * b / g, s * c * g
    for side in ("left", "right"):
        s = _side(side); ms = [f"{side}_ankle_{k}" for k in "AB"]; v = np.array([[SIGN[m] * (fb[m][0] - OFFSET[m]), SIGN[m] * fb[m][1], SIGN[m] * fb[m][2]] for m in ms])
        a, b = f"{side}_ankle_pitch_joint", f"{side}_ankle_roll_joint"; g0 = (guess[a], s * guess[b]) if guess else (0, 0)
        p, r = ankle_fk(v[:, 0], g0); J = ankle_jac(p, r); d = np.linalg.solve(J, v[:, 1]); t = J.T @ v[:, 2]
        q[a], q[b], dq[a], dq[b], tau[a], tau[b] = p, s * r, d[0], s * d[1], t[0], s * t[1]
    return q, dq, tau


def joint_tau_to_motor(q, tau):
    """joint torque -> har motor ka torque (sim2sim mein motor overload dekhne ke liye)"""
    o = {n.replace("_joint", ""): tau[n] / g / (P["gear_eff"] if g > 1 else 1) for n, g in GEARED.items()}
    for side in ("left", "right"):
        s = _side(side); a, b = f"{side}_ankle_pitch_joint", f"{side}_ankle_roll_joint"
        f = np.linalg.solve(ankle_jac(q[a], s * q[b]).T, [tau[a], s * tau[b]]); o[f"{side}_ankle_A"], o[f"{side}_ankle_B"] = f
    return o


def can_load(rate, frames=2, bits=128 + 29):
    """har bus par kitna % load. 29-bit ID + 8 byte = 128 bit + inter-frame 3, bit stuffing ke saath ~157 tak. command + jawab = 2 frame"""
    n = {}
    for m, (b, _) in P["can"].items(): n[b] = n.get(b, 0) + 1
    return {b: 100 * k * frames * bits * rate / 1e6 for b, k in sorted(n.items())}


if __name__ == "__main__":
    print("takhna: joint (deg) -> crank (deg)")
    for p, r in ((0, 0), (-30, 0), (20, 0), (0, 10), (-20, 10), (25, 15), (-45, -15)):
        print(f"  pitch {p:4} roll {r:4} -> A {math.degrees(ankle_ik(math.radians(p), math.radians(r))[0]):7.2f}  B {math.degrees(ankle_ik(math.radians(p), math.radians(r))[1]):7.2f}")
    rng = np.random.default_rng(0); w = 0
    for _ in range(300):
        q = {j.name: rng.uniform(j.lo, j.hi) for j in JOINTS}; c = joint_to_motor(q, q); tq = {j.name: rng.normal() * 10 for j in JOINTS}; dqj = {j.name: rng.normal() for j in JOINTS}
        mt = joint_tau_to_motor(q, tq); fb = {m: (v[0], 0, mt[m] * (P["gear_eff"] if P["motors"]["RS04"]["peak"] == LIM[m] else 1)) for m, v in c.items()}
        q2, _, t2 = motor_to_joint(fb); w = max(w, max(abs(q2[k] - q[k]) for k in q), max(abs(t2[k] - tq[k]) for k in q))
    print("joint -> motor -> joint wapas, sabse bada farak:", f"{w:.1e}")
    for hz in (1000, 500, 250): print(f"CAN load @ {hz} Hz:", {b: f"{v:.0f}%" for b, v in can_load(hz).items()})
