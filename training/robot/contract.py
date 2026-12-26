"""Policy ka contract: kaunsa number kis jagah jaata hai. CPU trainer, mjlab, Isaac Lab, sim2sim aur ROS 2 node sab yehi use karte hain.

Observation (74):
  0:3    base angular velocity, pelvis IMU frame (rad/s)
  3:6    gravity ki disha, pelvis frame (seedha khada = 0, 0, -1)
  6:9    command: vx, vy (m/s), wz (rad/s)
  9:11   chaal ki ghadi: sin, cos. Khade rehne ke command par dono 0
  11:32  joint position - q0 (21 policy joints)
  32:53  joint velocity (21)
  53:74  pichhla action (21)
Action (21): q_target = q0 + 0.25 * action
"""
import numpy as np
from params import JOINTS, POLICY_JOINTS, BY_NAME, ACTION_SCALE

NJ = len(POLICY_JOINTS)
OBS_DIM = 11 + 3 * NJ
GAIT_T = 0.85          # ek poora chakkar (dono pair), second
STANCE = 0.58          # chakkar ka itna hissa pair zameen par
CMD_EPS = 0.05         # isse chhota command = khade raho
CMD_MAX = {"vx": (-0.3, 0.7), "vy": (-0.2, 0.2), "wz": (-0.5, 0.5)}   # isi range par train hua
CLIP_A = 8.0
IDX = np.array([i for i, j in enumerate(JOINTS) if j.policy])
Q0_ALL = np.array([j.q0 for j in JOINTS], np.float32)
Q0 = Q0_ALL[IDX]
KP = np.array([j.kp for j in JOINTS], np.float32); KD = np.array([j.kd for j in JOINTS], np.float32)
EFFORT = np.array([j.effort for j in JOINTS], np.float32)
VEL_FB = np.array([j.vel_fb_max for j in JOINTS], np.float32)[IDX]     # CAN feedback mein speed yahan kat jaati hai


def moving(cmd):
    return np.linalg.norm(cmd, axis=-1) > CMD_EPS


def phase_obs(phase, cmd):
    a = 2 * np.pi * np.asarray(phase); m = moving(cmd)
    return np.stack([np.sin(a) * m, np.cos(a) * m], -1).astype(np.float32)


def quat_rot_inv(q, v):
    """v (world) ko body frame mein. q = (w, x, y, z)"""
    w, u = q[..., :1], q[..., 1:]
    t = 2 * np.cross(u, v); return v - w * t + np.cross(u, t)


def make_obs(ang_vel, gravity, cmd, phase, q, dq, last_action):
    """q, dq: 21 policy joints, POLICY_JOINTS ke order mein"""
    dq = np.clip(dq, -VEL_FB, VEL_FB)
    return np.concatenate([ang_vel, gravity, cmd, phase_obs(phase, cmd), q - Q0, dq, last_action], -1).astype(np.float32)



LIFT = 0.25            # rad: hip -a, ghutna +2a, takhna -a  ->  pair seedha 7 cm upar
LEG = np.array([POLICY_JOINTS.index(f"{s}_{k}_joint") for s in ("left", "right") for k in ("hip_pitch", "knee", "ankle_pitch")])


def step_offset(phase, cmd):
    """(n,21) rad. gait clock ka chhota kadam. baayan pair phase 0 se zameen par, daayan aadha chakkar baad"""
    p = np.stack([np.asarray(phase), (np.asarray(phase) + .5) % 1], -1); sw = np.clip((p - STANCE) / (1 - STANCE), 0, 1); a = LIFT * np.sin(np.pi * sw) * moving(cmd)[..., None]
    o = np.zeros((*a.shape[:-1], NJ), np.float32); o[..., LEG] = np.stack([-a, 2 * a, -a], -1).reshape(*a.shape[:-1], 6); return o


def target(phase, cmd, action):
    """policy ka action -> 21 joint ka target angle. sab tool yahi use karte hain"""
    return Q0 + step_offset(phase, cmd) + ACTION_SCALE * action


# baayan-daayan mirror
def _mirror_joints():
    perm, sign = [], []
    for n in POLICY_JOINTS:
        o = n.replace("left_", "R_").replace("right_", "left_").replace("R_", "right_")
        perm.append(POLICY_JOINTS.index(o)); sign.append(1.0 if BY_NAME[n].axis == (0, 1, 0) else -1.0)
    return np.array(perm), np.array(sign, np.float32)


J_PERM, J_SIGN = _mirror_joints()
OBS_PERM = np.concatenate([np.arange(11)] + [11 + k * NJ + J_PERM for k in range(3)])
OBS_SIGN = np.concatenate([[-1, 1, -1, 1, -1, 1, 1, -1, -1, -1, -1], J_SIGN, J_SIGN, J_SIGN]).astype(np.float32)
