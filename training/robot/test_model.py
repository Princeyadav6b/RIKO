"""Model ki jaanch: CAD wale model se mass/FK/COM milta hai? motor model T-N curve par baithta hai? khada rehta hai?"""
import numpy as np, mujoco
from params import JOINTS, P
a = mujoco.MjModel.from_xml_path('cad_mass_model.xml'); b = mujoco.MjModel.from_xml_path('humanoid_v3_scene.xml'); u = mujoco.MjModel.from_xml_path('humanoid_v3.urdf')
print('mass  CAD %.3f  MJCF %.3f  URDF %.3f kg | joints %d actuators %d' % (a.body_mass.sum(), b.body_mass.sum(), u.body_mass.sum() + b.body('pelvis').mass[0], b.njnt - 1, b.nu))  # MuJoCo URDF mein pelvis ko zameen se jod deta hai, isliye alag joda
order = [b.joint(i).name for i in range(1, b.njnt)]; assert order == [j.name for j in JOINTS], 'joint order galat'
R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.]]); rng = np.random.default_rng(0); w = 0; wu = 0; O = np.array([0, .03, .87])
da, db, du = mujoco.MjData(a), mujoco.MjData(b), mujoco.MjData(u)
for _ in range(100):
    da.qpos[:] = 0; da.qpos[3] = 1; db.qpos[:] = 0; db.qpos[3] = 1
    for j in JOINTS:
        q = rng.uniform(j.lo, j.hi); db.qpos[b.joint(j.name).qposadr[0]] = q; du.qpos[u.joint(j.name).qposadr[0]] = q
        da.qpos[a.joint(j.cad).qposadr[0]] = (-1 if j.axis == (1, 0, 0) else 1) * q
    for m, d in ((a, da), (b, db), (u, du)): mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
    w = max(w, np.abs(R @ (da.subtree_com[0] - O) - db.subtree_com[0]).max())
    for j in JOINTS:
        n = 'torso_link' if j.cad == 'torso' else j.name.replace('_joint', '_link')
        w = max(w, np.abs(R @ (da.body(j.cad).xpos - O) - db.body(n).xpos).max())
        wu = max(wu, np.abs(du.body(n).xpos - (db.body(n).xpos - db.body('pelvis').xpos)).max())
print('sabse bada farak: CAD vs MJCF %.2g mm, URDF vs MJCF %.2g mm' % (w * 1e3, wu * 1e3))
# torque-speed: ghutne ko alag speed par poora torque maango
d = db; k = b.actuator('left_knee_joint').id; ja = b.joint('left_knee_joint')
print('ghutna (RS04 + 2.5:1), maximum torque vs speed:', end=' ')
for v in (0, 2, 4, 5, 6, 7, 8):
    mujoco.mj_resetDataKeyframe(b, d, 0); d.ctrl[k] = 50; d.qvel[ja.dofadr[0]] = v; mujoco.mj_forward(b, d); print('%g:%.0f' % (v, d.actuator_force[k]), end='  ')
print('(rad/s:N.m)')
# sirf PD par khada rehna (policy ke bina)
mujoco.mj_resetDataKeyframe(b, d, 0); mujoco.mj_forward(b, d); c = d.subtree_com[b.body('pelvis').id]
fx = .5 * (d.site('left_foot').xpos + d.site('right_foot').xpos); print('home pose: COM x %.1f mm, pair ke talwe ka beech %.1f mm, talwa z %.1f mm' % (c[0] * 1e3, fx[0] * 1e3, fx[2] * 1e3))
con = [(b.geom(x.geom1).name, b.geom(x.geom2).name) for x in d.contact if x.dist < 0]; print('home par takkar:', con)
t = 0
while t < 10 and d.qpos[2] > .5: mujoco.mj_step(b, d); t = d.time
print('PD par bina policy: %.2f s mein gira' % t if t < 10 else 'PD par bina policy 10 s khada raha')

# har motor ka kp, kd CAN frame mein samata hai? (har model ka scale alag hai, robstride.GAIN)
import joint_map as JM, robstride as RS
_q = {j.name: j.q0 for j in JOINTS}; _c = JM.joint_to_motor(_q, _q)
for _m in JM.MOTORS: RS.control(P["can"][_m][1], P["can"][_m][2] if len(P["can"][_m]) > 2 else JM.MODEL[_m], _c[_m][0], 0., _c[_m][2], _c[_m][3], 0.)
print("CAN gain:", len(JM.MOTORS), "motor theek")
