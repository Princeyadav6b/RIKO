"""Dimaag: 50 Hz par trained policy.

  sunta hai : /joint_states, /imu/data, /cmd_vel
  bhejta hai: /joint_command (29 joint ka target angle), /robot_mode ("damp" | "hold" | "walk")
  service   : /policy_node/stand, /walk, /damp

DAMP (motor dheela, sirf damping) -> stand -> 3 s mein home pose -> HOLD -> walk -> WALK. Kuch bhi galat ho to DAMP.
"""
from . import common
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from params import JOINTS
from policy import DT, C, Policy

NAMES = [j.name for j in JOINTS]; LO, HI = np.array([j.lo for j in JOINTS]), np.array([j.hi for j in JOINTS])


class PolicyNode(Node):
    def __init__(self):
        super().__init__("policy_node"); path = self.declare_parameter("policy", str(common.ROOT / "policy" / "walk.onnx")).value; self.stand_time = self.declare_parameter("stand_time", 3.0).value
        self.p = Policy(path); self.mode, self.q, self.dq, self.w, self.g = "damp", None, None, None, None; self.cmd, self.t_cmd, self.t_js, self.t_imu = np.zeros(3), 0., 0., 0.; self.late = 0
        self.create_subscription(JointState, "joint_states", self.on_js, qos_profile_sensor_data); self.create_subscription(Imu, "imu/data", self.on_imu, qos_profile_sensor_data); self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.pub = self.create_publisher(JointState, "joint_command", 1); self.pub_m = self.create_publisher(String, "robot_mode", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for n in ("stand", "walk", "damp"): self.create_service(Trigger, f"~/{n}", getattr(self, "srv_" + n))
        self.set_mode("damp"); self.create_timer(DT, self.tick); self.get_logger().info(f"policy {path}. pehle `stand`, phir `walk` service bulayein")

    def now(self): return self.get_clock().now().nanoseconds * 1e-9
    def set_mode(self, m, why=""):
        self.mode = m; self.pub_m.publish(String(data=m)); self.get_logger().info(f"mode: {m} {why}")

    def on_js(self, m):
        i = {n: k for k, n in enumerate(m.name)}
        if any(n not in i for n in NAMES): return
        k = [i[n] for n in NAMES]; self.q, self.dq, self.t_js = np.array(m.position)[k], np.array(m.velocity)[k], self.now()

    def on_imu(self, m):
        o = m.orientation; self.g = C.quat_rot_inv(np.array([[o.w, o.x, o.y, o.z]]), np.array([0, 0, -1.]))[0]; v = m.angular_velocity; self.w = np.array([v.x, v.y, v.z]); self.t_imu = self.now()

    def on_cmd(self, m): self.cmd, self.t_cmd = np.array([m.linear.x, m.linear.y, m.angular.z]), self.now()

    def srv_stand(self, _, r):
        if self.q is None or self.g is None: r.success, r.message = False, "joint_states ya imu nahi aa raha"
        elif self.g[2] > -.85: r.success, r.message = False, "robot seedha nahi hai"
        else: self.q_from, self.t0 = self.q.copy(), self.now(); self.set_mode("hold"); r.success, r.message = True, f"{self.stand_time} s mein khada hoga"
        return r

    def srv_walk(self, _, r):
        ok = self.mode == "hold" and self.now() - self.t0 > self.stand_time; r.success, r.message = ok, "walk" if ok else "pehle stand karein aur poora hone dein"
        if ok: self.p.reset(); self.cmd[:] = 0; self.set_mode("walk")
        return r

    def srv_damp(self, _, r): self.set_mode("damp", "(user)"); r.success = True; return r

    def tick(self):
        if self.mode == "damp" or self.q is None: return
        t = self.now()
        if t - min(self.t_js, self.t_imu) > .1: return self.set_mode("damp", "sensor data 100 ms se band")
        if self.g[2] > -.6: return self.set_mode("damp", "robot gir raha hai")
        if self.mode == "hold": s = min(1., (t - self.t0) / self.stand_time); s = s * s * (3 - 2 * s); q = self.q_from + s * (C.Q0_ALL - self.q_from)
        else: q = self.p.step(self.w, self.g, self.cmd if t - self.t_cmd < .5 else np.zeros(3), self.q[C.IDX], self.dq[C.IDX])
        m = JointState(); m.header.stamp = self.get_clock().now().to_msg(); m.name = NAMES; m.position = np.clip(q, LO, HI).tolist(); self.pub.publish(m)


def main():
    rclpy.init(); n = PolicyNode()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        if rclpy.ok(): n.set_mode("damp", "(node band)"); rclpy.shutdown()
