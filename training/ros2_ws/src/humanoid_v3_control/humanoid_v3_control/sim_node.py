"""Nakli robot: MuJoCo. Asli robot (can_node / motion board) jaise hi topic, isliye policy_node ko farak nahi pata.
Shuru mein robot rassi (elastic band) se latka rehta hai. `walk` ke 2 s baad rassi khul jaati hai."""
from . import common
import numpy as np
import mujoco
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from params import JOINTS

NAMES = [j.name for j in JOINTS]


class SimNode(Node):
    def __init__(self):
        super().__init__("sim_node"); self.view = self.declare_parameter("view", False).value; self.band_on = self.declare_parameter("band", True).value
        self.m = mujoco.MjModel.from_xml_path(str(common.ROOT / "robot" / "humanoid_v3_scene.xml")); self.m.opt.timestep = .001; self.d = mujoco.MjData(self.m); self.kp = self.m.actuator_gainprm[:, 4].copy(); self.rng = np.random.default_rng(0)
        self.js = self.create_publisher(JointState, "joint_states", qos_profile_sensor_data); self.imu = self.create_publisher(Imu, "imu/data", qos_profile_sensor_data); self.odom = self.create_publisher(Odometry, "sim/odom", 1)
        self.create_subscription(JointState, "joint_command", self.on_cmd, 1); self.create_subscription(String, "robot_mode", self.on_mode, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); self.create_service(Trigger, "~/reset", self.srv_reset)
        self.v = None
        if self.view: from mujoco import viewer; self.v = viewer.launch_passive(self.m, self.d)
        self.reset(); self.create_timer(.005, self.tick)

    def reset(self): mujoco.mj_resetDataKeyframe(self.m, self.d, 0); self.d.qpos[2] += .03; self.mode, self.band, self.t_walk, self.t_cmd = "damp", self.band_on, None, 0.; self.k = 0
    def srv_reset(self, _, r): self.reset(); r.success = True; return r
    def on_mode(self, m):
        self.mode = m.data
        if m.data == "walk": self.t_walk = self.d.time
        if m.data == "damp" and self.d.qpos[2] > .7: self.band = self.band_on

    def on_cmd(self, m):
        i = {n: k for k, n in enumerate(m.name)}; self.d.ctrl[:] = [m.position[i[n]] for n in NAMES]; self.t_cmd = self.d.time

    def tick(self):
        m, d = self.m, self.d; on = self.mode != "damp" and d.time - self.t_cmd < .1 or self.mode == "hold"; m.actuator_gainprm[:, 4] = self.kp * on                # command 100 ms band = dheela
        if self.t_walk and d.time - self.t_walk > 2.: self.band = False
        d.xfrc_applied[1] = 0
        if self.band: d.xfrc_applied[1, 2] = np.clip(9000 * (.875 - d.qpos[2]) - 900 * d.qvel[2], 0, 900); d.xfrc_applied[1, :2] = -300 * d.qpos[:2] - 80 * d.qvel[:2]; r = np.zeros(3); mujoco.mju_quat2Vel(r, d.qpos[3:7], 1.); r[2] = 0; d.xfrc_applied[1, 3:] = -250 * r - 20 * d.qvel[3:6]
        mujoco.mj_step(m, d, 5); s = self.get_clock().now().to_msg(); n = self.rng.normal
        j = JointState(); j.header.stamp = s; j.name = NAMES; j.position = d.qpos[7:].tolist(); j.velocity = (d.qvel[6:] + n(0, .05, 29)).tolist(); j.effort = d.actuator_force.tolist(); self.js.publish(j)
        i = Imu(); i.header.stamp = s; i.header.frame_id = "imu_link"; w = d.qvel[3:6] + n(0, .02, 3); a = d.sensor("imu_lin_acc").data; q = d.qpos[3:7]
        i.orientation.w, i.orientation.x, i.orientation.y, i.orientation.z = map(float, q); i.angular_velocity.x, i.angular_velocity.y, i.angular_velocity.z = map(float, w); i.linear_acceleration.x, i.linear_acceleration.y, i.linear_acceleration.z = map(float, a); self.imu.publish(i)
        self.k += 1
        if self.k % 10 == 0:
            o = Odometry(); o.header.stamp = s; o.header.frame_id = "odom"; o.child_frame_id = "pelvis"; p = o.pose.pose; p.position.x, p.position.y, p.position.z = map(float, d.qpos[:3]); p.orientation = i.orientation; self.odom.publish(o)
        if self.v and self.k % 4 == 0: self.v.sync()


def main():
    rclpy.init(); n = SimNode()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
