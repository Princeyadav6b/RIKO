"""Asli motor: SocketCAN (Linux) par RobStride. BENCH TEST ke liye: ek motor, ek pair, ya ek haath.
Poore robot par ye kaam motion board (STM32H723) karega, isi hisaab (joint_map.py, robstride.py) ko C mein likh kar.

  sudo ip link set can0 up type can bitrate 1000000 && sudo ifconfig can0 txqueuelen 1000
  ros2 run humanoid_v3_control can_node --ros-args -p joints:=[left_knee_joint] -p buses:=['1:can0'] -p effort:=10.0

joints: jo sach mein lage hain. baaki joint home pose par "nakli" dikhaye jaate hain. takhna: pitch aur roll dono saath likhein.
"""
from . import common
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import joint_map as JM
import robstride as RS
from params import JOINTS, P, BY_NAME

NAMES = [j.name for j in JOINTS]; Q0 = {j.name: j.q0 for j in JOINTS}


def motors_of(joints):
    out = []
    for j in joints:
        s = j.split("_")[0]; out += [f"{s}_ankle_A", f"{s}_ankle_B"] if "ankle" in j else [j.replace("_joint", "")]
    return sorted(set(out))


class CanNode(Node):
    def __init__(self):
        super().__init__("can_node"); import can
        J = list(self.declare_parameter("joints", ["left_knee_joint"]).value); B = dict(b.split(":") for b in self.declare_parameter("buses", ["1:can0"]).value); self.eff = self.declare_parameter("effort", 10.).value; rate = self.declare_parameter("rate", 200.).value; ifc = self.declare_parameter("interface", "socketcan").value
        self.joints = J; self.mot = motors_of(J); self.info = {m: (P["can"][m][0], P["can"][m][1], JM.MODEL[m]) for m in self.mot}
        self.bus = {int(k): can.interface.Bus(channel=v, interface=ifc) for k, v in B.items()}; self.can = can; self.by = {(b, i): (m, t) for m, (b, i, t) in self.info.items()}
        self.fb, self.t_fb, self.mode, self.cmd, self.t_cmd = {}, {}, "damp", None, 0.
        for m, (b, i, t) in self.info.items():
            for f in RS.setup(i, min(self.eff, JM.LIM[m])): self.send(b, f)
        self.js = self.create_publisher(JointState, "joint_states", qos_profile_sensor_data); self.create_subscription(JointState, "joint_command", self.on_cmd, 1); self.create_subscription(String, "robot_mode", lambda s: setattr(self, "mode", s.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); self.create_timer(1 / rate, self.tick)

    def send(self, b, f): self.bus[b].send(self.can.Message(arbitration_id=f[0], data=f[1], is_extended_id=True), timeout=.002)
    def now(self): return self.get_clock().now().nanoseconds * 1e-9
    def on_cmd(self, m): self.cmd = dict(zip(m.name, m.position)); self.t_cmd = self.now()

    def tick(self):
        for b, bus in self.bus.items():
            while (r := bus.recv(0)) is not None:
                k = self.by.get((b, r.arbitration_id >> 8 & 0xFF)) if r.is_extended_id else None; f = RS.feedback(r.arbitration_id, bytes(r.data), k[1]) if k and len(r.data) == 8 else None
                if f:
                    self.fb[k[0]] = f; self.t_fb[k[0]] = self.now()
                    if f["faults"] or f["temp"] > 90: self.get_logger().error(f"{k[0]}: {f['faults']} {f['temp']} C", throttle_duration_sec=1.)
        t = self.now(); dead = [m for m in self.mot if t - self.t_fb.get(m, 0.) > .1]          # 100 ms se jawab nahi
        if dead: self.get_logger().error(f"motor jawab nahi de rahe: {dead}", throttle_duration_sec=1.)
        on = self.cmd and t - self.t_cmd < .1 and self.mode != "damp" and not dead
        full = JM.joint_to_motor(Q0, Q0); fb = {m: ((self.fb[m]["q"], self.fb[m]["dq"], self.fb[m]["tau"]) if m in self.fb else (full[m][0], 0., 0.)) for m in JM.MOTORS}; q, dq, tau = JM.motor_to_joint(fb)
        c = JM.joint_to_motor({**Q0, **(self.cmd if on else {})}, q)
        for m, (b, i, t) in self.info.items(): a = c[m]; self.send(b, RS.control(i, t, a[0], 0., a[2] if on else 0., a[3], 0.))
        if dead: return                                                                      # purani position mat bhejo. policy_node 100 ms mein DAMP kar dega
        j = JointState(); j.header.stamp = self.get_clock().now().to_msg(); j.name = NAMES; j.position, j.velocity, j.effort = [[float(x[n]) for n in NAMES] for x in (q, dq, tau)]; self.js.publish(j)

    def close(self):
        for m, (b, i, t) in self.info.items(): self.send(b, RS.stop(i))


def main():
    rclpy.init(); n = CanNode()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: n.close(); rclpy.ok() and rclpy.shutdown()
