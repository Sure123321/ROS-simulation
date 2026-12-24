#!/usr/bin/env bash
set -e

pkill -f "robot_state_publisher|joint_state_publisher|rviz2|hold_all_joints_pose" || true
source /opt/ros/humble/setup.bash
source /home/sure3334/ros2_ws/install/setup.bash

xacro /home/sure3334/ros2_ws/src/ROS-simulation/urdf/tabletop_ur5e.urdf.xacro > /tmp/tabletop_ur5e.urdf

python3 - <<'PY'
import math, subprocess, time, textwrap, xml.etree.ElementTree as ET
import numpy as np
import yaml

with open("/tmp/tabletop_ur5e.urdf", "r", encoding="utf-8") as f:
    urdf_xml = f.read()

root = ET.fromstring(urdf_xml)
joints = []
all_movable_joints = []
for j in root.findall("joint"):
    jname = j.attrib["name"]
    jtype = j.attrib.get("type", "fixed")
    if jtype in ("revolute", "continuous", "prismatic"):
        all_movable_joints.append(jname)
    parent = j.find("parent").attrib["link"]
    child = j.find("child").attrib["link"]
    orig = j.find("origin")
    xyz = [float(v) for v in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
    rpy = [float(v) for v in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
    axis_el = j.find("axis")
    axis = [float(v) for v in axis_el.attrib.get("xyz", "0 0 1").split()] if axis_el is not None else [0.0, 0.0, 1.0]
    joints.append({
        "name": jname, "type": jtype, "parent": parent, "child": child,
        "xyz": np.array(xyz, dtype=float), "rpy": np.array(rpy, dtype=float), "axis": np.array(axis, dtype=float)
    })

def rpy_to_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx

def make_tf(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_mat(rpy[0], rpy[1], rpy[2])
    T[:3, 3] = xyz
    return T

def axis_angle_mat(axis, theta):
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return np.eye(3)
    u = axis / n
    x, y, z = u
    c, s = math.cos(theta), math.sin(theta)
    C = 1.0 - c
    return np.array([
        [c + x*x*C, x*y*C - z*s, x*z*C + y*s],
        [y*x*C + z*s, c + y*y*C, y*z*C - x*s],
        [z*x*C - y*s, z*y*C + x*s, c + z*z*C]
    ])

child_to_joint = {j["child"]: j for j in joints}
chain = []
cur = "tool0"
while cur != "world" and cur in child_to_joint:
    j = child_to_joint[cur]
    chain.append(j)
    cur = j["parent"]
chain.reverse()
arm_joints = [j for j in chain if j["type"] in ("revolute", "continuous")]

def fk_tool0(q_vals):
    q_iter = iter(q_vals)
    T = np.eye(4)
    for j in chain:
        T = T @ make_tf(j["xyz"], j["rpy"])
        if j["type"] in ("revolute", "continuous"):
            q_val = next(q_iter)
            Tq = np.eye(4)
            Tq[:3, :3] = axis_angle_mat(j["axis"], q_val)
            T = T @ Tq
    return T

target_pos = np.array([1.20, 0.0, 1.80])
target_z = np.array([0.0, 0.0, -1.0])

best_q = None
best_err = 1e9
for seed in [
    np.array([-1.57, -1.1, 1.3, -1.76, 1.57, 1.57]),
    np.array([-1.20, -1.2, 1.4, -1.77, 1.57, 1.57]),
    np.array([-1.80, -1.0, 1.1, -1.68, 1.57, 1.57]),
]:
    q = seed[:len(arm_joints)].copy()
    lam = 1e-2
    eps = 1e-6
    max_step = 0.05
    for _ in range(3000):
        T = fk_tool0(q)
        pos_err = target_pos - T[:3, 3]
        rot_err = 3.0 * np.cross(T[:3, 2], target_z)
        err = np.concatenate([pos_err, rot_err])
        total_err = float(np.linalg.norm(pos_err) + np.linalg.norm(rot_err))
        if total_err < best_err:
            best_err = total_err
            best_q = q.copy()
        if np.linalg.norm(pos_err) < 1e-4 and np.linalg.norm(rot_err) < 1e-4:
            best_q = q.copy()
            break
        J = np.zeros((6, len(q)))
        for i in range(len(q)):
            dq = np.zeros(len(q))
            dq[i] = eps
            Tp = fk_tool0(q + dq)
            dp = (Tp[:3, 3] - T[:3, 3]) / eps
            dz = (Tp[:3, 2] - T[:3, 2]) / eps
            J[:3, i] = dp
            J[3:, i] = 3.0 * np.cross(dz, target_z)
        JT = J.T
        delta = JT @ np.linalg.solve(J @ JT + (lam ** 2) * np.eye(6), err)
        norm_d = np.linalg.norm(delta)
        if norm_d > max_step:
            delta = delta * (max_step / norm_d)
        q = (q + delta + math.pi) % (2 * math.pi) - math.pi

q = best_q
pose_map = {name: 0.0 for name in all_movable_joints}
for j, val in zip(arm_joints, q):
    pose_map[j["name"]] = float(val)

params_data = {
    "/robot_state_publisher": {
        "ros__parameters": {
            "robot_description": urdf_xml
        }
    }
}
with open("/tmp/rsp_params.yaml", "w", encoding="utf-8") as f:
    yaml.safe_dump(params_data, f, allow_unicode=True, sort_keys=False)

hold_script = textwrap.dedent(f"""\
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class HoldAllJoints(Node):
    def __init__(self, names, positions):
        super().__init__("hold_all_joints_pose")
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.names = names
        self.positions = positions
        self.timer = self.create_timer(0.05, self.tick)

    def tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = self.positions
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = HoldAllJoints({list(pose_map.keys())!r}, {list(pose_map.values())!r})
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
""")

with open("/tmp/hold_init_pose.py", "w", encoding="utf-8") as f:
    f.write(hold_script)

rsp = subprocess.Popen([
    "ros2", "run", "robot_state_publisher", "robot_state_publisher",
    "--ros-args", "--params-file", "/tmp/rsp_params.yaml"
])
time.sleep(0.5)
holder = subprocess.Popen(["python3", "/tmp/hold_init_pose.py"])
rviz = subprocess.Popen([
    "rviz2", "-d", "/home/sure3334/ros2_ws/src/ROS-simulation/rviz/tabletop_view.rviz"
])
try:
    rviz.wait()
finally:
    for p in (rsp, holder, rviz):
        if p.poll() is None:
            p.terminate()
    time.sleep(0.5)
    for p in (rsp, holder, rviz):
        if p.poll() is None:
            p.kill()
PY
