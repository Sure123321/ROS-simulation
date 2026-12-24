#!/usr/bin/env bash
set -e

pkill -9 -f gzserver || true
pkill -9 -f gzclient || true
pkill -9 -f robot_state_publisher || true
sleep 1

source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

export GAZEBO_MASTER_URI=http://127.0.0.1:11451
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH=/home/sure3334/ros2_ws/install/rh56dfx_description/share:/home/sure3334/ros2_ws/src:${GAZEBO_MODEL_PATH:-}
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:${GAZEBO_PLUGIN_PATH:-}

# 同步回 /tmp，兼容 URDF 中写死的路径
cp ~/ros2_ws/sim_config/ros2_controllers_with_hand.yaml /tmp/ros2_controllers_with_hand.yaml

cleanup() {
    echo "正在关闭仿真..."
    kill $GUI_PID $RQT_PID $RSP_PID $GZ_PID 2>/dev/null || true
    pkill -9 -f gzserver || true
    pkill -9 -f gzclient || true
}
trap cleanup EXIT INT TERM

echo "1/6 启动 gzserver..."
gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so /usr/share/gazebo-11/worlds/empty.world &
GZ_PID=$!
sleep 3

echo "2/6 启动 robot_state_publisher..."
ros2 run robot_state_publisher robot_state_publisher \
    --ros-args --params-file ~/ros2_ws/sim_config/rsp_params_with_hand.yaml &
RSP_PID=$!
sleep 2

echo "3/6 生成机械臂、控制器、红方块与坐标轴..."
ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity tabletop_ur10e
sleep 3

# 补回 3 个控制器的加载与激活
ros2 run controller_manager spawner joint_state_broadcaster
ros2 run controller_manager spawner joint_trajectory_controller
ros2 run controller_manager spawner hand_controller

ros2 run gazebo_ros spawn_entity.py -file ~/ros2_ws/sim_config/red_cube.sdf -entity red_cube
ros2 run gazebo_ros spawn_entity.py -file ~/ros2_ws/sim_config/world_axes.sdf -entity world_axes

echo "4/6 移动到 Home 点..."
python3 - << 'PYEOF'
import json, time, rclpy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

d = json.load(open("/home/sure3334/ros2_ws/home_pose.json"))
rclpy.init()
node = rclpy.create_node("auto_go_home")
arm_pub = node.create_publisher(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)
hand_pub = node.create_publisher(JointTrajectory, "/hand_controller/joint_trajectory", 10)

deadline = time.time() + 10.0
while time.time() < deadline and (arm_pub.get_subscription_count() == 0 or hand_pub.get_subscription_count() == 0):
    time.sleep(0.2)

arm_msg = JointTrajectory(
    joint_names=d["joint_names"],
    points=[JointTrajectoryPoint(positions=d["positions"], time_from_start=Duration(sec=3, nanosec=0))]
)
arm_pub.publish(arm_msg)

hand_joints = [
    "right_wrist_yaw_joint", "right_hand_base_joint",
    "right_thumb_1_joint", "right_thumb_2_joint", "right_thumb_3_joint", "right_thumb_4_joint",
    "right_index_1_joint", "right_index_2_joint",
    "right_middle_1_joint", "right_middle_2_joint",
    "right_ring_1_joint", "right_ring_2_joint",
    "right_little_1_joint", "right_little_2_joint",
]
hand_msg = JointTrajectory(
    joint_names=hand_joints,
    points=[JointTrajectoryPoint(positions=[0.0]*len(hand_joints), time_from_start=Duration(sec=1, nanosec=0))]
)
hand_pub.publish(hand_msg)

time.sleep(1.0)
node.destroy_node()
rclpy.shutdown()
PYEOF

echo "5/6 启动 Gazebo 界面..."
gzclient &
GUI_PID=$!
sleep 2

echo "6/6 启动滑块控制界面..."
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller &
RQT_PID=$!

echo "启动完成！关闭 Gazebo 窗口或按 Ctrl+C 即可退出。"
wait $GUI_PID
