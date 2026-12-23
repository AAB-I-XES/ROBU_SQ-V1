#!/usr/bin/env python3
"""ROS 2 bridge for the obstacle tour.   python3 sim/ros2_bridge.py [--headless]
Publishes : /clock /imu /joint_states /odom and the TF odom -> base_link
Subscribes: /cmd_vel (geometry_msgs/Twist), /jump (std_msgs/Empty), /autopilot (std_msgs/Empty)
The tour starts on autopilot. The first /cmd_vel takes over; if commands stop for 0.5 s the robot stops."""
import argparse
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster

from park import Park

JOINTS = [f"{k}_{s}" for s in "LR" for k in ("hip", "knee", "wheel")]
PUB_EVERY = 10          # physics steps (2 ms) per message: 50 Hz


def fill(msg, values, names="xyz"):
    for n, v in zip(names, values):
        setattr(msg, n, float(v))


class Bridge(Node):
    def __init__(self, park):
        super().__init__("wheeled_biped")
        self.park, self.t, self.last_cmd = park, 0.0, None
        self.clock = self.create_publisher(Clock, "/clock", 10)
        self.imu = self.create_publisher(Imu, "/imu", 10)
        self.joints = self.create_publisher(JointState, "/joint_states", 10)
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Empty, "/jump", lambda _: self.park.bot.jump(), 10)
        self.create_subscription(Empty, "/autopilot", self.on_auto, 10)

    def on_cmd(self, msg):
        if not np.isfinite([msg.linear.x, msg.angular.z]).all():
            return
        self.park.auto = False
        self.park.v = float(np.clip(msg.linear.x, -0.4, 0.8))
        self.park.w = float(np.clip(msg.angular.z, -1.2, 1.2))
        self.last_cmd = time.monotonic()

    def on_auto(self, _):
        self.park.auto, self.last_cmd = True, None

    def step(self):
        """Advance 20 ms of simulation and publish."""
        p = self.park
        if self.last_cmd is not None and time.monotonic() - self.last_cmd > 0.5:
            p.v = p.w = 0.0
        for _ in range(PUB_EVERY):
            p.step()
            self.t += p.m.opt.timestep      # own clock: stays monotonic across resets
        if p.fallen():
            self.get_logger().warn("fell, restarting this section")
            p.place()
        self.publish()

    def publish(self):
        p, d, r = self.park, self.park.d, self.park.r
        clk = Clock()
        clk.clock.sec, clk.clock.nanosec = int(self.t), int((self.t % 1.0) * 1e9)
        self.clock.publish(clk)
        stamp = clk.clock

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "base_link"     # IMU reported in the body frame
        fill(imu.orientation, d.sensordata[r.quat:r.quat + 4], "wxyz")
        fill(imu.angular_velocity, d.sensordata[r.gyro:r.gyro + 3])
        fill(imu.linear_acceleration, d.sensordata[r.accel:r.accel + 3])
        self.imu.publish(imu)

        js = JointState()
        js.header.stamp = stamp
        js.name = JOINTS
        js.position = [float(d.qpos[r.q_adr[n]]) for n in JOINTS]
        js.velocity = [float(d.qvel[r.v_adr[n]]) for n in JOINTS]
        self.joints.publish(js)

        a, v = r.qpos_root, r.qvel_root
        pos, quat = d.qpos[a:a + 3], d.qpos[a + 3:a + 7]
        R = d.xmat[r.base].reshape(3, 3)
        od = Odometry()                                                # ground truth from the simulator
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, "odom", "base_link"
        fill(od.pose.pose.position, pos)
        fill(od.pose.pose.orientation, quat, "wxyz")
        fill(od.twist.twist.linear, R.T @ d.qvel[v:v + 3])             # world -> body frame
        fill(od.twist.twist.angular, d.qvel[v + 3:v + 6])              # already body frame
        self.odom.publish(od)

        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, "odom", "base_link"
        fill(tf.transform.translation, pos)
        fill(tf.transform.rotation, quat, "wxyz")
        self.tf.sendTransform(tf)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--headless", action="store_true")
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = Bridge(Park())
    viewer = None
    if not a.headless:
        from mujoco import viewer as mjv
        viewer = mjv.launch_passive(node.park.m, node.park.d)
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 3.5, 60, -25
    try:
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            t0 = time.perf_counter()
            rclpy.spin_once(node, timeout_sec=0.0)
            node.step()
            if viewer:
                with viewer.lock():
                    node.park.links.update()
                    viewer.cam.lookat[:] = node.park.d.xpos[node.park.r.base]
                viewer.sync()
            time.sleep(max(0.0, PUB_EVERY * node.park.m.opt.timestep - (time.perf_counter() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        if viewer:
            viewer.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
