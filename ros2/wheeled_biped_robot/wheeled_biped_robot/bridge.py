"""ROS 2 <-> ESP32 serial bridge.  ros2 run wheeled_biped_robot bridge --ros-args -p port:=/dev/ttyACM0
Publishes /imu, /joint_states, /robot_state.  Subscribes /cmd_vel, /arm (std_msgs/Bool)."""
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, String

JOINTS = ["hip_L", "knee_L", "wheel_L", "hip_R", "knee_R", "wheel_R"]
STATES = ["DISARMED", "RISING", "BALANCE", "FAULT"]


class Bridge(Node):
    def __init__(self):
        super().__init__("wheeled_biped_bridge")
        port = self.declare_parameter("port", "/dev/ttyACM0").value
        self.ser = serial.Serial(port, 921600, timeout=0, write_timeout=0.1)
        self.buf, self.v, self.w, self.last_cmd = b"", 0.0, 0.0, 0.0
        self.imu = self.create_publisher(Imu, "/imu", 10)
        self.js = self.create_publisher(JointState, "/joint_states", 10)
        self.st = self.create_publisher(String, "/robot_state", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "/arm", lambda m: self.send(f"A {int(m.data)}"), 10)
        self.create_timer(0.005, self.read)
        self.create_timer(0.05, self.heartbeat)

    def send(self, line):
        self.ser.write((line + "\n").encode())

    def on_cmd(self, m):
        if math.isfinite(m.linear.x) and math.isfinite(m.angular.z):
            self.v, self.w, self.last_cmd = m.linear.x, m.angular.z, time.monotonic()

    def heartbeat(self):
        if time.monotonic() - self.last_cmd > 0.5:      # stale command: stop
            self.v = self.w = 0.0
        self.send(f"C {self.v:.3f} {self.w:.3f} 0.385")

    def read(self):
        self.buf += self.ser.read(4096)
        *lines, self.buf = self.buf.split(b"\n")
        for raw in lines:
            text = raw.decode(errors="ignore").strip()
            if text.startswith("#"):
                self.get_logger().info(text[1:].strip())
            elif text.startswith("S "):
                self.publish(text.split()[1:])

    def publish(self, f):
        try:
            state, x = int(f[0]), [float(s) for s in f[1:]]
            assert len(x) == 19
        except (ValueError, IndexError, AssertionError):
            return
        stamp = self.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "base_link"
        imu.orientation_covariance[0] = -1.0            # orientation not provided
        g, a = imu.angular_velocity, imu.linear_acceleration
        g.x, g.y, g.z = x[1:4]
        a.x, a.y, a.z = x[4:7]
        self.imu.publish(imu)
        js = JointState()
        js.header.stamp, js.name, js.position, js.velocity = stamp, JOINTS, x[7:13], x[13:19]
        self.js.publish(js)
        self.st.publish(String(data=f"{STATES[state % 4]} pitch={x[0]:.3f}"))


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send("A 0")
        finally:
            node.ser.close()
            node.destroy_node()
            rclpy.try_shutdown()
