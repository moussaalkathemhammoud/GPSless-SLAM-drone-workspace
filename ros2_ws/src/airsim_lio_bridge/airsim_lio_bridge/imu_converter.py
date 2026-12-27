"""
IMU -> LIO-SAM (/imu/data, FLU body in ENU world, 9-axis with orientation).

source:=airsim  AirSim ROS 2 wrapper IMU (FRD body / NED world). Default in simulation: it shares
                AirSim's clock with the lidar, so the timestamps line up.
source:=tcp     scripts/airsim_imu_relay.py (WSL, ~150 Hz), connects to relay_host:relay_port. Used with Docker Desktop,
                where the wrapper's IMU only reaches ~20 Hz. Same AirSim clock as the lidar.
source:=px4     PX4 over uXRCE-DDS (/fmu/out/sensor_combined + /fmu/out/vehicle_attitude, needs
                px4_msgs). Use on the real drone, where the lidar driver stamps in ROS time too.
"""

import os
import socket
import struct
import threading
import time

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Vector3
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu

from airsim_lio_bridge.conversions import frd_to_flu_vec, ned_frd_quat_to_enu_flu


class ImuConverter(Node):
    def __init__(self):
        super().__init__("airsim_imu_converter")
        self.declare_parameter("source", "airsim")
        self.declare_parameter("input_topic", "/airsim_node/PX4/imu/Imu")
        self.declare_parameter("output_topic", "/imu/data")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("relay_host", os.environ.get("LIO_IMU_HOST", "127.0.0.1"))
        self.declare_parameter("relay_port", int(os.environ.get("LIO_IMU_PORT", "6008")))
        self.frame_id = self.get_parameter("frame_id").value
        self.pub = self.create_publisher(Imu, self.get_parameter("output_topic").value, 200)
        self._last_t = None
        src = self.get_parameter("source").value
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        if src == "px4":
            from px4_msgs.msg import SensorCombined, VehicleAttitude

            self._q_ned = None
            self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", self.on_px4_att, qos)
            self.create_subscription(SensorCombined, "/fmu/out/sensor_combined", self.on_px4_imu, qos)
        elif src == "tcp":
            # Own thread: reading must never wait for ROS callbacks.
            threading.Thread(target=self._relay_loop, daemon=True).start()
        else:
            self.create_subscription(Imu, self.get_parameter("input_topic").value, self.on_airsim, qos)
        self.get_logger().info(f"IMU source={src} -> {self.get_parameter('output_topic').value}")

    def _publish(self, stamp, q_ned, gyr_frd, acc_frd):
        # LIO-SAM's IMU preintegration throws (and the node dies) on dt <= 0. AirSim can return the
        # same sample twice when it is polled faster than its physics step: drop repeats.
        t = stamp.sec + stamp.nanosec * 1e-9
        if self._last_t is not None and t <= self._last_t:
            return
        self._last_t = t
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = self.frame_id
        qx, qy, qz, qw = ned_frd_quat_to_enu_flu(q_ned)
        m.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        m.angular_velocity = Vector3(**dict(zip("xyz", frd_to_flu_vec(*gyr_frd))))
        m.linear_acceleration = Vector3(**dict(zip("xyz", frd_to_flu_vec(*acc_frd))))
        m.orientation_covariance[0] = m.orientation_covariance[4] = m.orientation_covariance[8] = 1e-3
        m.angular_velocity_covariance[0] = m.angular_velocity_covariance[4] = m.angular_velocity_covariance[8] = 1e-4
        m.linear_acceleration_covariance[0] = m.linear_acceleration_covariance[4] = m.linear_acceleration_covariance[8] = 1e-2
        self.pub.publish(m)

    def on_airsim(self, msg: Imu):
        o, g, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        self._publish(msg.header.stamp, (o.x, o.y, o.z, o.w), (g.x, g.y, g.z), (a.x, a.y, a.z))

    _PACKET = struct.Struct("<d4d3d3d")  # see scripts/airsim_imu_relay.py

    def _relay_loop(self):
        addr = (self.get_parameter("relay_host").value, int(self.get_parameter("relay_port").value))
        size = self._PACKET.size
        while rclpy.ok():
            try:
                with socket.create_connection(addr, timeout=10.0) as sock:
                    self.get_logger().info(f"IMU relay connected: {addr[0]}:{addr[1]}")
                    buf = b""
                    while rclpy.ok():
                        chunk = sock.recv(65536)
                        if not chunk:
                            raise ConnectionError("relay closed the connection")
                        buf += chunk
                        n = len(buf) // size * size
                        for v in self._PACKET.iter_unpack(buf[:n]):
                            sec = int(v[0])
                            stamp = Time(sec=sec, nanosec=min(999999999, int(round((v[0] - sec) * 1e9))))
                            self._publish(stamp, v[1:5], v[5:8], v[8:11])
                        buf = buf[n:]
            except OSError as e:
                if rclpy.ok():
                    self.get_logger().warn(f"IMU relay {addr[0]}:{addr[1]}: {e}; retrying", throttle_duration_sec=5.0)
                time.sleep(0.5)

    def on_px4_att(self, msg):
        w, x, y, z = (float(v) for v in msg.q)  # PX4 stores (w, x, y, z), FRD body in NED
        self._q_ned = (x, y, z, w)

    def on_px4_imu(self, msg):
        if self._q_ned is None:
            return
        g, a = msg.gyro_rad, msg.accelerometer_m_s2
        self._publish(self.get_clock().now().to_msg(), self._q_ned, tuple(map(float, g)), tuple(map(float, a)))


def main():
    rclpy.init()
    node = ImuConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
