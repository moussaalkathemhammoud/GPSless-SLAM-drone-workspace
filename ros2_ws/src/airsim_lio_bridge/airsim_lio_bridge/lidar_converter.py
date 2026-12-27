"""
AirSim lidar -> LIO-SAM point cloud.

AirSim's ROS 2 wrapper publishes x/y/z only, in the sensor's FRD frame, and polls faster than the
lidar updates (so the same sweep can arrive twice). This node converts to FLU, adds the `ring`
and `time` fields LIO-SAM needs, and drops duplicates and invalid points. AirSim sweeps are
instant snapshots, so the stamp is kept and there is nothing to de-skew (see snapshot_times).
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

from airsim_lio_bridge.conversions import (
    build_points,
    clean_points,
    frd_to_flu_points,
    snapshot_times,
    ring_index,
    xyz_from_cloud_bytes,
)


class LidarConverter(Node):
    def __init__(self):
        super().__init__("airsim_lidar_converter")
        self.declare_parameter("input_topic", "/airsim_node/PX4/lidar/LidarSensor1")
        self.declare_parameter("output_topic", "/points")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("input_frame", "frd")  # "frd" (AirSim) or "flu"
        self.declare_parameter("n_scan", 16)
        self.declare_parameter("vfov_lower_deg", -15.0)
        self.declare_parameter("vfov_upper_deg", 15.0)
        self.declare_parameter("min_range", 0.5)
        self.declare_parameter("max_range", 100.0)
        self.declare_parameter("min_points", 200)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame_id = gp("frame_id")
        self.input_frd = gp("input_frame") == "frd"
        self.n_scan = int(gp("n_scan"))
        self.vlo, self.vhi = float(gp("vfov_lower_deg")), float(gp("vfov_upper_deg"))
        self.rmin, self.rmax = float(gp("min_range")), float(gp("max_range"))
        self.min_points = int(gp("min_points"))
        self._last_stamp = None

        # Best effort matches both reliable and best-effort publishers.
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PointCloud2, gp("output_topic"), 5)
        self.sub = self.create_subscription(PointCloud2, gp("input_topic"), self.on_cloud, qos)
        self.get_logger().info(f"{gp('input_topic')} -> {gp('output_topic')} ({self.n_scan} rings)")

    def on_cloud(self, msg: PointCloud2):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self._last_stamp or msg.width * msg.height == 0:
            return  # the wrapper polled the same sweep twice
        self._last_stamp = stamp

        offs = {f.name: f.offset for f in msg.fields}
        if not all(k in offs for k in ("x", "y", "z")):
            self.get_logger().error("input cloud has no x/y/z fields", throttle_duration_sec=5.0)
            return
        xyz = xyz_from_cloud_bytes(bytes(msg.data), msg.point_step, (offs["x"], offs["y"], offs["z"]))
        if self.input_frd:
            xyz = frd_to_flu_points(xyz)
        xyz = clean_points(xyz, self.rmin, self.rmax)
        if xyz.shape[0] < self.min_points:
            return

        pts = build_points(xyz, ring_index(xyz, self.n_scan, self.vlo, self.vhi), snapshot_times(len(xyz)))

        out = PointCloud2()
        out.header.frame_id = self.frame_id
        out.header.stamp = msg.header.stamp  # the instant of the snapshot
        out.height, out.width = 1, pts.shape[0]
        out.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
            PointField(name="time", offset=20, datatype=PointField.FLOAT32, count=1),
        ]
        out.is_bigendian = False
        out.point_step = pts.dtype.itemsize
        out.row_step = out.point_step * out.width
        out.is_dense = True
        out.data = np.ascontiguousarray(pts).tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
