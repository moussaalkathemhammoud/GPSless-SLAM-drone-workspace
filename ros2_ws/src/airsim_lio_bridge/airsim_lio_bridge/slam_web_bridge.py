"""
LIO-SAM -> slam_web.

Publishes what slam_web consumes from any SLAM backend:
  - pose stream: UDP JSON packets (v2, frame "flu") to slam_web's listener (SLAM_UDP_PORT, 5005)
  - keyframe trajectory: TUM file, rewritten atomically about once a second
  - map for the web UI: the global map cloud (map_cloud.bin, every few seconds) and the latest
    registered scan (scan_cloud.bin, ~2 Hz). Both are voxel-downsampled float32 x,y,z in the
    LIO-SAM odom frame (FLU), described by map_meta.json. slam_web anchors them to the nav frame.
and handles slam_web's mode commands on UDP SLAM_CMD_PORT (6007):
  - "localization" (map finalized): save the map with /lio_sam/save_map
  - "mapping": nothing to do, LIO-SAM always maps
"""

import json
import os
import socket
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from .conversions import voxel_downsample, write_cloud_atomic, xyz_from_cloud_bytes


def _env_int(name, default):
    try:
        return int(os.environ.get(name, default))
    except ValueError:
        return default


class SlamWebBridge(Node):
    def __init__(self):
        super().__init__("slam_web_bridge")
        out_dir = os.path.expanduser(os.environ.get("LIO_SAM_OUTPUT_DIR", "~/.slam_web/lio_sam"))
        self.declare_parameter("odom_topic", "/lio_sam/mapping/odometry")
        self.declare_parameter("path_topic", "/lio_sam/mapping/path")
        self.declare_parameter("udp_ip", os.environ.get("SLAM_UDP_IP", "127.0.0.1"))
        self.declare_parameter("udp_port", _env_int("SLAM_UDP_PORT", 5005))
        self.declare_parameter("cmd_port", _env_int("SLAM_CMD_PORT", 6007))
        self.declare_parameter("keyframe_file", os.path.join(out_dir, "live_keyframes.tum"))
        self.declare_parameter("map_dir", os.path.join(out_dir, "map"))
        self.declare_parameter("map_resolution", 0.2)
        self.declare_parameter("map_topic", "/lio_sam/mapping/map_global")
        self.declare_parameter("scan_topic", "/lio_sam/mapping/cloud_registered")
        self.declare_parameter("web_dir", out_dir)
        self.declare_parameter("web_map_leaf", 0.4)       # m, voxel size of the exported map
        self.declare_parameter("web_map_max_points", 120000)  # keeps the browser light
        self.declare_parameter("web_scan_leaf", 0.3)
        self.declare_parameter("web_scan_max_points", 20000)
        self.declare_parameter("web_scan_period", 0.5)     # s

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.dest = (gp("udp_ip"), int(gp("udp_port")))
        self.kf_file = Path(gp("keyframe_file"))
        self.kf_file.parent.mkdir(parents=True, exist_ok=True)
        self.map_dir = gp("map_dir")
        self.map_res = float(gp("map_resolution"))

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # In Docker (run_lio_sam.sh) the command port is published, so it must listen on all interfaces.
        self.cmd.bind((os.environ.get("SLAM_CMD_BIND_IP", "127.0.0.1"), int(gp("cmd_port"))))
        self.cmd.setblocking(False)
        self._last_path_write = 0.0
        self._save_client = None
        self._mode = "mapping"
        self.web_dir = Path(os.path.expanduser(gp("web_dir")))
        self.web_dir.mkdir(parents=True, exist_ok=True)
        self._map_seq = 0
        self._scan_seq = 0
        self._last_scan_write = 0.0

        # LIO-SAM publishes odometry best-effort: a reliable subscriber would never get a message.
        # Best-effort subscriptions also match reliable publishers, so use them for everything.
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, gp("odom_topic"), self.on_odom, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PathMsg, gp("path_topic"), self.on_path, best_effort)
        self.create_subscription(PointCloud2, gp("map_topic"), self.on_map, best_effort)
        self.create_subscription(PointCloud2, gp("scan_topic"), self.on_scan, best_effort)
        self.create_timer(0.1, self.poll_commands)
        self.get_logger().info(f"pose -> udp://{self.dest[0]}:{self.dest[1]}, keyframes -> {self.kf_file}")

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pkt = {
            "v": 2,
            "frame": "flu",
            "p": [p.x, p.y, p.z],
            "q": [q.x, q.y, q.z, q.w],
            "ts": time.time(),
            # slam_web times poses with this one: the wall clock jumps under WSL. The container
            # shares the kernel, so its monotonic clock is the same.
            "mono": time.monotonic(),
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
        }
        try:
            self.sock.sendto(json.dumps(pkt).encode("utf-8"), self.dest)
        except OSError as e:
            self.get_logger().warn(f"UDP send failed: {e}", throttle_duration_sec=5.0)

    def on_path(self, msg: PathMsg):
        now = time.monotonic()
        if now - self._last_path_write < 1.0:
            return
        self._last_path_write = now
        lines = []
        for ps in msg.poses:
            t = ps.header.stamp.sec + ps.header.stamp.nanosec * 1e-9
            p, q = ps.pose.position, ps.pose.orientation
            lines.append(f"{t:.6f} {p.x:.4f} {p.y:.4f} {p.z:.4f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}")
        tmp = self.kf_file.with_suffix(".tum.tmp")
        tmp.write_text("\n".join(lines) + "\n")
        os.replace(tmp, self.kf_file)

    @staticmethod
    def _xyz(msg: PointCloud2):
        offs = {f.name: f.offset for f in msg.fields}
        if not all(k in offs for k in ("x", "y", "z")):
            return None
        return xyz_from_cloud_bytes(bytes(msg.data), msg.point_step, (offs["x"], offs["y"], offs["z"]))

    def _write_meta(self):
        meta = {
            "frame": "flu",
            "map_seq": self._map_seq,
            "scan_seq": self._scan_seq,
            "ts": time.time(),
        }
        tmp = self.web_dir / "map_meta.json.tmp"
        tmp.write_text(json.dumps(meta))
        os.replace(tmp, self.web_dir / "map_meta.json")

    def on_map(self, msg: PointCloud2):
        xyz = self._xyz(msg)
        if xyz is None:
            return
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        pts = voxel_downsample(xyz, float(gp("web_map_leaf")), int(gp("web_map_max_points")))
        write_cloud_atomic(self.web_dir / "map_cloud.bin", pts)
        self._map_seq += 1
        self._write_meta()

    def on_scan(self, msg: PointCloud2):
        now = time.monotonic()
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        if now - self._last_scan_write < float(gp("web_scan_period")):
            return
        self._last_scan_write = now
        xyz = self._xyz(msg)
        if xyz is None:
            return
        pts = voxel_downsample(xyz, float(gp("web_scan_leaf")), int(gp("web_scan_max_points")))
        write_cloud_atomic(self.web_dir / "scan_cloud.bin", pts)
        self._scan_seq += 1
        self._write_meta()

    def poll_commands(self):
        while True:
            try:
                data = self.cmd.recv(256).decode("utf-8", "ignore").strip().lower()
            except BlockingIOError:
                return
            if "localization" in data:
                # "Finish map": save it once. LIO-SAM keeps tracking (and extending the map) afterwards.
                if self._mode != "localization":
                    self._mode = "localization"
                    self.save_map()
            elif "mapping" in data:
                self._mode = "mapping"
                self.get_logger().info("mapping mode (LIO-SAM always maps)")

    def save_map(self):
        # LIO-SAM's mapOptimization dies (pcl::IOException) when asked to save an empty map, which
        # would end SLAM mid-flight. Only save once it has published a map.
        if self._map_seq == 0:
            self.get_logger().warn("finish map: LIO-SAM has no map yet, not saving (fly a bit first)")
            self._mode = "mapping"  # let the next finish command try again
            return
        from lio_sam.srv import SaveMap

        if self._save_client is None:
            self._save_client = self.create_client(SaveMap, "/lio_sam/save_map")
        if not self._save_client.service_is_ready():
            self.get_logger().warn("/lio_sam/save_map not available yet")
            return
        req = SaveMap.Request()
        req.resolution = self.map_res
        # LIO-SAM prepends $HOME to the destination and expects a trailing slash.
        home = os.path.expanduser("~")
        dest = self.map_dir if self.map_dir.endswith("/") else self.map_dir + "/"
        req.destination = dest[len(home):] if dest.startswith(home) else dest
        fut = self._save_client.call_async(req)
        fut.add_done_callback(lambda f: self.get_logger().info(f"map saved to {dest}: {f.result().success if f.result() else 'failed'}"))


def main():
    rclpy.init()
    node = SlamWebBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
