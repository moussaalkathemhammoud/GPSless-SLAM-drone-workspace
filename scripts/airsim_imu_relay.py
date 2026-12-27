#!/usr/bin/env python3
"""
airsim_imu_relay.py: poll AirSim's IMU from WSL and stream it to the LIO-SAM container over TCP.

Why not the AirSim ROS 2 wrapper: from the Docker Desktop VM its IMU only reaches ~20 Hz; LIO-SAM
needs >= 100 Hz without holes. From WSL a getImuData call takes a few ms.

Why several connections: every now and then one AirSim connection freezes for ~5 s (the reply was
computed in time but arrives late). AirSim only returns the latest sample, so with one connection
that was a 5 s IMU hole, and LIO-SAM diverged. The freezes hit one connection at a time, so
independent pollers merged by timestamp cover for each other, and an overdue connection is replaced.

Why TCP: UDP packets were dropped inside the container whenever a receive buffer filled up.

Packet (little endian): <d time_stamp_s> <4d orientation xyzw (NED)> <3d gyro (FRD)> <3d accel (FRD)>
The container side is imu_converter with imu_source:=tcp. Started by scripts/run_lio_sam.sh.
"""

from __future__ import annotations

import argparse
import ipaddress
import multiprocessing as mp
import os
import queue
import socket
import struct
import sys
import threading
import time

PACKET = struct.Struct("<d4d3d3d")


class ImuClient:
    """
    Minimal msgpack-RPC client for getImuData over a plain blocking socket. The airsim package waits
    ~5 s when a reply gets stuck; here a call that misses `deadline_s` raises, and poll() reconnects.
    """

    def __init__(self, ip: str, deadline_s: float) -> None:
        import msgpack  # from slam_web's venv (dependency of airsim)

        self._pack, self._unpacker = msgpack.packb, msgpack.Unpacker(raw=False)
        self._sock = socket.create_connection((ip, 41451), timeout=2.0)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._deadline_s = deadline_s
        self._id = 0

    def close(self) -> None:
        self._sock.close()

    def imu(self, imu: str, vehicle: str) -> dict:
        self._id += 1
        end = time.monotonic() + self._deadline_s
        self._sock.settimeout(self._deadline_s)
        self._sock.sendall(self._pack([0, self._id, "getImuData", [imu, vehicle]]))
        while True:
            for msg in self._unpacker:
                if msg[1] == self._id:
                    if msg[2] is not None:
                        raise RuntimeError(str(msg[2]))
                    return msg[3]
            left = end - time.monotonic()
            if left <= 0:
                raise socket.timeout("reply overdue")
            self._sock.settimeout(left)
            data = self._sock.recv(65536)
            if not data:
                raise ConnectionError("AirSim closed the connection")
            self._unpacker.feed(data)


def pack_sample(d: dict) -> bytes:
    o, g, a = d["orientation"], d["angular_velocity"], d["linear_acceleration"]
    return PACKET.pack(d["time_stamp"] * 1e-9, o["x_val"], o["y_val"], o["z_val"], o["w_val"],
                       g["x_val"], g["y_val"], g["z_val"], a["x_val"], a["y_val"], a["z_val"])


def poll(airsim_ip: str, vehicle: str, imu: str, period: float, phase: float, deadline_s: float, parent: int,
         out: "mp.Queue") -> None:
    """One AirSim connection. Drops it and reconnects at once when a reply is overdue."""
    last = None
    client = None
    time.sleep(phase)
    try:
        while os.getppid() == parent:
            try:
                if client is None:
                    client = ImuClient(airsim_ip, deadline_s)
                t0 = time.monotonic()
                d = client.imu(imu, vehicle)
                if d["time_stamp"] != last:  # same physics step: nothing new
                    last = d["time_stamp"]
                    out.put(pack_sample(d))
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
            except socket.timeout:
                if client is not None:
                    client.close()
                client = None  # frozen connection (or slow connect): replace it immediately
            except Exception:  # AirSim restarted or not up yet
                if client is not None:
                    client.close()
                client = None
                time.sleep(1.0)
    except KeyboardInterrupt:
        pass


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--airsim", default=os.getenv("AIRSIM_IP", "127.0.0.1"))
    ap.add_argument("--vehicle", default=os.getenv("AIRSIM_VEHICLE", "PX4"))
    ap.add_argument("--imu", default="", help="IMU sensor name ('' = first IMU)")
    ap.add_argument("--listen", default="127.0.0.1:6008", help="address:port the container connects to")
    ap.add_argument("--rate", type=float, default=200.0, help="total polling rate over all connections")
    ap.add_argument("--connections", type=int, default=3)
    ap.add_argument("--deadline", type=float, default=0.25, help="replace a connection whose reply is later than this (s)")
    args = ap.parse_args()

    parent = os.getppid()  # run_lio_sam.sh: stop when it is gone, even if it was killed hard
    host, port = args.listen.rsplit(":", 1)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, int(port)))
    srv.listen(1)
    client_box: list = [None]

    def accept_loop() -> None:
        while True:
            conn, peer = srv.accept()
            ip = ipaddress.ip_address(peer[0])
            if not (ip.is_loopback or ip.is_private):
                conn.close()
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(10.0)
            old, client_box[0] = client_box[0], conn
            if old is not None:
                old.close()
            print(f"[imu_relay] container connected from {peer[0]}", flush=True)

    samples: "mp.Queue" = mp.Queue()
    n = max(1, args.connections)
    period = n / args.rate
    for i in range(n):
        mp.Process(target=poll, args=(args.airsim, args.vehicle, args.imu, period, i / args.rate, args.deadline,
                                      os.getpid(), samples),
                   daemon=True).start()
    threading.Thread(target=accept_loop, daemon=True).start()
    print(f"[imu_relay] AirSim {args.airsim}, vehicle {args.vehicle} -> tcp {args.listen}, "
          f"{n} connections, {args.rate:.0f} Hz", flush=True)

    last, sent, max_gap, t_report = 0.0, 0, 0.0, time.monotonic()
    try:
        while os.getppid() == parent:
            now = time.monotonic()
            if now - t_report > 30.0:
                print(f"[imu_relay] {sent / (now - t_report):.0f} Hz, longest gap {max_gap * 1e3:.0f} ms (sim time)", flush=True)
                sent, max_gap, t_report = 0, 0.0, now
            try:
                pkt = samples.get(timeout=1.0)
            except queue.Empty:
                continue
            stamp = PACKET.unpack(pkt)[0]
            if stamp < last - 1.0:
                last = 0.0  # AirSim restarted: its clock went back
            if stamp <= last:
                continue  # another connection already delivered this (or a newer) sample
            if last:
                max_gap = max(max_gap, stamp - last)
            last = stamp
            sent += 1
            conn = client_box[0]
            if conn is not None:
                try:
                    conn.sendall(pkt)
                except OSError as e:
                    print(f"[imu_relay] container gone: {type(e).__name__}", flush=True)
                    conn.close()
                    if client_box[0] is conn:
                        client_box[0] = None
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
