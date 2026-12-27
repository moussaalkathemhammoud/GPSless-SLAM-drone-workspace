from __future__ import annotations

"""
flight_backend.py

Flight controller abstraction for drone_motion (FLIGHT_BACKEND env var):

  airsim  (default) AirSim RPC API. Works with AirSim's simple_flight and with a PX4 SITL
          vehicle inside AirSim (AirSim forwards the commands to PX4 as MAVLink offboard).
  px4     MAVSDK (mavsdk-grpc) straight to PX4 over MAVLink: SITL, HITL or a real drone.
          PX4_URL selects the link, e.g. udpin://0.0.0.0:14540 (SITL / companion over UDP)
          or serial:///dev/ttyACM0:921600 (USB / TELEM port).
  sim     Built-in kinematic model, no simulator needed (UI / logic testing).

All backends use local NED meters and degrees. Commands are horizontal velocity + altitude
target + absolute yaw, which is what the path follower produces; they are non-blocking and
must be re-sent every control tick (each one is valid for `duration_s`).
"""

import asyncio
import math
import os
import threading
import time
from typing import Optional

from app.nav_estimator import VehicleState


class FlightBackend:
    name = "base"

    def connect(self) -> None:
        raise NotImplementedError

    def get_state(self) -> VehicleState:
        raise NotImplementedError

    def get_truth(self) -> Optional[VehicleState]:
        """Simulator ground truth (for diagnostics only); None on real hardware."""
        return None

    def takeoff(self, z_ned: float, timeout_s: float = 30.0) -> None:
        raise NotImplementedError

    def velocity(self, vx: float, vy: float, z_ned: float, yaw_deg: float, duration_s: float) -> None:
        raise NotImplementedError

    def hover(self) -> None:
        raise NotImplementedError

    def land(self) -> None:
        raise NotImplementedError

    def release(self) -> None:
        """Disarm / give back control on shutdown."""

    def collision(self) -> tuple[bool, float]:
        return (False, 0.0)

    def send_vision_pose(self, x: float, y: float, z: float, yaw_deg: float) -> None:
        """Optional: feed the SLAM nav pose to the flight controller's estimator."""


# ------------------------------------------------------------------ AirSim
class AirSimBackend(FlightBackend):
    name = "airsim"

    def __init__(self, ip: str, vehicle_name: str = ""):
        import airsim  # imported lazily so other backends do not need it

        self._airsim = airsim
        self.ip = ip
        self.vehicle = vehicle_name
        self._c = None
        self._lock = threading.Lock()  # AirSim's msgpack-rpc client is not thread-safe

    def connect(self) -> None:
        c = self._airsim.MultirotorClient(ip=self.ip)
        with self._lock:
            c.confirmConnection()
            c.enableApiControl(True, self.vehicle)
            c.armDisarm(True, self.vehicle)
        self._c = c

    def _state_from_kin(self, kin) -> VehicleState:
        p, v, o = kin.position, kin.linear_velocity, kin.orientation
        _, _, yaw = self._airsim.to_eularian_angles(o)
        return VehicleState(p.x_val, p.y_val, p.z_val, v.x_val, v.y_val, v.z_val, math.degrees(yaw), time.monotonic())

    def get_state(self) -> VehicleState:
        with self._lock:
            s = self._c.getMultirotorState(self.vehicle)
        return self._state_from_kin(s.kinematics_estimated)

    def get_truth(self) -> Optional[VehicleState]:
        try:
            with self._lock:
                k = self._c.simGetGroundTruthKinematics(self.vehicle)
            return self._state_from_kin(k)
        except Exception:
            return None

    def takeoff(self, z_ned: float, timeout_s: float = 30.0) -> None:
        with self._lock:
            self._c.enableApiControl(True, self.vehicle)
            self._c.armDisarm(True, self.vehicle)
            landed = self._c.getMultirotorState(self.vehicle).landed_state == self._airsim.LandedState.Landed
        # join() spins the client's event loop, so it must run under the lock too.
        if landed:
            with self._lock:
                self._c.takeoffAsync(timeout_sec=timeout_s, vehicle_name=self.vehicle).join()
        with self._lock:
            self._c.moveToZAsync(float(z_ned), 1.5, timeout_sec=timeout_s, vehicle_name=self.vehicle).join()

    def velocity(self, vx: float, vy: float, z_ned: float, yaw_deg: float, duration_s: float) -> None:
        a = self._airsim
        with self._lock:
            # Not joined: the next control tick replaces this command.
            self._c.moveByVelocityZAsync(
                float(vx), float(vy), float(z_ned), float(duration_s),
                drivetrain=a.DrivetrainType.MaxDegreeOfFreedom,
                yaw_mode=a.YawMode(False, float(yaw_deg)),
                vehicle_name=self.vehicle,
            )

    def hover(self) -> None:
        with self._lock:
            self._c.cancelLastTask(self.vehicle)
            self._c.hoverAsync(self.vehicle)

    def land(self) -> None:
        with self._lock:
            self._c.landAsync(vehicle_name=self.vehicle).join()

    def release(self) -> None:
        if self._c is None:
            return
        with self._lock:
            self._c.hoverAsync(self.vehicle).join()
            self._c.armDisarm(False, self.vehicle)
            self._c.enableApiControl(False, self.vehicle)

    def collision(self) -> tuple[bool, float]:
        with self._lock:
            ci = self._c.simGetCollisionInfo(self.vehicle)
        return (bool(ci.has_collided), float(ci.time_stamp or 0.0))


# ------------------------------------------------------------------ PX4 (MAVSDK)
class Px4Backend(FlightBackend):
    name = "px4"

    def __init__(self, url: str, *, z_kp: float = 0.8, vz_max: float = 1.0):
        try:
            import mavsdk_grpc as mavsdk
        except ImportError:  # older installs: mavsdk<4 has the same API
            import mavsdk  # type: ignore[no-redef]
        self._m = mavsdk
        from importlib import import_module

        pkg = mavsdk.__name__
        self._offboard = import_module(pkg + ".offboard")
        self._mocap = import_module(pkg + ".mocap")
        self.url = url
        self.z_kp, self.vz_max = z_kp, vz_max
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._drone = None
        self._state: Optional[VehicleState] = None
        self._yaw_deg = 0.0
        self._in_air = False
        self._offboard_on = False
        self._vision_reset = 0

    def _run(self, coro, timeout: float = 30.0):
        return asyncio.run_coroutine_threadsafe(coro, self._loop).result(timeout)

    def connect(self) -> None:
        self._thread.start()
        self._run(self._connect(), timeout=60.0)

    async def _connect(self) -> None:
        drone = self._m.System()
        await drone.connect(system_address=self.url)
        async for st in drone.core.connection_state():
            if st.is_connected:
                break
        self._drone = drone
        for setter in (drone.telemetry.set_rate_position_velocity_ned, drone.telemetry.set_rate_attitude_euler):
            try:
                await setter(30.0)
            except Exception:
                pass
        self._loop.create_task(self._watch_pos())
        self._loop.create_task(self._watch_att())
        self._loop.create_task(self._watch_in_air())
        t0 = time.monotonic()
        while self._state is None and time.monotonic() - t0 < 10.0:
            await asyncio.sleep(0.05)

    async def _watch_pos(self) -> None:
        async for pv in self._drone.telemetry.position_velocity_ned():
            p, v = pv.position, pv.velocity
            self._state = VehicleState(p.north_m, p.east_m, p.down_m, v.north_m_s, v.east_m_s, v.down_m_s, self._yaw_deg, time.monotonic())

    async def _watch_att(self) -> None:
        async for a in self._drone.telemetry.attitude_euler():
            self._yaw_deg = float(a.yaw_deg)

    async def _watch_in_air(self) -> None:
        async for in_air in self._drone.telemetry.in_air():
            self._in_air = bool(in_air)

    def get_state(self) -> VehicleState:
        s = self._state
        if s is None:
            raise RuntimeError("no PX4 telemetry yet")
        return VehicleState(s.x, s.y, s.z, s.vx, s.vy, s.vz, self._yaw_deg, s.ts)

    def takeoff(self, z_ned: float, timeout_s: float = 30.0) -> None:
        self._run(self._takeoff(z_ned, timeout_s), timeout=timeout_s + 15.0)

    async def _takeoff(self, z_ned: float, timeout_s: float) -> None:
        d = self._drone
        if not self._in_air:
            await d.action.set_takeoff_altitude(float(max(1.5, -z_ned)))
            await d.action.arm()
            await d.action.takeoff()
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout_s:
                s = self._state
                if s is not None and self._in_air and s.z <= z_ned + 0.5:
                    break
                await asyncio.sleep(0.1)

    def velocity(self, vx: float, vy: float, z_ned: float, yaw_deg: float, duration_s: float) -> None:
        s = self._state
        vz = 0.0 if s is None else max(-self.vz_max, min(self.vz_max, self.z_kp * (float(z_ned) - s.z)))
        self._run(self._velocity(float(vx), float(vy), vz, float(yaw_deg)), timeout=2.0)

    async def _velocity(self, vn: float, ve: float, vd: float, yaw_deg: float) -> None:
        ob = self._offboard
        sp = ob.VelocityNedYaw(vn, ve, vd, yaw_deg)
        await self._drone.offboard.set_velocity_ned(sp)
        if not self._offboard_on:
            # PX4 needs a setpoint stream before accepting offboard mode.
            await self._drone.offboard.start()
            self._offboard_on = True

    def hover(self) -> None:
        self._run(self._hover(), timeout=5.0)

    async def _hover(self) -> None:
        if self._offboard_on:
            try:
                await self._drone.offboard.stop()  # PX4 switches to Hold
            except Exception:
                pass
            self._offboard_on = False
        else:
            try:
                await self._drone.action.hold()
            except Exception:
                pass

    def land(self) -> None:
        self._run(self._land(), timeout=10.0)

    async def _land(self) -> None:
        await self._hover()
        await self._drone.action.land()

    def release(self) -> None:
        if self._drone is None:
            return
        try:
            self._run(self._hover(), timeout=5.0)
        except Exception:
            pass

    def send_vision_pose(self, x: float, y: float, z: float, yaw_deg: float) -> None:
        mc = self._mocap
        nan = float("nan")
        est = mc.VisionPositionEstimate(
            int(time.time() * 1e6),
            mc.PositionBody(float(x), float(y), float(z)),
            mc.AngleBody(nan, nan, math.radians(yaw_deg)),
            mc.Covariance([nan]),
            self._vision_reset,
        )
        asyncio.run_coroutine_threadsafe(self._drone.mocap.set_vision_position_estimate(est), self._loop)

    def reset_vision(self) -> None:
        self._vision_reset = (self._vision_reset + 1) % 256


# ------------------------------------------------------------------ Kinematic sim
class SimBackend(FlightBackend):
    """First-order multirotor model integrated in a background thread. Ground truth = state."""

    name = "sim"

    def __init__(self, *, tau_v: float = 0.35, yaw_rate_max: float = 90.0, rate_hz: float = 100.0):
        self.tau_v, self.yaw_rate_max, self.dt = tau_v, yaw_rate_max, 1.0 / rate_hz
        self.x = self.y = 0.0
        self.z = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.yaw = 0.0
        self._cmd = (0.0, 0.0, 0.0, 0.0, 0.0)  # vx, vy, z, yaw, valid_until
        self._lock = threading.Lock()
        self._stop = threading.Event()

    def connect(self) -> None:
        threading.Thread(target=self._integrate, daemon=True).start()

    def _integrate(self) -> None:
        last = time.monotonic()
        while not self._stop.is_set():
            time.sleep(self.dt)
            now = time.monotonic()
            dt, last = now - last, now
            with self._lock:
                vx_c, vy_c, z_c, yaw_c, until = self._cmd
                if now > until:
                    vx_c = vy_c = 0.0  # command expired: brake and hold altitude
                a = min(1.0, dt / self.tau_v)
                self.vx += (vx_c - self.vx) * a
                self.vy += (vy_c - self.vy) * a
                self.vz = max(-1.5, min(1.5, (z_c - self.z) / 0.8))
                self.x += self.vx * dt
                self.y += self.vy * dt
                self.z = min(0.0, self.z + self.vz * dt)
                err = (yaw_c - self.yaw + 180.0) % 360.0 - 180.0
                step = self.yaw_rate_max * dt
                self.yaw = (self.yaw + max(-step, min(step, err)) + 180.0) % 360.0 - 180.0

    def get_state(self) -> VehicleState:
        with self._lock:
            return VehicleState(self.x, self.y, self.z, self.vx, self.vy, self.vz, self.yaw, time.monotonic())

    def get_truth(self) -> Optional[VehicleState]:
        return self.get_state()

    def takeoff(self, z_ned: float, timeout_s: float = 30.0) -> None:
        with self._lock:
            self._cmd = (0.0, 0.0, float(z_ned), self.yaw, time.monotonic() + 3600.0)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s and abs(self.get_state().z - z_ned) > 0.3:
            time.sleep(0.05)

    def velocity(self, vx: float, vy: float, z_ned: float, yaw_deg: float, duration_s: float) -> None:
        with self._lock:
            self._cmd = (float(vx), float(vy), float(z_ned), float(yaw_deg), time.monotonic() + float(duration_s))

    def hover(self) -> None:
        with self._lock:
            self._cmd = (0.0, 0.0, self.z, self.yaw, time.monotonic() + 3600.0)

    def land(self) -> None:
        with self._lock:
            self._cmd = (0.0, 0.0, 0.0, self.yaw, time.monotonic() + 3600.0)

    def release(self) -> None:
        self._stop.set()


def create_backend() -> FlightBackend:
    kind = os.getenv("FLIGHT_BACKEND", "airsim").strip().lower()
    if kind == "px4":
        return Px4Backend(os.getenv("PX4_URL", "udpin://0.0.0.0:14540"))
    if kind == "sim":
        return SimBackend()
    return AirSimBackend(os.getenv("AIRSIM_IP", "127.0.0.1"), os.getenv("AIRSIM_VEHICLE", ""))
