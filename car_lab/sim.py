"""AirSim v1 car RPC and front depth measurements."""
from dataclasses import dataclass
from math import atan2, radians, tan
from pathlib import Path
from secrets import randbelow
from time import sleep
import socket
import sys

try:
    import msgpack
except ModuleNotFoundError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / ".deps"))
    import msgpack

import numpy as np

PORT = 41451


@dataclass(frozen=True)
class State:
    x: float
    y: float
    z: float
    yaw: float
    speed: float
    time_ns: int


class Car:
    # Same synchronous AirSim v1 transport as the multirotor workspace.
    def __init__(self, port=PORT):
        self.port = port
        endpoint = ("127.0.0.1", port)
        try:
            self.connection = socket.create_connection(endpoint, 4)
        except OSError as exc:
            if getattr(exc, "winerror", None) != 10048:
                raise
            for attempt in range(8):
                try:
                    self.connection = socket.create_connection(endpoint, 4, ("127.0.0.1", 55000 + randbelow(9000)))
                    break
                except OSError as retry:
                    if getattr(retry, "winerror", None) != 10048 or attempt == 7:
                        raise
        self.connection.settimeout(4)
        self.inbox = msgpack.Unpacker(raw=False, strict_map_key=False, max_buffer_size=16 << 20,
                                       unicode_errors="surrogateescape")
        self.sequence = 0
        self.fov = 90.0

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.connection.close()

    def call(self, method, *args):
        self.sequence += 1
        self.connection.sendall(msgpack.packb([0, self.sequence, method, args], use_bin_type=True))
        while True:
            for kind, sequence, error, result in self.inbox:
                if kind != 1 or sequence != self.sequence:
                    raise RuntimeError(f"Unexpected RPC response to {method}")
                if error is not None:
                    raise RuntimeError(f"{method}: {error}")
                return result
            block = self.connection.recv(65536)
            if not block:
                raise ConnectionError(f"AirSim disconnected during {method}")
            self.inbox.feed(block)

    def state(self):
        raw = self.call("getCarState", "")
        pose = raw["kinematics_estimated"]
        w, x, y, z = (pose["orientation"][f"{axis}_val"] for axis in "wxyz")
        yaw = atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        position = [pose["position"][f"{axis}_val"] for axis in "xyz"]
        if not np.isfinite([*position, yaw, raw["speed"]]).all():
            raise RuntimeError("AirSim returned invalid car telemetry")
        return State(*position, yaw, abs(raw["speed"]), raw["timestamp"])

    def enable(self):
        self.state()
        self.fov = self.call("simGetCameraInfo", "0", "")["fov"]
        self.call("enableApiControl", True, "")
        if not self.call("isApiControlEnabled", ""):
            raise RuntimeError("AirSim car API control is unavailable")

    def reset(self):
        self.call("reset")
        # The packaged map applies reset asynchronously on the game thread.
        sleep(0.6)

    def control(self, steering=0.0, throttle=0.0, brake=0.0, handbrake=False):
        self.call("setCarControls", {
            "throttle": float(throttle), "steering": float(steering), "brake": float(brake),
            "handbrake": handbrake, "is_manual_gear": False, "manual_gear": 0, "gear_immediate": True,
        }, "")

    def park(self):
        self.control(brake=1.0, handbrake=True)

    def collision(self):
        info = self.call("simGetCollisionInfo", "")
        return (info["object_name"] or "unknown") if info["has_collided"] else None

    def image(self, *, depth=False):
        request = {"camera_name": "0", "image_type": 2 if depth else 0,
                   "pixels_as_float": depth, "compress": not depth}
        frame, = self.call("simGetImages", [request], "")
        return frame

    def camera(self):
        frame = self.image()
        payload = frame["image_data_uint8"]
        if isinstance(payload, str):
            return payload.encode("utf-8", "surrogateescape")
        return bytes(payload)

    def obstacles(self, road_z):
        frame = self.image(depth=True)
        h, w = frame["height"], frame["width"]
        if h < 24 or w < 32 or not frame["image_data_float"]:
            raise RuntimeError("AirSim returned an empty depth frame")
        depth = np.array(frame["image_data_float"], dtype=np.float32).reshape(h, w)
        lo, hi = int(h*0.28), int(h*0.96)
        focal = w / (2 * tan(radians(self.fov) / 2))
        right, down = np.meshgrid((np.arange(w) + 0.5 - w/2) / focal,
                                  (np.arange(lo, hi) + 0.5 - h/2) / focal)
        band = depth[lo:hi]
        if np.count_nonzero(np.isfinite(band) & (band > 0.05)) < band.size / 2:
            raise RuntimeError("AirSim returned an incomplete depth frame")
        forward = band / np.sqrt(1 + right**2 + down**2)
        lateral = forward * right
        q = frame["camera_orientation"]
        qw, qx, qy, qz = (q[f"{axis}_val"] for axis in "wxyz")
        # Project depth into NED to retain low obstacles while rejecting road pixels.
        fwd = np.array([1-2*(qy*qy+qz*qz), 2*(qx*qy+qz*qw), 2*(qx*qz-qy*qw)])
        side = np.array([2*(qx*qy-qz*qw), 1-2*(qx*qx+qz*qz), 2*(qy*qz+qx*qw)])
        down_axis = np.array([2*(qx*qz+qy*qw), 2*(qy*qz-qx*qw), 1-2*(qx*qx+qy*qy)])
        position = np.array([frame["camera_position"][f"{axis}_val"] for axis in "xyz"])
        z = position[2] + forward * (fwd[2] + side[2]*right + down_axis[2]*down)
        mask = (forward > 0.15) & (forward < 30.0) & (abs(lateral) < 7.0)
        mask &= (z < road_z - 0.22) & (z > road_z - 2.6)
        local = np.column_stack((forward[mask], lateral[mask], (forward*down)[mask]))
        world = local @ np.stack((fwd[:2], side[:2], down_axis[:2])) + position[:2]
        return world, frame["time_stamp"]
