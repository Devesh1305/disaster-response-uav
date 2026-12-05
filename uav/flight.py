"""Pixhawk control over MAVLink (ArduCopter, GUIDED mode).

Velocity commands are sent in the **body frame** (MAV_FRAME_BODY_OFFSET_NED),
so "back" always means away from where the camera is pointing, whatever the
drone's heading.
"""

from __future__ import annotations

import time

# Only the velocity fields of SET_POSITION_TARGET_LOCAL_NED are used.
VELOCITY_ONLY_MASK = 0b0000_1101_1100_0111  # = 3527, ArduPilot velocity-only example


class Pixhawk:
    def __init__(self, device: str, baud: int = 57600, allow_mode_switch: bool = False) -> None:
        from pymavlink import mavutil

        self.mavutil = mavutil
        self.allow_mode_switch = allow_mode_switch
        self.master = mavutil.mavlink_connection(device, baud=baud)
        print(f"Waiting for heartbeat on {device} ...")
        self.master.wait_heartbeat(timeout=30)
        print(f"Connected to system {self.master.target_system}")

    @property
    def mode(self) -> str:
        self.master.recv_match(type="HEARTBEAT", blocking=False)
        return self.master.flightmode

    def ensure_guided(self) -> bool:
        if self.mode == "GUIDED":
            return True
        if not self.allow_mode_switch:
            return False  # pilot keeps control unless explicitly allowed
        self.master.set_mode("GUIDED")
        time.sleep(0.5)
        return self.mode == "GUIDED"

    def send_body_velocity(self, vx: float, vy: float = 0.0, vz: float = 0.0) -> None:
        """vx forward(+)/back(-), vy right(+), vz down(+), all in m/s."""
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            self.mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            VELOCITY_ONLY_MASK,
            0, 0, 0,
            vx, vy, vz,
            0, 0, 0,
            0, 0,
        )

    def back_off(self, speed: float) -> bool:
        if not self.ensure_guided():
            return False
        self.send_body_velocity(-abs(speed))
        return True

    def hold(self) -> None:
        if self.mode == "GUIDED":
            self.send_body_velocity(0.0)

    def close(self) -> None:
        self.master.close()


class DryRunPixhawk:
    """Stand-in that prints commands, for bench testing without a drone."""

    def back_off(self, speed: float) -> bool:
        print(f"[dry-run] BACK at {speed:.1f} m/s")
        return True

    def hold(self) -> None:
        pass

    def close(self) -> None:
        pass
