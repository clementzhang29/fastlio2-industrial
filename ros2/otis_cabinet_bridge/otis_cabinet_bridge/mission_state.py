"""Safety-focused pure state machine for the cabinet delivery mission."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from math import hypot


class MissionState(Enum):
    IDLE = auto()
    LANDING_REQUESTED = auto()
    LANDING = auto()
    RELEASING = auto()
    TAKEOFF = auto()
    CLEARING = auto()
    NOTIFYING = auto()
    RTL = auto()
    COMPLETE = auto()
    ABORTED = auto()


@dataclass(frozen=True)
class CabinetSnapshot:
    connected: bool
    standby: bool
    landing_ready: bool
    fault_code: int
    stamp: float


@dataclass(frozen=True)
class FlightSnapshot:
    connected: bool
    armed: bool
    altitude_m: float
    horizontal_distance_m: float
    vertical_speed_mps: float
    stamp: float


class MissionStateMachine:
    def __init__(
        self,
        *,
        ready_samples: int = 2,
        sample_interval_s: float = 0.2,
        takeoff_clear_altitude_m: float = 2.0,
        clear_radius_m: float = 3.0,
        freshness_timeout_s: float = 2.0,
    ) -> None:
        if ready_samples < 2:
            raise ValueError("ready_samples must be >= 2")
        self.ready_samples = ready_samples
        self.sample_interval_s = sample_interval_s
        self.takeoff_clear_altitude_m = takeoff_clear_altitude_m
        self.clear_radius_m = clear_radius_m
        self.freshness_timeout_s = freshness_timeout_s
        self.state = MissionState.IDLE
        self.ready_confirmed = False
        self.can_notify_unload = False
        self._ready_count = 0
        self._last_ready_stamp = None
        self.cabinet = CabinetSnapshot(False, False, False, 0, 0.0)
        self.flight = FlightSnapshot(False, False, 0.0, 0.0, 0.0, 0.0)

    def force_state(self, state: MissionState) -> None:
        self.state = state

    def update_cabinet(self, snapshot: CabinetSnapshot) -> None:
        self.cabinet = snapshot
        if not (snapshot.connected and snapshot.standby and snapshot.fault_code == 0):
            self._ready_count = 0
            self.ready_confirmed = False
            return
        if not snapshot.landing_ready:
            self._ready_count = 0
            self.ready_confirmed = False
            return
        if (
            self._last_ready_stamp is None
            or snapshot.stamp - self._last_ready_stamp + 1e-9 >= self.sample_interval_s
        ):
            self._ready_count += 1
            self._last_ready_stamp = snapshot.stamp
        self.ready_confirmed = self._ready_count >= self.ready_samples

    def update_flight(self, snapshot: FlightSnapshot) -> None:
        self.flight = snapshot
        self.can_notify_unload = (
            self.state in {MissionState.CLEARING, MissionState.NOTIFYING}
            and snapshot.connected
            and snapshot.armed
            and snapshot.altitude_m >= self.takeoff_clear_altitude_m
            and snapshot.horizontal_distance_m >= self.clear_radius_m
        )

    def start(self, now: float) -> None:
        del now
        if self.state != MissionState.IDLE:
            raise RuntimeError(f"mission cannot start from {self.state.name}")
        if not self.ready_confirmed:
            raise RuntimeError("cabinet landing permission is not debounced")
        self.state = MissionState.LANDING_REQUESTED

    def mark_land_mode_requested(self) -> None:
        if self.state != MissionState.LANDING_REQUESTED:
            raise RuntimeError("LAND mode request is out of sequence")
        self.state = MissionState.LANDING

    def mark_landed_and_releasing(self) -> None:
        if self.state != MissionState.LANDING:
            raise RuntimeError("landing completion is out of sequence")
        self.state = MissionState.RELEASING

    def mark_gripper_released(self) -> None:
        if self.state != MissionState.RELEASING:
            raise RuntimeError("gripper release is out of sequence")
        self.state = MissionState.TAKEOFF

    def mark_takeoff_started(self) -> None:
        if self.state != MissionState.TAKEOFF:
            raise RuntimeError("takeoff is out of sequence")
        self.state = MissionState.CLEARING

    def mark_notify_started(self) -> None:
        if not self.can_notify_unload:
            raise RuntimeError("aircraft has not cleared the cabinet")
        self.state = MissionState.NOTIFYING

    def mark_notified(self) -> None:
        if self.state != MissionState.NOTIFYING:
            raise RuntimeError("unload notification is out of sequence")
        self.state = MissionState.RTL

    def mark_rtl_complete(self) -> None:
        if self.state != MissionState.RTL:
            raise RuntimeError("RTL completion is out of sequence")
        self.state = MissionState.COMPLETE

    def abort(self) -> None:
        if self.state not in {MissionState.COMPLETE, MissionState.ABORTED}:
            self.state = MissionState.ABORTED

    def check(self, now: float) -> None:
        if self.state in {MissionState.IDLE, MissionState.COMPLETE, MissionState.ABORTED}:
            return
        if not self.cabinet.connected or now - self.cabinet.stamp > self.freshness_timeout_s:
            self.abort()
            return
        if not self.flight.connected or now - self.flight.stamp > self.freshness_timeout_s:
            self.abort()
            return
        if self.cabinet.fault_code != 0:
            self.abort()
            return
        if self.state in {MissionState.TAKEOFF, MissionState.CLEARING, MissionState.NOTIFYING}:
            self.can_notify_unload = (
                self.flight.armed
                and self.flight.altitude_m >= self.takeoff_clear_altitude_m
                and self.flight.horizontal_distance_m >= self.clear_radius_m
            )
