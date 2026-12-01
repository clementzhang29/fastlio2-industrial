import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from otis_cabinet_bridge.mission_state import (  # noqa: E402
    CabinetSnapshot,
    FlightSnapshot,
    MissionState,
    MissionStateMachine,
)


class MissionStateMachineTests(unittest.TestCase):
    def setUp(self):
        self.machine = MissionStateMachine(
            ready_samples=2,
            sample_interval_s=0.2,
            takeoff_clear_altitude_m=2.0,
            clear_radius_m=3.0,
        )

    def test_ready_requires_two_samples_and_start_then_lands(self):
        self.assertEqual(self.machine.state, MissionState.IDLE)
        self.machine.update_cabinet(CabinetSnapshot(True, True, True, 0, 1.0))
        self.assertEqual(self.machine.state, MissionState.IDLE)
        self.machine.update_cabinet(CabinetSnapshot(True, True, True, 0, 1.2))
        self.assertTrue(self.machine.ready_confirmed)
        self.machine.start(1.3)
        self.assertEqual(self.machine.state, MissionState.LANDING_REQUESTED)
        self.machine.mark_land_mode_requested()
        self.assertEqual(self.machine.state, MissionState.LANDING)

    def test_unload_notification_is_blocked_until_clear_of_cabinet(self):
        self.machine.force_state(MissionState.CLEARING)
        self.machine.update_flight(FlightSnapshot(True, True, 0.2, 0.1, 0.0, 2.0))
        self.assertFalse(self.machine.can_notify_unload)
        self.machine.update_flight(FlightSnapshot(True, True, 2.1, 3.5, 0.0, 2.1))
        self.assertTrue(self.machine.can_notify_unload)

    def test_freshness_or_fault_aborts_automatic_flow(self):
        self.machine.force_state(MissionState.LANDING)
        self.machine.update_cabinet(CabinetSnapshot(False, False, False, 0, 10.0))
        self.machine.update_flight(FlightSnapshot(False, False, 0.0, 0.0, 0.0, 0.0))
        self.machine.check(10.1)
        self.assertEqual(self.machine.state, MissionState.ABORTED)


if __name__ == "__main__":
    unittest.main()
