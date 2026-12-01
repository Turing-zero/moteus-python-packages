import asyncio
import sys
import time
import unittest
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
REPO_MOTEUS = PROJECT.parent.parent / "moteus"
sys.path.insert(0, str(PROJECT))
sys.path.insert(0, str(REPO_MOTEUS))

from moteus.protocol import Mode, Register

from _support import fake_controller, feed
from backends import BackendCycleTimeout, BackendError

RAW = [10.25, -3.5, 0.75]


def results_for(controller, raw, ms):
    return {
        motor_id: {
            Register.POSITION: float(position),
            Register.MODE: int(Mode.STOPPED),
            Register.FAULT: 0,
            Register.VELOCITY: 0.0,
            Register.TORQUE: 0.0,
            Register.Q_CURRENT: 0.0,
            Register.VOLTAGE: 24.0,
            Register.TEMPERATURE: 30.0,
            Register.TRAJECTORY_COMPLETE: 1,
            Register.MILLISECOND_COUNTER: int(count),
        }
        for motor_id, position, count in zip(controller.ids, raw, ms)
    }


def calibrated_holding(ms=(100000, 200000, 300000)):
    controller = fake_controller()
    feed(controller, RAW, ms_counters=ms)
    controller.calibrate()
    controller.hold()
    return controller


def lose_and_recover(controller, outage_s, ms_after, raw=RAW):
    controller._enter_link_loss("测试断链")
    # Pretend the last good frame was outage_s ago.
    for motor_id in controller.ids:
        controller._link_loss.update_time[motor_id] -= outage_s
    controller._link_loss.since -= outage_s
    controller._apply_results(results_for(controller, raw, ms_after), time.monotonic())


class FollowErrorTests(unittest.TestCase):
    def test_stalled_axis_target_does_not_wind_up(self):
        controller = fake_controller()
        controller.calibrate()
        controller.set_motor_velocity([0.5, 0.0, 0.0])
        command = controller._velocity_command
        actual = controller._raw_positions().copy()
        follow = controller.config.safety.velocity_follow_error_deg / 360.0
        # Feedback never moves (blocked), integrate for many cycles.
        for _ in range(50):
            command.last_time_s -= 0.25
            velocities = controller._current_velocities()
        self.assertLessEqual(abs(command.position_rev[0] - actual[0]), follow + 1e-12)
        self.assertTrue(command.follow_limited)
        self.assertEqual(velocities[controller.ids[0]], 0.0)
        self.assertIsNone(controller.fault)
        # Reversing immediately commands motion again: no stored windup to unwind.
        controller.set_motor_velocity([-0.5, 0.0, 0.0])
        controller._velocity_command.last_time_s -= 0.01
        velocities = controller._current_velocities()
        self.assertLess(velocities[controller.ids[0]], 0.0)
        self.assertFalse(controller._velocity_command.follow_limited)


class ZeroVelocityHoldTests(unittest.TestCase):
    def test_zero_velocity_holds_at_actual_position(self):
        for kind in ("motor", "rpy"):
            controller = fake_controller()
            controller.calibrate()
            setter = (controller.set_motor_velocity if kind == "motor"
                      else controller.set_rpy_velocity)
            setter([0.2, 0.0, 0.0] if kind == "motor" else [5.0, 0.0, 0.0])
            controller._velocity_command.last_time_s -= 0.25
            controller._current_velocities()  # target now leads feedback
            actual = controller._raw_positions().copy()
            setter([0, 0, 0])
            self.assertIsNone(controller._velocity_command)
            self.assertTrue(controller.enabled)
            self.assertIsNone(controller._trajectory)
            targets = [controller.motors[m].raw_target_rev for m in controller.ids]
            np.testing.assert_allclose(targets, actual)
            self.assertIn("在当前位置保持", controller.message)

    def test_zero_velocity_does_not_enable_stopped_group(self):
        controller = fake_controller()
        controller.calibrate()
        controller.stop()
        controller.set_motor_velocity([0, 0, 0])  # no error, no enable
        controller.set_rpy_velocity([0, 0, 0])
        self.assertFalse(controller.enabled)
        self.assertIsNone(controller._velocity_command)


class LinkRecoveryTests(unittest.TestCase):
    def test_dropout_keeps_zero_and_resumes_hold(self):
        controller = calibrated_holding()
        zero = controller.zero_rev.copy()
        lose_and_recover(controller, 2.0, (102000, 202000, 302000))
        self.assertTrue(controller.calibrated)
        np.testing.assert_allclose(controller.zero_rev, zero)
        self.assertTrue(controller.enabled)
        self.assertIsNone(controller.fault)
        self.assertIsNone(controller._link_loss)
        self.assertEqual(controller._link_recoveries, 1)
        self.assertIn("零位校验通过", controller.message)

    def test_counter_reset_means_reboot_and_invalidates(self):
        controller = calibrated_holding()
        lose_and_recover(controller, 2.0, (1500, 202000, 302000))
        self.assertFalse(controller.calibrated)
        self.assertFalse(controller.enabled)
        self.assertIn("疑似重启", controller.message)

    def test_missing_counter_invalidates(self):
        controller = fake_controller()
        controller.calibrate()  # fed without MILLISECOND_COUNTER
        controller.hold()
        lose_and_recover(controller, 1.0, (1000, 1000, 1000))
        self.assertFalse(controller.calibrated)
        self.assertIn("毫秒计数器", controller.message)

    def test_position_outside_calibrated_range_invalidates(self):
        controller = calibrated_holding()
        raw = list(RAW)
        raw[1] += 10.0  # ten turns: impossible for this mechanism
        lose_and_recover(controller, 1.0, (101000, 201000, 301000), raw=raw)
        self.assertFalse(controller.calibrated)
        self.assertIn("超出标定范围", controller.message)

    def test_stop_during_outage_does_not_auto_hold(self):
        controller = calibrated_holding()
        controller._enter_link_loss("测试断链")
        controller.stop()
        controller._apply_results(
            results_for(controller, RAW, (100500, 200500, 300500)), time.monotonic())
        self.assertTrue(controller.calibrated)
        self.assertFalse(controller.enabled)

    def test_stale_single_motor_does_not_latch_fault(self):
        controller = calibrated_holding()
        stale = time.monotonic() - 10.0
        for motor in controller.motors.values():
            motor.last_update = stale
        controller._apply_results({}, time.monotonic())
        self.assertIsNone(controller.fault)
        self.assertTrue(controller.calibrated)
        self.assertFalse(controller.enabled)
        self.assertIsNotNone(controller._link_loss)


class RunLoopLinkTests(unittest.IsolatedAsyncioTestCase):
    async def test_backend_error_enters_link_loss_not_invalidate(self):
        controller = calibrated_holding()
        backend = controller.backend
        calls = {"n": 0}

        async def cycle(*args, **kwargs):
            calls["n"] += 1
            if calls["n"] == 1:
                raise BackendError("moteus 控制周期超时")
            await asyncio.sleep(0.005)
            ms = [100000 + int((time.monotonic() - started) * 1000) + k * 100000
                  for k in range(3)]
            return results_for(controller, RAW, ms)

        async def open_():
            backend.is_open = True

        backend.cycle = cycle
        backend.open = open_
        started = time.monotonic() - 0.0
        # Make the pre-loss snapshot consistent with the counter model above.
        feed(controller, RAW, ms_counters=(100000, 200000, 300000))
        for motor in controller.motors.values():
            motor.last_update = started
        await controller.start()
        try:
            for _ in range(200):
                if controller._link_recoveries:
                    break
                await asyncio.sleep(0.01)
            self.assertEqual(controller._link_recoveries, 1, controller.message)
            self.assertTrue(controller.calibrated)
            self.assertTrue(controller.enabled)
            self.assertIsNone(controller.fault)
        finally:
            await controller.shutdown()

    async def _run_with_cycle(self, controller, cycle, until, timeout_s=3.0):
        backend = controller.backend

        async def open_():
            backend.is_open = True

        backend.cycle = cycle
        backend.open = open_
        await controller.start()
        try:
            deadline = time.monotonic() + timeout_s
            while not until() and time.monotonic() < deadline:
                await asyncio.sleep(0.01)
            # shutdown() stops the group; capture the live state first.
            return {"velocity_command": controller._velocity_command,
                    "enabled": controller.enabled,
                    "backend_open": controller.backend.is_open}
        finally:
            await controller.shutdown()

    async def test_sporadic_lost_replies_keep_velocity_stream(self):
        controller = calibrated_holding()
        controller.set_rpy_velocity([0.0, 0.0, 2.0])
        calls = {"n": 0, "ok": 0}
        started = time.monotonic()

        async def cycle(*args, **kwargs):
            calls["n"] += 1
            await asyncio.sleep(0.002)
            if calls["n"] % 4 in (1, 2):  # two of every four cycles lose replies
                raise BackendCycleTimeout("moteus 控制周期超时")
            calls["ok"] += 1
            ms = [100000 + int((time.monotonic() - started) * 1000) + k * 100000
                  for k in range(3)]
            return results_for(controller, RAW, ms)

        live = await self._run_with_cycle(controller, cycle, lambda: calls["ok"] >= 10)
        self.assertGreaterEqual(calls["ok"], 10)
        self.assertGreater(controller._missed_cycles, 0)
        self.assertEqual(controller._timeouts, 0)
        self.assertIsNone(controller._link_loss)
        self.assertEqual(controller._reconnects, 0)  # transport never closed/reopened
        self.assertTrue(live["backend_open"])
        self.assertIsNotNone(live["velocity_command"])
        self.assertTrue(live["enabled"])
        self.assertIsNone(controller.fault)
        self.assertEqual(controller.snapshot()["backend"]["missed_cycles"],
                         controller._missed_cycles)

    async def test_sustained_lost_replies_enter_link_loss(self):
        controller = calibrated_holding()
        controller.config.safety.feedback_timeout_s = 0.1
        for motor in controller.motors.values():
            motor.last_update = time.monotonic()

        async def cycle(*args, **kwargs):
            await asyncio.sleep(0.002)
            raise BackendCycleTimeout("moteus 控制周期超时")

        live = await self._run_with_cycle(controller, cycle,
                                          lambda: controller._link_loss is not None)
        self.assertGreater(controller._missed_cycles, 0)
        self.assertGreaterEqual(controller._timeouts, 1)
        self.assertIsNotNone(controller._link_loss)
        self.assertFalse(live["backend_open"])
        self.assertTrue(controller.calibrated)  # link loss, not invalidation


class MotorLimitClipTests(unittest.TestCase):
    def test_axis_outside_motor_limit_is_not_pulled_back(self):
        controller = fake_controller()
        controller.calibrate()
        # Actual motor angle (0 deg) is now above every motor's upper limit.
        controller.config.safety.motor_min_deg = (-20.0, -20.0, -20.0)
        controller.config.safety.motor_max_deg = (-10.0, -10.0, -10.0)
        controller.set_rpy_velocity([0.0, 0.0, 5.0])
        command = controller._velocity_command
        actual = controller._raw_positions().copy()
        command.last_time_s -= 0.05
        velocities = np.array(list(controller._current_velocities().values()))
        # Never yanked back towards the limit: the target stays at or beyond
        # the measured position for every axis.
        self.assertTrue(np.all(command.position_rev >= actual - 1e-12))
        # Outward (positive) axes are stopped; inward ones keep moving.
        self.assertTrue(np.all(velocities <= 1e-12))
        self.assertTrue(command.blocked)
        self.assertIsNone(controller.fault)
        self.assertIn("电机软限位", controller.message)
        # Reverse input moves inward and is not blocked by the soft limit.
        controller.set_rpy_velocity([0.0, 0.0, -5.0])
        controller._velocity_command.last_time_s -= 0.05
        reverse = np.array(list(controller._current_velocities().values()))
        self.assertTrue(np.any(np.abs(reverse) > 1e-9))
        self.assertTrue(np.all(reverse <= 1e-12))


if __name__ == "__main__":
    unittest.main()
