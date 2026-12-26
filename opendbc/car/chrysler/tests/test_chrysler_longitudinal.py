import unittest

import numpy as np

from opendbc.car import structs
from opendbc.car.chrysler.carcontroller import (
  COAST_TORQUE_BP, COAST_TORQUE_V, LONG_ACCEL_TORQUE_MAX_BP, LONG_ACCEL_TORQUE_MAX_V,
)
from opendbc.car.chrysler.tests.conftest import (
  LongCtrlState, car_interface, cc_reader, das_3_frames, feed_long_can, parse_frame, step_long,
)


class TestRamDtLongitudinal(unittest.TestCase):
  def setUp(self):
    self.ci = car_interface(alpha_long=True)

  def _last(self, sends):
    frames = das_3_frames(sends)
    self.assertEqual(len(frames), 1)
    return parse_frame(frames[-1])

  def test_disengaged_mirrors_torque_and_is_inactive(self):
    sends = step_long(self.ci, long_active=False, ENGINE_TORQUE_REQUEST=12.5)
    das = self._last(sends)
    self.assertEqual(das["ACC_ACTIVE"], 0)
    self.assertEqual(das["ACC_AVAILABLE"], 1)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 12.5, places=2)
    self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 0)
    self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 0)
    self.assertEqual(das["ACC_DECEL_REQ"], 0)
    self.assertAlmostEqual(das["ACC_DECEL"], 3.994, places=3)
    self.assertEqual(das["ACC_STANDSTILL"], 0)
    self.assertEqual(das["ACC_GO"], 0)

  def test_disengaged_torque_is_clipped(self):
    sends = step_long(self.ci, long_active=False, ENGINE_TORQUE_REQUEST=290.25)
    das = self._last(sends)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 20.0, places=2)
    sends = step_long(self.ci, long_active=False, ENGINE_TORQUE_REQUEST=-38.5)
    das = self._last(sends)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], -38.5, places=2)

  def test_engaged_gas_sets_torque_and_fuel_shutoff(self):
    first = self._last(step_long(self.ci, accel=1.0, long_active=True))
    das = self._last(step_long(self.ci, accel=1.0, long_active=True))
    self.assertEqual(first["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 3.0, places=2)
    self.assertEqual(das["ACC_ACTIVE"], 1)
    self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 1)
    self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertEqual(das["ACC_DECEL_REQ"], 0)
    self.assertAlmostEqual(das["ACC_DECEL"], 3.994, places=3)
    self.assertGreater(das["ENGINE_TORQUE_REQUEST"], 5.5)

  def test_brake_has_two_frame_torque_max_pre_drop(self):
    first = self._last(step_long(self.ci, accel=-1.0))
    second = self._last(step_long(self.ci, accel=-1.0))
    third = self._last(step_long(self.ci, accel=-1.0))
    for das in (first, second):
      self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 1)
      self.assertEqual(das["ACC_DECEL_REQ"], 0)
      self.assertAlmostEqual(das["ACC_DECEL"], 3.994, places=3)
      self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 0)
    self.assertEqual(third["ENGINE_TORQUE_REQUEST_MAX"], 0)
    self.assertEqual(third["ACC_DECEL_REQ"], 1)
    self.assertAlmostEqual(third["ACC_DECEL"], -1.0, places=2)
    self.assertEqual(third["DISABLE_FUEL_SHUTOFF"], 0)
    self.assertLess(third["ENGINE_TORQUE_REQUEST"], 0.0)

  def test_standstill_hold(self):
    sends = step_long(self.ci, long_state=LongCtrlState.stopping, ENGINE_TORQUE_REQUEST=0.0)
    das = self._last(sends)
    self.assertEqual(das["ACC_STANDSTILL"], 0)

    for _ in range(12):
      sends = step_long(self.ci, accel=-1.5, long_state=LongCtrlState.stopping, speed=0.0)
      das = self._last(sends)
    self.assertEqual(das["ACC_STANDSTILL"], 1)
    self.assertEqual(das["ACC_GO"], 0)
    self.assertEqual(das["ACC_DECEL_REQ"], 1)
    self.assertAlmostEqual(das["ACC_DECEL"], -1.5, places=2)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], -30.0, places=2)

  def test_standstill_transition_rate_limits_from_positive(self):
    self.ci.CC.engine_torque_req_last = 10.0
    torques = []
    for _ in range(12):
      das = self._last(step_long(self.ci, accel=-1.5, long_state=LongCtrlState.stopping, speed=0.0))
      torques.append(das["ENGINE_TORQUE_REQUEST"])
    self.assertAlmostEqual(torques[0], 6.0, places=2)
    self.assertAlmostEqual(torques[-1], -30.0, places=2)
    self.assertTrue(all(abs(b - a) <= 4.0 + 1e-6 for a, b in zip(torques, torques[1:], strict=False)), torques)

  def test_positive_accel_rate_scales_above_10_mps(self):
    first = self._last(step_long(self.ci, accel=1.0, speed=45.0))
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 6.0, places=2)
    second = self._last(step_long(self.ci, accel=1.0, speed=45.0))
    self.assertAlmostEqual(second["ENGINE_TORQUE_REQUEST"], 12.0, places=2)

  def test_positive_accel_rate_scales_at_lower_accel_threshold(self):
    first = self._last(step_long(self.ci, accel=0.2, speed=45.0))
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 6.0, places=2)

  def test_positive_accel_rate_near_zero_and_low_speed_asymmetric_slew(self):
    near_zero = self._last(step_long(self.ci, accel=0.1, speed=45.0))
    self.assertAlmostEqual(near_zero["ENGINE_TORQUE_REQUEST"], 4.0, places=2)

    low_speed_ci = car_interface(alpha_long=True)
    first = self._last(step_long(low_speed_ci, accel=1.0, speed=18.0))
    second = self._last(step_long(low_speed_ci, accel=1.0, speed=18.0))
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 2.75, places=2)
    self.assertAlmostEqual(second["ENGINE_TORQUE_REQUEST"], 5.5, places=2)

    down_ci = car_interface(alpha_long=True)
    down_ci.CC.engine_torque_req_last = 50.0
    down = self._last(step_long(down_ci, accel=0.0, speed=20.0))
    self.assertAlmostEqual(down["ENGINE_TORQUE_REQUEST"], 46.0, places=2)

  def test_positive_accel_rate_schedule(self):
    cases = (
      (0.0, 1.0, 2.75),
      (18.0, 1.0, 2.75),
      (20.0, 1.0, 3.0),
      (21.6, 1.0, 3.5),
      (25.2, 1.0, 4.0),
      (28.8, 1.0, 4.0),
      (36.0, 1.0, 4.0),
      (45.0, 0.1, 4.0),
      (45.0, 1.0, 6.0),
    )
    for speed_kmh, accel, expected_rate in cases:
      with self.subTest(speed_kmh=speed_kmh, accel=accel):
        ci = car_interface(alpha_long=True)
        first = self._last(step_long(ci, accel=accel, speed=speed_kmh))
        self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], expected_rate, places=2)

    for speed_kmh in (0.0, 18.0, 20.0, 25.2, 45.0):
      with self.subTest(down_speed_kmh=speed_kmh):
        ci = car_interface(alpha_long=True)
        ci.CC.engine_torque_req_last = 200.0
        down = self._last(step_long(ci, accel=0.0, speed=speed_kmh))
        self.assertAlmostEqual(down["ENGINE_TORQUE_REQUEST"], 196.0, places=2)

  def test_braking_rate_stays_four_at_high_speed(self):
    first = self._last(step_long(self.ci, accel=-1.0, speed=45.0))
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], -4.0, places=2)

  def test_positive_accel_can_reach_torque_max(self):
    for _ in range(60):
      das = self._last(step_long(self.ci, accel=2.0, speed=60.0))
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 320.0, places=2)

  def test_speed_scheduled_accel_torque_max(self):
    self.assertEqual(LONG_ACCEL_TORQUE_MAX_BP, [0.0, 4.0, 8.0, 12.0, 20.0])
    self.assertEqual(LONG_ACCEL_TORQUE_MAX_V, [180.0, 225.0, 285.0, 320.0, 320.0])
    for speed_kmh, expected_max, steps in (
      (0.0, 180.0, 130),
      (14.4, 225.0, 130),
      (28.8, 285.0, 130),
      (43.2, 320.0, 80),
      (72.0, 320.0, 80),
    ):
      with self.subTest(speed_kmh=speed_kmh):
        ci = car_interface(alpha_long=True)
        for _ in range(steps):
          das = self._last(step_long(ci, accel=2.0, speed=speed_kmh))
        self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], expected_max, places=2)

  def test_mid_accel_knee(self):
    cases = ((0.0, 113.0), (0.6, 233.0), (1.4, 320.0))
    for accel, expected_torque in cases:
      with self.subTest(accel=accel):
        ci = car_interface(alpha_long=True)
        for _ in range(90):
          das = self._last(step_long(ci, accel=accel, speed=82.8))
        self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], expected_torque, places=2)

  def test_coast_torque_curve_is_monotonic_and_anchored(self):
    self.assertEqual(len(COAST_TORQUE_BP), len(COAST_TORQUE_V))
    self.assertTrue(all(b > a for a, b in zip(COAST_TORQUE_BP, COAST_TORQUE_BP[1:], strict=False)))
    self.assertTrue(all(b >= a for a, b in zip(COAST_TORQUE_V, COAST_TORQUE_V[1:], strict=False)))
    self.assertAlmostEqual(np.interp(7.5, COAST_TORQUE_BP, COAST_TORQUE_V), 25.0, places=3)
    self.assertAlmostEqual(np.interp(12.5, COAST_TORQUE_BP, COAST_TORQUE_V), 60.0, places=3)
    self.assertAlmostEqual(np.interp(17.5, COAST_TORQUE_BP, COAST_TORQUE_V), 82.0, places=3)
    self.assertAlmostEqual(np.interp(23.0, COAST_TORQUE_BP, COAST_TORQUE_V), 113.0, places=3)
    self.assertAlmostEqual(np.interp(28.0, COAST_TORQUE_BP, COAST_TORQUE_V), 113.0, places=3)
    self.assertAlmostEqual(np.interp(30.0, COAST_TORQUE_BP, COAST_TORQUE_V), 113.0, places=3)

  def test_fuel_shutoff_strict_two_nm_boundary(self):
    self.ci.CC.engine_torque_req_last = -0.75
    at_two = self._last(step_long(self.ci, accel=1.0, speed=0.0))
    self.assertAlmostEqual(at_two["ENGINE_TORQUE_REQUEST"], 2.0, places=2)
    self.assertEqual(at_two["DISABLE_FUEL_SHUTOFF"], 0)
    above = self._last(step_long(self.ci, accel=1.0, speed=0.0))
    self.assertGreater(above["ENGINE_TORQUE_REQUEST"], 2.0)
    self.assertEqual(above["DISABLE_FUEL_SHUTOFF"], 1)

  def test_standstill_resume_transitions_to_starting_and_ramps(self):
    for _ in range(12):
      hold = self._last(step_long(self.ci, accel=-1.5, long_state=LongCtrlState.stopping, speed=0.0))
    self.assertEqual(hold["ACC_STANDSTILL"], 1)
    self.assertEqual(hold["ACC_DECEL_REQ"], 1)
    self.assertAlmostEqual(hold["ENGINE_TORQUE_REQUEST"], -30.0, places=2)

    prev = hold["ENGINE_TORQUE_REQUEST"]
    reached_above_coast = False
    for step in range(36):
      speed = 0.0 if step < 5 else 20.0
      das = self._last(step_long(self.ci, accel=0.7, long_state=LongCtrlState.starting, speed=speed))
      self.assertEqual(das["ACC_STANDSTILL"], 0)
      self.assertEqual(das["ACC_GO"], 1)
      self.assertEqual(das["ACC_DECEL_REQ"], 0)
      self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 1)
      torque = das["ENGINE_TORQUE_REQUEST"]
      self.assertLessEqual(abs(torque - prev), 4.0 + 1e-6)
      prev = torque
      if torque > COAST_TORQUE_V[0]:
        reached_above_coast = True
    self.assertTrue(reached_above_coast)

  def test_starting_from_standstill(self):
    sends = step_long(self.ci, long_state=LongCtrlState.starting)
    das = self._last(sends)
    self.assertEqual(das["ACC_STANDSTILL"], 0)
    self.assertEqual(das["ACC_GO"], 1)
    self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 1)
    self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 2.5, places=2)
    self.assertEqual(das["ACC_DECEL_REQ"], 0)
    self.assertAlmostEqual(das["ACC_DECEL"], 3.994, places=3)

  def test_factory_aeb_passthrough(self):
    sends = step_long(self.ci, accel=1.0, COLLISION_BRK_PREP=1, ACC_DECEL_REQ=1, ACC_DECEL=-2.0)
    das = self._last(sends)
    self.assertEqual(das["COLLISION_BRK_PREP"], 1)
    self.assertEqual(das["ACC_DECEL_REQ"], 1)
    self.assertAlmostEqual(das["ACC_DECEL"], -2.0, places=2)
    self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 0)
    self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 0)

  def test_factory_aeb_passthrough_acc_decel_req_above_one(self):
    sends = step_long(self.ci, accel=1.0, ACC_DECEL_REQ=2, ACC_DECEL=-2.5, ENGINE_TORQUE_REQUEST=12.5)
    das = self._last(sends)
    self.assertEqual(das["ACC_ACTIVE"], 0)
    self.assertEqual(das["ACC_DECEL_REQ"], 2)
    self.assertAlmostEqual(das["ACC_DECEL"], -2.5, places=2)
    self.assertEqual(das["COLLISION_BRK_PREP"], 0)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 12.5, places=2)
    self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 0)
    self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 0)

  def test_factory_aeb_passthrough_when_long_inactive(self):
    sends = step_long(self.ci, long_active=False, ENGINE_TORQUE_REQUEST=12.5,
                      COLLISION_BRK_PREP=1, ACC_DECEL_REQ=2, ACC_DECEL=-3.0)
    das = self._last(sends)
    self.assertEqual(das["ACC_ACTIVE"], 0)
    self.assertEqual(das["COLLISION_BRK_PREP"], 1)
    self.assertEqual(das["ACC_DECEL_REQ"], 2)
    self.assertAlmostEqual(das["ACC_DECEL"], -3.0, places=2)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 12.5, places=2)
    self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 0)
    self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 0)

  def test_factory_aeb_passthrough_acc_brk_prep(self):
    for long_active in (True, False):
      with self.subTest(long_active=long_active):
        sends = step_long(self.ci, accel=1.0, long_active=long_active, ACC_BRK_PREP=1,
                          ACC_DECEL_REQ=1, ACC_DECEL=3.994, ENGINE_TORQUE_REQUEST=290.25)
        das = self._last(sends)
        self.assertEqual(das["ACC_ACTIVE"], 0)
        self.assertEqual(das["ACC_BRK_PREP"], 1)
        self.assertEqual(das["ACC_DECEL_REQ"], 1)
        self.assertAlmostEqual(das["ACC_DECEL"], 3.994, places=3)
        self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 20.0, places=2)
        self.assertEqual(das["ENGINE_TORQUE_REQUEST_MAX"], 0)
        self.assertEqual(das["DISABLE_FUEL_SHUTOFF"], 0)

  def test_no_stock_buttons_or_icbm_when_long(self):
    step_long(self.ci)
    self.ci.CC.frame = 10
    CC = structs.CarControl()
    CC.cruiseControl.cancel = True
    sends = self.ci.apply(CC.as_reader(), structs.CarControlSP(), 0)[1]
    self.assertNotIn(0xB1, [addr for addr, _, _ in sends])

    self.ci.CC.frame = 10
    CC = structs.CarControl()
    CC.cruiseControl.resume = True
    sends = self.ci.apply(CC.as_reader(), structs.CarControlSP(), 0)[1]
    self.assertNotIn(0xB1, [addr for addr, _, _ in sends])

    self.ci.CC.frame = 10
    self.ci.CS.button_counter = 1
    cc_sp = structs.CarControlSP()
    cc_sp.intelligentCruiseButtonManagement.sendButton = structs.IntelligentCruiseButtonManagement.SendButtonState.increase
    sends = self.ci.apply(structs.CarControl().as_reader(), cc_sp, 0)[1]
    self.assertNotIn(0xB1, [addr for addr, _, _ in sends])

  def test_stock_buttons_still_send_when_not_long(self):
    ci = car_interface(alpha_long=False)
    ci.CC.frame = 10
    CC = structs.CarControl()
    CC.cruiseControl.cancel = True
    sends = ci.apply(CC.as_reader(), structs.CarControlSP(), 0)[1]
    self.assertIn(0xB1, [addr for addr, _, _ in sends])

  def test_icbm_still_sends_when_not_long(self):
    ci = car_interface(alpha_long=False)
    ci.CC.frame = 10
    ci.CS.button_counter = 1
    cc_sp = structs.CarControlSP()
    cc_sp.intelligentCruiseButtonManagement.sendButton = structs.IntelligentCruiseButtonManagement.SendButtonState.increase
    sends = ci.apply(structs.CarControl().as_reader(), cc_sp, 0)[1]
    self.assertIn(0xB1, [addr for addr, _, _ in sends])

  def test_starting_torque_rate_limit(self):
    first = self._last(step_long(self.ci, long_state=LongCtrlState.starting))
    second = self._last(step_long(self.ci, long_state=LongCtrlState.starting))
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 2.5, places=2)
    self.assertAlmostEqual(second["ENGINE_TORQUE_REQUEST"], 5.0, places=2)
    self.assertEqual(first["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertEqual(second["DISABLE_FUEL_SHUTOFF"], 1)

  def test_starting_torque_capped_at_50(self):
    for _ in range(40):
      das = self._last(step_long(self.ci, accel=1.0, long_state=LongCtrlState.starting))
    self.assertLessEqual(das["ENGINE_TORQUE_REQUEST"], 50.0)
    self.assertAlmostEqual(das["ENGINE_TORQUE_REQUEST"], 50.0, places=2)

  def test_engagement_torque_ramp(self):
    disengaged = self._last(step_long(self.ci, long_active=False, ENGINE_TORQUE_REQUEST=0.0))
    self.assertAlmostEqual(disengaged["ENGINE_TORQUE_REQUEST"], 0.0, places=2)
    first = self._last(step_long(self.ci, accel=1.0, long_active=True))
    second = self._last(step_long(self.ci, accel=1.0, long_active=True))
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 3.0, places=2)
    self.assertAlmostEqual(second["ENGINE_TORQUE_REQUEST"], 6.25, places=2)
    self.assertEqual(first["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertEqual(second["DISABLE_FUEL_SHUTOFF"], 1)

  def test_coast_fuel_shutoff_follows_torque_sign(self):
    first = self._last(step_long(self.ci, accel=0.0))
    positive = self._last(step_long(self.ci, accel=0.0))
    self.assertGreater(first["ENGINE_TORQUE_REQUEST"], 2.0)
    self.assertEqual(first["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertGreater(positive["ENGINE_TORQUE_REQUEST"], 5.0)
    self.assertEqual(positive["DISABLE_FUEL_SHUTOFF"], 1)

    neg_ci = car_interface(alpha_long=True)
    negative = self._last(step_long(neg_ci, accel=-0.25))
    self.assertLess(negative["ENGINE_TORQUE_REQUEST"], 0.0)
    self.assertEqual(negative["DISABLE_FUEL_SHUTOFF"], 0)

  def test_fuel_shutoff_and_etr_max_gating(self):
    low = self._last(step_long(self.ci, accel=-0.13))
    self.assertGreater(low["ENGINE_TORQUE_REQUEST"], 0.0)
    self.assertLessEqual(low["ENGINE_TORQUE_REQUEST"], 2.0)
    self.assertEqual(low["DISABLE_FUEL_SHUTOFF"], 0)
    self.assertEqual(low["ENGINE_TORQUE_REQUEST_MAX"], 1)

    high = self._last(step_long(self.ci, accel=-0.10))
    self.assertGreater(high["ENGINE_TORQUE_REQUEST"], 2.0)
    self.assertEqual(high["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertEqual(high["ENGINE_TORQUE_REQUEST_MAX"], 1)

  def test_brake_mode_hysteresis(self):
    between = self._last(step_long(self.ci, accel=-0.25))
    self.assertFalse(self.ci.CC.in_braking_mode)
    self.assertEqual(between["ACC_DECEL_REQ"], 0)

    for _ in range(3):
      braking = self._last(step_long(self.ci, accel=-1.0))
    self.assertTrue(self.ci.CC.in_braking_mode)
    self.assertEqual(braking["ACC_DECEL_REQ"], 1)

    braking = self._last(step_long(self.ci, accel=-0.20))
    self.assertTrue(self.ci.CC.in_braking_mode)
    self.assertEqual(braking["ACC_DECEL_REQ"], 1)

    torque = self._last(step_long(self.ci, accel=-0.10))
    self.assertFalse(self.ci.CC.in_braking_mode)
    self.assertEqual(torque["ACC_DECEL_REQ"], 0)

    torque = self._last(step_long(self.ci, accel=-0.20))
    self.assertFalse(self.ci.CC.in_braking_mode)
    self.assertEqual(torque["ACC_DECEL_REQ"], 0)

  def test_brake_torque_rate_limit_from_positive(self):
    self.ci.CC.engine_torque_req_last = 20.0
    first = self._last(step_long(self.ci, accel=-1.0))
    second = self._last(step_long(self.ci, accel=-1.0))
    self.assertTrue(self.ci.CC.in_braking_mode)
    self.assertAlmostEqual(first["ENGINE_TORQUE_REQUEST"], 16.0, places=2)
    self.assertAlmostEqual(second["ENGINE_TORQUE_REQUEST"], 12.0, places=2)
    self.assertLessEqual(first["ENGINE_TORQUE_REQUEST"] - second["ENGINE_TORQUE_REQUEST"], 4.0 + 1e-6)

  def test_aeb_reports_factory_decel_in_actuators(self):
    feed_long_can(self.ci, COLLISION_BRK_PREP=1, ACC_DECEL_REQ=1, ACC_DECEL=-2.0)
    new_actuators, sends = self.ci.apply(cc_reader(accel=1.0), structs.CarControlSP(), 0)
    self.assertAlmostEqual(new_actuators.accel, -2.0, places=2)
    self.assertEqual(len(das_3_frames(sends)), 1)

  def test_odd_frame_persists_applied_accel(self):
    sends = step_long(self.ci, accel=-1.5, long_state=LongCtrlState.stopping, speed=0.0)
    das = self._last(sends)
    self.assertAlmostEqual(das["ACC_DECEL"], -1.5, places=2)

    feed_long_can(self.ci, speed=0.0)
    new_even, _ = self.ci.apply(cc_reader(accel=-1.5, long_state=LongCtrlState.stopping), structs.CarControlSP(), 0)
    self.assertAlmostEqual(new_even.accel, -1.5, places=3)
    new_odd, sends = self.ci.apply(cc_reader(accel=-1.2, long_state=LongCtrlState.stopping), structs.CarControlSP(), 0)
    self.assertAlmostEqual(new_odd.accel, -1.5, places=3)
    self.assertEqual(das_3_frames(sends), [])

    feed_long_can(self.ci, speed=0.0)
    new_even, _ = self.ci.apply(cc_reader(accel=0.7, long_state=LongCtrlState.starting), structs.CarControlSP(), 0)
    self.assertAlmostEqual(new_even.accel, 0.0, places=3)
    new_odd, sends = self.ci.apply(cc_reader(accel=0.7, long_state=LongCtrlState.starting), structs.CarControlSP(), 0)
    self.assertAlmostEqual(new_odd.accel, 0.0, places=3)
    self.assertEqual(das_3_frames(sends), [])

  def test_torque_stays_in_bounds(self):
    for _ in range(60):
      sends = step_long(self.ci, accel=2.0)
    das = self._last(sends)
    self.assertLessEqual(das["ENGINE_TORQUE_REQUEST"], 320.0)
    for _ in range(60):
      sends = step_long(self.ci, accel=-3.5)
    das = self._last(sends)
    self.assertGreaterEqual(das["ENGINE_TORQUE_REQUEST"], -50.0)


if __name__ == "__main__":
  unittest.main()
