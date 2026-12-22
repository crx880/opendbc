#!/usr/bin/env python3
import unittest

from opendbc.car.chrysler.chryslercan import chrysler_checksum
from opendbc.car.chrysler.values import ChryslerSafetyFlags
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerSafetyFlagsSP
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
class TestChryslerSafety(common.CarSafetyTest, common.MotorTorqueSteeringSafetyTest):
  DBC = "chrysler_pacifica_2017_hybrid_generated"
  SAFETY_MODEL = CarParams.SafetyModel.chrysler

  TX_MSGS = [[0x23B, 0], [0x292, 0], [0x2A6, 0], [0x2D9, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x292, 0x2A6, 0x2D9)}
  FWD_BLACKLISTED_ADDRS = {2: [0x292, 0x2A6, 0x2D9]}

  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [261]
  MAX_RT_DELTA = 112
  MAX_TORQUE_ERROR = 80

  LKAS_ACTIVE_VALUE = 1

  DAS_BUS = 0

  def _button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.DAS_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACC_ACTIVE": enable}
    return self.packer.make_can_msg_safety("DAS_3", self.DAS_BUS, values)

  def _speed_msg(self, speed):
    values = {"SPEED_LEFT": speed, "SPEED_RIGHT": speed}
    return self.packer.make_can_msg_safety("SPEED_1", 0, values)

  def _user_gas_msg(self, gas):
    values = {"Accelerator_Position": gas}
    return self.packer.make_can_msg_safety("ECM_5", 0, values)

  def _user_brake_msg(self, brake):
    values = {"Brake_Pedal_State": 1 if brake else 0}
    return self.packer.make_can_msg_safety("ESP_1", 0, values)

  def _torque_meas_msg(self, torque):
    values = {"EPS_TORQUE_MOTOR": torque}
    return self.packer.make_can_msg_safety("EPS_2", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"STEERING_TORQUE": torque, "LKAS_CONTROL_BIT": self.LKAS_ACTIVE_VALUE if steer_req else 0}
    return self.packer.make_can_msg_safety("LKAS_COMMAND", 0, values)

  def test_buttons(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)

      # resume/accel/decel only while controls allowed
      self.assertEqual(controls_allowed, self._tx(self._button_msg(resume=True)))
      self.assertEqual(controls_allowed, self._tx(self._button_msg(accel=True)))
      self.assertEqual(controls_allowed, self._tx(self._button_msg(decel=True)))

      # can always cancel
      self.assertTrue(self._tx(self._button_msg(cancel=True)))

      # invalid: more than one button pressed
      combos = [
        # 2 buttons
        {"cancel": True, "resume": True},
        {"cancel": True, "accel": True},
        {"cancel": True, "decel": True},
        {"resume": True, "accel": True},
        {"resume": True, "decel": True},
        {"accel": True, "decel": True},

        # 3 buttons
        {"cancel": True, "resume": True, "accel": True},
        {"cancel": True, "resume": True, "decel": True},
        {"cancel": True, "accel": True, "decel": True},
        {"resume": True, "accel": True, "decel": True},

        # all 4 buttons
        {"cancel": True, "resume": True, "accel": True, "decel": True},
      ]

      for combo in combos:
        with self.subTest(combo=combo):
          self.assertFalse(self._tx(self._button_msg(**combo)))

  def _lkas_button_msg(self, enabled):
    values = {"TOGGLE_LKAS": enabled}
    return self.packer.make_can_msg_safety("TRACTION_BUTTON", 0, values)

  def _ignore_frequency_check_msgs(self):
    return [self._lkas_button_msg(False)]


class TestChryslerRamDTSafety(TestChryslerSafety):
  DBC = "chrysler_ram_dt_generated"

  SAFETY_PARAM = ChryslerSafetyFlags.RAM_DT

  TX_MSGS = [[0xB1, 2], [0xA6, 0], [0xFA, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0xA6, 0xFA)}
  FWD_BLACKLISTED_ADDRS = {2: [0xA6, 0xFA]}

  MAX_RATE_UP = 6
  MAX_RATE_DOWN = 6
  MAX_TORQUE_LOOKUP = [0], [350]

  DAS_BUS = 2

  LKAS_ACTIVE_VALUE = 2

  def _speed_msg(self, speed):
    values = {"Vehicle_Speed": speed}
    return self.packer.make_can_msg_safety("ESP_8", 0, values)

  def _lkas_button_msg(self, enabled):
    values = {"LKAS_Button": enabled}
    return self.packer.make_can_msg_safety("Center_Stack_2", 0, values)

  def test_cruise_buttons_forwarding_unchanged_stock(self):
    msg = self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {"ACC_Decel": 1, "ACC_Cancel": 1})
    self.assertEqual(fwd_rewrite(self.safety, msg), bytes(msg.data[0:8]))

class TestChryslerRamHDSafety(TestChryslerSafety):
  DBC = "chrysler_ram_hd_generated"

  SAFETY_PARAM = ChryslerSafetyFlags.RAM_HD

  TX_MSGS = [[0x275, 0], [0x276, 0], [0x23A, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x276, 0x275)}
  FWD_BLACKLISTED_ADDRS = {2: [0x275, 0x276]}

  MAX_TORQUE_LOOKUP = [0], [361]
  MAX_RATE_UP = 14
  MAX_RATE_DOWN = 14
  MAX_RT_DELTA = 182

  DAS_BUS = 2

  LKAS_ACTIVE_VALUE = 2

  def _speed_msg(self, speed):
    values = {"Vehicle_Speed": speed}
    return self.packer.make_can_msg_safety("ESP_8", 0, values)

  def _lkas_button_msg(self, enabled):
    values = {"LKAS_Button": enabled}
    return self.packer.make_can_msg_safety("Center_Stack_2", 0, values)


class TestChryslerRamHDAltButtonSafety(TestChryslerRamHDSafety):
  TX_MSGS = [[0x275, 0], [0x276, 0], [0x23B, 2]]

  def setUp(self):
    self._safety_param_sp = ChryslerSafetyFlagsSP.RAM_HD_ALT_BUTTONS
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def _button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.DAS_BUS, values)


def fwd_rewrite(safety, msg):
  out = libsafety_py.ffi.new('CANPacket_t *')
  out[0] = msg[0]
  safety.safety_fwd_rewrite(out)
  return bytes(out[0].data[0:8])


class TestChryslerRamDTLongSafety(TestChryslerRamDTSafety):
  SAFETY_PARAM = ChryslerSafetyFlags.RAM_DT | ChryslerSafetyFlags.LONG

  TX_MSGS = [[0xA6, 0], [0xFA, 0], [0x99, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0xA6, 0xFA, 0x99)}
  FWD_BLACKLISTED_ADDRS = {2: [0xA6, 0xFA, 0x99]}

  # openpilot longitudinal bypasses stock PCM cruise engagement
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  # cruise buttons are not TX'd under openpilot longitudinal
  def test_buttons(self):
    pass

  def test_cruise_buttons_forwarding_unchanged_stock(self):
    pass

  def _button_msg(self, cancel=False, resume=False, accel=False, decel=False):
    values = {"ACC_Cancel": cancel, "ACC_Resume": resume, "ACC_Accel": accel, "ACC_Decel": decel}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, values)

  def _das_3_msg(self, **values):
    defaults = {
      "ENGINE_TORQUE_REQUEST": 0.0, "ENGINE_TORQUE_REQUEST_MAX": 0,
      "ACC_STANDSTILL": 0, "ACC_GO": 0, "ACC_DECEL": 3.994,
      "ACC_AVAILABLE": 1, "ACC_ACTIVE": 0, "DISABLE_FUEL_SHUTOFF": 0,
      "GR_MAX_REQ": 0, "ACC_DECEL_REQ": 0, "ACC_FAULTED": 0,
      "COLLISION_BRK_PREP": 0, "ACC_BRK_PREP": 0,
    }
    return self.packer.make_can_msg_safety("DAS_3", 0, {**defaults, **values})

  def _acc_msg(self, main_on):
    return self.packer.make_can_msg_safety("DAS_3", 2, {"ACC_AVAILABLE": int(main_on)})

  def test_buttons_engage_and_cancel(self):
    self._rx(self._acc_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

    for btn in ("accel", "decel", "resume"):
      self.safety.set_controls_allowed(False)
      self._rx(self._button_msg(**{btn: False}))
      self._rx(self._button_msg(**{btn: True}))
      self.assertTrue(self.safety.get_controls_allowed(), btn)
      self._rx(self._button_msg(**{btn: False}))

      self._rx(self._button_msg(cancel=True))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._button_msg(cancel=False))

  def test_buttons_cancel_precedence_over_resume(self):
    self._rx(self._acc_msg(True))
    self._rx(self._button_msg())

    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(cancel=True, resume=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg())

    self.safety.set_controls_allowed(False)
    self._rx(self._button_msg(cancel=True, resume=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg())

  def test_buttons_do_not_engage_without_main_or_with_brake(self):
    for main_on in (False, True):
      self._rx(self._acc_msg(main_on))
      if main_on:
        self._rx(self._user_brake_msg(True))

      self.safety.set_controls_allowed(False)
      self._rx(self._button_msg(resume=True))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._button_msg(resume=False))

      if main_on:
        self._rx(self._user_brake_msg(False))

  def test_gas_or_brake_disengage(self):
    self._rx(self._acc_msg(True))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(True))
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self._rx(self._user_gas_msg(False))
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(False))

  def test_pcm_status_does_not_engage_controls(self):
    self.safety.set_controls_allowed(False)
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_buttons_forwarding_strips_engage_bits(self):
    msg = self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {
      "ACC_Cancel": 1, "ACC_Distance_Dec": 1, "ACC_Accel": 1, "ACC_Decel": 1, "ACC_Resume": 1, "Cruise_OnOff": 1,
    })
    rewritten = fwd_rewrite(self.safety, msg)
    original = int(msg.data[0])
    self.assertEqual(original & 0x1C, 0x1C)
    self.assertEqual(rewritten[0], original & ~0x1C)
    self.assertTrue(rewritten[0] & 0x01)
    self.assertTrue(rewritten[0] & 0x02)
    self.assertTrue(rewritten[0] & 0x40)
    self.assertEqual(rewritten[2], chrysler_checksum(0xB1, None, bytearray(rewritten[:3])))

  def test_cruise_buttons_forwarding_recomputes_crc_for_engage_bits(self):
    for signal in ("ACC_Accel", "ACC_Decel", "ACC_Resume"):
      with self.subTest(signal=signal):
        msg = self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {signal: 1})
        rewritten = fwd_rewrite(self.safety, msg)
        self.assertEqual(rewritten[0] & 0x1C, 0)
        self.assertEqual(rewritten[2], chrysler_checksum(0xB1, None, bytearray(rewritten[:3])))

  def test_cruise_buttons_forwarding_only_changes_cruise_buttons(self):
    other = common.make_msg(0, 0x99, 8)
    self.assertEqual(fwd_rewrite(self.safety, other), bytes(other.data[0:8]))

  def test_cruise_buttons_forwarding_noop_when_no_engage_bits(self):
    msg = self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {"ACC_Cancel": 1, "ACC_Distance_Dec": 1})
    self.assertEqual(fwd_rewrite(self.safety, msg), bytes(msg.data[0:8]))

  def test_das_3_inactive(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._das_3_msg()))
    self.assertTrue(self._tx(self._das_3_msg(ENGINE_TORQUE_REQUEST=20.0)))
    self.assertTrue(self._tx(self._das_3_msg(ENGINE_TORQUE_REQUEST=-50.0)))

    active = [
      {"ACC_ACTIVE": 1}, {"ACC_DECEL_REQ": 1}, {"ACC_DECEL": 3.0},
      {"ENGINE_TORQUE_REQUEST_MAX": 1}, {"ACC_STANDSTILL": 1}, {"ACC_GO": 1},
      {"ENGINE_TORQUE_REQUEST": 21.0}, {"ENGINE_TORQUE_REQUEST": -51.0},
      {"GR_MAX_REQ": 1}, {"ACC_FAULTED": 1}, {"DISABLE_FUEL_SHUTOFF": 1},
    ]
    for values in active:
      with self.subTest(values=values):
        self.assertFalse(self._tx(self._das_3_msg(**values)))

  def test_das_3_active_bounds(self):
    self.safety.set_controls_allowed(True)

    self.assertTrue(self._tx(self._das_3_msg(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=100.0)))
    self.assertTrue(self._tx(self._das_3_msg(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=320.0)))
    self.assertTrue(self._tx(self._das_3_msg(ACC_ACTIVE=1, ENGINE_TORQUE_REQUEST=-50.0)))
    self.assertFalse(self._tx(self._das_3_msg(ACC_DECEL=-4.0)))
    self.assertFalse(self._tx(self._das_3_msg(ACC_DECEL=4.0)))
    self.assertFalse(self._tx(self._das_3_msg(ENGINE_TORQUE_REQUEST=-51.0)))
    self.assertFalse(self._tx(self._das_3_msg(ENGINE_TORQUE_REQUEST=321.0)))
    self.assertFalse(self._tx(self._das_3_msg(ENGINE_TORQUE_REQUEST_MAX=1, ACC_DECEL_REQ=1)))
    self.assertFalse(self._tx(self._das_3_msg(ENGINE_TORQUE_REQUEST_MAX=1, ACC_DECEL=-1.0)))
    self.assertFalse(self._tx(self._das_3_msg(GR_MAX_REQ=1)))
    self.assertFalse(self._tx(self._das_3_msg(ACC_FAULTED=1)))

  def test_das_3_aeb_passthrough_when_inactive(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._das_3_msg(COLLISION_BRK_PREP=1, ACC_DECEL_REQ=1, ACC_DECEL=0.0)))
    self.assertTrue(self._tx(self._das_3_msg(ACC_DECEL_REQ=2, ACC_DECEL=-2.0)))
    self.assertTrue(self._tx(self._das_3_msg(ACC_BRK_PREP=1, ACC_DECEL_REQ=1, ACC_DECEL=-2.0)))

    # exact boundaries accepted in AEB passthrough
    self.assertTrue(self._tx(self._das_3_msg(COLLISION_BRK_PREP=1, ENGINE_TORQUE_REQUEST=20.0)))
    self.assertTrue(self._tx(self._das_3_msg(COLLISION_BRK_PREP=1, ENGINE_TORQUE_REQUEST=-50.0)))
    self.assertTrue(self._tx(self._das_3_msg(COLLISION_BRK_PREP=1, ACC_DECEL=3.994)))
    self.assertTrue(self._tx(self._das_3_msg(COLLISION_BRK_PREP=1, ACC_DECEL=-10.0)))

  def test_das_3_aeb_passthrough_invalid_fields(self):
    invalid = [
      {"ENGINE_TORQUE_REQUEST": 21.0},
      {"ENGINE_TORQUE_REQUEST": -51.0},
      {"ENGINE_TORQUE_REQUEST_MAX": 1},
      {"ACC_GO": 1},
      {"ACC_STANDSTILL": 1},
      {"ACC_ACTIVE": 1},
      {"ACC_DECEL": 4.0},
      {"GR_MAX_REQ": 1},
      {"ACC_FAULTED": 1},
      {"DISABLE_FUEL_SHUTOFF": 1},
    ]
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._das_3_msg(COLLISION_BRK_PREP=1, ACC_DECEL=-2.0)))
      self.assertTrue(self._tx(self._das_3_msg(ACC_BRK_PREP=1, ACC_DECEL=-2.0)))
      for flag in ({"COLLISION_BRK_PREP": 1}, {"ACC_BRK_PREP": 1}):
        for values in invalid:
          with self.subTest(controls_allowed=controls_allowed, flag=flag, values=values):
            self.assertFalse(self._tx(self._das_3_msg(**flag, **values)))


if __name__ == "__main__":
  unittest.main()
