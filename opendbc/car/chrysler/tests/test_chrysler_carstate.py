import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR

DBC_NAME = "chrysler_ram_dt_generated"
DAS_3 = 0x99
ESP_8 = 0x79


def interface(alpha_long):
  CP = CarInterface.get_params(CAR.RAM_1500_5TH_GEN, gen_empty_fingerprint(), [], alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_1500_5TH_GEN, gen_empty_fingerprint(), [], alpha_long, False, False)
  return CarInterface(CP, CP_SP)


class TestRamDtCarState(unittest.TestCase):
  def _feed(self, ci, das_3_values, speed=0.0):
    ci.update([])
    packer = CANPacker(DBC_NAME)
    das_3 = packer.make_can_msg("DAS_3", 2, das_3_values)[1]
    esp_8 = packer.make_can_msg("ESP_8", 0, {"Vehicle_Speed": speed})[1]
    return ci.update([(0, [(DAS_3, das_3, 2), (ESP_8, esp_8, 0)])])[0]

  def test_caches_das_3_and_overrides_cruise_state_when_long(self):
    ci = interface(True)
    ret = self._feed(ci, {
      "ENGINE_TORQUE_REQUEST": 12.5, "COLLISION_BRK_PREP": 1,
      "ACC_DECEL_REQ": 2, "ACC_DECEL": -3.0, "ACC_BRK_PREP": 1,
      "ACC_AVAILABLE": 1, "ACC_ACTIVE": 1, "ACC_STANDSTILL": 1,
    }, speed=0.0)

    self.assertEqual(ci.CS.das_3_engine_torque_req, 12.5)
    self.assertEqual(ci.CS.das_3_collision_brk_prep, 1)
    self.assertEqual(ci.CS.das_3_acc_decel_req, 2)
    self.assertAlmostEqual(ci.CS.das_3_acc_decel, -3.0, places=2)
    self.assertEqual(ci.CS.das_3_acc_brk_prep, 1)
    self.assertTrue(ret.cruiseState.available)
    self.assertFalse(ret.cruiseState.enabled)
    self.assertEqual(ret.cruiseState.standstill, ret.standstill)
    self.assertTrue(ret.standstill)

  def test_reads_driver_buttons_from_bus0(self):
    ci = interface(True)
    ci.update([])
    packer = CANPacker(DBC_NAME)
    buttons = packer.make_can_msg("CRUISE_BUTTONS", 0, {"ACC_Decel": 1})[1]
    das_3 = packer.make_can_msg("DAS_3", 2, {"ACC_AVAILABLE": 1})[1]
    esp_8 = packer.make_can_msg("ESP_8", 0, {"Vehicle_Speed": 10.0})[1]
    ret = ci.update([(0, [(0xB1, buttons, 0), (DAS_3, das_3, 2), (ESP_8, esp_8, 0)])])[0]
    self.assertTrue(any(e.type == structs.CarState.ButtonEvent.Type.decelCruise and e.pressed for e in ret.buttonEvents))

  def test_long_standstill_override_is_isolated(self):
    ci = interface(True)
    ret = self._feed(ci, {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 1, "ACC_STANDSTILL": 1}, speed=10.0)
    self.assertFalse(ret.standstill)
    self.assertFalse(ret.cruiseState.standstill)

  def test_stock_cruise_state_unchanged(self):
    ci = interface(False)
    ret = self._feed(ci, {"ACC_AVAILABLE": 1, "ACC_ACTIVE": 1}, speed=10.0)
    self.assertTrue(ret.cruiseState.available)
    self.assertTrue(ret.cruiseState.enabled)


if __name__ == "__main__":
  unittest.main()
