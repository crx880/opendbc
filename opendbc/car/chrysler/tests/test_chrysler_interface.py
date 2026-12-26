import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR, ChryslerSafetyFlags
from opendbc.sunnypilot.car.lateral_tune import get_low_speed_kp_scale


class TestRamDtAlphaLongInterface(unittest.TestCase):
  def _params(self, candidate, alpha_long):
    return CarInterface.get_params(candidate, gen_empty_fingerprint(), [], alpha_long, False, False)

  def test_ram_dt_offered_but_stock_by_default(self):
    CP = self._params(CAR.RAM_1500_5TH_GEN, False)
    self.assertTrue(CP.alphaLongitudinalAvailable)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertTrue(CP.pcmCruise)
    self.assertEqual(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG.value, 0)

  def test_ram_dt_alpha_long(self):
    CP = self._params(CAR.RAM_1500_5TH_GEN, True)
    self.assertTrue(CP.alphaLongitudinalAvailable)
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.pcmCruise)
    self.assertTrue(CP.radarUnavailable)
    self.assertEqual(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG.value,
                     ChryslerSafetyFlags.LONG.value)
    self.assertEqual(list(CP.longitudinalTuning.deprecated.kpBP), [0., 5., 15., 35.])
    for got, want in zip(CP.longitudinalTuning.deprecated.kpV, [0.45, 0.55, 0.70, 0.55], strict=True):
      self.assertAlmostEqual(got, want, places=6)
    self.assertEqual(list(CP.longitudinalTuning.kiBP), [0., 10., 20., 35.])
    for got, want in zip(CP.longitudinalTuning.kiV, [0.12, 0.22, 0.20, 0.14], strict=True):
      self.assertAlmostEqual(got, want, places=6)
    self.assertAlmostEqual(CP.steerActuatorDelay, 0.24, places=6)
    self.assertAlmostEqual(CP.lateralTuning.torque.latAccelFactor, 1.85, places=6)
    self.assertAlmostEqual(CP.lateralTuning.torque.friction, 0.06, places=6)
    self.assertEqual(CP.deprecated.vEgoStopping, 0.5)
    self.assertEqual(CP.deprecated.vEgoStarting, 0.5)
    self.assertEqual(CP.stopAccel, -1.5)
    self.assertAlmostEqual(CP.deprecated.stoppingDecelRate, 0.8, places=6)
    self.assertTrue(CP.deprecated.startingState)

  def test_ram_dt_low_speed_kp_scale_lookup(self):
    CP = self._params(CAR.RAM_1500_5TH_GEN, True)
    self.assertEqual(get_low_speed_kp_scale(CP), ([3.0, 10.0, 15.0, 25.0], [0.55, 0.55, 0.75, 1.0]))

  def _params_sp(self, car_fw, fingerprint=None):
    fingerprint = fingerprint or gen_empty_fingerprint()
    CP = CarInterface.get_params(CAR.RAM_1500_5TH_GEN, fingerprint, car_fw, True, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_1500_5TH_GEN, fingerprint, car_fw, True, False, False)
    return CP, CP_SP

  def test_ram_dt_min_steer_speed_for_68552788ac(self):
    fw = [structs.CarParams.CarFw(ecu='eps', fwVersion=b"68552788AC")]
    CP, _ = self._params_sp(fw)
    self.assertAlmostEqual(CP.minSteerSpeed, 2.85, places=6)

  def test_ram_dt_min_steer_speed_older_eps_and_no_min_override(self):
    older = [structs.CarParams.CarFw(ecu='eps', fwVersion=b"68312176AG")]
    CP, _ = self._params_sp(older)
    self.assertEqual(CP.minSteerSpeed, 0.0)

    current = [structs.CarParams.CarFw(ecu='eps', fwVersion=b"68552788AC")]
    fp = gen_empty_fingerprint()
    fp[0][0x4FF] = 8
    CP, _ = self._params_sp(current, fp)
    self.assertEqual(CP.minSteerSpeed, 0.0)

  def test_other_chrysler_platforms_unaffected(self):
    for candidate in (CAR.CHRYSLER_PACIFICA_2018, CAR.RAM_HD_5TH_GEN, CAR.JEEP_GRAND_CHEROKEE_2019):
      with self.subTest(candidate=candidate):
        CP = self._params(candidate, True)
        self.assertFalse(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertEqual(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG.value, 0)


if __name__ == "__main__":
  unittest.main()
