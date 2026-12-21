import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.chrysler.chryslercan import chrysler_checksum, create_das_3

DBC_NAME = "chrysler_ram_dt_generated"
DAS_3 = 0x99


def parse(dat):
  cp = CANParser(DBC_NAME, [("DAS_3", float("nan"))], 0)
  cp.update([(0, [(DAS_3, dat, 0)])])
  return dict(cp.vl["DAS_3"])


class TestCreateDas3(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)

  def _pack(self, **kwargs):
    values = {
      "active": 1, "available": 1, "engine_torque_req": 100.0,
      "engine_torque_req_max": 1, "disable_fuel_shutoff": 1,
      "acc_decel_req": 0, "acc_decel": 3.994, "standstill": 0, "go": 0,
    }
    return create_das_3(self.packer, **{**values, **kwargs})

  def test_fields_and_bus(self):
    addr, dat, bus = self._pack()
    self.assertEqual(addr, DAS_3)
    self.assertEqual(bus, 0)
    parsed = parse(dat)
    self.assertEqual(parsed["ACC_ACTIVE"], 1)
    self.assertEqual(parsed["ACC_AVAILABLE"], 1)
    self.assertAlmostEqual(parsed["ENGINE_TORQUE_REQUEST"], 100.0, places=3)
    self.assertEqual(parsed["ENGINE_TORQUE_REQUEST_MAX"], 1)
    self.assertEqual(parsed["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertEqual(parsed["ACC_DECEL_REQ"], 0)
    self.assertAlmostEqual(parsed["ACC_DECEL"], 3.994, places=3)
    self.assertEqual(parsed["ACC_STANDSTILL"], 0)
    self.assertEqual(parsed["ACC_GO"], 0)
    self.assertEqual(parsed["ACC_FAULTED"], 0)
    self.assertEqual(parsed["GR_MAX_REQ"], 0)
    self.assertEqual(parsed["COLLISION_BRK_PREP"], 0)
    self.assertEqual(parsed["ACC_BRK_PREP"], 0)

  def test_raw_layout_checksum_and_counter(self):
    _, dat, _ = self._pack()
    self.assertEqual(((dat[0] & 0x1F) << 8) | dat[1], 2400)
    self.assertEqual(((dat[2] & 0x0F) << 8) | dat[3], 0x0FFD)
    self.assertEqual((dat[4] >> 4) & 0x07, 0)
    self.assertEqual(dat[7], chrysler_checksum(DAS_3, None, bytearray(dat)))

    _, second, _ = self._pack()
    self.assertEqual(second[6] >> 4, ((dat[6] >> 4) + 1) % 16)

  def test_aeb_fields(self):
    _, dat, _ = self._pack(collision_brk_prep=1, acc_brk_prep=1, acc_decel_req=2, acc_decel=-2.0)
    parsed = parse(dat)
    self.assertEqual(parsed["COLLISION_BRK_PREP"], 1)
    self.assertEqual(parsed["ACC_BRK_PREP"], 1)
    self.assertEqual(parsed["ACC_DECEL_REQ"], 2)
    self.assertAlmostEqual(parsed["ACC_DECEL"], -2.0, places=3)


if __name__ == "__main__":
  unittest.main()
