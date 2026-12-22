from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR

DBC_NAME = "chrysler_ram_dt_generated"
DAS_3 = 0x99
ESP_8 = 0x79

LongCtrlState = structs.CarControl.Actuators.LongControlState


def car_params(alpha_long):
  return CarInterface.get_params(CAR.RAM_1500_5TH_GEN, gen_empty_fingerprint(), [], alpha_long, False, False)


def car_params_sp(CP, alpha_long):
  return CarInterface.get_params_sp(CP, CAR.RAM_1500_5TH_GEN, gen_empty_fingerprint(), [], alpha_long, False, False)


def car_interface(alpha_long=False):
  CP = car_params(alpha_long)
  CP_SP = car_params_sp(CP, alpha_long)
  ci = CarInterface(CP, CP_SP)
  ci.update([])  # register lazy CAN parser signals
  return ci


def parse_frame(dat):
  cp = CANParser(DBC_NAME, [("DAS_3", float("nan"))], 0)
  cp.update([(0, [(DAS_3, dat, 0)])])
  return dict(cp.vl["DAS_3"])


def das_3_frames(sends):
  return [dat for addr, dat, bus in sends if addr == DAS_3 and bus == 0]


def feed_long_can(ci, speed=20.0, **das_3_overrides):
  packer = getattr(ci, "_test_can_packer", None)
  if packer is None:
    packer = CANPacker(DBC_NAME)
    ci._test_can_packer = packer
  values = {
    "ENGINE_TORQUE_REQUEST": 12.5, "ACC_AVAILABLE": 1, "ACC_ACTIVE": 0,
    "COLLISION_BRK_PREP": 0, "ACC_DECEL_REQ": 0, "ACC_DECEL": 3.994,
    "ACC_STANDSTILL": 0, "ACC_GO": 0,
  }
  values.update(das_3_overrides)
  ci.update([(0, [
    (DAS_3, packer.make_can_msg("DAS_3", 2, values)[1], 2),
    (ESP_8, packer.make_can_msg("ESP_8", 0, {"Vehicle_Speed": speed})[1], 0),
  ])])


def cc_reader(accel=0.5, long_active=True, long_state=LongCtrlState.pid):
  CC = structs.CarControl()
  CC.longActive = long_active
  CC.actuators.accel = accel
  CC.actuators.longControlState = long_state
  return CC.as_reader()


def step_long(ci, accel=0.5, long_active=True, long_state=LongCtrlState.pid, speed=20.0, **das_3_overrides):
  """Feed one RAM DT DAS_3/ESP_8 pair, then advance two 100 Hz controller frames (one DAS_3)."""
  feed_long_can(ci, speed, **das_3_overrides)
  cc_reader_ = cc_reader(accel, long_active, long_state)
  cc_sp = structs.CarControlSP()

  sends = []
  sends.extend(ci.apply(cc_reader_, cc_sp, 0)[1])
  sends.extend(ci.apply(cc_reader_, cc_sp, 0)[1])
  return sends
