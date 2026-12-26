import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import CUSW_CARS, RAM_CARS, CarControllerParams, ChryslerFlags, RAM_DT
from opendbc.car.interfaces import CarControllerBase

from opendbc.sunnypilot.car.chrysler.carcontroller_ext import CarControllerExt
from opendbc.sunnypilot.car.chrysler.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.chrysler.mads import MadsCarController
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

LongCtrlState = structs.CarControl.Actuators.LongControlState

LONG_TORQUE_RATE_NM = 4.0
LONG_TORQUE_ACCEL_RATE_NM = 6.0
LONG_TORQUE_ACCEL_RATE_MIN_SPEED = 10.0
LONG_TORQUE_ACCEL_RATE_MIN_ACCEL = 0.15
LONG_TORQUE_LOW_SPEED_UP_RATE_NM = 2.75
LONG_TORQUE_LOW_SPEED_MAX_SPEED = 5.0
LONG_TORQUE_MID_SPEED_UP_RATE_NM = 4.0
LONG_TORQUE_MID_SPEED_MAX_SPEED = 7.0
LONG_TORQUE_START_UP_RATE_NM = 2.5
LONG_TORQUE_START_MAX_NM = 50.0
# Anchored near combined 7a/7b/7e steady-state DAS_3 medians: 0-5 m/s (10.0), 5-10
# (~25-27), 15-20 (79.8), and the high-speed plateau (~113 at 23-30 m/s). The 10-15
# route median (100-103) is intentionally bridged through 60 Nm at 12.5 m/s to avoid
# the previous 25->100 Nm cliff while keeping the table monotonic.
COAST_TORQUE_BP = [0.0, 2.5, 7.5, 12.5, 17.5, 23.0, 28.0, 30.0]
COAST_TORQUE_V = [10.0, 10.0, 25.0, 60.0, 82.0, 113.0, 113.0, 113.0]
LONG_ACCEL_TORQUE_MAX_BP = [0.0, 4.0, 8.0, 12.0, 20.0]
LONG_ACCEL_TORQUE_MAX_V = [180.0, 225.0, 285.0, 320.0, 320.0]
BRAKE_ENTER_ACCEL = -0.30
BRAKE_EXIT_ACCEL = -0.15
FUEL_SHUTOFF_NM = 2.0


def _long_torque_rates(desired_torque: float, last_torque: float, applied_accel: float, v_ego: float) -> tuple[float, float]:
  down_rate = LONG_TORQUE_RATE_NM
  if desired_torque <= last_torque:
    return down_rate, down_rate
  if v_ego <= LONG_TORQUE_LOW_SPEED_MAX_SPEED:
    up_rate = LONG_TORQUE_LOW_SPEED_UP_RATE_NM
  elif v_ego < LONG_TORQUE_MID_SPEED_MAX_SPEED:
    up_rate = float(np.interp(v_ego,
                              [LONG_TORQUE_LOW_SPEED_MAX_SPEED, LONG_TORQUE_MID_SPEED_MAX_SPEED],
                              [LONG_TORQUE_LOW_SPEED_UP_RATE_NM, LONG_TORQUE_MID_SPEED_UP_RATE_NM]))
  elif v_ego <= LONG_TORQUE_ACCEL_RATE_MIN_SPEED or applied_accel <= LONG_TORQUE_ACCEL_RATE_MIN_ACCEL:
    up_rate = LONG_TORQUE_MID_SPEED_UP_RATE_NM
  else:
    up_rate = LONG_TORQUE_ACCEL_RATE_NM
  return up_rate, down_rate


class CarController(CarControllerBase, MadsCarController, CarControllerExt, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)
    CarControllerExt.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.last_lkas_falling_edge = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.engine_torque_req_last = 0.0
    self.brake_pre_drop = 0
    self.long_applied_accel = 0.0
    self.in_braking_mode = False

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update_mads(self, CC, CC_SP, CS)
    can_sends = []
    applied_accel = float(CC.actuators.accel)

    lkas_active = CC.latActive and self.lkas_control_bit_prev

    # cruise buttons
    if not self.CP.openpilotLongitudinalControl and (self.frame - self.last_button_frame) * DT_CTRL > 0.05:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      # ACC cancellation
      if CC.cruiseControl.cancel:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.cruise_btns, CS.button_counter + 1, das_bus, cancel=True))

      # ACC resume from standstill
      elif CC.cruiseControl.resume:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.cruise_btns, CS.button_counter + 1, das_bus, resume=True))

    # HUD alerts
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        can_sends.append(chryslercan.create_lkas_hud(self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
                                                     self.hud_count, CS.lkas_car_model, CS.auto_high_beam, self.mads))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:

      # TODO: can we make this more sane? why is it different for all the cars?
      lkas_control_bit = self.lkas_control_bit_prev
      if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED or self.CP.carFingerprint in RAM_DT:
        lkas_control_bit = CarControllerExt.get_lkas_control_bit(self, CS, CC, lkas_control_bit)
      elif CS.out.vEgo > self.CP.minSteerSpeed:
        lkas_control_bit = True
      elif self.CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 3.0):
          lkas_control_bit = False
      elif self.CP.carFingerprint in RAM_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 0.5):
          lkas_control_bit = False
      elif self.CP.carFingerprint in CUSW_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 2.0):
          lkas_control_bit = False

      # EPS faults if LKAS re-enables too quickly
      lkas_control_bit = lkas_control_bit and (self.frame - self.last_lkas_falling_edge > 200)

      if not lkas_control_bit and self.lkas_control_bit_prev:
        self.last_lkas_falling_edge = self.frame
      self.lkas_control_bit_prev = lkas_control_bit

      # steer torque
      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      if not lkas_active or not lkas_control_bit:
        apply_torque = 0
      self.apply_torque_last = apply_torque

      can_sends.append(chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit))

    if self.CP.openpilotLongitudinalControl and self.frame % self.params.LONG_STEP == 0:
      aeb_passthrough = CS.das_3_collision_brk_prep == 1 or CS.das_3_acc_brk_prep == 1 or CS.das_3_acc_decel_req > 1
      applied_accel = float(np.clip(CC.actuators.accel, self.params.ACCEL_MIN, self.params.ACCEL_MAX))
      active = 0
      standstill = 0
      go = 0
      collision_brk_prep = 0
      acc_brk_prep = 0

      if aeb_passthrough:
        self.brake_pre_drop = 0
        self.in_braking_mode = False
        engine_torque_req = float(np.clip(CS.das_3_engine_torque_req, self.params.TORQUE_MIN, 20.0))
        acc_decel_req = CS.das_3_acc_decel_req
        acc_decel = CS.das_3_acc_decel
        collision_brk_prep = CS.das_3_collision_brk_prep
        acc_brk_prep = CS.das_3_acc_brk_prep
        applied_accel = float(CS.das_3_acc_decel)
      elif not CC.longActive:
        self.brake_pre_drop = 0
        self.in_braking_mode = False
        engine_torque_req = float(np.clip(CS.das_3_engine_torque_req, self.params.TORQUE_MIN, 20.0))
        acc_decel_req = 0
        acc_decel = self.params.NEUTRAL_DECEL
      else:
        active = 1
        long_state = CC.actuators.longControlState

        if long_state == LongCtrlState.stopping and CS.out.standstill:
          self.brake_pre_drop = 0
          self.in_braking_mode = False
          engine_torque_req = float(np.clip(-30.0,
                                            self.engine_torque_req_last - LONG_TORQUE_RATE_NM,
                                            self.engine_torque_req_last + LONG_TORQUE_RATE_NM))
          acc_decel_req = 1
          acc_decel = -1.5
          standstill = 1
          applied_accel = -1.5
        elif long_state == LongCtrlState.starting:
          self.brake_pre_drop = 0
          self.in_braking_mode = False
          coast_torque = float(np.interp(CS.out.vEgo, COAST_TORQUE_BP, COAST_TORQUE_V))
          start_torque = float(np.interp(applied_accel, [0.0, 1.0], [coast_torque, LONG_TORQUE_START_MAX_NM]))
          engine_torque_req = float(np.clip(start_torque,
                                            self.engine_torque_req_last - LONG_TORQUE_RATE_NM,
                                            self.engine_torque_req_last + LONG_TORQUE_START_UP_RATE_NM))
          acc_decel_req = 0
          acc_decel = self.params.NEUTRAL_DECEL
          go = 1
          applied_accel = 0.0
        else:
          if self.in_braking_mode:
            if applied_accel > BRAKE_EXIT_ACCEL:
              self.in_braking_mode = False
          elif applied_accel < BRAKE_ENTER_ACCEL:
            self.in_braking_mode = True

          if self.in_braking_mode:
            desired_torque = float(np.clip(-25.0 - 11.0 * min(1.0, (-applied_accel - 0.25) / 3.25),
                                           self.params.TORQUE_MIN, -25.0))
            engine_torque_req = float(np.clip(desired_torque,
                                              self.engine_torque_req_last - LONG_TORQUE_RATE_NM,
                                              self.engine_torque_req_last + LONG_TORQUE_RATE_NM))
            if self.brake_pre_drop < 2:
              self.brake_pre_drop += 1
              acc_decel_req = 0
              acc_decel = self.params.NEUTRAL_DECEL
            else:
              acc_decel_req = 1
              acc_decel = applied_accel
          else:
            self.brake_pre_drop = 0
            coast_torque = float(np.interp(CS.out.vEgo, COAST_TORQUE_BP, COAST_TORQUE_V))
            accel_torque_max = min(
              float(np.interp(CS.out.vEgo, LONG_ACCEL_TORQUE_MAX_BP, LONG_ACCEL_TORQUE_MAX_V)),
              self.params.TORQUE_MAX,
            )
            mid_torque = coast_torque + 0.58 * (accel_torque_max - coast_torque)
            desired_torque = float(np.interp(applied_accel, [-0.25, 0.0, 0.6, 1.4],
                                             [-15.0, coast_torque, mid_torque, accel_torque_max]))
            desired_torque = min(desired_torque, self.params.TORQUE_MAX)
            up_rate, down_rate = _long_torque_rates(desired_torque, self.engine_torque_req_last, applied_accel, CS.out.vEgo)
            engine_torque_req = float(np.clip(desired_torque,
                                              self.engine_torque_req_last - down_rate,
                                              self.engine_torque_req_last + up_rate))
            acc_decel_req = 0
            acc_decel = self.params.NEUTRAL_DECEL

      engine_torque_req = float(np.clip(engine_torque_req, self.params.TORQUE_MIN, self.params.TORQUE_MAX))
      engine_torque_req_max = int(active == 1 and acc_decel_req == 0)
      disable_fuel_shutoff = int(engine_torque_req > FUEL_SHUTOFF_NM) if active == 1 else 0
      self.engine_torque_req_last = engine_torque_req
      self.long_applied_accel = applied_accel

      can_sends.append(chryslercan.create_das_3(
        self.packer, active, int(CS.out.cruiseState.available), engine_torque_req,
        engine_torque_req_max, disable_fuel_shutoff, acc_decel_req, acc_decel,
        standstill, go, collision_brk_prep, acc_brk_prep))

    if self.frame % 10 == 0 and self.CP.carFingerprint not in (RAM_CARS | CUSW_CARS):
      can_sends.append(MadsCarController.create_lkas_heartbit(self.packer, CS.lkas_heartbit, self.mads))

    # Intelligent Cruise Button Management
    if not self.CP.openpilotLongitudinalControl:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame))

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.accel = self.long_applied_accel if self.CP.openpilotLongitudinalControl else applied_accel
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends
