import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.nissan import nissancan
from opendbc.car.nissan.values import CAR, CarControllerParams
from opendbc.car.common.filter_simple import FirstOrderFilter

from opendbc.sunnypilot.car.nissan.icbm import IntelligentCruiseButtonManagementInterface

VisualAlert = structs.CarControl.HUDControl.VisualAlert


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.car_fingerprint = CP.carFingerprint

    self.angle_filter = FirstOrderFilter(0.0, 0.1, DT_CTRL)

    self.apply_angle_last = 0

    self.packer = CANPacker(dbc_names[Bus.pt])

  def create_neutral_msgs(self, CS):
    """No control, only stock content: the host may be blocked while the Panda still blocks the stock
    messages, e.g. after a CAN dropout on the host only, and the EPS latches a fault without LKAS.
    If the Panda is blocked too, it refuses these and forwards the stock messages itself."""
    can_sends = []
    if self.frame % 2 == 0:
      self.reset()  # no button press of ours, now or once unblocked
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, structs.CarControlSP(), self.packer, self.frame,
                                                                             self.last_button_frame, False))
    can_sends.append(nissancan.create_steering_control(self.packer, self.apply_angle_last, self.frame, False, 0))
    if self.frame % 2 == 0:
      can_sends.append(nissancan.create_lkas_hud_msg(self.packer, CS.lkas_hud_msg, False, False, False, False, False))
    if self.frame % 50 == 0:
      can_sends.append(nissancan.create_lkas_hud_info_msg(self.packer, CS.lkas_hud_info_msg, 0))
    return can_sends

  def update(self, CC, CC_SP, CS, now_nanos):
    # Firmware passes stock PPP frames through while host output is suppressed.
    # Keep suppressing cancellation/HUD/steering until an explicit cruise-main cycle.
    if CS.parking is not None and CS.parking.blocked:
      self.apply_angle_last = CS.out.steeringAngleDeg
      self.angle_filter.x = CS.out.steeringAngleDeg
      can_sends = [] if CS.parking.active else self.create_neutral_msgs(CS)
      self.frame += 1
      return structs.CarControl.Actuators(), can_sends

    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    ### STEER ###
    steer_hud_alert = 1 if hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw) else 0

    # At low speeds and at high steering angles, EPS is sensitive to jitter in angle request. Smooth to fix uncomfortable response.
    if CC.latActive:
      self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5, 10, 20], [0.2, 0.1, 0.0])))
      self.angle_filter.update(actuators.steeringAngleDeg)
    else:
      self.angle_filter.x = actuators.steeringAngleDeg

    # windup slower
    self.apply_angle_last = apply_std_steer_angle_limits(self.angle_filter.x, self.apply_angle_last, CS.out.vEgoRaw,
                                                         CS.out.steeringAngleDeg, CC.latActive, CarControllerParams.ANGLE_LIMITS)

    lkas_max_torque = 0
    if CC.latActive:
      # Max torque from driver before EPS will give up and not apply torque
      if not bool(CS.out.steeringPressed):
        lkas_max_torque = CarControllerParams.LKAS_MAX_TORQUE
      else:
        # Scale max torque based on how much torque the driver is applying to the wheel.
        # Start scaling torque at STEER_THRESHOLD down to 0.2. If we don't scale this low, EPS will temp fault from high driver and LKAS torque
        lkas_max_torque = max(
          CarControllerParams.LKAS_MIN_TORQUE,
          CarControllerParams.LKAS_MAX_TORQUE - 0.6 * max(0, abs(CS.out.steeringTorque) - CarControllerParams.STEER_THRESHOLD),
        )

    if self.CP.carFingerprint == CAR.NISSAN_ALTIMA and pcm_cancel_cmd:
      can_sends.append(nissancan.create_acc_cancel_cmd(self.packer, self.car_fingerprint, CS.cruise_throttle_msg))

    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA and self.frame % 2 == 0:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, pcm_cancel_cmd))

    can_sends.append(nissancan.create_steering_control(
      self.packer, self.apply_angle_last, self.frame, CC.latActive, lkas_max_torque))

    # Below are the HUD messages. We copy the stock message and modify
    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA:
      if self.frame % 2 == 0:
        can_sends.append(nissancan.create_lkas_hud_msg(self.packer, CS.lkas_hud_msg, CC_SP.mads.enabled, hud_control.leftLaneVisible,
                                                       hud_control.rightLaneVisible, hud_control.leftLaneDepart, hud_control.rightLaneDepart))

      if self.frame % 50 == 0:
        can_sends.append(nissancan.create_lkas_hud_info_msg(
          self.packer, CS.lkas_hud_info_msg, steer_hud_alert
        ))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
