import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.psa.psacan import create_lka_steering
from opendbc.car.psa.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


def get_safety_CP():
  # use PSA_PEUGEOT_208 for lateral limiting to match safety
  from opendbc.car.psa.interface import CarInterface
  return CarInterface.get_non_essential_params("PSA_PEUGEOT_208")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.main])
    self.apply_angle_last = 0
    self.lat_active = False
    self.status = 2
    self.torque_factor = 0
    self.VM = VehicleModel(get_safety_CP())

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators

    # lateral control
    if self.frame % CarControllerParams.STEER_STEP == 0:
      # EPS releases on driver override: track measured angle without torque so command stays synced with wheel
      # don't take over a curve beyond the lateral accel limit, safety would block the unwind
      max_angle = get_max_angle_vm(max(CS.out.vEgoRaw, 1), self.VM, CarControllerParams)
      within_limits = self.lat_active or max(abs(self.apply_angle_last), abs(CS.out.steeringAngleDeg)) < max_angle
      # the EPS activates while the driver still pushes lightly, no need to wait for hands off
      override = CS.out.steeringPressed and abs(CS.out.steeringTorque) > CarControllerParams.REACTIVATE_DRIVER_TORQUE
      self.lat_active = CC.latActive and not (override and not CS.eps_active) and within_limits

      # soft handover: lower EPS torque as the driver pushes, so the EPS doesn't release abruptly
      if self.lat_active:
        P = CarControllerParams
        target = np.interp(abs(CS.out.steeringTorque), P.TORQUE_FACTOR_DRIVER_BP, [P.TORQUE_FACTOR_MAX, P.TORQUE_FACTOR_MIN])
        if self.torque_factor > 0:
          target = np.clip(target, self.torque_factor - P.TORQUE_FACTOR_DOWN, self.torque_factor + P.TORQUE_FACTOR_UP)
        self.torque_factor = int(round(target))
      else:
        self.torque_factor = 0

      # also move the target to the wheel's own angle as the driver pushes, so the EPS doesn't resist corrections
      target_angle = CS.out.steeringAngleDeg
      if CS.eps_active and self.lat_active:
        steer_weight = np.interp(self.torque_factor, [CarControllerParams.TORQUE_FACTOR_MIN, CarControllerParams.TORQUE_FACTOR_MAX], [0, 1])
        target_angle += steer_weight * (actuators.steeringAngleDeg - CS.out.steeringAngleDeg)
      apply_angle = apply_steer_angle_limits_vm(target_angle, self.apply_angle_last, CS.out.vEgoRaw,
                                                CS.out.steeringAngleDeg, self.lat_active, CarControllerParams, self.VM)

      # EPS disengages on steering override, activation sequence 2->3->4 to re-engage
      # STATUS  -  0: UNAVAILABLE, 1: UNSELECTED, 2: READY, 3: AUTHORIZED, 4: ACTIVE
      if not self.lat_active:
        self.status = 2
      elif not CS.eps_active:
        self.status = 2 if self.status == 4 else self.status + 1
      else:
        self.status = 4

      can_sends.append(create_lka_steering(self.packer, self.torque_factor, apply_angle, self.status))

      self.apply_angle_last = apply_angle

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    self.frame += 1
    return new_actuators, can_sends
