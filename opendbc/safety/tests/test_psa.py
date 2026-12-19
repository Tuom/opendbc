#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.psa.carcontroller import get_safety_CP
from opendbc.car.psa.values import CarControllerParams
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
import opendbc.safety.tests.common as common
from opendbc.sunnypilot.car.psa.values_ext import PSASafetyFlagsSP
from opendbc.safety.tests.common import away_round

LANE_KEEP_ASSIST = 0x3F2


def safety_max_can(max_angle_float, can_offset=0):
  # Matches C: max_angle_can = (int)(max_angle * 10 + 1.) which is floor(max_angle * 10) + 1
  return int(max_angle_float * 10 + 1.) + can_offset


class TestPsaSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "psa_aee2010_r3"
  SAFETY_MODEL = CarParams.SafetyModel.psa

  RELAY_MALFUNCTION_ADDRS = {0: (LANE_KEEP_ASSIST,)}
  FWD_BLACKLISTED_ADDRS = {2: [LANE_KEEP_ASSIST]}
  TX_MSGS = [[1010, 0]]

  MAIN_BUS = 0
  ADAS_BUS = 1
  CAM_BUS = 2

  STEER_ANGLE_MAX = 390
  DEG_TO_CAN = 10

  # Real time limits
  LATERAL_FREQUENCY = 20  # Hz

  cnt_angle_cmd = 0

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP())

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    values = {"SET_ANGLE": angle, "TORQUE_FACTOR": 100 if enabled else 0}
    if increment_timer:
      self.safety.set_timer(self.__class__.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    values = {"ANGLE": angle}
    return self.packer.make_can_msg_safety("STEERING_ALT", self.MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"RVV_ACC_ACTIVATION_REQ": enable}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _cruise_mode_msg(self, mode):
    # LONGITUDINAL_REGULATION_TYPE: 0 none, 1 CC, 2 limiter, 3 ACC
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, {"LONGITUDINAL_REGULATION_TYPE": mode})

  def _speed_msg(self, speed):
    values = {"VITESSE_VEHICULE_ROUES": speed * 3.6}
    return self.packer.make_can_msg_safety("HS2_DYN_ABR_38D", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"P013_MainBrake": brake}
    return self.packer.make_can_msg_safety("Dat_BSI", self.CAM_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"P002_Com_rAPP": int(gas * 100)}
    return self.packer.make_can_msg_safety("Dyn_CMM", self.MAIN_BUS, values)

  def _sent_speed(self, speed):
    # match both CAN encoding (0.01 kph/LSB) and VEHICLE_SPEED_FACTOR=1000 rounding in UPDATE_VEHICLE_SPEED,
    # the safety fudges the speed by 1 m/s
    sent_can = away_round((speed + 1) / 0.01 * 3.6) * 0.01 / 3.6
    return round(sent_can * 1000) / 1000 - 1

  # PSA uses get_max_angle_delta_vm and get_max_angle_vm for lateral accel and jerk limits
  def test_angle_cmd_when_enabled(self):
    # We properly test lateral acceleration and jerk below
    pass

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._sent_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        max_angle_float = get_max_angle_vm(speed, self.VM, CarControllerParams)

        # at limit (safety tolerance adds 1 CAN unit)
        max_angle_can = min(safety_max_can(max_angle_float), self.STEER_ANGLE_MAX * self.DEG_TO_CAN)
        max_angle = sign * max_angle_can / self.DEG_TO_CAN
        self.safety.set_desired_angle_last(sign * max_angle_can)
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # 1 unit above limit
        over_can = safety_max_can(max_angle_float, 1)
        over_angle = sign * min(over_can, self.STEER_ANGLE_MAX * self.DEG_TO_CAN) / self.DEG_TO_CAN
        self._tx(self._angle_cmd_msg(over_angle, True))

        # at low speeds max angle is above STEER_ANGLE_MAX, so adding 1 has no effect
        should_tx = over_can >= self.STEER_ANGLE_MAX * self.DEG_TO_CAN
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(over_angle, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._sent_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        max_delta_float = get_max_angle_delta_vm(speed, self.VM, CarControllerParams)

        # Stay within limits: up, don't change, down
        max_delta_can = safety_max_can(max_delta_float)
        max_angle_delta = sign * max_delta_can / self.DEG_TO_CAN
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # Inject too high rates: up, don't change, down
        over_delta_can = safety_max_can(max_delta_float, 1)
        max_angle_delta = sign * over_delta_can / self.DEG_TO_CAN
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.safety.set_desired_angle_last(sign * over_delta_can)
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # Recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))


class TestPsaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1, 2, 3}  # IS_DAT_BSI_432->ETAT_PRINCIP_SEV 0=stop, 1=ignition on, 2=cranking
  IGNITION_COUNTER_MOD = 16
  IGNITION_BUSES = (0, 2)  # the BSI is on bus 2 and only reaches bus 0 while the relay is open

  def _ignition_msg(self, value, counter=None, bus=0):
    assert counter is not None  # IGNITION_COUNTER_MOD is set
    return common.make_msg(bus, 0x432, dat=bytes([0, counter, 0, 0, 0, 0, value, 0]))


class TestPsaStockSafety(TestPsaSafetyBase):
  def test_acc_main_not_from_cruise_mode(self):
    for mode in (0, 1, 2, 3):
      self._rx(self._cruise_mode_msg(mode))
      self.assertFalse(self.safety.get_acc_main_on(), mode)

  def test_non_acc_flag_cleared_on_init(self):
    self.safety.set_current_safety_param_sp(PSASafetyFlagsSP.NON_ACC)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self._rx(self._cruise_mode_msg(1))
    self.assertFalse(self.safety.get_acc_main_on())


class TestPsaNonACCSafety(TestPsaSafetyBase):
  def setUp(self):
    self._safety_param_sp = PSASafetyFlagsSP.NON_ACC
    super().setUp()

  def _pcm_status_msg(self, enable):
    # CC can only be engaged with cruise mode CC selected
    values = {"RVV_ACC_ACTIVATION_REQ": enable, "LONGITUDINAL_REGULATION_TYPE": 1}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _acc_state_msg(self, enabled):
    # mode only, the activation bit stays 0: in the car both are in the same frame
    return self._cruise_mode_msg(1 if enabled else 0)

  def test_acc_main_from_cruise_mode(self):
    for mode in (0, 1, 2, 3, 1, 0):
      self._rx(self._cruise_mode_msg(mode))
      self.assertEqual(mode == 1, self.safety.get_acc_main_on(), mode)

  def test_mads_lateral_follows_cruise_mode(self):
    self.safety.set_mads_params(True, False, False)
    self._rx(self._cruise_mode_msg(0))
    self._rx(self._cruise_mode_msg(1))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    for off_mode in (2, 0):
      self._rx(self._cruise_mode_msg(1))
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self._rx(self._cruise_mode_msg(off_mode))
      self.assertFalse(self.safety.get_controls_allowed_lateral(), off_mode)
      self._rx(self._cruise_mode_msg(0))


if __name__ == "__main__":
    unittest.main()
