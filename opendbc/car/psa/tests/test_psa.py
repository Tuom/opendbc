from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.psa.interface import CarInterface
from opendbc.car.psa.values import CAR, CarControllerParams


class TestPsaCarController:
  def setup_method(self):
    CP = CarInterface.get_non_essential_params(CAR.PSA_CITROEN_BERLINGO_NON_ACC)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.PSA_CITROEN_BERLINGO_NON_ACC)
    self.CC = CarInterface(CP, CP_SP).CC

  def _step(self, desired, angle, pressed, eps_active, lat_active=True, v_ego=10.):
    CC = structs.CarControl(latActive=lat_active)
    CC.actuators.steeringAngleDeg = desired
    CS = SimpleNamespace(out=SimpleNamespace(steeringPressed=pressed, steeringAngleDeg=angle, vEgoRaw=v_ego), eps_active=eps_active)
    for _ in range(5):  # one LKA frame
      actuators, sends = self.CC.update(CC.as_reader(), structs.CarControlSP(), CS, 0)
    return actuators.steeringAngleDeg

  def test_command_follows_wheel_on_override(self):
    # steering, then the driver turns the wheel far and the EPS releases
    assert self._step(0., 0., False, True) == 0.
    assert self._step(-150., -300., True, False) == -300.
    # driver straightens the wheel and lets go: the command resumes from the wheel, not from a stale angle
    assert self._step(0., -5., True, False) == -5.
    assert abs(self._step(0., -5., False, False)) <= 5.

  def test_no_sync_while_eps_active(self):
    # light hand force while the EPS keeps steering: rate limited as before
    angle = self._step(-150., -100., True, True)
    max_delta = CarControllerParams.ANGLE_LIMITS.ANGLE_RATE_LIMIT_UP[1][0]
    assert abs(angle) <= max_delta

  def test_override_clipped_to_max_angle(self):
    assert self._step(0., -500., True, False) == -CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
