import random
import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import messaging
from openpilot.selfdrive.locationd.paramsd import retrieve_initial_vehicle_params, VehicleParamsLearner # Clarity steer ratio fixed commit
from openpilot.selfdrive.locationd.models.car_kf import CarKalman, States # Clarity steer ratio fixed commit
from openpilot.common.params import Params
from opendbc.car.structs import car


def get_random_vehicle_parameters(CP):
  msg = messaging.new_message("vehicleParameters")
  msg.vehicleParameters.steerRatio = (random.random() + 0.5) * CP.steerRatio
  msg.vehicleParameters.stiffnessFactor = random.random()
  msg.vehicleParameters.angleOffsetAverageDeg = random.random()
  msg.vehicleParameters.debugFilterState.std = [random.random() for _ in range(CarKalman.P_initial.shape[0])]
  return msg


class TestParamsd(OpenpilotTestCase):
  def test_read_saved_params(self):
    params = Params()

    CP = car.CarParams(carFingerprint="HONDA_CIVIC", steerRatio=15.38)

    msg = get_random_vehicle_parameters(CP)
    params.put("LiveParametersV2", msg.to_bytes(), block=True)
    params.put("CarParamsPrevRoute", CP.to_bytes(), block=True)

    sr, sf, offset, p_init = retrieve_initial_vehicle_params(params, CP, replay=True, debug=True)
    np.testing.assert_allclose(sr, msg.vehicleParameters.steerRatio)
    np.testing.assert_allclose(sf, msg.vehicleParameters.stiffnessFactor)
    np.testing.assert_allclose(offset, msg.vehicleParameters.angleOffsetAverageDeg)
    np.testing.assert_equal(p_init.shape, CarKalman.P_initial.shape)
    np.testing.assert_allclose(np.diagonal(p_init), msg.vehicleParameters.debugFilterState.std)

  def _angle_eps_learner(self, steer_control_type, steer_ratio):
    CP = car.CarParams(carFingerprint="HONDA_CLARITY", steerRatio=steer_ratio, steerControlType=steer_control_type,
                       rotationalInertiaPerMass=1.6, wheelbase=2.75, centerToFront=1.1,
                       tireStiffnessFrontPerMass=100., tireStiffnessRearPerMass=120.,
                       carFw=[car.CarParams.CarFw(ecu="eps", fwVersion=b"39990+TRW+A020\x00\x00")])
    return CP, VehicleParamsLearner(CP, 14.0, 1.0, 0.0)

  def _drive(self, learner):
    # steady turn whose yaw rate implies a different ratio from the one in CP
    car_state = messaging.new_message("carState").carState
    car_state.vEgo = 20.0
    car_state.steeringAngleDeg = 10.0
    device_motion = messaging.new_message("deviceMotion").deviceMotion
    device_motion.angularVelocityDevice.valid = True
    device_motion.angularVelocityDevice.z = 0.09
    device_motion.angularVelocityDevice.zStd = 0.01
    device_motion.orientationNED.xStd = 0.001
    device_motion.sensorsOK = True
    device_motion.posenetOK = True
    for i in range(2000):
      t = i * 0.01
      learner.handle_log(t, "carState", car_state)
      device_motion.timestamp = int(t * 1e9)
      learner.handle_log(t, "deviceMotion", device_motion)
    return learner.get_msg(True)

  def test_angle_eps_steer_ratio_locked(self):
    CP, learner = self._angle_eps_learner("angle", 17.38)
    msg = self._drive(learner)
    np.testing.assert_allclose(learner.kf.x[States.STEER_RATIO].item(), CP.steerRatio, atol=1e-2)
    assert msg.vehicleParameters.steerRatio == CP.steerRatio
    assert msg.vehicleParameters.steerRatioValid

  def test_angle_eps_stock_mode_learns(self):
    _, learner = self._angle_eps_learner("torque", 17.38)
    msg = self._drive(learner)
    assert abs(msg.vehicleParameters.steerRatio - 17.38) > 0.1
