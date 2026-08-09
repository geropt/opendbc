from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.fca_giorgio.carcontroller import CarController
from opendbc.car.fca_giorgio.carstate import CarState
from opendbc.car.fca_giorgio.values import CAR, FcaGiorgioSafetyFlags


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate: CAR, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "fca_giorgio"
    ret.radarUnavailable = True

    # Capture phase, see CAPTURE_MODE in carcontroller.py.
    #
    # dashcamOnly cannot be used here. openpilot/selfdrive/car/card.py:113-118 turns it into
    # CP.passive, which replaces our safetyConfigs with SafetyModel.noOutput, and panda keeps
    # the harness relay closed under noOutput. Bus 0 and bus 2 then stay bridged, which is
    # exactly what we need to avoid: we cannot tell camera traffic from car traffic.
    # Confirmed on route ea7f763f76efcb45|00000000--e741528c12.
    #
    # So the car is left non-dashcam in order to get the real fcaGiorgio safety model and an
    # open relay, and CAPTURE_MODE makes the controller emit zero CAN frames instead. Nothing
    # is transmitted, so the unfinished tx_hook cannot matter.
    ret.dashcamOnly = False

    # Set global parameters

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.fcaGiorgio)]
    if candidate == CAR.JEEP_COMPASS_MP:
      ret.safetyConfigs[0].safetyParam |= FcaGiorgioSafetyFlags.NO_EPS_3.value

    # Global lateral tuning defaults, can be overridden per-vehicle

    ret.steerLimitTimer = 1.0
    ret.steerActuatorDelay = 0.1
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    # Global longitudinal tuning defaults, can be overridden per-vehicle

    ret.pcmCruise = not ret.openpilotLongitudinalControl

    return ret
