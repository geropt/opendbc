from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.fca_giorgio.values import CAR, DBC, CanBus, CarControllerParams


GearShifter = structs.CarState.GearShifter

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.frame = 0
    self.CCP = CarControllerParams(CP)

  def update(self, can_parsers) -> structs.CarState:
    pt_cp = can_parsers[Bus.pt]

    ret = structs.CarState()

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_FL"],
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_FR"],
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_RL"],
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_RR"],
      unit=1,  # ABS_1 is already in m/s
    )
    ret.standstill = ret.vEgoRaw == 0

    ret.steeringAngleDeg = pt_cp.vl["EPS_1"]["STEERING_ANGLE"]
    ret.steeringRateDeg = pt_cp.vl["EPS_1"]["STEERING_RATE"]
    ret.steeringTorque = pt_cp.vl["EPS_2"]["DRIVER_TORQUE"]
    # EPS_3 (0x122) does not exist on the Compass bus reachable at the camera connector, so
    # there is no EPS motor torque feedback here yet. Restore this once the right bus is found;
    # apply_driver_steer_torque_limits does not need it, but the safety tx_hook will.
    ret.steeringTorqueEps = 0.
    ret.steeringPressed = ret.steeringTorque > 80
    ret.yawRate = pt_cp.vl["ABS_2"]["YAW_RATE"]
    ret.steerFaultPermanent = bool(pt_cp.vl["EPS_2"]["LKA_FAULT"])

    # TODO: unsure if this is accel pedal or engine throttle
    # ret.gas = pt_cp.vl["ENGINE_1"]["ACCEL_PEDAL"]
    # ret.gasPressed = ret.gas > 0
    # CarState.brake was dropped from the schema, only brakePressed remains and no other
    # port sets an analog value. ABS_4.BRAKE_PRESSURE is still parsed and available if a
    # future need shows up.
    ret.brakePressed = bool(pt_cp.vl["ABS_3"]["BRAKE_PEDAL_SWITCH"])
    #ret.parkingBrake = TODO

    if bool(pt_cp.vl["ENGINE_1"]["REVERSE"]):
      ret.gearShifter = GearShifter.reverse
    else:
      ret.gearShifter = GearShifter.drive

    # Keep engagement disabled during capture. COMPASS_CRUISE_STATUS and
    # COMPASS_CRUISE_DISPLAY are for offline analysis pending independent validation.
    ret.cruiseState.available = False
    ret.cruiseState.enabled = False
    ret.cruiseState.speed = 0.

    ret.leftBlinker = bool(pt_cp.vl["BCM_1"]["LEFT_TURN_STALK"])
    ret.rightBlinker = bool(pt_cp.vl["BCM_1"]["RIGHT_TURN_STALK"])
    # ret.buttonEvents = TODO
    # ret.espDisabled = TODO

    self.frame += 1
    return ret

  @staticmethod
  def get_can_parsers(CP):
    # Rates measured in Compass routes 6-8. Requiring absent messages such as
    # EPS_3 or ACC_1 would keep canValid false.
    compass = CP.carFingerprint == CAR.JEEP_COMPASS_MP
    pt_messages = [
      ("ABS_1", 100),      # confirmed present: wheel speeds
      ("ABS_2", 100),      # confirmed present: yaw rate
      ("ABS_3", 100),      # confirmed present: brake pedal switch
      ("EPS_1", 100),      # confirmed present: steering angle and rate
      ("EPS_2", 100 if compass else 50),
      ("ENGINE_1", 100 if compass else 50),
      ("BCM_1", 4 if compass else 10),
    ]

    # LKA_HUD_2 is the only one of the camera's three LKA messages that shows up here.
    cam_messages = [
      ("LKA_HUD_2", 4),
    ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
    }
