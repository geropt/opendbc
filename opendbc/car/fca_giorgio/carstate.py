from opendbc.car.common.conversions import Conversions as CV
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.fca_giorgio.values import DBC, CanBus, CarControllerParams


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
    )
    ret.standstill = ret.vEgoRaw == 0

    ret.steeringAngleDeg = pt_cp.vl["EPS_1"]["STEERING_ANGLE"]
    ret.steeringRateDeg = pt_cp.vl["EPS_1"]["STEERING_RATE"]
    ret.steeringTorque = pt_cp.vl["EPS_2"]["DRIVER_TORQUE"]
    ret.steeringTorqueEps = pt_cp.vl["EPS_3"]["EPS_TORQUE"]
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

    ret.cruiseState.available = pt_cp.vl["ACC_1"]["CRUISE_STATUS"] in (1, 2, 3)
    ret.cruiseState.enabled = pt_cp.vl["ACC_1"]["CRUISE_STATUS"] in (2, 3)
    ret.cruiseState.speed = pt_cp.vl["ACC_1"]["HUD_SPEED"] * CV.KPH_TO_MS

    ret.leftBlinker = bool(pt_cp.vl["BCM_1"]["LEFT_TURN_STALK"])
    ret.rightBlinker = bool(pt_cp.vl["BCM_1"]["RIGHT_TURN_STALK"])
    # ret.buttonEvents = TODO
    # ret.espDisabled = TODO

    self.frame += 1
    return ret

  @staticmethod
  def get_can_parsers(CP):
    # Rates marked (?) are estimates and must be confirmed against a capture from the car.
    # A wrong rate here shows up as "<MSG> TIMED OUT" from opendbc/can/parser.cc.
    # Confirmed rates come from the rx_checks in opendbc/safety/modes/fca_giorgio.h.
    pt_messages = [
      ("ABS_1", 100),      # confirmed: wheel speeds
      ("ABS_2", 100),      # (?) yaw rate
      ("ABS_3", 100),      # confirmed: brake pedal switch
      ("ABS_4", 50),       # (?) brake pressure
      ("EPS_1", 100),      # (?) steering angle and rate
      ("EPS_2", 50),       # (?) driver torque, LKA fault
      ("EPS_3", 100),      # confirmed: EPS torque
      ("ENGINE_1", 50),    # (?) rpm, accel pedal, reverse
      ("ACC_1", 12),       # confirmed: cruise status and set speed
      ("BCM_1", 10),       # (?) turn stalks
    ]

    # Stock camera output. Not consumed by carstate yet, but parsing it during the capture
    # phase is how we see what the factory FFCM actually sends on LKA_COMMAND.
    cam_messages = [
      ("LKA_COMMAND", 100),  # (?) matches STEER_STEP = 1
      ("LKA_HUD_1", 2),      # (?) matches HUD_1_STEP = 50
      ("LKA_HUD_2", 4),      # (?) matches HUD_2_STEP = 25
    ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
    }
