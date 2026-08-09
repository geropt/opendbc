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

    # ACC_1 (0x5A2) is absent from all three buses on the Compass. Measured over 14881 frames
    # where a 12 Hz message should have left ~38 samples. Without it there is no cruise state,
    # so openpilot can never consider itself engageable, which is correct for the capture
    # phase. Finding where this lives is the open question for this port.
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
    # Rates marked (?) are estimates and must be confirmed against a capture from the car.
    # A wrong rate here shows up as "<MSG> TIMED OUT" from opendbc/can/parser.cc.
    # Confirmed rates come from the rx_checks in opendbc/safety/modes/fca_giorgio.h.
    # Only messages actually observed on the Compass are listed. Declaring a message the car
    # never sends leaves the CANParser permanently invalid: the first run on the car reported
    # carState.canValid == False for exactly this reason.
    #
    # Absent on all three buses, measured over 14881 frames from routes
    # ea7f763f76efcb45|00000001--a6e2a45da7 and |00000000--1d7f7d5256, where a 100 Hz message
    # leaves ~315 samples: ABS_4 (0x107), EPS_3 (0x122), ACC_1 (0x5A2), LKA_COMMAND (0x1F6),
    # LKA_HUD_1 (0x4AE). Add them back when the bus that carries them is found.
    pt_messages = [
      ("ABS_1", 100),      # confirmed present: wheel speeds
      ("ABS_2", 100),      # confirmed present: yaw rate
      ("ABS_3", 100),      # confirmed present: brake pedal switch
      ("EPS_1", 100),      # confirmed present: steering angle and rate
      ("EPS_2", 50),       # confirmed present: driver torque, LKA fault
      ("ENGINE_1", 50),    # confirmed present: rpm, accel pedal, reverse
      ("BCM_1", 10),       # confirmed present: turn stalks
    ]

    # LKA_HUD_2 is the only one of the camera's three LKA messages that shows up here.
    cam_messages = [
      ("LKA_HUD_2", 4),    # (?) rate not yet measured
    ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
    }
