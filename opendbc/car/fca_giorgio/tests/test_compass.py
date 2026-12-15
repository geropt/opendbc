import unittest

from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.fca_giorgio.interface import CarInterface
from opendbc.car.fca_giorgio.values import CAR, DBC


class TestCompassCapture(unittest.TestCase):
  # Sampled from route 6 near t=800s. The two display units describe the same set speed.
  frames = [
    (0xEE, bytes.fromhex("33d19d8cf0670c69"), 0),
    (0xFE, bytes.fromhex("8028068030328c16"), 0),
    (0xFA, bytes.fromhex("80200000080800d5"), 0),
    (0xDE, bytes.fromhex("1c2197d00214"), 0),
    (0x106, bytes.fromhex("7c337f600402d0"), 0),
    (0xFC, bytes.fromhex("1fb0c702084b5dd4"), 0),
    (0x73E, bytes(4), 0),
    (0x547, bytes(8), 2),
    (0x227, bytes.fromhex("8520001c14000ef8"), 0),
    (0x5D0, bytes.fromhex("6b42a04948001000"), 0),
  ]

  def test_wheel_speed_and_capture(self):
    ci = CarInterface(CarInterface.get_non_essential_params(CAR.JEEP_COMPASS_MP))
    cs = ci.update([(1_000_000_000, self.frames)])
    self.assertAlmostEqual(cs.vEgoRaw, 28.118, places=4)
    self.assertFalse(cs.cruiseState.available)
    self.assertFalse(cs.cruiseState.enabled)
    cc = structs.CarControl()
    cc.enabled = cc.latActive = True
    _, sends = ci.apply(cc.as_reader(), 1_000_000_000)
    self.assertEqual(sends, [])

  def test_cruise_observations(self):
    parser = CANParser("fca_giorgio", [("COMPASS_CRUISE_STATUS", 50), ("COMPASS_CRUISE_DISPLAY", 1)], 0)
    parser.update([(1_000_000_000, self.frames)])
    self.assertEqual(parser.vl[0x227]["CRUISE_STATE_RAW"], 2)
    self.assertEqual(parser.vl[0x5D0]["SET_SPEED_KPH"], 107)
    self.assertEqual(parser.vl[0x5D0]["SET_SPEED_MPH"], 66)
    self.assertEqual(parser.vl[0x5D0]["DISPLAY_STATE_RAW"], 0xA0)

  def test_display_transition(self):
    # Route 6 near 779.8 and 780.7 s. Cruise state stays at 2 across the transition.
    parser = CANParser("fca_giorgio", [(0x227, 50), (0x5D0, 1), (0x1F0, 50)], 0)
    parser.update([(1_000_000_000, [(0x227, bytes.fromhex("8520531a13000df3"), 0),
                                    (0x5D0, bytes.fromhex("653fa04844002000"), 0)])])
    self.assertEqual(parser.vl[0x227]["EVENT_CODE_RAW"], 0x53)
    self.assertEqual(parser.vl[0x5D0]["ASSIST_FLAG_RAW"], 0)
    parser.update([(1_900_000_000, [(0x227, bytes.fromhex("8520541a13000aab"), 0),
                                    (0x5D0, bytes.fromhex("653fa04948001000"), 0),
                                    (0x1F0, bytes.fromhex("06e0000000000000"), 0)])])
    self.assertEqual(parser.vl[0x227]["CRUISE_STATE_RAW"], 2)
    self.assertEqual(parser.vl[0x227]["EVENT_CODE_RAW"], 0x54)
    self.assertEqual(parser.vl[0x227]["COUNTER_RAW"], 10)
    self.assertEqual(parser.vl[0x5D0]["ASSIST_FLAG_RAW"], 1)
    self.assertEqual(parser.vl[0x1F0]["DEMAND_RAW"], 55)

  def test_sign_on_separate_buses(self):
    pt = CANParser("fca_giorgio", [(0xE0, 10)], 0)
    cam = CANParser("fca_giorgio", [(0x380, 10)], 2)
    frames = [(1_000_000_000, [(0x380, bytes.fromhex("6000400200002000"), 2),
                               (0x380, bytes.fromhex("fff60ed0001e7210"), 1),
                               (0xE0, bytes.fromhex("78000000"), 0)])]
    for parser in (pt, cam):
      parser.update(frames)
    self.assertEqual(cam.vl[0x380]["SPEED_LIMIT"], 120)
    self.assertEqual(pt.vl[0xE0]["SPEED_LIMIT"], 120)

  def test_vision_observations(self):
    self.assertNotIn(Bus.adas, DBC[CAR.ALFA_ROMEO_STELVIO_1ST_GEN])
    frames = [(0x200, bytes.fromhex("50002f37f800093a"), 1),
              (0x220, bytes.fromhex("9803665df92ec99a"), 1),
              (0x240, bytes.fromhex("02802c802d000966"), 1),
              (0x260, bytes.fromhex("680069bbf90cc9ea"), 1),
              (0x280, bytes.fromhex("0280227f7600092e"), 1),
              (0x7A9, bytes.fromhex("0200"), 1)]
    parser = CANParser(DBC[CAR.JEEP_COMPASS_MP][Bus.adas], [(a, 0) for a, _, _ in frames], 1)
    parser.update([(1_000_000_000, frames)])
    for addr in (0x200, 0x220, 0x240, 0x260, 0x280):
      self.assertEqual(parser.vl[addr]["COUNTER_RAW"], 9)
    self.assertEqual(parser.vl[0x220]["OFFSET_RAW"], -419)
    self.assertEqual(parser.vl[0x260]["OFFSET_RAW"], 443)
    self.assertEqual(parser.vl[0x220]["HEADING_RAW"], 3)
    self.assertEqual(parser.vl[0x260]["BYTE_4_RAW"], 249)
    self.assertEqual(parser.vl[0x240]["CURVE_CANDIDATE_RAW"], 44)
    self.assertEqual(parser.vl[0x280]["CURVE_CANDIDATE_RAW"], 34)
    self.assertEqual(parser.vl[0x7A9]["CRUISE_STATE_RAW"], 2)

  def test_radar_observations(self):
    frames = [(0x202, bytes.fromhex("000000e21ae3f02c"), 1)]
    for slot in range(10):
      frames.extend([(0x2A2 + 2 * slot, bytes.fromhex("a6fe11f36602f8f2"), 1),
                     (0x2C2 + 2 * slot, bytes.fromhex("000003f5050cf028"), 1)])
    parser = CANParser(DBC[CAR.JEEP_COMPASS_MP][Bus.adas], [(a, 25) for a, _, _ in frames], 1)
    parser.update([(1_000_000_000, frames)])
    self.assertEqual(parser.vl[0x202]["COUNTER_RAW"], 15)
    for slot in range(1, 11):
      motion = parser.vl[f"COMPASS_RADAR_MOTION_{slot}"]
      position = parser.vl[f"COMPASS_RADAR_POSITION_{slot}"]
      self.assertEqual(motion["REL_SPEED_RAW"], -13)
      self.assertEqual(motion["TRACK_ID_RAW"], 25)
      self.assertEqual(position["DISTANCE_RAW"], 1292)
      self.assertEqual(motion["COUNTER_RAW"], 15)
      self.assertEqual(position["COUNTER_RAW"], 15)
