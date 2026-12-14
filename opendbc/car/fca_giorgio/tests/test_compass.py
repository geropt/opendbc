import unittest

from opendbc.can.parser import CANParser
from opendbc.car import structs
from opendbc.car.fca_giorgio.interface import CarInterface
from opendbc.car.fca_giorgio.values import CAR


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
