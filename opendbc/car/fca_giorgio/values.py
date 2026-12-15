from enum import IntFlag
from dataclasses import dataclass, field

from opendbc.car import Bus, CanBusBase, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16

Ecu = CarParams.Ecu


class FcaGiorgioSafetyFlags(IntFlag):
  # Set for cars that do not have EPS_3 (0x122) or ACC_1 (0x5A2) on the bus reachable at the
  # camera connector. Measured on a 2025 Jeep Compass MP over 28 minutes of full-rate CAN:
  # neither address appears on any bus. Driver torque comes from EPS_2 instead.
  NO_EPS_3 = 1

class CarControllerParams:
  STEER_STEP = 1
  HUD_1_STEP = 50
  HUD_2_STEP = 25

  STEER_MAX = 300
  STEER_DRIVER_ALLOWANCE = 80
  STEER_DRIVER_MULTIPLIER = 3  # weight driver torque heavily
  STEER_DRIVER_FACTOR = 1  # from dbc
  STEER_DELTA_UP = 4
  STEER_DELTA_DOWN = 4

  def __init__(self, CP):
    pass


class CanBus(CanBusBase):
  def __init__(self, CP=None, fingerprint=None) -> None:
    super().__init__(CP, fingerprint)

  @property
  def pt(self) -> int:
    return self.offset

  @property
  def cam(self) -> int:
    return self.offset + 2


@dataclass
class FcaGiorgioPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'fca_giorgio'})


@dataclass(frozen=True, kw_only=True)
class FcaGiorgioCarSpecs(CarSpecs):
  centerToFrontRatio: float = 0.45
  steerRatio: float = 14.2


@dataclass
class FcaGiorgioCarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC) & Lane Assist"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.vw_a]))


class CAR(Platforms):
  config: FcaGiorgioPlatformConfig

  ALFA_ROMEO_STELVIO_1ST_GEN = FcaGiorgioPlatformConfig(
    [FcaGiorgioCarDocs("Alfa Romeo Stelvio 2017-24")],
    FcaGiorgioCarSpecs(mass=1660, wheelbase=2.82),
  )

  # Compass MP bus 1 carries both vision and radar data. The ADAS DBC is for offline analysis.
  # TODO: mass is a placeholder for a 2025 EU Compass, confirm against the car's papers
  # TODO: steerRatio inherits the Stelvio default of 14.2, measure with measure_steering_accuracy.py
  JEEP_COMPASS_MP = FcaGiorgioPlatformConfig(
    [FcaGiorgioCarDocs("Jeep Compass 2022-25")],
    FcaGiorgioCarSpecs(mass=1560, wheelbase=2.636),
    dbc_dict={Bus.pt: 'fca_giorgio', Bus.adas: 'jeep_compass_mp_adas'},
  )


# Stellantis DID 0xF132 returns a clean Mopar part number, same identifier the Chrysler port
# uses. Confirmed against a 2025 Jeep Compass (route ea7f763f76efcb45|00000001--a6e2a45da7):
# eps and srs answer on bus 0, combinationMeter on bus 1. Addressing is 29 bit physical
# (0x18DA<target>F1); opendbc/car/uds.py derives the response address by flipping the last
# two bytes, so no rx_offset override is needed. Same approach as the Honda port.
FCA_GIORGIO_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + p16(0xf132)
FCA_GIORGIO_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + p16(0xf132)

FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    Request(
      [FCA_GIORGIO_VERSION_REQUEST],
      [FCA_GIORGIO_VERSION_RESPONSE],
      # engine is kept for the Stelvio's existing placeholder entry
      whitelist_ecus=[Ecu.eps, Ecu.srs, Ecu.combinationMeter, Ecu.engine],
      bus=0,
    ),
    Request(
      [FCA_GIORGIO_VERSION_REQUEST],
      [FCA_GIORGIO_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.combinationMeter],
      bus=1,
    ),
    # 0xF181 and 0xF112 also answer on this platform but return binary blobs rather than a
    # part number. Logged for data collection, not used to fingerprint.
    Request(
      [StdQueries.UDS_VERSION_REQUEST],
      [StdQueries.UDS_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.eps, Ecu.combinationMeter],
      bus=0,
      logging=True,
    ),
  ],
)


DBC = CAR.create_dbc_map()
