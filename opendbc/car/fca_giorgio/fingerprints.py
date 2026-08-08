from opendbc.car.structs import CarParams
from opendbc.car.fca_giorgio.values import CAR

Ecu = CarParams.Ecu

# Jeep Compass MP versions read from a 2025 South American car (Goiana build), route
# ea7f763f76efcb45|00000001--a6e2a45da7, via DID 0xF132. Only one car has been sampled, so
# expect these to need widening as other Compasses report in.
FW_VERSIONS = {
  CAR.ALFA_ROMEO_STELVIO_1ST_GEN: {
    (Ecu.engine, 0x7e0, None): [
      b'PLACEHOLDER',
    ],
  },
  CAR.JEEP_COMPASS_MP: {
    (Ecu.eps, 0x18da30f1, None): [
      b'68668694AB',
    ],
    (Ecu.srs, 0x18dac0f1, None): [
      b'68449602AD',
    ],
    (Ecu.combinationMeter, 0x18da60f1, None): [
      b'68645518AE',
    ],
  },
}
