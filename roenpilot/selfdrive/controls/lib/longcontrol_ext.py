from opendbc.car.honda.values import CAR as HONDA_CAR

DEFAULT_STOPPING_DECEL_RATE = 1.0

STOPPING_DECEL_RATE = {
  **{car: 0.1 for car in HONDA_CAR},   # all Hondas default to 0.1
  HONDA_CAR.HONDA_CITY_7G: 0.3,        # City overrides
}


class LongControlExt:
  def __init__(self, CP, CP_SP):
    self.stopping_decel_rate = STOPPING_DECEL_RATE.get(CP.carFingerprint, DEFAULT_STOPPING_DECEL_RATE)
