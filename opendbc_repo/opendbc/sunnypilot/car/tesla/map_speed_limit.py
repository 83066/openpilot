"""Offline decoding of archived Tesla navigation frames. No runtime speed input."""

MPH_TO_KPH = 1.609344
MIN_KPH, MAX_KPH = 5., 150.


def limit_kph(values: dict) -> float:
  """Physical limit from decoded 0x2F8 values; 0 when missing, SNA or out of range."""
  if values.get("UI_gpsNmeaMIA") != 0 or values.get("UI_mapSpeedLimitUnits") not in (0, 1):
    return 0.0
  raw = values.get("UI_mppSpeedLimit", 0.0)
  kph = raw if values["UI_mapSpeedLimitUnits"] == 1 else raw * MPH_TO_KPH
  return round(kph, 1) if MIN_KPH <= kph <= MAX_KPH else 0.0
