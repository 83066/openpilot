"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tesla keeps ignitionCan high in Park until a door opens. Treat a stable Park
gear as an offroad request, and leave Park as an immediate onroad request.
"""
from collections.abc import Callable, Iterable
import math

from openpilot.cereal import messaging
from opendbc.car.structs import car
from openpilot.common.params import Params

TESLA_DI_SYSTEM_STATUS_ADDR = 0x118
TESLA_PARTY_BUS = 0
DI_GEAR_P = 1
DI_GEAR_DRIVE_STATES = (2, 3, 4)  # R, N, D; 0=INVALID and 7=SNA are ignored
PARK_OFFROAD_DEBOUNCE_S = 1.0
PARK_SIGNAL_TIMEOUT_S = 2.0
BRAND_REFRESH_S = 5.0


def decode_tesla_gear(src: int, address: int, dat: bytes | bytearray) -> int | None:
  if src != TESLA_PARTY_BUS or address != TESLA_DI_SYSTEM_STATUS_ADDR or len(dat) != 8:
    return None
  # same as opendbc tesla_checksum with checksum in byte 0
  checksum = ((address & 0xFF) + ((address >> 8) & 0xFF) + sum(dat[1:8])) & 0xFF
  if dat[0] != checksum:
    return None
  return (dat[2] >> 5) & 0x07  # DI_gear: bit 21, len 3


def _params_is_tesla(params: Params) -> bool:
  for key in ("CarParams", "CarParamsPersistent"):
    try:
      CP_bytes = params.get(key)
    except Exception:
      return False
    if CP_bytes:
      try:
        return messaging.log_from_bytes(CP_bytes, car.CarParams).brand == "tesla"
      except Exception:
        return False
  return False


class TeslaParkOffroad:
  def __init__(self, params: Params | None = None, is_tesla_fn: Callable[[], bool] | None = None):
    if is_tesla_fn is None:
      params = params if params is not None else Params()
      is_tesla_fn = lambda: _params_is_tesla(params)
    self._is_tesla_fn = is_tesla_fn
    self.is_tesla = False
    self.parked = False
    self.park_since: float | None = None
    self.last_valid_ts: float | None = None
    self._brand_ts: float | None = None
    self._is_onroad_prev = False

  @property
  def not_parked(self) -> bool:
    return not self.parked

  def _reset(self) -> None:
    self.parked = False
    self.park_since = None

  def _refresh_brand(self, now: float, is_onroad: bool) -> None:
    onroad_edge = is_onroad and not self._is_onroad_prev
    self._is_onroad_prev = is_onroad
    if self._brand_ts is None or onroad_edge or not (0. <= now - self._brand_ts < BRAND_REFRESH_S):
      self._brand_ts = now
      try:
        self.is_tesla = bool(self._is_tesla_fn())
      except Exception:
        self.is_tesla = False

  def update(self, can_msgs: Iterable, now: float, is_onroad: bool) -> bool:
    if not math.isfinite(now):
      self._reset()
      self.last_valid_ts = None
      return False

    self._refresh_brand(now, is_onroad)
    if not self.is_tesla:
      self._reset()
      self.last_valid_ts = None
      return False

    # clear stale or backward-clock state before consuming new frames so old debounce cannot carry over
    if self.last_valid_ts is not None and not (0. <= now - self.last_valid_ts <= PARK_SIGNAL_TIMEOUT_S):
      self._reset()

    # observe every batch, even offroad, so waking in Park already knows the gear
    for msg in can_msgs:
      gear = decode_tesla_gear(msg.src, msg.address, msg.dat)
      if gear in DI_GEAR_DRIVE_STATES:
        self.last_valid_ts = now
        self._reset()
      elif gear == DI_GEAR_P:
        self.last_valid_ts = now
        if not is_onroad:
          self.parked = True
        else:
          if self.park_since is None or now < self.park_since:
            self.park_since = now
          if now - self.park_since >= PARK_OFFROAD_DEBOUNCE_S:
            self.parked = True

    # fail-open: missing/stale/corrupt gear never keeps the car offroad
    if self.last_valid_ts is None or not (0. <= now - self.last_valid_ts <= PARK_SIGNAL_TIMEOUT_S):
      self._reset()

    return self.parked
