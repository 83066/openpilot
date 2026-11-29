import math
import threading

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge, MdnsPhone, XlinkCompanionGpsPusher, companion_peer, companion_token


def sample_loop(ch_gps: ChGpsBridge, pusher: XlinkCompanionGpsPusher) -> None:
  sm = messaging.SubMaster(['deviceState', 'carState', 'carStateSP'])
  while True:
    sm.update(100)
    if sm.updated['deviceState'] or sm.updated['carState']:
      onroad = sm.valid['deviceState'] and sm['deviceState'].started
      gear, speed = 'unknown', 0.0
      if onroad and sm.valid['carState'] and sm.alive['carState']:
        car = sm['carState']
        value = str(car.gearShifter)
        gear = value if value in ('park', 'reverse', 'neutral', 'drive') else 'unknown'
        speed = car.vEgo if math.isfinite(car.vEgo) else 0.0
      pusher.vehicle = (onroad, gear, speed)
    if sm.updated['carStateSP'] and sm.valid['carStateSP']:  # an invalid carStateSP is never a fix
      ch_gps.ingest(sm['carStateSP'].teslaLaneGate, ch_gps.clock_ns())


def main():
  ch_gps = ChGpsBridge()
  params = Params()
  pusher = XlinkCompanionGpsPusher(ch_gps, lambda: companion_peer(params), lambda: params.get("XlinkCompanionToken") or companion_token(),
                                   params.get("DongleId") or "", params=params, branch=params.get("GitBranch") or "", discover=MdnsPhone())
  threading.Thread(target=pusher.run, daemon=True).start()
  try:
    sample_loop(ch_gps, pusher)
  finally:
    pusher.stop()


if __name__ == '__main__':
  main()
