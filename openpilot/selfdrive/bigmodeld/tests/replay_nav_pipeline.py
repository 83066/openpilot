"""Synthetic Kotlin snapshot -> production socket -> C3 writer -> map controller."""
from pathlib import Path
import json, subprocess, sys
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_controller import SmartCruiseControlMap

art=Path(sys.argv[1])
replay=sys.argv[2]
results={}
for side,command in [('left',15),('right',10)]:
  packets=[]
  for packet in (art/f'socket-{side}').glob('packet-*.bin'):
    raw=packet.read_bytes()
    if len(raw)==8480 and raw[5]==0x11 and raw[8304]&4:
      assert raw[8309]==command
      packets.append(packet)
  assert packets
  target=art/f'{side}-targets.json'
  subprocess.run([replay,str(packets[0]),str(target)],check=True)
  envelope=json.loads(target.read_text())
  now=envelope['sample_time_ns']+700_000_000
  with OpenpilotPrefix():
    p=Params();p.put_bool('SmartCruiseControlMap',True)
    p.put('NavMapTargetVelocities',target.read_text(),block=True)
    controller=SmartCruiseControlMap(clock=lambda:now)
    for _ in range(2):controller.update(True,False,25.,0.,30.)
    assert controller.is_active and 9.4<=controller.v_target<=10.3
    results[side]={'target_mps':controller.v_target,'target_kph':controller.v_target*3.6,'points':len(envelope['points']),'curve_packets':len(packets)}
    # A legacy mapd writer cannot replace this producer's target.
    p.put('MapTargetVelocities','[]',block=True)
    controller.update(True,False,25.,0.,30.)
    assert controller.is_active
    now=envelope['valid_until_ns']+1
    controller.update(True,False,25.,0.,30.)
    assert not controller.is_active and controller.v_target==0
    results[side]['expired_clears']=True
(art/'pipeline-result.json').write_text(json.dumps(results,indent=2)+'\n')
print(json.dumps(results,indent=2))
