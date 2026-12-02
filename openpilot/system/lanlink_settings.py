"""Native companion form, derived from this C3's installed settings definition."""

from decimal import Decimal
from openpilot.system.lanlink_devices import device_groups
from openpilot.common.params import Params
from openpilot.system.ui.lib.multilang import tr
from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import generate_schema


def settings(request):
  params = Params()
  registered = {k.decode() for k in params.all_keys()}
  caps = generate_capabilities(params)
  offroad = params.get_bool("IsOffroad")
  schema = generate_schema()
  groups, writable = [], {}

  def value(k):
    return params.get(k, return_default=True) if k in registered else None

  def rule(r):
    kind = r['type']
    if kind == 'not':
      return not rule(r['condition'])
    if kind in ('any', 'all'):
      return (any if kind == 'any' else all)(rule(i) for i in r['conditions'])
    if kind == 'capability':
      return caps.get(r['field']) == r['equals']
    if kind == 'param':
      return value(r['key']) == r['equals']
    if kind == 'param_compare':
      actual = value(r['key'])
      return actual is not None and r['op'] == '>' and actual > r['value']
    return kind in ('offroad_only', 'not_engaged') and offroad

  def allowed(node, field):
    return all(rule(r) for r in node.get(field, []))

  def collect(node, items, enabled):
    if not allowed(node, 'visibility'):
      return
    enabled = enabled and allowed(node, 'enablement') and not node.get('attestation_required')
    if 'trigger_condition' in node:
      enabled = enabled and rule(node['trigger_condition'])
    if 'widget' in node:
      k = node['key']
      if k not in registered:
        return
      actual = value(k)
      options = [o for o in node.get('options', []) if allowed(o, 'enablement') and allowed(o, 'visibility')]
      typ = 'enum' if options else params.get_type(k).name.lower()
      if typ not in ('float', 'int', 'bool', 'string', 'enum'):
        return
      toggle = node['widget'] == 'toggle' and not options and params.get_type(k).name in ('BOOL', 'INT')
      if toggle:
        typ, actual = 'bool', bool(actual)
      can_write = enabled and offroad and not node.get('blocked') and node['widget'] != 'info'
      if node.get('options') and not options:
        can_write = False
      if actual is None:
        can_write = False
        typ, actual = 'string', ''
      item = {
        "key": k,
        "title": tr(node['title']),
        "desc": tr(node.get('description', '')),
        "value_type": typ,
        "value": actual,
        "policy": 'offroad_only',
        "available": can_write,
        "options": options,
      }
      item.update({x: node[x] for x in ('min', 'max', 'step') if x in node})
      items.append(item)
      if can_write:
        writable[k] = item
    for field in ('sections', 'items', 'sub_items', 'sub_panels'):
      for child in node.get(field, []):
        collect(child, items, enabled)

  vehicle = schema['vehicle_settings'].get(caps.get('brand'), {})
  for p in [*schema['panels'], {"id": 'vehicle', "label": 'Vehicle', "items": vehicle.get('items', [])}]:
    if p['id'] == 'display':
      present = {i.get('key') for section in p['sections'] for i in section.get('items', [])}
      extra = [
        {"key": 'Brightness', "title": 'Screen Brightness', "widget": 'option', "min": 0, "max": 100, "step": 10},
        {"key": 'ScreenSaverEnabled', "title": 'Screen Saver', "widget": 'toggle'},
        {"key": 'ScreenSaverTimeout', "title": 'Screen Saver Duration', "widget": 'option', "min": 60, "max": 600, "step": 60},
      ]
      p['items'] = [node for node in extra if node['key'] not in present]
    items = []
    collect(p, items, p.get('remote_configurable', True))
    if items:
      groups.append({"id": p['id'], "title": tr(p['label']), "items": items})
  if caps.get('brand') == 'tesla':
    from openpilot.selfdrive.ui.sunnypilot.tesla_settings import BOOL_KEYS, CAN_CHECK_KEYS, CAN_ROWS, CHOICES, TITLES
    from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import NEAR_SIDE_MIN_M, NEAR_SIDE_MAX_M

    items = next((g['items'] for g in groups if g['id'] == 'vehicle'), None)
    if items is None:  # the schema loop skips an empty vehicle panel
      items = []
      groups.append({"id": 'vehicle', "title": tr('Vehicle'), "items": items})
    seen = {i['key'] for i in items}
    ch = params.get_bool("TeslaChCan")
    stalk = ch and params.get_bool("TeslaChTurnSignal")
    advanced = params.get_bool("ShowAdvancedControls")
    longitudinal = caps.get('has_longitudinal_control', False)
    dynamic = params.get_bool('DynamicAutoStock')
    hybrid = params.get_bool('TeslaApHybrid')
    speed = params.get_bool('TeslaSpeedLimitEnabled')
    available = {
      'TeslaMadsScreenButton': caps.get('tesla_has_vehicle_bus', False),
      'TeslaTouchLongitudinalSwitch': longitudinal,
      'TeslaApHybrid': longitudinal,
      'DynamicAutoStock': longitudinal,
      'TeslaDynamicApLongitudinal': longitudinal and hybrid,
      'DynamicAutoStockCurveToSP': longitudinal and dynamic,
      'DynamicAutoStockBlinkerToSP': longitudinal and dynamic,
      'TeslaChTurnSignal': ch,
      'TeslaAutoOvertake': stalk,
      'TeslaAutoOvertakeMinSpeedKph': stalk and params.get_bool('TeslaAutoOvertake'),
      'TeslaChLongSafety': ch,
      'TeslaTrafficFlashingGreenStop': longitudinal,
      'TeslaTrafficControlMaxSpeed': longitudinal,
      'TeslaTrafficStopReference': longitudinal,
      'TeslaTrafficSignalControlEnabled': longitudinal,
      'BydRouteLaneSignals': params.get_bool('NavLaneChange'),
      'TeslaLaneNearSideDistance': advanced and ch,
      'TeslaBlindspotAmbientBrightness': params.get_bool('TeslaBlindspotAmbientEnabled'),
      'TeslaBlindspotAmbientDayBrightness': params.get_bool('TeslaBlindspotAmbientEnabled'),
    }
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.registry import BackendId

    tn = value('LongitudinalPlannerMode') == int(BackendId.TN_NO_DEC)
    available.update(AccelPersonalityEnabled=tn, AccelPersonality=tn and params.get_bool('AccelPersonalityEnabled'))
    for k in ('DynamicAutoStockSpeedKph', 'DynamicAutoStockSpeedLowKph'):
      available[k] = dynamic or params.get_bool('TeslaDynamicApLongitudinal')
    for k in CAN_CHECK_KEYS:
      available[k] = advanced and (ch or k != 'TeslaLaneNearSideCheck')
    labels = dict(
      TITLES,
      NavLaneChange='Nav Model Turn Signals',
      BydRouteLaneSignals='BYD Map Lane Recommendation Signals',
      TeslaSpeedLimitEnabled='Automatic Set Speed',
      TeslaLaneNearSideDistance='0x5D9 Front-Side Distance',
    )
    labels.update({k: title for k, title, _ in CAN_ROWS})
    descriptions = {k: desc for k, _, desc in CAN_ROWS}

    def tesla(k, **attributes):
      if k in seen:
        return
      collect(dict(widget='toggle', key=k, title=labels.get(k, k), description=descriptions.get(k, ''), **attributes), items, available.get(k, True))
      seen.add(k)

    for k in (*BOOL_KEYS, *descriptions, 'NavLaneChange', 'BydRouteLaneSignals', 'TeslaSpeedLimitEnabled'):
      tesla(k)
    for k, choices in CHOICES.items():
      tesla(k, options=[{"value": v, "label": l} for l, v in choices])
    tesla('TeslaLaneNearSideDistance', min=NEAR_SIDE_MIN_M, max=NEAR_SIDE_MAX_M, step=1)
    for k, choices in {
      'TeslaSpeedLimitStep': [(1, '1'), (5, '5')],
      'TeslaSpeedLimitPolicy': list(enumerate(['Car Only', 'Map Only', 'Car First', 'Map First', 'Combined'])),
      'TeslaSpeedLimitOffsetType': list(enumerate(['None', 'Fixed', '%'])),
    }.items():
      available[k] = speed
      tesla(k, options=[{"value": v, "label": l} for v, l in choices])
    for k, lo, hi, step in [('TeslaSpeedLimitValueOffset', -30, 30, 1), ('TeslaSpeedLimitOffsetMaxSpeed', 0, 150, 5)]:
      available[k] = bool(speed and value('TeslaSpeedLimitOffsetType'))
      tesla(k, min=lo, max=hi, step=step)
  if request.get('op') == 'set' and request.get('key') == 'TeslaTrafficSignalControlEnabled':
    from openpilot.cereal import messaging
    import time

    msg = messaging.recv_one(messaging.sub_sock('deviceState', conflate=True, timeout=1200))
    if not msg or not msg.valid or msg.deviceState.started or not 0 <= time.monotonic_ns() - msg.logMonoTime < 1500000000:
      raise ValueError('无法确认规划器已停止')
  more, operations = device_groups(params, offroad)
  groups.extend(more)
  if request.get('op') == 'set' and request.get('key') in operations:
    current, options, apply = operations[request['key']]
    v = request['value']
    if type(v) is not type(current) or (options and v not in [o[0] for o in options]):
      raise ValueError('选项无效')
    if not params.get_bool('IsOffroad'):
      raise ValueError('行车中禁止修改')
    apply(v)
    return {"ok": True}
  if request.get('op') == 'set':
    key = request.get('key')
    item = writable.get(key)
    if not item:
      raise ValueError('当前状态不能修改该设置')
    v = request['value']
    if item['options']:
      choices = [o['value'] for o in item['options'] if str(o['value']) == str(v)]
      if len(choices) != 1:
        raise ValueError('选项无效')
      v = choices[0]
    elif item['value_type'] == 'bool':
      if type(v) is not bool:
        raise ValueError('需要布尔值')
    elif item['value_type'] in ('float', 'int'):
      n = Decimal(str(v))
      lo, hi, step = (Decimal(str(item[x])) for x in ('min', 'max', 'step'))
      if not n.is_finite() or not lo <= n <= hi or (n - lo) % step or (item['value_type'] == 'int' and n != int(n)):
        raise ValueError('数值超出范围或步长不符')
      v = int(n) if item['value_type'] == 'int' else float(n)
    else:
      raise ValueError('此设置需要专用操作')
    if not params.get_bool('IsOffroad'):
      raise ValueError('行车中禁止修改')
    if item["value_type"] == "bool":
      params.put_bool(key, v, block=True)
    else:
      params.put(key, v, block=True)
    return {"ok": True, "value": value(key)}
  if request.get('op') != 'list':
    raise ValueError('未知操作')
  for group in groups:
    for item in group['items']:
      item['options'] = [{"value": o['value'], "label": tr(o['label'])} for o in item['options']]
  return {"schema_version": 1, "onroad": not offroad, "groups": groups}
