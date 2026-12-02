"""Settings backed by device services rather than a single Params value."""

import json
import time
from decimal import Decimal
from pathlib import Path
from openpilot.common.basedir import BASEDIR
import re
import subprocess
from openpilot.sunnypilot.models.fetcher import get_cached_bundles
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, get_selected_bundle
from openpilot.sunnypilot.hardware.branches import selectable_tici_branches
from openpilot.sunnypilot.hardware.profile import get_hardware_profile
from jeepney.wrappers import DBusErrorResponse
from openpilot.system.ui.lib.bluetooth_manager import BluetoothManager, BluetoothState

bluetooth = BluetoothManager()


def device_groups(params, offroad):
  groups, operations = [], {}

  def group(name, title):
    rows = []
    groups.append({'id': name, 'title': title, 'items': rows})
    return rows

  def row(rows, key, title, current, options=None, apply=None, desc=''):
    options = options or []
    rows.append(
      {
        'key': key,
        'title': title,
        'value': current,
        'options': [{'value': v, 'label': l} for v, l in options],
        'value_type': 'enum' if options else 'bool' if type(current) is bool else 'string',
        'desc': desc,
        'available': offroad and apply is not None,
        'policy': 'offroad_only',
      }
    )
    if apply and offroad:
      operations[key] = (current, options, apply)

  net = group('connectivity', '网络与手机 NPU')
  row(
    net,
    'BigmodelServerHost',
    '推理服务器地址',
    params.get('BigmodelServerHost') or '',
    apply=lambda v: set_host(params, v),
    desc='留空自动发现；也可以填写手机 IP 或主机名。',
  )
  rates = [('', '自动')] + [(str(i * 1000000), f'{i} Mbps') for i in (1, 2, 3, 4, 6, 8)]
  row(
    net,
    'BigmodelEncoderBitrate',
    '每路摄像头编码码率',
    params.get('BigmodelEncoderBitrate') or '',
    rates,
    lambda v: params.put('BigmodelEncoderBitrate', v, block=True),
  )
  try:
    saved = subprocess.check_output(['nmcli', '-t', '--escape', 'no', '-f', 'UUID,TYPE,NAME', 'connection', 'show'], text=True, timeout=4)
    profiles = [(x[0], x[2]) for line in saved.splitlines() if len(x := line.split(':', 2)) == 3 and x[1] == '802-11-wireless']
    active = subprocess.check_output(['nmcli', '-g', 'GENERAL.CON-UUID', 'device', 'show', 'wlan0'], text=True, timeout=4).strip()
    visible = subprocess.check_output(['nmcli', '-g', 'SSID', '--escape', 'no', 'device', 'wifi', 'list', '--rescan', 'no'], text=True, timeout=5)
  except (OSError, subprocess.SubprocessError):
    profiles, visible = [], ''
    row(net, '@wifi-state', 'Wi-Fi 状态', '网络管理暂不可用')
  else:
    row(
      net,
      '@wifi',
      '切换已保存 Wi-Fi',
      active,
      profiles,
      lambda v: subprocess.run(['nmcli', '-w', '20', 'connection', 'up', 'uuid', v], check=True),
      '切换后手机可能需要连接同一网络。',
    )

  for ssid in dict.fromkeys(visible.splitlines()):
    if ssid and not any(name == 'sunnypilot connection ' + ssid for _, name in profiles):

      def connect(passphrase, name=ssid):
        if '\n' in passphrase or len(passphrase) > 64:
          raise ValueError('Wi-Fi 密码长度无效')
        result = subprocess.run(
          ['nmcli', '--ask', '-w', '20', 'dev', 'wifi', 'connect', name, 'ifname', 'wlan0'], input=passphrase + '\n', text=True, capture_output=True, timeout=24
        )
        if result.returncode:
          raise ValueError('Wi-Fi 连接失败；请检查密码和信号')

      row(net, '@join:' + ssid, ssid, '', apply=connect, desc='输入 Wi-Fi 密码连接。开放网络留空。')
  if profiles:
    row(net, '@forget', '忘记已保存 Wi-Fi', '', profiles, lambda uuid: subprocess.run(['nmcli', 'connection', 'delete', 'uuid', uuid], check=True))

  bt = group('bluetooth', '蓝牙')
  try:
    state = bluetooth.refresh()
  except (DBusErrorResponse, OSError, TimeoutError):
    state = BluetoothState()
    row(bt, '@bt-state', '蓝牙状态', '适配器暂不可用')
  row(bt, '@bt-power', '蓝牙开关', state.powered, apply=bluetooth.set_power if state.available else None)
  row(bt, '@bt-scan', '扫描附近设备', state.scanning, apply=(lambda v: bluetooth.start_scan() if v else bluetooth.stop_scan()) if state.powered else None)
  for dev in state.devices:
    row(bt, '@bt:' + dev.address, dev.name, dev.connected, apply=lambda v, path=dev.path: bluetooth.set_connected(path, v), desc=dev.address)

  models = group('model_slots', '模型管理')
  for source, title in [('qcom', '小模型'), ('chestnut', '大模型')]:
    bundles = get_cached_bundles(params, source)
    selected = get_selected_bundle(params, source)
    choices = [('Default', '默认模型')] + [(b.ref, b.displayName) for b in bundles]
    row(
      models,
      '@model:' + source,
      title,
      selected.ref if selected else 'Default',
      choices,
      lambda v, s=source: params.remove(ACTIVE_BUNDLE_KEYS[s]) if v == 'Default' else params.put('ModelManager_DownloadRef', v, block=True),
    )

  def model_action(v):
    if v == 'refresh':
      for k in ('ModelManager_LastSyncTime', 'ModelManager_LastSyncTime_Chestnut'):
        params.put(k, 0, block=True)
    elif v == 'cancel':
      params.remove('ModelManager_DownloadRef')
    else:
      params.put_bool('ModelManager_ClearCache', True, block=True)

  model_actions = [('cancel', '取消下载')] if params.get('ModelManager_DownloadRef') else [('refresh', '刷新模型列表')]
  if not params.get('ModelManager_DownloadRef') and not params.get_bool('ModelManager_ClearCache'):
    model_actions.append(('clear', '清除模型缓存'))
  row(models, '@model-actions', '模型操作', '', model_actions, model_action)
  updates = group('maintenance', '软件与离线地图')
  branch = params.get('GitBranch') or ''
  choices = selectable_tici_branches((params.get('UpdaterAvailableBranches') or '').split(','), get_hardware_profile(), branch)

  def updater_signal(sig):
    subprocess.run(['pkill', sig, '-f', '^openpilot.system.updated.updated'], check=True)

  def select_branch(v):
    params.put('UpdaterTargetBranch', v, block=True)
    updater_signal('-SIGUSR1')

  row(updates, '@branch', '更新分支', params.get('UpdaterTargetBranch') or branch, [(b, b) for b in choices if b], select_branch if choices else None)
  row(
    updates, '@update', '软件更新', '', [('check', '检查更新'), ('download', '下载更新')], lambda v: updater_signal('-SIGUSR1' if v == 'check' else '-SIGHUP')
  )
  row(
    updates,
    '@map',
    '离线地图',
    '',
    [('check', '检查地图更新'), ('clear', '删除已下载地图')],
    lambda v: params.put_bool('OsmDbUpdatesCheck' if v == 'check' else 'Mapd_ClearCache', True, block=True),
  )

  def set_region(kind, ref):
    from urllib.request import urlopen

    file = "nation_bounding_boxes.json" if kind == "country" else "us_states_bounding_boxes.json"
    with urlopen("https://raw.githubusercontent.com/pfeiferj/openpilot-mapd/main/" + file, timeout=5) as response:
      regions = json.load(response)
    if kind == "state" and ref == "All":
      title = "All states"
    elif ref in regions:
      title = regions[ref]['full_name']
    else:
      raise ValueError("地区代码不在地图目录中")
    if not params.get_bool("IsOffroad"):
      raise ValueError("行车中禁止修改")
    if kind == "country":
      params.put_bool("OsmLocal", True, block=True)
      params.remove("OsmStateName")
      params.remove("OsmStateTitle")
    key = "OsmLocation" if kind == "country" else "OsmState"
    params.put(key + "Name", ref, block=True)
    params.put(key + "Title", title, block=True)
    if ref != "US":
      params.put_bool("OsmDbUpdatesCheck", True, block=True)

  row(
    updates,
    '@country',
    '离线地图国家代码',
    params.get('OsmLocationName') or '',
    apply=lambda v: set_region("country", v),
    desc='使用地图目录中的国家代码，例如 US。',
  )
  if params.get('OsmLocationName') == "US":
    row(updates, '@state', '美国州代码', params.get('OsmStateName') or '', apply=lambda v: set_region("state", v), desc='输入州代码或 All。')
  car = group('car_platform', '车型与设备')
  current = params.get('CarPlatformBundle') or {}
  catalog_path = Path(BASEDIR) / 'openpilot/sunnypilot/selfdrive/car/car_list.json'
  catalog = json.loads(catalog_path.read_text())

  def select_car(name):
    if name:
      params.put('CarPlatformBundle', {**catalog[name], 'name': name}, block=True)
    else:
      params.remove('CarPlatformBundle')

  row(car, '@platform', '手动车型', current.get('name', ''), [('', '自动识别')] + [(name, name) for name in sorted(catalog)], select_car)
  for k, title in [('QuietMode', '安静模式'), ('OnroadUploads', '行驶中上传')]:
    row(car, '@device:' + k, title, params.get_bool(k), apply=lambda v, key=k: params.put_bool(key, v, block=True))
  row(
    car,
    '@power',
    '电源',
    '',
    [('reboot', '重启 C3'), ('shutdown', '关闭 C3')],
    lambda v: params.put_bool('DoReboot' if v == 'reboot' else 'DoShutdown', True, block=True),
  )
  from openpilot.system.ui.lib.multilang import multilang

  row(
    car,
    '@language',
    'C3 语言',
    params.get('LanguageSetting') or 'en',
    [(code, label) for label, code in multilang.languages.items()],
    multilang.change_language,
    desc='设置会保存到 C3，下次打开原机 UI 时也会生效。',
  )
  row(car, '@logging', '行程数据记录与上传', params.get_bool('LoggingEnabled'), apply=lambda v: params.put_bool('LoggingEnabled', v, block=True))

  def reset_calibration(_):
    for key in ('CalibrationParams', 'LiveTorqueParameters', 'LiveParametersV2', 'LiveDelay'):
      params.remove(key)
    params.put_bool('OnroadCycleRequested', True, block=True)

  row(car, '@calibration', '校准', '', [('reset', '清除校准并重新学习')], reset_calibration)
  row(
    car,
    '@offroad',
    '始终离车模式',
    str(int(params.get_bool('OffroadMode'))),
    [('0', '关闭'), ('1', '开启')],
    lambda v: params.put_bool('OffroadMode', v == '1', block=True),
  )
  from openpilot.sunnypilot.selfdrive.car.tesla.ch_can_bled import SERVICE_UUID
  from openpilot.system.ui.lib.bluetooth_manager import connected_with_service

  if current.get('brand') == 'tesla':
    peers = connected_with_service(state.devices, SERVICE_UUID)
    row(
      bt,
      '@ch-ble',
      'CH CAN 蓝牙设备',
      params.get('TeslaChBleDevice') or '',
      [('', '关闭')] + [(d.address, d.name) for d in peers],
      lambda v: params.put('TeslaChBleDevice', v, block=True),
    )
  from openpilot.common.version import sunnylink_consent_version

  cloud = group('sunnylink', 'Sunnylink')
  enabled = params.get_bool('SunnylinkEnabled')
  consent = params.get('CompletedSunnylinkConsentVersion') == sunnylink_consent_version
  row(
    cloud,
    '@sunnylink',
    'Sunnylink',
    enabled,
    apply=(lambda v: params.put_bool('SunnylinkEnabled', v, block=True)) if consent or enabled else None,
    desc='' if consent else '首次启用请在 C3 阅读并同意 Sunnylink 服务条款。',
  )
  row(
    cloud,
    '@uploader',
    'Sunnylink 上传',
    params.get_bool('EnableSunnylinkUploader'),
    apply=(lambda v: params.put_bool('EnableSunnylinkUploader', v, block=True)) if enabled else None,
  )
  row(
    cloud,
    '@backup',
    '设置备份与恢复',
    '',
    [('backup', '备份当前设置'), ('restore', '恢复最新备份')],
    (
      lambda v: (
        params.put_bool('BackupManager_CreateBackup', True, block=True) if v == 'backup' else params.put('BackupManager_RestoreVersion', 'latest', block=True)
      )
    )
    if enabled
    else None,
  )
  if current.get('brand') == 'tesla':
    planner = group('planner', '纵向规划器与 MPC')
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.registry import ordered_backends
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.tuning import VALUE_SPECS, backend_profile
    from openpilot.selfdrive.ui.sunnypilot.tesla_settings import apply_tuning_profile, load_tuning, save_tuning, TUNING_ITEMS
    from openpilot.cereal import messaging

    def session_stopped():
      msg = messaging.recv_one(messaging.sub_sock('deviceState', conflate=True, timeout=1200))
      return bool(msg and msg.valid and not msg.deviceState.started and 0 <= time.monotonic_ns() - msg.logMonoTime < 1500000000)

    backends = ordered_backends()
    backend = next((b for b in backends if int(b.id) == params.get('LongitudinalPlannerMode', return_default=True)), backends[0])

    def select_backend(v):
      if not session_stopped():
        raise ValueError('无法确认规划器已停止')
      target = next(b for b in backends if str(int(b.id)) == v)
      params.put('LongitudinalPlannerMode', int(target.id), block=True)
      params.put('MpcTuningProfile', backend_profile(params, target), block=True)

    row(planner, '@planner', '纵向规划器', str(int(backend.id)), [(str(int(b.id)), b.label) for b in backends], select_backend)
    tuning, error = load_tuning(params, backend)
    if tuning is not None:
      profile = backend_profile(params, backend)

      def select_profile(v):
        _, error = apply_tuning_profile(params, backend, int(v))
        if error:
          raise ValueError(error)
        params.put('MpcTuningProfile', int(v), block=True)

      row(
        planner, '@profile:' + backend.slug, 'MPC 配置', str(profile), list(zip(('0', '1', '2'), ('默认', 'CrazyMax', '自定义'), strict=False)), select_profile
      )

      def tune(field, v):
        values = tuning.as_dict()
        lo, hi, step, _ = (Decimal(str(n)) for n in VALUE_SPECS[field])
        n = Decimal(v)
        if not n.is_finite() or not lo <= n <= hi or (n - lo) % step:
          raise ValueError('参数超出允许范围或步长不符')
        values[field] = float(n)
        error = save_tuning(params, backend, values)
        if error:
          raise ValueError(error)

      for field, _, title, unit in TUNING_ITEMS:
        row(
          planner,
          '@tune:' + backend.slug + ':' + field,
          title,
          str(tuning.as_dict()[field]),
          apply=(lambda v, f=field: tune(f, v)) if profile == 2 else None,
          desc=unit,
        )
  return groups, operations


def set_host(params, host):
  if host and not re.fullmatch(r'[A-Za-z0-9.\-]{1,253}', host):
    raise ValueError('推理服务器地址无效')
  params.put('BigmodelServerHost', host, block=True)
