# Tesla CH CAN（Panda bus 1）转向意图与变道门控

目标分支 dev-sp-npu。外部 CAN 网关（SANPO SPINE V8）把 2024 HW4 Model Y 的原车 Chassis（CH）总线汇聚到 C3 Panda `bus 1`，
并用 `remap_id` 消除跨总线冲突（Vehicle 侧 1 字节 `0x24A` 改写为 `0x64A`，3 字节 `0x399` 改写为 `0x699`）。
`card` 里的 `TeslaCardAdapter.observe_can()` 直接读取这些帧。原 ESP32 BLE 接收进程 `ble_turn_intentd`、
`TeslaBleTurnSignalDevice` 参数和蓝牙页的 ESP32 选择项都已删除。

## 报文约定

只有 `src == 1` 且长度严格等于 8 的帧才是 CH 帧：

| ID | 频率 | 字段 |
| --- | --- | --- |
| `0x24A` | 10 Hz | `data[7] & 3`：2 左、3 右、0/1 无 |
| `0x247` | 10 Hz | `val = int.from_bytes(data, "little")`；`laneChangeState = (val >> 50) & 0x3F`，`requestedBehaviorStatus = (val >> 40) & 0x1F` |
| `0x399` | ~3.6 Hz | `autoLaneChangeState = (val >> 46) & 0x1F` |

防误解析：

- bus 0 / 2 上的同 ID 帧完全忽略（bus 0 的 `0x399` 是 TrafficLight）。
- bus 1 上长度不是 8 的 `0x24A`：不解析、不续期，并解除武装，下一次请求必须先见到无方向。
- bus 1 上长度不是 8 的 `0x247` / `0x399`：不解析、不续期、也不撤销，已缓存状态按 750 ms 自然过期。
  门控在缺数据时放行，所以撤销反而会放宽限制。
- 每类错误长度帧都计入 `teslaLaneGate.rejectedFrames`，方便确认网关配置。
- card 的 `can` 列表不带 IDE 位，所以 Python 无法区分标准帧和数值相同的扩展帧，只能依赖 bus + 长度。

时间戳使用帧所属 `can` 消息的 `logMonoTime`（pandad 的 CLOCK_MONOTONIC，与 card 的 `time.monotonic_ns()` 同源）。
三类帧各自独立计时：`0x24A` 2 s（`INTENT_FRESH_NS`），`0x247` / `0x399` 750 ms（`CH_FRESH_NS`）。
其他 CAN 帧不会续期或撤销它们。同一 `can` 消息里的多帧共用时间戳，按顺序逐帧处理。

## 设置

设置 → 转向 → 变道：

- `TeslaChCan`（CH CAN 报文（Bus 1），默认关）：读取上述三类帧，驱动变道门控和 CH 意图跟踪；同时在驾驶界面显示 CH CAN 调试信息，
  不需要开 Developer UI。运行中切换约 1 秒内生效；关闭时立即清空缓存的 CH 状态。
- `TeslaChTurnSignal`（CH CAN 转向灯，默认关，依赖 `TeslaChCan`）：允许 `0x24A` 触发 `0x249` 拨杆脉冲。
  它在指纹识别时写入 `CarParamsSP.flags` 的 `CH_TURN_SIGNAL` 和 Panda `safetyParam` 的 `CH_TURN_SIGNAL = 4096`，下次驾驶生效。
- 5 个门控开关（`TeslaLanePermissionCheck`、`TeslaLaneRequestCheck`、`TeslaLaneSideCheck`、`TeslaLaneFrontCheck`、
  `TeslaLaneTtcCheck`）保持原样。

## Panda

`tesla.h` 的 `0x249` 克隆检查原来要求 `tesla_has_vehicle_bus`，现在改为 `tesla_has_vehicle_bus || tesla_ch_turn_signal`。
其余检查全部保留：`controls_allowed`、300 ms 内的新鲜中性模板、只改方向/counter/checksum、counter 连续、方向只能是 2/6、
checksum、≥50 ms 间隔、每 10 s 最多 30 帧。所以没有 `0x3DF` 指纹（无 `HAS_VEHICLE_BUS`）的网关车，在用户显式开启后也能发 `0x249`。

## 转向意图与仲裁（未变）

先见到无方向意图才武装，再接受新的左/右边沿。意图超过 2 秒、错误长度的 `0x24A`、`TeslaChCan` 关闭、手动拨杆、相反方向灯、
双闪或退出横向控制时停止请求。必须有有效 CAN、原车中性拨杆模板（250 ms 内且在意图之后）和 UI_warning `0x311`（500 ms 内）。

只在 C3 enabled 且 latActive、没有踩踏板或手动转向时工作。脉冲最长 350 ms，发送间隔至少 50 ms，启动间隔至少 3 秒。
新鲜的 CH 左右请求优先于导航打灯；CH 无方向或超过 2 秒未更新时，导航请求可以接替。
`TeslaChTurnSignal` 关闭时，CH 意图仍会被跟踪：新鲜的反向 CH 请求仍会阻止导航往反方向打灯，但不会发送 `0x249`。
CH 请求受阻时不回退到导航来绕过限制，CH 请求会打断导航脉冲，来源切换保留冷却。

## CH 变道门控（未变）

`0x247.laneChangeState`：8 左、9 右、10 双侧可用；0、2、3、4 不阻止；其他新鲜值阻止。
`requestedBehaviorStatus` 20/21 为左/右慢车；`0x399` 11/12 侧方、13/14 前方、22/24 TTC。
缺失或过期数据放行，HUD 显示为已跳过（missing/stale）。

## 调试信息

`carStateSP.teslaLaneGate` 新增字段（只追加，旧字段编号不变）：`chEnabled`、`turnSignalEnabled`、`turnIntent`、
`turnIntentFresh`、`turnArmed`、`turnPending`、`rejectedFrames`。HUD 顶部两行：

```
CH CAN 0x24A=left (fresh) armed=no pending=left TX=on
0x247 lane=10 req=0 (fresh) 0x399 auto=0 (fresh) bad DLC=0
```

`bleTurnIntent`（Event 槽 138）和 `services.py` 里的同名服务保留，但已经没有发布者，只用于回放旧日志。
用新代码重跑旧 BLE 日志不会复现当时的 CH 行为，因为那些日志的 bus 1 上没有 CH 帧。

## 检查

```sh
pytest openpilot/sunnypilot/selfdrive/car/tesla/tests openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_permission.py \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_obstacles.py openpilot/sunnypilot/selfdrive/controls/lib/tests/test_nav_lane_change.py \
  openpilot/selfdrive/ui/tests/test_ch_gate_switches.py
pytest opendbc_repo/opendbc/safety/tests/test_tesla.py opendbc_repo/opendbc/car/tesla/tests/test_tesla.py
python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_can_e2e
```

E2E 使用隔离的 Params/IPC：序列化的 `can` 消息 → `can_capnp_to_list` → card 适配器 → 编译后的 Panda 安全库，不向真实 CAN 发包。
网关实际转发、车辆实际灯光和 Chassis 总线上是否也有 `0x249`/`0x311`/`0x3C2`/`0x3DF` 冲突，仍需在实车 bus 1 抓包确认。
