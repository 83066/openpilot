# Tesla CH CAN（Panda bus 1）转向意图与变道门控

目标分支 dev-sp-npu。外部 CAN 网关（SANPO SPINE V8）把 2024 HW4 Model Y 的原车 Chassis（CH）总线汇聚到 C3 Panda `bus 1`，
并用 `remap_id` 消除跨总线冲突（Vehicle 侧 1 字节 `0x24A` 改写为 `0x64A`，3 字节 `0x399` 改写为 `0x699`）。
`card` 里的 `TeslaCardAdapter.observe_can()` 直接读取这些帧。原 ESP32 BLE 接收进程 `ble_turn_intentd`、
`TeslaBleTurnSignalDevice` 参数和蓝牙页的 ESP32 选择项都已删除。

## 报文约定

只有 `src == 1` 且长度严格等于 8 的帧才是 CH 帧：

| ID | 频率 | 字段 |
| --- | --- | --- |
| `0x24A` | 10 Hz | `data[7] & 3`：2 左、3 右、0/1 无；只读诊断 `plannerState = (val >> 28) & 0xF`（5 等待侧方障碍、6 等待前方障碍），`offsetSide = (val >> 14) & 0x3`（0 无、1 右侧物体、2 左侧物体、3 两侧） |
| `0x247` | 10 Hz | `val = int.from_bytes(data, "little")`；`laneChangeState = (val >> 50) & 0x3F`，`requestedBehaviorStatus = (val >> 40) & 0x1F`；只读诊断 `alcInternalState = (val >> 12) & 0xF`，`behaviorReport = (val >> 16) & 0x7F` |
| `0x399` | ~3.6 Hz | `autoLaneChangeState = (val >> 46) & 0x1F` |
| `0x5D9` | ~5 Hz（5 个 mux 轮换，单个 mux 约 1 Hz） | `mux = val & 0xF`。mux 4：`leftLaneTargetDx = ((val >> 28) & 0xFFF) * 0.0625`，`rightLaneTargetDx = ((val >> 40) & 0xFFF) * 0.0625`（m，0 为 NO_TARGET）。mux 0：`carLogAlcAbortReason = (val >> 11) & 0xF`，`carLogAlcState = (val >> 15) & 0x7`（实车样本 `10 03 03 00 00 00 00 00` 为 6/0）。其他 mux 忽略 |
| `0x389` | ~2.5–3.6 Hz | 只读诊断。`ppOffsetDesiredM = (((val >> 40) & 0xFF) - 128) * 0.01`（原始值 128 为 0.00 m，无偏移） |

防误解析：

- bus 0 / 2 上的同 ID 帧完全忽略（bus 0 的 `0x399` 是 TrafficLight）。
- bus 1 上长度不是 8 的 `0x24A`：不解析、不续期，并解除武装，下一次请求必须先见到无方向。
- bus 1 上长度不是 8 的 `0x247` / `0x399` / `0x5D9` / `0x389`：不解析、不续期、也不撤销，已缓存状态按各自窗口自然过期。
  门控在缺数据时放行，所以撤销反而会放宽限制。长度错误的 `0x24A` 同样不会清掉已缓存的 `plannerState` / `offsetSide`。
- 8 字节 `0x5D9` 的 mux 1/2/3 等是合法帧：直接忽略，不计入 `rejectedFrames`，也不续期 mux 0 / mux 4。
- 每类错误长度帧都计入 `teslaLaneGate.rejectedFrames`，方便确认网关配置。
- card 的 `can` 列表不带 IDE 位，所以 Python 无法区分标准帧和数值相同的扩展帧，只能依赖 bus + 长度。

时间戳使用帧所属 `can` 消息的 `logMonoTime`（pandad 的 CLOCK_MONOTONIC，与 card 的 `time.monotonic_ns()` 同源）。
各类帧各自独立计时：`0x24A` 转向意图 2 s（`INTENT_FRESH_NS`）；`0x24A` 诊断、`0x247`、`0x399`、`0x389` 750 ms（`CH_FRESH_NS`）；
`0x5D9` mux 0 和 mux 4 各自 2.5 s（`CAR_LOG_FRESH_NS`，因为每个 mux 约 1 Hz）。`0x247` 的诊断字段 `alcInternalState` /
`behaviorReport` 没有单独的 fresh 标志，与 `laneStatus` / `requestStatus` 共用 `laneStatusFresh`。
其他 CAN 帧不会续期或撤销它们。同一 `can` 消息里的多帧共用时间戳，按顺序逐帧处理。

GPS HUD 从 bus 1 的 8 字节 `0x309` 读取经纬度和水平精度，从 `0x2F8` 读取地速、航向和 HDOP。
两个报文各自按 1.5 秒判断新鲜度。缺失、超时或无效数据显示为 `--`。这些字段用于 HUD 诊断。

## 设置

设置 → 转向 → 变道：

- `TeslaChCan`（CH CAN 报文（Bus 1），默认关）：读取上述报文，驱动变道门控和 CH 意图跟踪；同时在驾驶界面显示 CH CAN 调试信息，
  不需要开 Developer UI。运行中切换约 1 秒内生效；关闭时立即清空缓存的 CH 状态。
- `TeslaChTurnSignal`（CH CAN 转向灯，默认关，依赖 `TeslaChCan`）：允许 `0x24A` 触发 `0x249` 拨杆脉冲。
  它在指纹识别时写入 `CarParamsSP.flags` 的 `CH_TURN_SIGNAL` 和 Panda `safetyParam` 的 `CH_TURN_SIGNAL = 4096`，下次驾驶生效。
- 高级控制中的 `TeslaLaneNearSideCheck`（0x5D9 车头侧方目标检查）默认关闭，依赖 `TeslaChCan`。
  `TeslaLaneNearSideDistance` 是纵向距离阈值，可按 1 米步进在 1–8 米间设置，默认 3 米。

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

## CH 变道门控

`0x247.laneChangeState` 放行值（`ch_lane_gate.py` 的 `SIDES`）：左侧 8（左侧可用）/ 10（双侧可用）/ 27（正在向左变道），
右侧 9（右侧可用）/ 10 / 28（正在向右变道）；0、2、3、4 不阻止；其他新鲜值阻止该侧（`TeslaLanePermissionCheck`）。

| 报文 | 左 | 右 | 开关 | 含义 |
| --- | --- | --- | --- | --- |
| `0x247.requestedBehaviorStatus` | 20 | 21 | `TeslaLaneRequestCheck` | 目标车道慢车 |
| `0x247.requestedBehaviorStatus` | 7 / 8 / 10 | 12 / 13 / 15 | `TeslaLaneSideCheck` | 超声波 / 盲区摄像头 / 两者受阻 |
| `0x399.autoLaneChangeState` | 11 / 15 | 12 / 16 | `TeslaLaneSideCheck` | 等待侧方障碍 / 因侧方障碍中止 |
| `0x399.autoLaneChangeState` | 13 | 14 | `TeslaLaneFrontCheck` | 等待前方障碍 |
| `0x399.autoLaneChangeState` | 22 / 23 | 24 / 25 | `TeslaLaneTtcCheck` | TTC / TTC 加超声波受限 |

`requestedBehaviorStatus` 9/14（盲区摄像头无效）和 11/16（车道线类型）**不**当作侧方障碍，不阻止，
避免把摄像头失效或车道线类型误判成“旁边有车”。上表除慢车 20/21 外都计入 `laneChange*Obstacle` 和路口转弯阻止
`laneTurn*Blocked`；慢车 20/21 只计入 `laneChange*Obstacle`。关闭对应开关后，原因显示为已跳过。
缺失或过期数据放行，HUD 显示为已跳过（missing/stale）。

开启车头侧方目标检查后，同侧连续两帧 `0x5D9 mux4` 在 1.5 秒内均报告 `0 < Dx ≤ 所设阈值`，会暂缓该侧变道起步及导航变道拨杆请求。
最近一次确认后最多保持 1.5 秒，避免单帧目标丢失立刻解除。调整阈值后会清空已确认的状态。该检查只参与变道起步，路口转弯和变道中的障碍复检沿用现有判定。
HUD 会按侧显示 `0x5D9 车头侧方有近距离目标`，并注明已阻止或已跳过。Dx 是从前保险杠量起的纵向距离。

`0x24A` 规划字段、`0x5D9 mux0`、`0x389` 以及 `0x247` 的 `alcInternalState` / `behaviorReport` 继续作为诊断信息显示。

## 调试信息

`carStateSP.teslaLaneGate` 新增字段（只追加，旧字段编号不变）：`chEnabled`、`turnSignalEnabled`、`turnIntent`、
`turnIntentFresh`、`turnArmed`、`turnPending`、`rejectedFrames`（@8–@14），以及只读诊断（@15–@27）：
`plannerState`、`offsetSide`、`visualDebugFresh`、`alcInternalState`、`behaviorReport`、`leftLaneTargetDx`、`rightLaneTargetDx`、
`carLogMux4Fresh`、`carLogAlcState`、`carLogAlcAbortReason`、`carLogMux0Fresh`、`ppOffsetDesiredM`、`status2Fresh`。
`nearSideTargetLeft`（@28）和 `nearSideTargetRight`（@29）记录门控使用的同侧近目标确认状态。
过期值保留可读，旁边的 fresh 标志说明是否新鲜；从未收到 `0x389` 时 `ppOffsetDesiredM` 为 0。HUD 顶部四行：

```
CH CAN 0x24A=left (fresh) armed=no pending=left TX=on
0x247 lane=10 req=0 (fresh) 0x399 auto=0 (fresh) bad DLC=0
0x5D9 L=1.2m R=-- m0=6/0 0x24A plan=0 off=0 0x247 alc=6 rep=8 0x389 off=+0.00m
CH GPS 0x309=-- 0x2F8=--
```

第三行每组按各自的 fresh 标志显示，不新鲜时为 `--`：
`0x5D9` `L`/`R` 用 `carLogMux4Fresh`（为 0 即 NO_TARGET 时也显示 `--`），`m0` 用 `carLogMux0Fresh`，
`0x24A` `plan`/`off` 用 `visualDebugFresh`，`0x389` `off` 用 `status2Fresh`。这四个标志是 @15–@27 新增字段，
回放旧日志时默认为 false，所以显示 `--`。`0x247` `alc`/`rep` 用 `laneStatusFresh`：`0x247` 缺失或过期时显示 `--`；
但旧日志（Phase 1 之前，schema 里没有 @18/@19）只要 `laneStatusFresh` 为 true，就会显示默认值 `0`，不是 `--`。

## 离线侧车对齐

```sh
tools/tesla_ch_side_audit.py <rlog> [--threshold 8] [--csv out.csv]
tools/tesla_ch_side_audit.py --self-test
```

按时间输出 bus 1 的 `0x5D9`（mux 4 L/R Dx、mux 0 alc/abort）、`0x247`、`0x24A`、`0x399`、`0x389`、`0x3E9`、`0x5E9`（m329/m271/m272），
bus 0/2 的 AP-PARTY `0x39B`，以及 `carState`（vEgo、转向灯、盲区、cruise）。它标出场景 1：新鲜的同侧 `0 < Dx <= threshold`
（mux 4 在 2.5 s 内），且至少一个新鲜（750 ms 内）有效的盲区来源（`0x399`、`0x39B`、`carState`）报告同侧无车、
没有新鲜来源报警的时间窗，并给出该窗口到同侧 `0x399` / `0x39B` `blindSpotRear` 首次变为 1/2 的提前量。
盲区电平与 `opendbc/car/tesla/carstate.py` 一致：1/2 报警，0 无车，3（SNA）无效，既不算无车也不算报警。
没有盲区数据或只有过期/SNA 数据时不开窗口。mux 4 或盲区证据过期时，窗口在确切过期时刻结束，之后的新帧开新窗口。
同一 `can` 消息里的帧先全部应用，再判定窗口。
`0x3E9` / `0x5E9` 布局取自 talas9/tesla-can-signal-db 的 Model Y 2026.26.6.5（提交 4850104d）VEH/CH DBC，未在本车逐位核验。

`bleTurnIntent`（Event 槽 138）和 `services.py` 里的同名服务保留，但已经没有发布者，只用于回放旧日志。
用新代码重跑旧 BLE 日志不会复现当时的 CH 行为，因为那些日志的 bus 1 上没有 CH 帧。

### 11 月 27 日 C3XL 日志回放

以 `c109a8056` 为基线，将 73 个完整 rlog 分片的原始 CH 帧和记录中的变道状态对齐。
关闭试验开关时，106,134 个回放检查点的门控判定与基线一致。按 3 米开启后有 2 个近目标确认窗口，
均未与同侧变道请求重叠。日志中有 13 次已开始的变道和 6 次导航变道请求，新增拦截为 0。
样本缺少侧视画面和同侧近目标下的实车变道请求，无法测量该场景的误拦率。

## 检查

```sh
pytest openpilot/sunnypilot/selfdrive/car/tesla/tests openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_permission.py \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_obstacles.py openpilot/sunnypilot/selfdrive/controls/lib/tests/test_nav_lane_change.py \
  openpilot/selfdrive/ui/tests/test_ch_gate_switches.py
pytest opendbc_repo/opendbc/safety/tests/test_tesla.py opendbc_repo/opendbc/car/tesla/tests/test_tesla.py
python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_can_e2e
python tools/tesla_ch_side_audit.py --self-test
```

E2E 使用隔离的 Params/IPC：序列化的 `can` 消息 → `can_capnp_to_list` → card 适配器 → 编译后的 Panda 安全库，不向真实 CAN 发包。
网关实际转发、车辆实际灯光和 Chassis 总线上是否也有 `0x249`/`0x311`/`0x3C2`/`0x3DF` 冲突，仍需在实车 bus 1 抓包确认。
