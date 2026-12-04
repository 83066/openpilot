# Tesla CH CAN（ESP32 蓝牙）转向意图与变道门控

目标分支 dev-sp-npu。2024 HW4 Model Y 原车 Chassis（CH）总线上的报文由一块 ESP32 通过 BLE 转给 C3，不再用外部 CAN 网关
（SANPO SPINE V8，STM32）汇聚到 Panda `bus 1`。Panda `bus 1` 只剩 Vehicle 总线，网关的 `remap_id` 不再需要。
Vehicle 总线自带的 1 字节 `0x24A`、3 字节 `0x399` 会原样出现在 `bus 1` 上，card 不把 `bus 1` 上原 ID 的帧当作 CH 帧；
`bus 1` 上只有 ESP32 有线转发的重映射 ID `0x560–0x568` 是 CH 帧（见「有线链路」）。

## 蓝牙链路

- 设置 → 蓝牙：先连上一台 ESP32，再打开「CH CAN Bluetooth device」，把地址写入 `TeslaChBleDevice`（字符串，默认空）。下次驾驶生效。
  只接受已连接且暴露 Nordic UART 服务的设备；旧版本存下的手机/耳机等地址，在 BlueZ 完成该设备服务发现（`ServicesResolved`）后仍不含该服务时，打开蓝牙页会清除。
- `ch_can_bled`（manager 进程，非 PC、Tesla、onroad、`TeslaChCan` 开且 `TeslaChBleDevice` 非空时运行；蓝牙未开、找不到 ESP32、
  BlueZ 返回错误或断连时在进程内按 1→30 s 指数退避重连，收到过帧后退避复位，每次断开都发一条 invalid 让 card 解除 0x24A 意图）订阅 Nordic UART
  服务 `6e400001-b5a3-f393-e0a9-e50e54dccaec` 的通知特征 `6e400003-…`，每条通知一帧：ID uint32 LE、DLC、flags（bit 0 扩展帧、
  bit 1 RTR）、8 字节数据，之后是 2 个零字节（16 字节旧格式）或 recordType、status、源 millis uint32 LE（20 字节）。
  recordType 0 接收帧、1 TX 诊断（忽略）、2 BOOT、3 BUS_OFF。格式错误的单条通知直接丢弃。
- 只转发 flags 为 0 的标准数据帧，且 ID 属于 `ch_frames.CH_ADDRESSES`：`0x24A`、`0x238`、`0x247`、`0x399`、`0x5D9`（全部 mux）、
  `0x389`、`0x309`、`0x2F8`、`0x239`。ESP32 端用这 9 个 ID 过滤即可，不需要 DBC，解码全部在 card。
- 每帧发一条 `bleTurnIntent`（Event 槽 138，字段 `chAddress` / `chData` / `chFlags` / `chReceivedNanos` / `sourceMillis` /
  `sourceAddress`）。`chReceivedNanos` 是 `CLOCK_BOOTTIME`，与 pandad 的 `can` 同一时钟：有递增的源 millis 时按源时钟映射，
  映射偏移每次最多向本地时钟修正经过时间的 2%，否则用本地到达时间；同一连接内严格递增。
- BOOT / BUS_OFF 和断连（进程退出前）各发一条 `valid=False` 的 `bleTurnIntent`。card 把它当成一帧错误长度的 `0x24A`：解除武装、
  计入 `rejectedFrames`，其他缓存按各自窗口自然过期。
- card 每个循环 drain `bleTurnIntent`（不合并），在 `TeslaCardAdapter.observe_can` 里以伪总线 `CH_BLE_SOURCE = 64` 排在本批 `can` 帧之后处理；
  这些帧不进入 CANParser。

## 有线链路（Panda bus 1 重映射，优先于蓝牙）

ESP32 也可以把同样 9 个 CH 帧转发到 Vehicle 总线（C3 Panda `bus 1`），换成空闲 ID，8 字节原始负载（含校验和）不改：

| bus 1 ID | 原 CH ID | 报文 |
| --- | --- | --- |
| `0x560` | `0x238` | `UI_driverAssistMapData` |
| `0x561` | `0x239` | `DAS_lanes` |
| `0x562` | `0x247` | `DAS_autopilotDebug` |
| `0x563` | `0x24A` | `DAS_visualDebug` |
| `0x564` | `0x2F8` | `UI_gpsVehicleSpeed` |
| `0x565` | `0x309` | `UI_locationStatus` |
| `0x566` | `0x389` | `DAS_status2` |
| `0x567` | `0x399` | `DAS_statusCH` |
| `0x568` | `0x5D9` | `DAS_carLog` |

- 映射在 `ch_frames.CH_BUS1_REMAP`。card 先还原原 CH ID，再走与蓝牙相同的解码、`0x238` / `0x399` 校验和（按原 ID 计算）、
  `0x399` 滚动计数器和 `0x24A` 意图逻辑；时间戳就是 pandad `can` 的 `logMonoTime`。ESP32 不能按新 ID 重算校验和。
- 长度不是 8 的 `0x560–0x568` 与错误长度的蓝牙 CH 帧相同：计入 `rejectedFrames`，`0x563` 解除武装。
- `bus 1` 上原 ID 的 `0x24A` / `0x399` / `0x238` / `0x309` 等仍完全忽略。
- 有线优先：最近 2 s 内（`CH_WIRED_PRIORITY_NS`，can 时钟）收到过 8 字节有线 CH 帧时，蓝牙 CH 帧和蓝牙 invalid（BOOT / BUS_OFF /
  断连）全部忽略，迟到的蓝牙 `0x399` / `0x24A` 不会打乱滚动计数器或解除有线意图。同一循环里 `can` 先于 `bleTurnIntent` 处理，
  所以同批次也生效。有线超过 2 s 没帧（长于 `0x399` 的 1 s 新鲜期，计数器会重新同步）后蓝牙自动接管。关闭 `TeslaChCan` 清除有线状态。
- 只用有线时可以清空 `TeslaChBleDevice`，`ch_can_bled` 就不会运行。

## 帧表与入口层（`ch_frames.py`）

- `ch_frames.MESSAGES` 是唯一的报文表：每个 CH ID（`0x5D9` 按 mux 分条）和原生 bus 2 的 `0x39B` 各一条，写明名义周期、新鲜窗口
  （`fresh_ns`，各处的 `*_FRESH_NS` 常量都由它派生）和信号 `(lsb 起始位, 位宽, scale, offset, signed)`，约定同下文
  `val = int.from_bytes(data, "little")`。所有解码都走表里的 `decode()`；gate、card、`turn_signals.decode_intent` 里没有手写的移位/掩码。
  信号名用 Tesla DBC 名（如 `DAS_blindSpotRearLeft`），DBC 没有的用下文字段名。
- `ch_frames.ChFrameIntake` 是唯一的入口：蓝牙（`ch_can_bled` 与 `phonelinkd` 都是 `bleTurnIntent`）、有线 bus 1 重映射、原生 bus 2 `0x39B`
  都调用 `feed(stamp_ns, address, data, source, now_ns)`。它负责还原重映射 ID、8 字节规则与 `rejectedFrames`、有线优先
  （`CH_WIRED_PRIORITY_NS`，含屏蔽蓝牙 invalid）、每个 ID（`0x5D9` 每个 mux）“不接受更旧时间戳”、`0x238` / `0x399` / `0x39B` 校验和和
  `0x399` 滚动计数器；通过的帧以解码后的 `ChFrame` 交给 `TeslaChLaneGate.accept()`，`0x24A` 方向交给 `turn_signals.ch`。gate 不再认识传输层。
- 校验：`python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_signal_table_check` 用 opendbc 的 DBC 解析器逐信号比对起始位、位宽、
  factor、offset、符号，并用随机帧交叉解码。已知偏差：`0x2F8` 的 `UI_gpsNmeaMIA` 表里读 2 位（`(motion >> 53) & 3`），DBC 只有 1 位。

## 报文约定

只有经蓝牙（`CH_BLE_SOURCE`）或有线 `bus 1` 重映射 ID 到达、且长度严格等于 8 的帧才是 CH 帧：

| ID | 频率 | 字段 |
| --- | --- | --- |
| `0x24A` | 10 Hz | `data[7] & 3`：2 左、3 右、1 车道内（唯一有效的无方向）、0 无效/不可用；只读诊断 `plannerState = (val >> 28) & 0xF`（5 等待侧方障碍、6 等待前方障碍），`offsetSide = (val >> 14) & 0x3`（0 无、1 右侧物体、2 左侧物体、3 两侧） |
| `0x247` | 10 Hz | `val = int.from_bytes(data, "little")`；`laneChangeState = (val >> 50) & 0x3F`，`requestedBehaviorStatus = (val >> 40) & 0x1F`；只读诊断 `alcInternalState = (val >> 12) & 0xF`，`behaviorReport = (val >> 16) & 0x7F` |
| `0x399` | ~3.6 Hz | `autoLaneChangeState = (val >> 46) & 0x1F` |
| `0x5D9` | ~5 Hz（5 个 mux 轮换，单个 mux 约 1 Hz） | `mux = val & 0xF`。mux 4：`leftLaneTargetDx = ((val >> 28) & 0xFFF) * 0.0625`，`rightLaneTargetDx = ((val >> 40) & 0xFFF) * 0.0625`（m，0 为 NO_TARGET）。mux 0：`carLogAlcAbortReason = (val >> 11) & 0xF`，`carLogAlcState = (val >> 15) & 0x7`（实车样本 `10 03 03 00 00 00 00 00` 为 6/0）。其他 mux 忽略 |
| `0x389` | ~2.5–3.6 Hz | 只读诊断。`ppOffsetDesiredM = (((val >> 40) & 0xFF) - 128) * 0.01`（原始值 128 为 0.00 m，无偏移） |
| `0x239` | 10 Hz | DAS_lanes：`leftLaneExists = val & 1`，`rightLaneExists = (val >> 1) & 1`，`virtualLaneWidth = 2.0 + 0.3125 * ((val >> 4) & 0xF)` m，`virtualLaneViewRange = (val >> 8) & 0xFF` m（0 时宽度无效），`virtualLaneC0 = 0.035 * ((val >> 16) & 0xFF) - 3.5` m，`left/rightLineUsage = (val >> 48/50) & 3`，`left/rightFork = (val >> 52/54) & 3`（2 = 已选择分叉）。750 ms 新鲜（`lanesFresh`），首次收到前全为 0 |
| `0x5D9` mux 4 车道内目标 | ~1 Hz | `leadTargetDx = ((val >> 4) & 0xFFF) * 0.0625`，`secondLeadTargetDx = ((val >> 16) & 0xFFF) * 0.0625`（m，0 为 NO_TARGET），`leadTargetVxRel = ((val >> 52) & 0x3FF) * 0.1 - 51.1` m/s；原始 Dx 或 VxRel 为 0 时 `leadTargetVxRelValid = False`。与侧向目标共用 `carLogMux4Fresh`（2.5 s） |
| `0x309` / `0x2F8` | — | CH GPS 位置 / 运动，见下文「CH GPS 转发到 xlink」 |

防误解析：

- Panda bus 0 / 1 / 2 上的同 ID 帧完全忽略（bus 0 的 `0x399` 是 TrafficLight，bus 1 的 `0x24A` / `0x399` 是 Vehicle 总线报文）；
  bus 1 只读 `0x560–0x568`。
- 长度不是 8 的 CH `0x24A`：不解析、不续期，并解除武装，下一次请求必须先见到无方向。
- 长度不是 8 的 CH `0x247` / `0x399` / `0x5D9` / `0x389`：不解析、不续期、也不撤销，已缓存状态按各自窗口自然过期。
  门控在缺数据时放行，所以撤销反而会放宽限制。长度错误的 `0x24A` 同样不会清掉已缓存的 `plannerState` / `offsetSide`。
- 8 字节 `0x5D9` 的 mux 1/2/3 等是合法帧：直接忽略，不计入 `rejectedFrames`，也不续期 mux 0 / mux 4。
- 每类错误长度帧和蓝牙链路复位都计入 `teslaLaneGate.rejectedFrames`，方便确认 ESP32 配置。
- 扩展帧和 RTR 帧在 `ch_can_bled` 就被丢弃。

CH 时间戳使用 `bleTurnIntent.chReceivedNanos`（`CLOCK_BOOTTIME`，与 pandad `can` 的 `logMonoTime` 同源）。休眠期间它继续计时，
`CLOCK_MONOTONIC` 不计时，所以休眠后它会领先 SubMaster 的 `time.monotonic_ns()`。CH 帧的年龄因此用同一时钟的 `can_now_ns()` 计算。
card 发出的 `sendcan` 也用 `CLOCK_BOOTTIME` 打 `logMonoTime`：pandad 丢弃 `nanos_since_boot() - logMonoTime ≥ 1 s` 的 `sendcan`，
用 `CLOCK_MONOTONIC` 打戳会在任何 ≥ 1 s 的休眠之后丢掉全部 `sendcan`。

`0x399` 带校验和 `data[6] >> 4` 的 4 位滚动计数器。新鲜期内只接受模 16 的前进步长 1–7（正常 +1、`15 → 0` 回绕、链路最多漏 6 帧）；
步长 0 是重复帧，8–15 是迟到的旧帧（例如 4 → 5 → 4 的步长是 15），都计入 `rejectedFrames`，不会续期也不会清掉障碍否决。
过期后任何校验正确的帧都重新同步计数器。
各类帧各自独立计时：`0x24A` 转向意图 2 s（`INTENT_FRESH_NS`）；`0x24A` 诊断、`0x247`、`0x399`、`0x389` 750 ms（`CH_FRESH_NS`）；
`0x5D9` mux 0 和 mux 4 各自 2.5 s（`CAR_LOG_FRESH_NS`，因为每个 mux 约 1 Hz）。`0x247` 的诊断字段 `alcInternalState` /
`behaviorReport` 没有单独的 fresh 标志，与 `laneStatus` / `requestStatus` 共用 `laneStatusFresh`。
其他 CAN 帧不会续期或撤销它们。同一 `can` 消息里的多帧共用时间戳，按顺序逐帧处理。

GPS HUD 从蓝牙 CH 的 8 字节 `0x309` 读取经纬度和水平精度，从 `0x2F8` 读取地速、航向和 HDOP。
两个报文各自按 1.5 秒判断新鲜度。缺失、超时或无效数据显示为「等待报文」。这些字段用于 HUD 诊断。

## 设置

设置 → 转向 → 变道：

- `TeslaChCan`（CH CAN 报文（蓝牙），默认关）：读取上述报文，驱动变道门控和 CH 意图跟踪；同时在驾驶界面显示 CH CAN 调试信息，
  不需要开 Developer UI。运行中切换约 1 秒内生效；关闭时立即清空缓存的 CH 状态。
- `TeslaChTurnSignal`（CH CAN 转向灯，默认关，依赖 `TeslaChCan`）：允许 `0x24A` 触发 `0x249` 拨杆脉冲。
  它在指纹识别时写入 `CarParamsSP.flags` 的 `CH_TURN_SIGNAL` 和 Panda `safetyParam` 的 `CH_TURN_SIGNAL = 4096`，下次驾驶生效。
- `TeslaAutoOvertake`（CH CAN 自动超车（试用），默认关，依赖 `TeslaChCan` 和 `TeslaChTurnSignal`）：见「自动超车」。
- `TeslaAutoOvertakeMinSpeedKph`（自动超车最低车速，INT，默认 20 km/h，范围 20–100 km/h，步进 5）：仅在自动超车开启时可调。
  卡线程在下一次 CAN / 控制 / 发布入口应用参数快照，不与 params 线程竞争。只有本次驾驶的 `CarParamsSP` 带 `CH_TURN_SIGNAL` 时才真正启用。
- `TeslaChLongSafety`（0x5D9 纵向辅助安全（试用），默认关，依赖 `TeslaChCan`，位于 Tesla 车辆 → 纵向）：见「0x5D9 纵向辅助安全」：把 0x5D9 前车作为 MPC 前车。
- `XlinkCompanionToken`（字符串，默认空）：xlink 伴随服务的可选 token，见「CH GPS 转发到 xlink」。环境变量 `XLINK_COMPANION_TOKEN` 优先。
- 高级控制中的 `TeslaLaneNearSideCheck`（0x5D9 车头侧方目标检查）默认开启（只收紧变道），依赖 `TeslaChCan`。
  `TeslaLaneNearSideDistance` 是纵向距离阈值，可按 1 米步进在 1–8 米间设置，默认 3 米。

## Panda

`tesla.h` 的 `0x249` 克隆检查原来要求 `tesla_has_vehicle_bus`，现在改为 `tesla_has_vehicle_bus || tesla_ch_turn_signal`。
其余检查全部保留：`controls_allowed`、300 ms 内的新鲜中性模板、只改方向/counter/checksum、counter 连续、方向只能是 2/6、
checksum、≥50 ms 间隔、每 10 s 最多 30 帧。所以没有 `0x3DF` 指纹（无 `HAS_VEHICLE_BUS`）的车，在用户显式开启后也能发 `0x249`。

## 转向意图与仲裁（未变）

先见到有效的无方向意图（原始值 1）才武装，再接受新的左/右边沿；原始值 0（无效）不武装并解除武装。等待新的 `0x249`
模板期间方向反转会取消待发请求，必须重新见到无方向。意图超过 2 秒、错误长度的 `0x24A`、`TeslaChCan` 关闭、手动拨杆、相反方向灯、
双闪或退出横向控制时停止请求。左/右意图必须以 10 Hz 连续保持至少 600 ms（相邻两帧间隔不超过 350 ms，否则重新计时）才确认，
之后才可能发出 `0x249` 脉冲。CH 帧时间戳是 `CLOCK_BOOTTIME`，休眠后会领先 `CLOCK_MONOTONIC`，所以 CH 新鲜度用
`can_now_ns()` 计时；`modelDataV2SP` / `navStateSP` 新鲜度实车用 SubMaster 的 `recv_time`（单调时钟），回放（`REPLAY`）时用
`logMonoTime`，与回放的 CAN 日志时间同源。必须有有效 CAN、原车中性拨杆模板（250 ms 内且在意图之后）和 UI_warning `0x311`（500 ms 内）。

只在 C3 enabled 且 latActive、没有踩踏板或手动转向时工作。脉冲最长 350 ms，发送间隔至少 50 ms，启动间隔至少 3 秒。
新鲜的 CH 左右请求优先于导航打灯；CH 无方向或超过 2 秒未更新时，导航请求可以接替。
`TeslaChTurnSignal` 关闭时，CH 意图仍会被跟踪：新鲜的反向 CH 请求仍会阻止导航往反方向打灯，但不会发送 `0x249`。
CH 请求受阻时不回退到导航来绕过限制，CH 请求会打断导航脉冲，来源切换保留冷却。

## CH 变道门控

`0x247.laneChangeState` 放行值（`ch_lane_gate.py` 的 `SIDES`）：左侧 8（左侧可用）/ 10（双侧可用）/ 27（正在向左变道），
右侧 9（右侧可用）/ 10 / 28（正在向右变道）。以下新鲜状态会阻止该侧（`TeslaLanePermissionCheck`）：物理阻挡 14（盲区有车）、
左 29 / 右 30（该侧受阻）和 36（盲区限制，同时计入障碍和路口转弯阻挡），以及单侧许可/线型限制：左侧 9（仅右可用）、右侧 8（仅左可用）
与双侧 16（车道线类型限制，不计入障碍或路口转弯阻挡）。其他值（道路不适合、分叉、超声波、模式无效、未知等）只作为已跳过显示，从不阻止。
`0x399` 除下表障碍值外，6（仅左可用）/ 7（仅右可用）/ 21（实线）/ 26（左线型）/ 27（右线型）同样按侧阻止变道许可。

| 报文 | 左 | 右 | 开关 | 含义 |
| --- | --- | --- | --- | --- |
| `0x247.requestedBehaviorStatus` | 20 | 21 | `TeslaLaneRequestCheck` | 目标车道慢车 |
| `0x247.requestedBehaviorStatus` | 7 / 8 / 10 | 12 / 13 / 15 | `TeslaLaneSideCheck` | 超声波 / 盲区摄像头 / 两者受阻 |
| `0x399.autoLaneChangeState` | 11 / 15 | 12 / 16 | `TeslaLaneSideCheck` | 等待侧方障碍 / 因侧方障碍中止 |
| `0x399.autoLaneChangeState` | 13 | 14 | `TeslaLaneFrontCheck` | 等待前方障碍 |
| `0x399.autoLaneChangeState` | 22 / 23 | 24 / 25 | `TeslaLaneTtcCheck` | TTC / TTC 加超声波受限 |

`requestedBehaviorStatus` 9/14（盲区摄像头无效）和 11/16（车道线类型）**不**当作侧方障碍，不阻止，
避免把摄像头失效或车道线类型误判成“旁边有车”。上表除慢车 20/21 外都计入 `laneChange*Obstacle` 和路口转弯阻止
`laneTurn*Blocked`；慢车 20/21 只在变道起步时通过 `laneChange*Allowed` 阻止，不计入 `laneChange*Obstacle`，
因此不会触发变道中的障碍复检、手机大模型否决或路口转弯阻止。关闭对应开关后，原因显示为已跳过。
变道中的障碍复检和同侧手机大模型否决只在开启“变道中障碍复查”且 `laneChangeStarting` 的前 1.0 秒（`LANE_CHANGE_RECHECK_TIME_MAX`）内生效；
过了 1.0 秒不可逆点后就完成变道、不再中止（即使速度降入路口转弯速段也不打断或切回本地模型），对侧障碍仍会否决手机大模型。变道结束时该侧仍有上述物理障碍，视为障碍中止，不发送自动关闭转向灯的拨杆。
缺失或过期数据放行，HUD 显示为已跳过（missing/stale）。

开启车头侧方目标检查后，同侧连续两帧 `0x5D9 mux4` 在 1.5 秒内均报告 `0 < Dx ≤ 所设阈值`，会暂缓该侧变道起步及导航变道拨杆请求。
最近一次确认后最多保持 1.5 秒，避免单帧目标丢失立刻解除。调整阈值后会清空已确认的状态。该检查只参与变道起步，路口转弯和变道中的障碍复检沿用现有判定。
HUD 会按侧显示 `0x5D9 车头侧方有近距离目标`，并注明已阻止或已跳过。Dx 是从前保险杠量起的纵向距离。

`0x24A` 规划字段、`0x5D9 mux0`、`0x389` 以及 `0x247` 的 `alcInternalState` / `behaviorReport` 继续作为诊断信息显示。

## 每侧一个裁决（`ch_lane_gate.side_verdict` / `is_allowed`）

`side_verdict(gate, side)` 是唯一的构建器，从同一份门控状态算出每侧一个 `Verdict`；`is_allowed(action, verdict)` 是唯一的策略表。
`carStateSP` 与卡片线程（`TeslaChLaneGate.snapshot()`，另带 CarState 盲区等级）都用它；跨进程消费者读发布字段
`sideLevelLeft/Right`（UInt8）和 `recentlyObstructedLeft/Right`（Bool），旧字段含义不变。

等级（越小越严）：`OBSTACLE 0` 物理障碍（盲区、侧方/前方障碍、TTC、近侧目标、`0x247` 14/29/30/36）；`FORBIDDEN 1` 其他阻挡码
（线型、无车道、方向性/NO_LANES、慢目标）；`UNKNOWN 2` 无阻挡码但 CH 关闭或 `0x247`/`0x399` 都过期；`OPEN 3` 无阻挡码、CH 新鲜、未被肯定确认；
`CONFIRMED 4` 肯定确认（0x239 车道存在、有新鲜 0x247/0x399 明确允许或 0x239 几何代位）。`recentlyObstructed`：混合 4 侧目标 ≤ 12 m
（或其消失 / 跳远 > 15 m）后 3.5 s，任一盲区警告解除后 1.5 s；由卡片线程每周期更新一次。

| 动作 | 允许条件 |
|---|---|
| `DRIVER_LANE_CHANGE` / `NAV_LANE_CHANGE` / `CH_0X24A` | 等级 ≥ `UNKNOWN`（即 `laneChange*Allowed`） |
| `ABORT` | 等级不是 `OBSTACLE`（即不是 `laneChange*Obstacle`；近侧目标计入） |
| `JUNCTION_TURN` | 物理障碍里除近侧目标外没有（近侧目标不计入） |
| `MANUAL_TURN` | `JUNCTION_TURN` 且导航规则（脉冲须同向转弯，脉冲期间过期样本保留其转弯；手动转弯时 CH 变道码（无车道、实线、线型、慢车）从不否决，只在有效导航的下一个转弯在 80 m（`TURN_DISTANCE_M`）内且方向相反时拒绝）= 发布的 `laneTurn*Blocked` 取反 |
| `ROUTE_ADVICE` | `CONFIRMED`、盲区肯定无车、无近侧目标（即使近侧检查开关关闭也计入） |
| `AUTO_OVERTAKE` | 无硬否决（无车道 / 实线 / 盲区过期 / 占用 / 未确认，与 `TeslaLanePermissionCheck` 无关）、等级 ≥ `UNKNOWN`、盲区 1.5 s 锁存已过；近侧锁存 3.5 s 由规划器按 `recent_near` 单独给出「目标车道有车」 |
| `OVERTAKE_PULSE` | 同 `AUTO_OVERTAKE`，不含锁存 |
| `CONFIRMED_OPEN` | 等级 = `CONFIRMED`（仅界面车道可变道提示；不解除模型道路边缘阻挡） |

CarState 自己的 `leftBlindspot/rightBlindspot` 通过 `Verdict.with_blindspot()` 并入同一裁决。

## 导航机动：一个读取器（`nav_maneuver.read_maneuver`）

所有进程（card、plannerd、modeld、UI）都通过 `controls/lib/nav_maneuver.py` 读 `navStateSP` 的机动，不再各自手写判断。
一个有效规则：`phoneLocationOk`、`routeOk`、`hasNavState`、非 `rerouting`、`navState.onRoute`、`ageMs < 2000`，再加调用方给的接收新鲜度（`NavManeuver.valid`）。
`NavManeuver.stale`：除 `ageMs < 2000` 外其余规则都成立（`navStateSP` 仍在发，电话端机动已过期）；`route_lane_policy` 据此推算锁存，
`MANUAL_TURN` 只在自己的导航转向灯脉冲期间据此保留同向转弯，手动转弯时过期样本仍算无导航。
`ageMs` 未知（0xFFFF）或饱和（0xFFFE）= 机动无效（沿用 `map_controller`）。
`distance_m` 已扣除电话端延迟：`max(0, distanceToManeuverM - v_ego * ageMs / 1000)`，未知为 `None`；`reported_m` 为原值。
`MANUAL_TURN` 的反向转弯否决、路线建议 / 导航转向灯的 80 m（`TURN_DISTANCE_M`）、路线车道策略区、UI 徽章都用补偿后的距离。
`NavManeuver.junction_m = routeRemainingM - distanceToManeuverM`（路口之后剩余的路线长度）：同一路口在重新规划前保持不变，
导航转向灯（`TurnSignal`）和路线建议锁存（`RouteAdviceLatch`）以 ±20 m 判断是否同一路口；任一距离无效时为 `None`，回退到推算距离。
只读限速的消费者（`speed_limit_resolver`、UI 徽章的限速）不需要机动，保持自己较宽松的规则。
`DistanceLatch` 也放在该模块（`route_lane_policy` 重新导出）。

## 调试信息

`carStateSP.teslaLaneGate` 新增字段（只追加，旧字段编号不变）：`chEnabled`、`turnSignalEnabled`、`turnIntent`、
`turnIntentFresh`、`turnArmed`、`turnPending`、`rejectedFrames`（@8–@14），以及只读诊断（@15–@27）：
`plannerState`、`offsetSide`、`visualDebugFresh`、`alcInternalState`、`behaviorReport`、`leftLaneTargetDx`、`rightLaneTargetDx`、
`carLogMux4Fresh`、`carLogAlcState`、`carLogAlcAbortReason`、`carLogMux0Fresh`、`ppOffsetDesiredM`、`status2Fresh`。
`nearSideTargetLeft`（@28）和 `nearSideTargetRight`（@29）记录门控使用的同侧近目标确认状态。
驾驶 HUD 在画面左侧显示精简的报文含义，例如：

```
0x24A: 请求向左变道
0x247: 只允许左侧变道
0x399: 等待右前方障碍通过
0x5D9: 左 1.2 m · 已阻止
CH GPS: 等待报文
```

路径偏移非零时显示 `0x389`。`0x5D9` 行在 mux 4 新鲜且有前车时先列出前车，例如 `0x5D9: 前车 16.5 m +2.3 m/s / 左 8.0 m`
（VxRel 无效时不显示速度）。`lanesFresh` 时在 GPS 行之前加一行 `0x239: 左 有车道 / 右 无车道 · 车道宽 3.6 m`
（`virtualLaneViewRange` 为 0 时不显示宽度）。GPS 行始终最后，盲区警告始终第一行，截断时只丢诊断。
现有调试字段可从日志读取。

`teslaLaneGate` @38–@56 追加 `0x239`（`lanesFresh` … `rightFork`）、`0x5D9 mux 4` 车道内目标（`leadTargetDx`、`secondLeadTargetDx`、
`leadTargetVxRel`、`leadTargetVxRelValid`）、`gpsPositionAgeMs` / `gpsMotionAgeMs` 和自动超车状态（`autoOvertakeState`、
`autoOvertakeDirection`（0 无、1 左、2 右）、`autoOvertakeReason`）。

## 车道线着色（需求 2，`0x239`）

`openpilot/selfdrive/ui/sunnypilot/onroad/ch_lane_overlay.py` 的 `lane_line_styles()` 给模型的 4 条车道线（0 左外、1 左本车道、
2 右本车道、3 右外）一个 mici 风格的宽度和颜色。只有 Tesla、`carStateSP` 新鲜（`all_checks` 且本次驾驶收到）、`chEnabled` 和
`lanesFresh` 都满足时才生效，否则返回 None，`ModelRenderer` 的宽度 `0.025 * prob` 和白色 `alpha = clip(prob, 0, 0.7)` 完全不变。

- 宽度（每单位概率的半宽，m）：本车道线 0.08，外侧线 0.05。
- 本车道线：该侧「可变道」时绿色 `(0, 255, 64)`，否则灰色 `(150, 150, 150)`。可变道要求 `0x239` 报告该侧车道存在、
  新鲜 `0x247` 或 `0x399` **明确许可**该侧（`0x247` 左 8/10/27、右 9/10/28，或 `0x399` 左 6/8/9、右 7/8/10）且两边均无线型/单侧限制
  （`0x247` 8/9/14/16/29/30/36、`requestStatus` 左 11 / 右 16、`0x399` 6/7/21/26/27）、`carStateSP.laneChange{Left,Right}Allowed` 放行且盲区无车；
  实线限制、AP 未激活或许可未知一律显示灰色。模型道路边缘检测（RELC）的阻挡始终有效，CH 许可不会解除它（模型优先）。
- 外侧线：`0x239` 报告该侧车道存在时浅灰 `(200, 200, 200)`，否则暗灰 `(110, 110, 110)`。
- 透明度 `clip(prob, 0, 0.75)`。样式每个 SubMaster 帧只算一次。

上游 `openpilot/selfdrive/ui/onroad/model_renderer.py` 只改两处调用：`self._lane_line_width(i, prob)` 和 `self._lane_line_color(i, prob)`，
实现在 `ModelRendererSP`。

## 三车道 / 0x5D9 目标卡片（需求 5）

`ChLaneOverlayRenderer` 在画面右上方（约 `y = 28%` 高度，宽 `min(380, 19%)`，高 `min(330, 40%)`）画一个半透明卡片，
避开左上设定速度、顶部中间车速、左侧 CH 调试框和底部 Developer UI。`TeslaChCan` 开且 `0x239` 或 `0x5D9 mux 4` 新鲜时显示：

- 左 / 本车道 / 右三列。`0x239` 报告存在的侧车道着色，不存在的画斜线。本车道底部是自车方块，内有车道宽度。
- 本车道两侧分隔线：可变道绿色，否则灰色（与车道线同一判定）。
- 本车道前车方块按 80 m 量程定位，显示 Dx 和相对速度：Dx < 15 m 或接近且 TTC < 4 s 红色，接近（VxRel < -0.3）琥珀色，远离绿色，
  VxRel 无效白色。第二前车画成空心 `2nd` 方块，始终叠在前车后面且不重叠，超出卡片时隐藏。
- 侧车道目标方块：近侧确认（`nearSideTarget*`）或该侧盲区有车时红色，Dx < 25 m 琥珀色，否则青色。该侧盲区有车时在自车旁画红色竖条。
- `autoOvertakeState != 0` 时底部药丸显示 `超车：评估中` / `向左超车` / `向右超车` / `超车：受阻` / `超车：冷却中`。
- `0x5D9` 过期时目标不再画（不会停在旧位置）。

## 0x5D9 纵向辅助安全（`TeslaChLongSafety`）

`openpilot/sunnypilot/selfdrive/controls/lib/tesla_ch_lead.py` 的 `TeslaChLead` 只在视觉大模型和雷达漏检或明显高估慢车/静止车距离时，
把 1 Hz 的 `0x5D9 mux 4` 本车道前车（`leadTargetDx` / `leadTargetVxRel`）作为前车交给 MPC；它本身不限速、不给减速度，
跟车、停车、加加速度和释放都由 MPC 按驾驶风格完成。不替代大模型和雷达前车识别，也不替代原车 AEB。参数每约 1 s 刷新，
需 `TeslaChLongSafety` 与 `TeslaChCan` 同时开启。

- 接入点：`LongitudinalPlannerSP.effective_radar_state()`（钩子，实体在 `TeslaChLead.effective_radar_state()`）每周期在任何后端之前算一次。CH 前车未激活，或雷达 `leadOne` 存在且
  `dRel ≤ CH dRel + 12 m` 时原样返回 `sm['radarState']`；否则返回一份副本：`leadOne` 换成 CH 前车（`modelProb 0`，走 MPC 的纯雷达
  路径，不与 `modelV2.leadsV3` 融合，也不触发 FCW，FCW 需要 `modelProb > 0.9`），原 `leadOne` 比原 `leadTwo` 近（或 `leadTwo` 不存在）时
  移到 `leadTwo`。Official（两处 `mpc.update`、`hasLead`）、legacy/Experimental 与 TN-NoDEC（`mpc.update`、`hasLead`、`accel_controller`）都读它。
- 距离与速度：前车速度在该帧第一次出现时固定（帧时刻的 `vEgo`（最近 3 s 自车速度记录）`+ vxRel`，< 0.5 m/s 视为静止 0）；`dRel` 从帧时刻按自车速度推算到当前。
- 视觉确认（D2）与权限上限（D1）：保持中雷达/视觉 `leadOne` 与 CH `dRel` 相差 `≤ max(12 m, 20%·dRel)` 连续 2 个周期即视为视觉确认，直到释放。
  未确认时交给 MPC 的距离不小于 `authority_distance()`：在这个距离上，恒定 `-A_CH(v)` 刹停（8.3/13.9/25/33.3 m/s 对应 1.0/1.2/1.5/1.8 m/s²）
  在 MPC 预测各节点上与 MPC 自己的目标车距平均误差为零（按规划器 MPC 的实时调参、驾驶风格、TN-NoDEC 高速舒适减速度计算），
  因此三种规划器的减速度都不超过 `A_CH(v) + 0.25 m/s²`；确认后直接用真实 `dRel`，恢复 MPC 全部制动权限。决策和回放始终用真实 `dRel`。
- 输入与时间戳：`carStateSP.teslaLaneGate` 的 `chEnabled`、`carLogMux4Fresh`、`carLogMux4MonoTime`（`CLOCK_BOOTTIME`）、`leadTargetDx`、
  `leadTargetVxRel(Valid)`、`autoOvertakeState`；以 `sm.logMonoTime['carState']` 计算帧龄（进入 ≤ 1.2 s、保持 ≤ 2.2 s），实车与回放一致。
- 进入：`vEgo ≥ 3 m/s`、接近速度 `≥ 0.5 m/s`、`max(45 m, 1.2 s·vEgo) ≤ Dx_now ≤ min(200 m, max(100 m, 7 s·vEgo))`（进入窗口随车速放大：
  90 km/h 175 m、100 km/h 194 m、120 km/h 200 m，任何 1 Hz 帧相位都能提前两帧确认）、前车速度比设定速度低 1 m/s 以上、危险判定（`ttc ≤ 7 s` 或
  `Dx_now ≤ max(18 m, 1.8 s·vEgo)`）且 `ttc ≥ 3 s`（80 km/h 在 40 m、TTC 1.8 s 不进入，避免 -3.5 m/s² 急刹）。距离和 TTC 都按帧龄补偿到当前：
  `Dx_now = max(0, Dx − 接近速度·帧龄)`、`ttc = Dx_now / max(接近速度, 0.5 m/s)`，旧帧不能凭过期距离通过近距下限。还需两帧不同 `0x5D9 mux 4`（间隔 `0.2–2.0 s` 且第 2 帧距离与帧间相对速度积分一致，容差 `max(8 m, 6·dt m)`）确认、
  `radarState` 有效且未看到这辆车（雷达 `leadOne.dRel ≤ Dx_now + 12 m` 即视为看到）、视觉没有否定它（D3：雷达 `leadOne.dRel > Dx_now + max(12 m, 20%·Dx_now)`
  说明车道在 CH 距离处是空的）、目标不是对向来车（D5：帧时刻 `vEgo + vxRel < -3.5 m/s` 的帧既不进入也不更新前车）、
  模型规划没有从侧面绕开它（同样按 `Dx_now`）。无单帧快通道：近距突现或邻车道轻微压线瞬态交给视觉大模型和原车 AEB，不触发 `0x5D9` 急刹。
  45 m（`D_VS`）、3.5 m/s（`V_ONC`）与一致性容差的实车统计见 `tesla_ch_lead.py` 注释（56 段 rlog，含 12 月 4 日 `0000003b--ee18795a08`、`0000003c--c7671c043b`）。
- 让行：油门、override、退出、转向灯、变道、自动超车、`|curvature| > 0.005`、帧过期、目标消失、
  目标远离（`vxRel > 0.5 m/s` 且低于 3 m/s 或在危险车距外；在车距内继续跟随，由 MPC 拉开距离，避免锯齿）、`Dx > max(进入窗口上限, 1.2·进入距离)`。
- 保持中的新帧：与已保持目标运动学不一致（容差同进入确认）的新 `0x5D9` 帧按丢帧处理，CH 前车继续按已保持帧推算；距已保持帧
  超过 2.2 s 仍不一致则释放（`jump`），连续两帧都比推算位置更远则立即释放（`jump_far`，D6），真实新目标须重新满足全部进入条件（近距切入交给雷达/视觉）。
  保持中 `effective_radar_state()` 每周期把更近的雷达前车交给 MPC，雷达闪现不会让已确认的 CH 前车丢失。
- 未确认的 CH 前车（D3/D4）：`dRel < 45 m` 时释放（`unconfirmed_close`，近距交给视觉），雷达/视觉 `leadOne` 超出上述容差时释放（`vision_contradicts`）。
- 例外：跟停在已视觉确认的静止 CH 前车后（已静止或低于 3 m/s）时，0x5D9 丢失、不一致帧（原地采用，释放会让车起步）、转向灯、弯道、变道和超车状态都不释放，只有驾驶员或目标本身结束；
  从这种停车中踩油门离开后 10 s 内不再进入。此时交通灯绿灯起步被 `FinalPlanArbitrator.start_veto`（= `TeslaChLead.start_veto`）否决。未确认的 CH 前车既不跟停也不否决起步（D4）。
- 已知限制：DEC 模式选择和 E2E 前车提示仍读真实 `radarState`；停车距离按 MPC 的正常停车距离，不再有额外 8 m 余量；`0x5D9` 只有 1 Hz，
  帧间前车急刹会让推算距离偏乐观约 `0.5·a` m，高速对静止目标只能起降速兜底作用（120 km/h 最早约 4–5 s TTC 确认，MPC 最大 -3.5 m/s² 不一定能停住；
  视觉确认前只有 `A_CH(v)` 的预减速，视觉晚看到时停车更依赖视觉本身）；
  跟停后 `0x5D9` 丢失时即使视觉已看到前车也保持 CH 停车，直到驾驶员踩油门（停住为安全侧）；前车变道后露出的更远静止车
  最多晚约 2 s 接管（先按旧目标推算，再走进入条件）。

验证：`python -m openpilot.sunnypilot.selfdrive.controls.tests.tesla_ch_lead_e2e`（闭环，真实 Official / Experimental / TN-NoDEC 规划器，离线）。

## 自动超车（需求 5，`TeslaAutoOvertake`）

`openpilot/sunnypilot/selfdrive/controls/lib/tesla_ch_overtake.py` 的 `TeslaAutoOvertake` 只决定何时、往哪边超车；
`TurnSignalArbiter` 拥有 `0x249`：封闭道路/高速或 `0x238` 缺失/未匹配时走 `0x24A` > 导航；确认普通道路（`0x238` 1.5 s 内新鲜且非受控通行）且开启自动超车时屏蔽 `0x24A`、由导航 > 自动超车控制。条件满足并持续达到**与相对接近速度负相关的动态确认时间（0.6–1.5 s）**（同一方向，评估间隔不超过 250 ms；仅 `0x239` 视距短时抖动允许 400 ms 暂停不复位，安全否决单帧立即清零）才发一次拨杆脉冲：

- 开关开、`chEnabled`、C3 enabled 且 latActive、`canValid`，没有转向/油门/刹车、没有转向灯，`modelV2.meta.laneChangeState == off`。
- 新鲜（1.5 s 内）、校验通过的 0x238 表示道路匹配且非受控通行，`vEgo ≥ TeslaAutoOvertakeMinSpeedKph`（默认 20 km/h，评估中带 3 km/h 滞回）且 `0 < vCruise ≤ V_CRUISE_MAX`（无需先被迫减速到低于巡航 2.5 m/s 才开始评估）。
- 慢前车：`0x5D9 mux 4` 新鲜，`0 < leadTargetDx ≤ 65 m`，VxRel 必须有效且 `≤ +1.5 m/s`（不超远离或速度未知的车），`v_lead = vEgo + VxRel > 0`，`vCruise - v_lead` 达到与前车车速负相关的激进门槛（激活 1.2–2.0 m/s，评估中带 0.4 m/s 滞回）。
- 曲率 `|modelV2.action.desiredCurvature| < 0.0035`；没有导航变道请求 / 导航打灯 / 导航占用转向灯，没有新鲜的 `0x24A` 左右意图或待发请求。
- 输入都是有限值，`modelV2` 有效且 200 ms 内新鲜，曲率有限。
- 交通控制（Layer A）：Tesla 交通控制观测 `available` 且类型为停车标志/红绿灯/让行/人行横道/行人过街/全向停车（2、3、4、5、9、14）、
  距离在 `0–200 m`（过滤 254/255 哨兵）内有效，任意类型（含红/黄灯）在 `max(100 m, 5 s × vEgo)` 内否决（原因 11）并锁存距离（100 km/h 约 139 m）；减速使范围缩小时，同一停止线的重复观测不会清除锁存；
  信号短时消失或无效时按 `vEgo` 推算剩余距离继续否决，直到驶过路口 30 m 或锁存超过 30 s。更远的新鲜有效控制会清除锁存。
- 前车停车（Layer B）：`modelV2.action.shouldStop` 否决（原因 11）；新鲜 `radarState.leadOne` 与 `0x5D9` 前车距离差 ≤ 5 m 时，
  雷达前车速度（`vLeadK`，缺失时 `vLead` 或 `vEgo + vRel`）< 1 m/s 否决（原因 12），避免 1 Hz `0x5D9` 滞后时超已停的车。
  雷达前车按自身加速度预测 3 s 后车速 `vLeadK + aLeadK·3`，与巡航速度之差低于门槛时视为不再是慢车（原因 3）；不使用本车加速度，本车刹车不会被误判为前车拉开。
- 导航路口保护（`route_lane_policy.py` 的 `RouteLanePolicy`，只用 `navStateSP`，不改手机大模型 `navLaneChange`）：路口型机动
  距离 ≤ `min(300, max(150, 10·vEgo)) m` 时两侧都禁止（原因 13）；左转/右转类机动在 ≤ 300 m 的接近段禁止转弯反方向一侧
  （该侧本可用时原因 13），并且前车（`0x5D9` 或雷达）< 11 km/h 或雷达 `aLeadK < -1 m/s²` 时两侧都禁止（原因 12）。导航短时过期或
  重新规划时按 `vEgo` 推算最多 15 s，驶过路口 30 m 清除；直行/继续/无效机动立即清除。直行开阔道路（无红绿灯、无导航转弯）不因前车慢于
  11 km/h 被一律禁止。
- 新鲜的 `0x247` 或 `0x399` 至少有一个（两者都过期时无法判断实线和 CH 阻挡，不超车）。
- 目标车道（两侧都有可比较的目标距离时选择较远侧，其余同等条件优先左侧）：`lanesFresh` 且 `virtualLaneViewRange` 达到车速自适应门槛（进入 `clip(int(vEgo * 1.1), 15, 22) m`，评估中带 4 m 滞回）；`0x239` 报告该侧车道存在、该侧线使用状态是
  1（AVAILABLE）或 2（FUSED，不接受 0 REJECTED_UNAVAILABLE 和 3 BLACKLISTED）且分叉不是 2；该侧盲区必须**明确无车**：新鲜 `0x399`
  的原始 `blindSpotRear{Left,Right}`（位 4–5 / 6–7）为 0，且 CarState 的盲区等级不是 1/2、`*Blindspot` 为 False。原始值 3（SNA）
  不算无车；CarState 的等级把 3 折算成 0，所以它只能否决、不能证明无车；
  该侧裁决允许 `AUTO_OVERTAKE`（显式 CH 阻挡、近侧目标、实线与无车道硬否决，见「CH 变道门控」的裁决表）；不是实线或双侧不可变道（新鲜 `0x247` `laneStatus` 为 3 或 16，或请求状态左 11 / 右 16，
  新鲜 `0x399` 为 1、21 或左 26 / 右 27）；该侧 `0x5D9` 目标 Dx 为 0，或按侧车相对速度预测超车完成时（`t_surpass`）仍在 `max(前车 Dx + 12, 30) m` 之外（侧车速度未知时按当前 Dx 判断；< 20 m 一律视为占用；1 Hz 原始速度估计需连续两次都判占用才否决；单次判占用时确认计时照常累计，但暂不触发，等下一次估计：判不占用立即触发，最多等 1.5 s，超时视为占用）。

触发后进入 10 s 冷却：前 5 s 显示「向左/右超车」，之后显示「冷却中」。拨杆脉冲复用 `StalkFrames`：需要新鲜 `0x249` 模板和 `0x311`、
两侧灯状态为 0，并与 `0x24A`/导航共用 3 s 启动间隔和导航点按间隔；脉冲最长 350 ms，每个新 counter 一帧。驾驶员操作、退出横向、
相反方向灯、`0x311` 双闪或对侧、`0x311` 过期、导航请求或 `0x24A` 意图都会立即中止。每一帧发送前都重新检查：开关仍开、
enabled 且 latActive、`canValid`、无驾驶员操作、无相反方向灯、同侧盲区无车、该侧裁决仍允许 `OVERTAKE_PULSE`；校验失败的 `0x249`
（驾驶员拨动了拨杆）或显示对侧/双闪的 `0x311` 一到达就取消脉冲。中止的脉冲不再显示「向左/右超车」，冷却仍然生效。
Panda 安全规则与 `0x24A` 脉冲完全相同。导航路口打灯在起步和脉冲期间也要求无转向/油门/刹车操作，驾驶员一操作就中止。
拨杆脉冲只是打灯；之后的变道由 sunnypilot 的变道逻辑按现有设置完成。

状态码（`autoOvertakeState`）：0 关、1 评估中、2 向左超车、3 向右超车、4 受阻、5 冷却。原因码（`autoOvertakeReason`）：0 无、1 未启用、
2 车速、3 无慢前车、4 无超车道、5 车道受阻、6 目标车道有车、7 弯道、8 导航/0x24A 冲突、9 冷却、10 就绪、
11 交通控制、12 前车停车/路口前慢车、13 导航路口。
无慢前车或车速不够时状态为 0，HUD 不显示药丸。

## CH GPS 转发到 xlink（需求 3）

card 把 `0x309` / `0x2F8` 解码进 `teslaLaneGate`，并附带真实样本年龄 `gpsPositionAgeMs` / `gpsMotionAgeMs`（0 = 从未收到）、
每接受一帧 8 字节 `0x309` 加一的 `gpsPositionSeq`（静止时坐标完全相同也加一）和该帧的 `can` `logMonoTime` `gpsPositionMonoTime`
（`CLOCK_BOOTTIME` ns）。`openpilot/sunnypilot/system/ch_gps_xlink.py` 的 `ChGpsBridge` 把 100 Hz 的 `carStateSP` 变成离散定位：
`gpsPositionSeq` 变化时 `seq` 加一；`fix_age_ms` 在 `CLOCK_BOOTTIME` 上从 `0x309` 到达 CAN 的时刻算起，`carStateSP` 在队列里耽搁的时间也计入。
`valid=False` 的 `carStateSP` 不会被当成定位。`0x2F8` 无效或超过 1.5 s 时 `bearing_deg`、`speed_mps`、`speed_kph`、`hdop` 为 `null`。
`phonelinkd`（HTTP 端口 8088，监听 `0.0.0.0`）提供：

- `GET /gps`：一次 JSON，`schema: "ch-gps-v1"`，字段 `device`、`peer_match`（本机与请求方是否有 bigmodeld 7070 连接）、`seq`、`valid`、
  `position_valid`、`motion_valid`、`lat`、`lon`、`alt`（0）、`acc_m`、`bearing_deg`、`speed_mps`、`speed_kph`、`hdop`、`fix_age_ms`、
  `motion_age_ms`、`sat_used`（0）、`source: "tesla_ch_can"`。`valid` 要求位置有效、年龄 ≤ 1500 ms、`|lat| ≤ 85`、`0 < acc_m ≤ 30`。
- `GET /gps/stream`：SSE（`text/event-stream`），连接时先发当前定位，之后每个新 `0x309` 一条 `event: gps` / `data: <同上 JSON>`，
  空闲时发 `: keepalive` 注释，phonelinkd 退出时结束。
- 授权：`/gps` 和 `/gps/stream` 只回应 bigmodeld 已建立 7070 连接的对端、`BigmodelServerHost` 配置的 IP 或本机回环地址；
  其他请求方得到 `403 {"error": "unauthorized_peer"}`，不泄露坐标。SSE 每次唤醒（每个定位前、至少每秒一次）都重新检查授权，
  失去授权立即关闭连接。
- `ws://<phone>:7071/v1`：`XlinkCompanionGpsPusher`（标准库 RFC 6455 客户端）主动连接手机上 xlink 的 C3CompanionServer。
  手机地址取 bigmodeld 已建立的 7070 连接对端，否则取 `BigmodelServerHost`。有 token 时先发
  `{"type": "hello", "proto": 1, "device": <hostname>, "token": <token>}`，之后每个新定位发
  `{"type": "gps", "seq", "valid", "lat", "lon", "alt", "acc_m", "bearing_deg", "speed_mps", "fix_age_ms", "motion_valid", "sat_used": 0, "source": "tesla_ch_can"}`，
  此处 `valid` 要求年龄 ≤ 500 ms。端口不可达时按 1 s → 15 s 指数退避。握手校验 `HTTP/1.1 101`、`Upgrade: websocket`、
  `Connection: upgrade` 和 `Sec-WebSocket-Accept`；读帧有总时限，单帧最大 64 KiB，服务端帧不得带掩码；回应 ping，收到 close 后回送并断开。
  畸形或超大帧直接关闭连接。phonelinkd 退出时停止推送并关闭 HTTP 服务，SSE 和推送线程立即结束。

原有 `/` 和 `/telemetry` 不变。

## 离线侧车对齐

```sh
tools/tesla_ch_side_audit.py <rlog> [--threshold 8] [--csv out.csv]
tools/tesla_ch_side_audit.py --self-test
```

按时间输出 CH（`bleTurnIntent`、有线 bus 1 `0x560–0x568` 还原为原 ID，旧网关日志为 bus 1 原 ID）的 `0x5D9`（mux 4 L/R Dx、mux 0 alc/abort）、`0x247`、`0x24A`、`0x399`、`0x389`、`0x3E9`、`0x5E9`（m329/m271/m272），
bus 0/2 的 AP-PARTY `0x39B`，以及 `carState`（vEgo、转向灯、盲区、cruise）。它标出场景 1：新鲜的同侧 `0 < Dx <= threshold`
（mux 4 在 2.5 s 内），且至少一个新鲜（750 ms 内）的原始 CAN 盲区来源（`0x399` / `0x39B` 电平 0）报告同侧无车、
没有新鲜来源（`0x399`、`0x39B`、有效的 `carState`）报警的时间窗。`carState` 只作报警证据：Tesla CarState 把 SNA 3 折叠为
False，所以它的 False 不算无车，`valid=False` 的 `carState` 整条忽略；并给出该窗口到同侧 `0x399` / `0x39B` `blindSpotRear` 首次变为 1/2 的提前量。
盲区电平与 `opendbc/car/tesla/carstate.py` 一致：1/2 报警，0 无车，3（SNA）无效，既不算无车也不算报警。
没有盲区数据或只有过期/SNA 数据时不开窗口。mux 4 或盲区证据过期时，窗口在确切过期时刻结束，之后的新帧开新窗口。
同一 `can` 消息里的帧先全部应用，再判定窗口。
`0x3E9` / `0x5E9` 布局取自 talas9/tesla-can-signal-db 的 Model Y 2026.26.6.5（提交 4850104d）VEH/CH DBC，未在本车逐位核验。

`process_replay` 的 card 配置不发布 `bleTurnIntent`，所以回放不复现 CH 行为。网关时期日志的 CH 帧在 bus 1 上，
新代码不再读取；11 月 26 日以前的 ESP32 日志 `chReceivedNanos` 是 `CLOCK_MONOTONIC`，休眠后与 `can` 时钟不一致。

### 11 月 27 日 C3XL 日志回放

以 `c109a8056` 为基线，将 73 个完整 rlog 分片的原始 CH 帧和记录中的变道状态对齐。
关闭试验开关时，106,134 个回放检查点的门控判定与基线一致。按 3 米开启后有 2 个近目标确认窗口，
均未与同侧变道请求重叠。日志中有 13 次已开始的变道和 6 次导航变道请求，新增拦截为 0。
样本缺少侧视画面和同侧近目标下的实车变道请求，无法测量该场景的误拦率。

## 检查

```sh
pytest openpilot/sunnypilot/selfdrive/car/tesla/tests openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_permission.py \
  openpilot/sunnypilot/selfdrive/controls/lib/tests/test_lane_change_obstacles.py openpilot/sunnypilot/selfdrive/controls/lib/tests/test_nav_lane_change.py \
  openpilot/selfdrive/ui/tests/test_ch_gate_switches.py openpilot/selfdrive/ui/tests/test_ch_lane_overlay.py \
  openpilot/sunnypilot/system/tests openpilot/system/tests/test_phonelinkd.py
pytest opendbc_repo/opendbc/safety/tests/test_tesla.py opendbc_repo/opendbc/car/tesla/tests/test_tesla.py
python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ch_can_e2e            # 含自动超车 → Panda
python -m openpilot.sunnypilot.system.tests.ch_gps_xlink_e2e
xvfb-run -s "-screen 0 2160x1080x24" python -m openpilot.selfdrive.ui.tests.ch_lane_overlay_e2e out.png
python tools/tesla_ch_side_audit.py --self-test
```

`ch_lane_overlay_e2e` 在 Xvfb 下用 raylib 实际绘制卡片并检查分隔线像素颜色。

E2E 使用隔离的 Params/IPC：序列化的 `can` 消息 → `can_capnp_to_list` → card 适配器 → 编译后的 Panda 安全库，不向真实 CAN 发包。
ESP32 实际转发的 ID / 频率 / 丢包、蓝牙延迟和车辆实际灯光仍需实车确认。拆掉网关后 Vehicle 总线必须直接接到 Panda bus 1，否则 `0x249` 模板和发送都会中断。

## TurnSignalArbiter 灯归属状态机

`TurnSignalArbiter.lamp` 是唯一的灯归属状态（owner × phase × dir）。只有 `_start_pulse / _end_pulse / _track_lamp / _arm_cancel / _clear_cancel / _driver_takes / _release_nav / _end_owner` 改 owner/phase；"能否启动 / 取消 / 重试 / 抢占"都从该状态推出。

| owner | 来源 | PULSE | WAIT_LIT | LIT | CANCELLING |
|---|---|---|---|---|---|
| NONE / DRIVER | 无 / 物理拨杆 | - (IDLE) | - | - | 仅当灭灯取消（lane_change / obstacle_abort）时 |
| CH | 0x24A 克隆（脉冲由 TeslaChTurnSignals 计时，起于 WAIT_LIT） | - | 起灯后 | 灯亮 | 完成变道取消 |
| NAV_LC / NAV_TURN / ADVICE / NAV_SIDE | 导航变道 / 路口转弯 / 路线建议 / 导航提前变道 | 发 0x249 起始脉冲 | 脉冲结束、灯未亮 | 灯已亮（lease 续期、可 stop 取消） | lane_change / obstacle_abort / stop 取消 |
| OVERTAKE | 自动超车 | 发 0x249 起始脉冲 | 同上 | 同上 | lane_change / obstacle_abort |

转移：任一起始源 -> PULSE（清取消，抢占当前 owner）；脉冲结束 / 释放 -> WAIT_LIT 或 LIT；灯亮 -> LIT；灯灭 / 对侧亮 / 2 s 未亮 -> NONE（nav lease 或 stop 资格仍在时延后）；完成变道、障碍撤销、停车 -> CANCELLING，取消结束 -> 回到原 phase；物理拨杆 -> DRIVER。PULSE 期间到来的取消请求被丢弃（起始脉冲占用拨杆）。
