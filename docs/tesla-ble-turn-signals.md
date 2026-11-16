# ESP32 CH CAN 转向意图

目标为 dev-sp-npu。ESP32 只上报 CH CAN；C3 经现有 Panda / VEHICLE bus 1 发送 SCCM 0x249 转向灯轻拨报文。不向 ESP32 下发 CAN，不改 ESP32 或 Panda 固件。

蓝牙设置中先连接一台 ESP32，再开启 `CH CAN turn signals`。仅有一台已连接设备时才能新选地址；开关显示已选地址。改动后重启生效，导航转向灯路径由 `NavLaneChange` 开关控制。接收端校验所选地址、Nordic UART 服务 6e400001-b5a3-f393-e0a9-e50e54dccaec 和通知特征 6e400003-b5a3-f393-e0a9-e50e54dccaec。Kimi 固件的通知特征不要求配对认证，不强制 BlueZ Paired=true。

接收端按长度识别两种格式，均先校验 ID、DLC 和 flags：

- 16 字节旧格式：ID uint32 little-endian、DLC、flags、8 字节数据、2 字节零保留位。没有源时钟或 BOOT/BUS_OFF 记录。
- 20 字节新格式：前14字节相同；原保留位改为 recordType/status，追加源 millis uint32 little-endian。35da4c4c2 当时只接受新格式，现恢复旧格式兼容；旧格式非零保留位仍拒绝。

仅标准数据帧 0x24A / DLC8 的 data[7]&3 产生意图：2 左、3 右、0/1 无。格式异常让接收进程退出并发布无效状态。

16字节以及从连接开始始终不递增的20字节源时钟，使用本地接收时间；解码时旧格式 source_ms=None，发布 schema 的 sourceMillis=0。首次观察到源时钟前进后，按 uint32 相对进度处理回绕；映射偏移每次最多向本地时钟修正经过时间的2%，避免慢1%等漂移无限累积，同时保留突发传输延迟。已经运行的源时钟随后停顿，不退回本地到达时间，也不恢复旧帧的新鲜度；倒退仍报错，BOOT 重置映射。每条新通知的映射时间严格递增，同毫秒的新意图不被当成重复摘要；其他 CH 帧复用的意图时间戳仍不续期。

这是相对年龄估计，不是端到端时钟同步：无源时钟无法识别发送前积压；有源时钟也无法完全区分缓慢增长的传输延迟与时钟漂移。2%是补偿边界，不是对 ESP32 实际误差的测量。ESP32 未订阅时仍需清空转发队列，避免新连接重放旧意图。

bleTurnIntent 使用 Event 槽 138、原 CustomReserved12 类型 ID；保持 bigModelReply 槽 137 和全部 NPU 字段不变。仅 card 负责 CAN 输出，接收进程只发布意图。

首次连接先等待无方向意图，再接受新的左/右边沿。通知超过 2 秒、断连、无效输入、源地址变化、手动拨杆、相反方向灯、双闪或退出横向控制时停止请求。无方向意图结束当前脉冲。必须有有效 CAN、原车中立拨杆模板（250ms 内且在意图之后）及 UI_warning（500ms 内）。模板 checksum 和原车字段均校验，发送仅更改方向、counter 和 checksum。

仅在 C3 enabled 且 latActive、没有踩踏板或手动转向时工作。脉冲最长 350ms，发送间隔至少 50ms，启动间隔至少 3 秒，匹配现有 Panda 每 10 秒最多 30 帧的限制。已选设备时 offroad 也运行只读接收进程，实际发送仍受 C3 控制权约束，noOutput 仍禁止所有发送。新鲜、地址匹配且有效的 BLE 左右请求优先；BLE 无方向、失效或超过 2 秒未更新时，允许手机 NPU 导航模型请求接替。BLE 请求受阻时不回退导航绕过限制。BLE 请求打断导航脉冲；来源切换保留发送冷却，避免立即反向打灯。导航仍要求 `NavLaneChange` 开启、导航模型及导航激活、模型消息新鲜及原有车况限制；不改导航模型或 NPU 推理。自动亮灯后，沿用现有变道辅助模式：选择 `Nudgeless` 或延时模式允许免扭矩确认；`Nudge` 仍需驾驶员确认，`Off` 禁止变道辅助。必须收到车辆实际转向灯反馈，不能仅凭 BLE 意图跳过车道许可、横向控制、盲区、路沿与刹车限制。该路径不依赖 `NavLaneChange` 开关。

检查：

```sh
python -m unittest -q openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_intent openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_signals openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_intentd openpilot.system.ui.tests.test_bluetooth_manager
python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ble_turn_signals_e2e
```

第二项使用隔离 Params/IPC 和编译的 Panda 安全库，覆盖 CH 通知解码、左右输出、断连撤销和控制权撤销，不向真实 CAN 发包。现场 BLE 通知、车辆实际灯光仍需分别验证。

盲区占用只阻止实际变道，不阻止提前打灯。Tesla 不再叠加固定变道车速门槛；其他车型保留原门槛。


当前 Waveshare 转发 11 个 CH ID：0x247、0x24A、0x399、0x239、0x249、0x293、0x3F5、0x238、0x2F8、0x3FD、0x331。
`bleTurnIntent` 同时携带 chAddress/chData/chFlags/chReceivedNanos/sourceMillis，来源固定为所选 ESP32 的 CH；不发布到 Panda 的 can 通道。原有 direction/receivedNanos 只在 RX 0x24A 更新，其他原始帧不会刷新或撤销缓存的意图。TX 诊断记录忽略，BOOT/BUS_OFF 和断连立即发布无效状态。新原始字段只提供数据，不更改此前变道许可开关或 NPU 规划逻辑。

## CH 变道可用状态

仅按 `0x247.DAS_laneChangeState`（小端 bit 50–55）判定启动许可：8 左、9 右、10 双侧；0（功能禁用）、4（原车未激活）不阻止；其他新鲜值阻止。无数据、过期或来源不符时不阻止（只显示为已跳过）。状态及原始时间戳单独缓存在 `bleTurnIntent.laneChangeState/laneChangeReceivedNanos`，其他 CH 报文不会续期；超过 750ms、断连、BOOT/BUS_OFF 或来源不符即失效（失效后不阻止）。不接入 `0x39B`、线型和障碍原因。

重复转向摘要的相同时间戳不续期、不撤销请求；倒退时间戳、无效消息及错误来源仍撤销。实际变道继续保留 SP 原有盲区、路沿和驾驶员接管约束。原车许可只控制启动，变道开始后的复查只检查目标侧盲区。
