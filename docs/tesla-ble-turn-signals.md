# ESP32 CH CAN 转向意图

目标为 dev-sp-npu。ESP32 只上报 CH CAN；C3 经现有 Panda / VEHICLE bus 1 发送 SCCM 0x249 转向灯轻拨报文。不向 ESP32 下发 CAN，不改 ESP32 或 Panda 固件。

蓝牙设置中先连接一台 ESP32，再开启 `CH CAN turn signals`。仅有一台已连接设备时才能新选地址；开关显示已选地址。改动后重启生效，导航转向灯路径由 `NavLaneChange` 开关控制。接收端校验所选地址、Nordic UART 服务 6e400001-b5a3-f393-e0a9-e50e54dccaec 和通知特征 6e400003-b5a3-f393-e0a9-e50e54dccaec。Kimi 固件的通知特征不要求配对认证，不强制 BlueZ Paired=true。

通知长度为 16：ID uint32 little-endian、DLC、flags（bit0 扩展帧，bit1 RTR）、8 字节数据、2 字节保留零。仅标准数据帧 0x24A / DLC8 的 data[7]&3 产生意图：2 左、3 右、0/1 无。格式异常让接收进程退出并发布无效状态。该固件不带源时间戳或序号，receivedNanos 仅是 C3 收到通知的时间，不能证明 ESP32 上游数据年龄。

bleTurnIntent 使用 Event 槽 138、原 CustomReserved12 类型 ID；保持 bigModelReply 槽 137 和全部 NPU 字段不变。仅 card 负责 CAN 输出，接收进程只发布意图。

首次连接先等待无方向意图，再接受新的左/右边沿。通知超过 2 秒、断连、无效输入、源地址变化、手动拨杆、相反方向灯、双闪或退出横向控制时停止请求。无方向意图结束当前脉冲。必须有有效 CAN、原车中立拨杆模板（250ms 内且在意图之后）及 UI_warning（500ms 内）。模板 checksum 和原车字段均校验，发送仅更改方向、counter 和 checksum。

仅在 C3 enabled 且 latActive、没有踩踏板或手动转向时工作。脉冲最长 350ms，发送间隔至少 50ms，启动间隔至少 3 秒，匹配现有 Panda 每 10 秒最多 30 帧的限制。offroad 不运行接收进程，noOutput 仍禁止所有发送。新鲜、地址匹配且有效的 BLE 左右请求优先；BLE 无方向、失效或超过 2 秒未更新时，允许手机 NPU 导航模型请求接替。BLE 请求受阻时不回退导航绕过限制。BLE 请求打断导航脉冲；来源切换保留发送冷却，避免立即反向打灯。导航仍要求 `NavLaneChange` 开启、导航模型及导航激活、模型消息新鲜及原有车况限制；不改导航模型或 NPU 推理。自动亮灯后，沿用现有变道辅助模式：选择 `Nudgeless` 或延时模式允许免扭矩确认；`Nudge` 仍需驾驶员确认，`Off` 禁止变道辅助。必须收到车辆实际转向灯反馈，不能仅凭 BLE 意图跳过车道许可、横向控制、盲区、路沿与刹车限制。该路径不依赖 `NavLaneChange` 开关。

检查：

```sh
python -m unittest -q openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_intent openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_signals openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ble_turn_intentd openpilot.system.ui.tests.test_bluetooth_manager
python -m openpilot.sunnypilot.selfdrive.car.tesla.tests.ble_turn_signals_e2e
```

第二项使用隔离 Params/IPC 和编译的 Panda 安全库，覆盖 CH 通知解码、左右输出、断连撤销和控制权撤销，不向真实 CAN 发包。现场 BLE 通知、车辆实际灯光仍需分别验证。

盲区占用只阻止实际变道，不阻止提前打灯。Tesla 不再叠加固定变道车速门槛；其他车型保留原门槛。

接收消息重复携带同一个意图时间戳时，执行端保持当前状态，不续期、不撤销。时间倒退、来源不符或消息无效仍撤销请求；原有超时、手动接管和脉冲限制保持不变。该规则也适用于设备上 20 字节协议接收器为其他 CH CAN 帧重复发布转向摘要的情况。
