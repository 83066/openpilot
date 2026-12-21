# C4 Companion (iOS)

Native SwiftUI companion app for comma four (c4) on `opc4`.

## v1.0.2 · 未签名发布版

[下载未签名 IPA](releases/C4Companion-v1.0.2.ipa)。安装前需自行签名。建议将 C4 一键安装库更新至 `3f7fd8d` 或更新版本，以支持停车唤醒和配对弹窗。旧版 1.0.0 客户端不支持新配对流程。

1. 保持停车、结束行程、关闭点火，确认 C4 显示停车主页。手机连接可信的 C4 热点。局域网 HTTP 未加密。
2. 打开「连接」，确认 C4 地址，点击「让 C4 显示配对码」。按手机提示的剩余时间输入 C4 弹窗上的六位 PIN。配对码有效期为 90 秒，重复请求不会延长有效期。地址更换后可能需要重新配对。
3. 「行驶同步」默认关闭，对所有已配对客户端生效。关闭时服务拒绝行驶中的状态请求，手机收到锁定响应后停止轮询。停车后点击「停车后重新连接」。打开时仅允许读取仪表盘状态与 GPU 诊断。无论开关状态如何，管理操作、配对、录像访问都需要停车。点火信号仍有效或状态数据过期时也会锁定。
4. 「解除全部设备配对」同时关闭行驶同步。配对 cookie 有效期 30 天，服务端最多保存 8 个设备令牌摘要。只在可信局域网使用。
5. 手机进入后台会暂停刷新和下载。录像导出要求相机分段连续，按 20 fps、完整中间段 60 秒校验，缺段或长度不足时拒绝导出。列表缓存 15 秒。

GPU 页面显示最近 30 分钟的进程内采样历史和日志事件计数。端口错误为硬件报告的原始值，可能复位。超时、加载失败和回退来自 logMessage，未覆盖所有内核事件。推理耗时来自 drivingModelData，包含模型执行时间，并非独立 GPU 内核计时。显存分配器报告可能只反映保留量。SMU 实测超过 15 秒、推理超过 2 秒或 C4 风扇超过 5 秒会标记缺失。故障触发后约 30 秒写入 /data/c4_companion/incidents，保留最近 20 份事件和遥测快照，不包含录像。服务重启会清空内存历史与未完成的故障窗口。

在仓库根目录运行 python3 -m unittest openpilot.sunnypilot.c4_companion.test_companion。测试使用模拟车辆依赖，不代表实车联调。

## Releases
- **v1.0.2** · [下载 IPA](releases/C4Companion-v1.0.2.ipa) · 配对期间暂停后台轮询，防止重复点击，显示配对码剩余时间和错误原因。
- **v1.0.1** · [下载 IPA](releases/C4Companion-v1.0.1.ipa) · 支持停车配对和行驶同步。
- **v1.0.0**: [`releases/C4Companion-v1.0.0.ipa`](releases/C4Companion-v1.0.0.ipa) (unsigned `arm64` Release, iOS 16.0+, Bundle ID `com.opc4.companion`)

## Features (v1.0.0)
- **Bonjour Auto-Discovery**: Automatically finds c4 (`_c4companion._tcp`) on LAN or connects directly via c4 hotspot (`192.168.43.1:8088`).
- **Live Telemetry Dashboard**: CPU/GPU temps, Chestnut GPU full telemetry (VRAM used/total, usage %, fan RPM, clock MHz, power W, ms/frame), C4 fan RPM, P4 radar distances & battery preheat control, default-OFF log upload toggle.
- **Tesla Driving Config & Model Manager**: Control mode, presets, launch/brake/follow/coast levels, feature toggles, and cached model switching + one-tap old model cleanup.
- **3-Angle Dashcam (`AVPlayer`)**: Seamless 前摄 / 广角 / 车内 switching preserving playback timestamp, auto-advance to next minute, `1× / 2×` speed, route cleanup, and cross-segment **1–5 min** lossless `hvc1` MP4 export directly to iPhone Photos.

## iOS 发布与归档约定

- 所有 iOS 源码、Xcode 工程、构建脚本和发布文档统一放在 `companion_ios/` 下。
- 每次迭代同步更新 Info.plist 与 Xcode 工程的版本号，递增构建号。从仓库根目录运行 `companion_ios/archive.sh`。脚本读取 App 版本、编译并校验安装包，拒绝覆盖已有版本。
- 归档路径统一为 `companion_ios/releases/C4Companion-vX.Y.Z.ipa`。保留历史版本，提交本次源码和对应 IPA，使用同名版本标签在主归档库创建 Release，上传同一份 IPA 并核对 SHA-256。
