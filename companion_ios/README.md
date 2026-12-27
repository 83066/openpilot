# C4 Companion (iOS)

Native SwiftUI companion app for comma four (c4) on `opc4`.

## v1.2.3 · 未签名本地版

[下载 IPA](releases/C4Companion-v1.2.3.ipa)。连接 API 15 服务端，停车并关闭点火后进入「日志 → 选择行程」。支持逐项勾选、全选当前列表、跨分页删除全部。清空搜索才能使用删除全部。操作前请核对预览，60 秒内确认。只清理 C4 上的 rlog.zst 和 qlog.zst，保留录像、其他诊断文件与已导出的副本。删除不能撤销，点火后停止，已删除部分不会恢复。请仅在可信局域网使用，服务端未启用配对认证。

## v1.2.2 · 未签名本地版

[下载 IPA](releases/C4Companion-v1.2.2.ipa)。连接 API 14 设备后，停车进入「网络诊断与故障记录」，下拉刷新。可查看启动时间线、五个域名的探测结果和两项云端心跳。故障报告按启动编号和开机秒数区分记录，旧记录保留。域名解析成功不保证业务请求成功。

## v1.2.1 · 未签名本地版

[下载 IPA](releases/C4Companion-v1.2.1.ipa)。需配套 API 13 服务端。停车后在仪表盘点“剩余存储”，按类别预览并确认永久清理。清理录像保留行车日志，跳过正在记录、受保护、有锁的行程和两分钟内修改的文件。清理过程中如车辆启动会停止，已删除的部分无法恢复。请先保存重要录像。

“故障记录”保留最近 80 组异常，文件最多 64 KiB。报告包含发生时间、可识别的来源与错误码，以及导出时设备状态。服务异常退出或断电可能丢失尚未落盘的记录。仅在可信网络使用，局域网内能访问服务的客户端也可请求删除操作。

## v1.2.0 · 未签名本地版

[下载 IPA](releases/C4Companion-v1.2.0.ipa)，安装前需自行签名。日志中心、GPS 测试和设备诊断需要同版 C4 服务端及进程管理器，安装手机端不会更新 C4。

1. 停车并结束行程，手机连入可信的 C4 热点，通过 Bonjour 或手动地址直连。连接无需配对码。局域网 HTTP 未加密，同网其他设备也可能访问日志和管理接口，请勿接入公共网络或转发端口。
2. 在日志页选择行程、分段和导出内容。ZIP 最多覆盖 240 段，排除视频、音频、精确定位和原始 CAN。分享前核对 manifest.json 中的缺段信息。设备快照反映导出时状态。导出仍可能包含驾驶习惯等敏感信息。任务有效期为 30 分钟，新任务会替换旧文件。
3. GPS 测试需要 C4 开机、停车状态有效且能够接收卫星信号。手机显示 C4 的定位状态，测试到期后释放请求。没有 P4 也可查看设备和行程。切换限速来源时需手动确认仅原车，原有配置不会因打开页面而覆盖。
4. 本地验证可从仓库根目录运行 `python3 -m unittest openpilot.sunnypilot.c4_companion.test_companion openpilot.sunnypilot.c4_companion.test_reports`。测试使用模拟车辆依赖。

GPU 页面显示最近 30 分钟的进程内采样历史和日志事件计数。端口错误为硬件报告的原始值，可能复位。超时、加载失败和回退来自 logMessage，未覆盖所有内核事件。推理耗时来自 drivingModelData，包含模型执行时间，并非独立 GPU 内核计时。显存分配器报告可能只反映保留量。SMU 实测超过 15 秒、推理超过 2 秒或 C4 风扇超过 5 秒会标记缺失。故障触发后约 30 秒写入 /data/c4_companion/incidents，保留最近 20 份事件和遥测快照，不包含录像。服务重启会清空内存历史与未完成的故障窗口。

在仓库根目录运行 python3 -m unittest openpilot.sunnypilot.c4_companion.test_companion。测试使用模拟车辆依赖，不代表实车联调。

## Releases
- **v1.2.0** · [下载 IPA](releases/C4Companion-v1.2.0.ipa) · 直连、日志、GPS 和诊断。
- **v1.1.0** · [下载 IPA](releases/C4Companion-v1.1.0.ipa)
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
