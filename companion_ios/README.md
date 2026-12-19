# C4 Companion (iOS)

Native SwiftUI companion app for comma four (c4) on `opc4`.

## Releases
- **v1.0.0**: [`releases/C4Companion-v1.0.0.ipa`](releases/C4Companion-v1.0.0.ipa) (unsigned `arm64` Release, iOS 16.0+, Bundle ID `com.opc4.companion`)

## Features (v1.0.0)
- **Bonjour Auto-Discovery**: Automatically finds c4 (`_c4companion._tcp`) on LAN or connects directly via c4 hotspot (`192.168.43.1:8088`).
- **Live Telemetry Dashboard**: CPU/GPU temps, Chestnut GPU full telemetry (VRAM used/total, usage %, fan RPM, clock MHz, power W, ms/frame), C4 fan RPM, P4 radar distances & battery preheat control, default-OFF log upload toggle.
- **Tesla Driving Config & Model Manager**: Control mode, presets, launch/brake/follow/coast levels, feature toggles, and cached model switching + one-tap old model cleanup.
- **3-Angle Dashcam (`AVPlayer`)**: Seamless 前摄 / 广角 / 车内 switching preserving playback timestamp, auto-advance to next minute, `1× / 2×` speed, route cleanup, and cross-segment **1–5 min** lossless `hvc1` MP4 export directly to iPhone Photos.
