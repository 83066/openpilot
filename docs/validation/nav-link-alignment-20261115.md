# 手机导航减速链路对齐（2026-11-15）

参考 lochuan/lean-mici lean-master `1f2ce129bbc61e1ccb1207192db69354aa9df775`。
C3 修复前版本 `d72a7c45f46`，工作分支 `publish/dev-sp-npu-20261115`（用户明确指定）。
手机对应提交 `c6b5177`，版本 `0.4.42-nav-curves` / 57。

## 已对齐与保留

- 移植 `NavLinkSession` / `MapTargetWriter` / `navStateSP`，接通 NavExt 的沿路线距离、目标速度、手机定位年龄，失效/断连/重连/退出时清理。
- 地图控制器采用有期限的距离 envelope，不再靠 C3 GPS 与目标点直线距离估算；倒车或无效 carState 不采用目标。
- 弯中/出弯状态使用 `controlsState.curvature`。保留本分支预测曲率、入弯确认和视觉减速策略。
- 保留左右 0x247 可用状态与原因 20/21、0x399 原因 11/12、13/14、22/24 的阻止逻辑、重检和标准 C3 HUD 提示。未新增其它报文原因。
- 保留当前相机几何、手机 NPU、蓝牙方向、导航转向意图和大模型传输修改，未整体替换 upstream main.cc。

## 必要适配

- 使用独立 `NavMapTargetVelocities` 参数，防止已运行的 mapd 覆盖手机目标；地图减速输入切换为手机导航链路，原 mapd 的旧格式弯道点不再用于这个控制器。其它 mapd 功能不变。
- `navStateSP` 使用本分支空闲的 union @139 / struct ID 0xcd96dafb67a082d0；保留现有 bigModelReply @137、bleTurnIntent @138。不能照搬上游已占用的编号。
- BGM1 仍为 v4 / 8480 字节 REPLY。只开放已有 NavExt 解析函数供手机私有快照复用，两端 codec 保持同源。手机内部快照更新为 XNV2 / 65916 字节，同一 APK 内所有调用与夹具一起更新。
- 手机原来不产生 CURVE_AHEAD，本次补齐生产者：路线固定 10 m 站点、20 m 弦长计算几何曲率，每 75 m 段取最大曲率，最多 8 点、前方最多 600 m，按 2 m/s² 换算目标速度。C3 地图控制器仍保留上游 20 km/h 最低目标。
- 有新鲜车速时使用外推后的沿路线位置；没有新鲜车速时距离保留 GPS 年龄，不能因重发而变新。地图纹理不可用时仍可使用有效路线/定位产生曲线；失去路线匹配、定位过期、取消导航时不输出曲线。

## 验证范围与结果

所有结果均为 Mac 宿主、合成路线/像素/推理输出。未改动设备状态。

- 导航 writer/session 178 个断言通过：期限、未来时间、断连/重连、缺失块、重算路线、删点降速、坐标边界、限频。
- 原有 bigmodeld 677 个断言通过。修正了原 HELLO golden 仍写 v2 的过时样本，实际协议已为 v4。
- 地图控制、视觉控制和导航 schema 共 63 项 Python 检查通过。
- 已安装变道修复相关 122 项 Python 检查、27 子测试通过。
- Kotlin 左右弯/直道/过期/取消/GPS 年龄与 native 输入生命周期回放通过。
- 生产手机 socket 服务 + 实际 C3 codec 的原有回放，以及左右路线注入回放通过 ASan/UBSan；NPU 用合成 runtime 替代。
- Kotlin -> native 输入 -> 生产 BGM1 服务 -> C3 解析/writer -> 实际 Params -> 地图控制器完整回放通过。50 m 半径左右弯均采用 9.722 m/s（约 35 km/h）目标，过期清空，mapd 旧参数写入不覆盖手机目标。
- Android APK 完整编译、JNI ABI、DEX、签名验证通过。SHA256 `1ac4c7ff03209de7f2838a5db01a49c5fc3c0cce567d7f0105e1e57b440f0edf`。

## 可重复检查

在 C3 仓库根目录：

```sh
clang++ -std=c++17 -O1 openpilot/selfdrive/bigmodeld/test_nav_outputs.cc openpilot/selfdrive/bigmodeld/nav_outputs.cpp -o /tmp/test_nav_outputs
/tmp/test_nav_outputs
python -m pytest -q openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/tests/test_map_controller.py openpilot/sunnypilot/selfdrive/controls/lib/smart_cruise_control/tests/test_vision_controller.py openpilot/selfdrive/bigmodeld/tests/test_nav_state_sp.py
clang++ -std=c++17 -O1 -Iopenpilot/selfdrive/bigmodeld openpilot/selfdrive/bigmodeld/replay_nav_reply.cc openpilot/selfdrive/bigmodeld/nav_outputs.cpp openpilot/selfdrive/bigmodeld/frame_codec.cpp -o /tmp/replay-nav-reply
python openpilot/selfdrive/bigmodeld/tests/replay_nav_pipeline.py EVIDENCE_DIR /tmp/replay-nav-reply
```

手机 `android/e2e/NavigationCurveReplay.kt` 与 `NavigationCore.kt` 一起编译，生成 left.bin/right.bin。
用 `android/e2e/chipmunk_socket_e2e.py --client-source C3_ROOT --out EVIDENCE_DIR/socket-left --sanitize --navigation-snapshot EVIDENCE_DIR/left.bin`，右侧同理。
测试库必须与本次 Params/schema 同步；本机旧 Params 动态库不认识新增键。

证据目录：`/Users/mile/Desktop/mo-op/artifacts/nav-align-20261115/`。

## 尚未验证

未执行 C3 完整原生编译、设备安装、真实 NPU/onroad 或道路测试。地图折线曲率属于估算，合成回放不证明实车转弯速度、制动舒适性或导航数据精度。安装必须另获设备状态变更确认；回退按两端本地提交分别 git revert，不能把主机检查当作部署完成。
