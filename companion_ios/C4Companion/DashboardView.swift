import SwiftUI

struct DashboardView: View {
  @EnvironmentObject var store: C4Store
  @Binding var showConnectSheet: Bool
  @State private var confirmAction: String?

  var body: some View {
    ScrollView {
      VStack(spacing: 14) {
        heroCard
        gpuDetailCard
        telemetryGrid
        p4Card
        quickActionsCard
      }
      .padding(.horizontal, 16)
      .padding(.top, 8)
      .padding(.bottom, 28)
    }
    .refreshable {
      await store.refreshAll()
    }
    .alert("确认操作", isPresented: Binding(get: { confirmAction != nil }, set: { if !$0 { confirmAction = nil } })) {
      Button("取消", role: .cancel) { confirmAction = nil }
      Button("确认", role: .destructive) {
        if let act = confirmAction {
          let label = act == "reboot" ? "已发送重启指令" : "已触发重载模型"
          Task { await store.systemAction(act, label: label) }
        }
        confirmAction = nil
      }
    } message: {
      Text(confirmAction == "reboot" ? "确定要立即重启 comma four (c4) 吗？" : "确定要重新加载驾驶模型与进程吗？")
    }
  }

  private var heroCard: some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 14) {
        HStack {
          VStack(alignment: .leading, spacing: 4) {
            Text("comma four")
              .font(.system(size: 22, weight: .bold))
              .foregroundStyle(Theme.textPrimary)
            Button {
              showConnectSheet = true
            } label: {
              HStack(spacing: 5) {
                Image(systemName: "wifi")
                  .font(.system(size: 11))
                Text(store.baseURL.replacingOccurrences(of: "http://", with: ""))
                  .font(.system(size: 12, design: .monospaced))
                Image(systemName: "chevron.right")
                  .font(.system(size: 10, weight: .semibold))
              }
              .foregroundStyle(Theme.textSecondary)
            }
            .buttonStyle(.plain)
          }
          Spacer()
          if store.connected, let s = store.status {
            StatusBadge(
              text: s.isOffroad ? "停车待机" : "驾驶中",
              color: s.isOffroad ? Theme.blue : Theme.accent,
              pulse: !s.isOffroad
            )
          } else {
            Button {
              showConnectSheet = true
            } label: {
              StatusBadge(text: "未连接", color: Theme.amber, pulse: true)
            }
            .buttonStyle(.plain)
          }
        }

        Divider().overlay(Theme.border)

        HStack(spacing: 12) {
          Image(systemName: "cpu.fill")
            .font(.system(size: 20))
            .foregroundStyle(gpuColor)
            .frame(width: 40, height: 40)
            .background(RoundedRectangle(cornerRadius: 12, style: .continuous).fill(gpuColor.opacity(0.16)))

          VStack(alignment: .leading, spacing: 3) {
            Text("Chestnut GPU 大模型")
              .font(.system(size: 12))
              .foregroundStyle(Theme.textSecondary)
            Text(store.status?.activeBigModel ?? "未选择")
              .font(.system(size: 14, weight: .semibold))
              .foregroundStyle(Theme.textPrimary)
              .lineLimit(1)
          }
          Spacer()
          Text(gpuLabel)
            .font(.system(size: 12, weight: .semibold))
            .foregroundStyle(gpuColor)
            .padding(.horizontal, 9)
            .padding(.vertical, 4)
            .background(Capsule().fill(gpuColor.opacity(0.15)))
        }
      }
    }
  }

  private var gpuLabel: String {
    guard let s = store.status else { return "--" }
    if s.chestnutActive { return "运行中" }
    if s.chestnutLoading { return "加载中" }
    return s.chestnutPresent ? "已就绪" : "未连接"
  }

  private var gpuColor: Color {
    guard let s = store.status else { return Theme.textSecondary }
    if s.chestnutActive { return Theme.accent }
    if s.chestnutLoading { return Theme.amber }
    return s.chestnutPresent ? Theme.blue : Theme.textSecondary
  }

  private var gpuDetailCard: some View {
    let g = store.status?.gpu
    let used = g?.vramUsedGb ?? 0.0
    let total = max(g?.vramTotalGb ?? 8.0, 0.1)
    let ratio = min(1.0, max(0.0, used / total))

    return GlassCard {
      VStack(alignment: .leading, spacing: 13) {
        HStack {
          Label("GPU 详细遥测 (Chestnut)", systemImage: "cpu")
            .font(.system(size: 15, weight: .semibold))
            .foregroundStyle(Theme.textPrimary)
          Spacer()
          if let ms = g?.modelExecMs {
            Text(String(format: "%.1f ms/帧", ms))
              .font(.system(size: 12, weight: .semibold).monospacedDigit())
              .foregroundStyle(Theme.accent)
              .padding(.horizontal, 8)
              .padding(.vertical, 3)
              .background(Capsule().fill(Theme.accent.opacity(0.14)))
          }
        }

        // VRAM Usage Bar
        VStack(alignment: .leading, spacing: 6) {
          HStack {
            Text("显存占用 / 默认总显存")
              .font(.system(size: 12))
              .foregroundStyle(Theme.textSecondary)
            Spacer()
            Text(String(format: "%.2f GB / %.1f GB (%.0f%%)", used, total, ratio * 100))
              .font(.system(size: 13, weight: .bold).monospacedDigit())
              .foregroundStyle(Theme.textPrimary)
          }
          GeometryReader { geo in
            ZStack(alignment: .leading) {
              Capsule().fill(Theme.cardElevated)
              Capsule()
                .fill(LinearGradient(colors: [Theme.blue, Theme.accent], startPoint: .leading, endPoint: .trailing))
                .frame(width: max(8, geo.size.width * ratio))
            }
          }
          .frame(height: 8)
        }

        LazyVGrid(columns: [GridItem(.flexible(), spacing: 10), GridItem(.flexible(), spacing: 10), GridItem(.flexible(), spacing: 10)], spacing: 10) {
          gpuMiniTile(
            title: "GPU 占用",
            value: g?.usagePct.map { String(format: "%.0f%%", $0) } ?? "--",
            color: Theme.accent
          )
          gpuMiniTile(
            title: "GPU 风扇",
            value: g?.fanRpm.map { "\($0) RPM" } ?? "--",
            color: Theme.blue
          )
          gpuMiniTile(
            title: "实时频率",
            value: g?.clockMhz.map { "\($0) MHz" } ?? "--",
            color: Theme.textPrimary
          )
          gpuMiniTile(
            title: "核心 / 显存",
            value: (g?.tempC != nil)
              ? String(format: "%.0f°/%.0f°", g?.tempC ?? 0, g?.memTempC ?? 0)
              : "--",
            color: tempColor(g?.tempC)
          )
          gpuMiniTile(
            title: "功耗 / 上限",
            value: (g?.powerW != nil)
              ? String(format: "%.0f/%.0fW", g?.powerW ?? 0, g?.powerLimitW ?? 100)
              : String(format: "--/%.0fW", g?.powerLimitW ?? 100),
            color: Theme.amber
          )
          gpuMiniTile(
            title: "C4 机身风扇",
            value: g?.c4FanRpm.map { "\($0) RPM" } ?? "--",
            color: Theme.textSecondary
          )
        }
      }
    }
  }

  private func gpuMiniTile(title: String, value: String, color: Color) -> some View {
    VStack(alignment: .leading, spacing: 4) {
      Text(title)
        .font(.system(size: 11))
        .foregroundStyle(Theme.textSecondary)
        .lineLimit(1)
      Text(value)
        .font(.system(size: 13, weight: .bold).monospacedDigit())
        .foregroundStyle(color)
        .lineLimit(1)
        .minimumScaleFactor(0.8)
    }
    .frame(maxWidth: .infinity, alignment: .leading)
    .padding(.horizontal, 10)
    .padding(.vertical, 9)
    .background(RoundedRectangle(cornerRadius: 11, style: .continuous).fill(Theme.cardElevated.opacity(0.85)))
  }

  private var telemetryGrid: some View {
    let s = store.status
    return LazyVGrid(columns: [GridItem(.flexible(), spacing: 12), GridItem(.flexible(), spacing: 12)], spacing: 12) {
      metricTile(
        icon: "thermometer.medium",
        title: "CPU 温度",
        value: s?.cpuTempC.map { String(format: "%.1f°C", $0) } ?? "--",
        color: tempColor(s?.cpuTempC)
      )
      metricTile(
        icon: "flame.fill",
        title: "GPU 温度",
        value: s?.gpuTempC.map { String(format: "%.1f°C", $0) } ?? "--",
        color: tempColor(s?.gpuTempC)
      )
      metricTile(
        icon: "memorychip",
        title: "内存占用",
        value: s.map { "\($0.memUsedPct)%" } ?? "--",
        color: (s?.memUsedPct ?? 0) > 85 ? Theme.amber : Theme.blue
      )
      metricTile(
        icon: "internaldrive.fill",
        title: "剩余存储",
        value: s.map { String(format: "%.1f GB", $0.diskFreeGb) } ?? "--",
        color: (s?.diskFreeGb ?? 10) < 3.0 ? Theme.red : Theme.accent
      )
    }
  }

  private func tempColor(_ c: Double?) -> Color {
    guard let c else { return Theme.textSecondary }
    if c >= 78 { return Theme.red }
    if c >= 68 { return Theme.amber }
    return Theme.accent
  }

  private func metricTile(icon: String, title: String, value: String, color: Color) -> some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 10) {
        HStack {
          Image(systemName: icon)
            .font(.system(size: 14, weight: .semibold))
            .foregroundStyle(color)
          Spacer()
        }
        Text(value)
          .font(.system(size: 22, weight: .bold).monospacedDigit())
          .foregroundStyle(Theme.textPrimary)
        Text(title)
          .font(.system(size: 12))
          .foregroundStyle(Theme.textSecondary)
      }
    }
  }

  private var p4Card: some View {
    let p4 = store.status?.p4
    return GlassCard {
      VStack(alignment: .leading, spacing: 14) {
        HStack {
          Label("P4 雷达 & 电池预热", systemImage: "wave.3.forward.circle.fill")
            .font(.system(size: 15, weight: .semibold))
            .foregroundStyle(Theme.textPrimary)
          Spacer()
          StatusBadge(
            text: (p4?.online == true) ? "在线" : ((p4?.enabled == true) ? "离线" : "已关闭"),
            color: (p4?.online == true) ? Theme.accent : Theme.textSecondary
          )
        }

        HStack(spacing: 12) {
          radarBox(title: "车头最近", cm: p4?.online == true ? (p4?.frontMinCm ?? -1) : -1)
          radarBox(title: "车尾最近", cm: p4?.online == true ? (p4?.rearMinCm ?? -1) : -1)
        }

        HStack(spacing: 12) {
          miniStat(title: "电池包温度", value: p4?.packTempC.map { String(format: "%.1f°C", $0) } ?? "--")
          miniStat(title: "室外温度", value: p4?.ambientTempC.map { String(format: "%.1f°C", $0) } ?? "--")
        }

        Divider().overlay(Theme.border)

        HStack {
          VStack(alignment: .leading, spacing: 3) {
            Text("一键电池预热")
              .font(.system(size: 15, weight: .medium))
              .foregroundStyle(Theme.textPrimary)
            Text(p4?.online == true
                 ? "目标 \(Int(p4?.preheatTargetC ?? 35))°C · \(p4?.preheatHeating == true ? "正在加热" : "待机")"
                 : "需 P4 在线后可用")
              .font(.system(size: 12))
              .foregroundStyle(Theme.textSecondary)
          }
          Spacer()
          Toggle("", isOn: Binding(
            get: { p4?.preheatEnabled ?? false },
            set: { val in
              Task { await store.patchConfig(["p4_preheat_enabled": val], toast: val ? "已开启电池预热" : "已关闭电池预热") }
            }
          ))
          .labelsHidden()
          .tint(Theme.accent)
          .disabled(p4?.online != true)
        }

        if p4?.online == true {
          HStack {
            Text("预热目标温度")
              .font(.system(size: 13))
              .foregroundStyle(Theme.textSecondary)
            Spacer()
            let targets = [25, 30, 35, 40]
            let curIdx = targets.firstIndex(of: Int(p4?.preheatTargetC ?? 35)) ?? 2
            PillSegmentPicker(options: targets.map { "\($0)°" }, selection: curIdx) { idx in
              Task { await store.patchConfig(["p4_preheat_target_c": targets[idx]], toast: "预热目标已设为 \(targets[idx])°C") }
            }
          }
        }
      }
    }
  }

  private func radarBox(title: String, cm: Int) -> some View {
    let valid = cm > 0 && cm < 500
    let c: Color = !valid ? Theme.textSecondary : (cm <= 50 ? Theme.red : (cm <= 100 ? Theme.amber : Theme.accent))
    return VStack(alignment: .leading, spacing: 6) {
      Text(title)
        .font(.system(size: 12))
        .foregroundStyle(Theme.textSecondary)
      Text(valid ? "\(cm) cm" : (cm >= 500 ? "畅通" : "--"))
        .font(.system(size: 19, weight: .bold).monospacedDigit())
        .foregroundStyle(c)
    }
    .frame(maxWidth: .infinity, alignment: .leading)
    .padding(12)
    .background(RoundedRectangle(cornerRadius: 12, style: .continuous).fill(Theme.cardElevated))
  }

  private func miniStat(title: String, value: String) -> some View {
    HStack {
      Text(title)
        .font(.system(size: 12))
        .foregroundStyle(Theme.textSecondary)
      Spacer()
      Text(value)
        .font(.system(size: 14, weight: .semibold).monospacedDigit())
        .foregroundStyle(Theme.textPrimary)
    }
    .padding(.horizontal, 12)
    .padding(.vertical, 9)
    .background(RoundedRectangle(cornerRadius: 10, style: .continuous).fill(Theme.cardElevated.opacity(0.7)))
  }

  private var quickActionsCard: some View {
    let uploadOn = store.config?.flags.logUpload ?? false
    return GlassCard {
      VStack(alignment: .leading, spacing: 14) {
        HStack {
          VStack(alignment: .leading, spacing: 3) {
            Label("行车日志自动上传", systemImage: uploadOn ? "icloud.and.arrow.up.fill" : "icloud.slash")
              .font(.system(size: 14, weight: .semibold))
              .foregroundStyle(Theme.textPrimary)
            Text(uploadOn ? "已开启 · 停车联网时自动上传日志" : "已暂停（默认关闭，保护随身 Wi-Fi 流量）")
              .font(.system(size: 12))
              .foregroundStyle(uploadOn ? Theme.amber : Theme.textSecondary)
          }
          Spacer()
          Toggle("", isOn: Binding(
            get: { uploadOn },
            set: { val in
              Task {
                await store.patchConfig(["log_upload": val], toast: val ? "已开启日志上传" : "已暂停日志上传")
              }
            }
          ))
          .labelsHidden()
          .tint(Theme.accent)
          .disabled(store.config == nil)
        }

        Divider().overlay(Theme.border)

        Text("设备操作")
          .font(.system(size: 13, weight: .semibold))
          .foregroundStyle(Theme.textSecondary)
        HStack(spacing: 10) {
          actionButton(title: "刷新状态", icon: "arrow.clockwise", color: Theme.blue) {
            store.hapticLight()
            Task { await store.refreshAll(); store.showToast("已刷新") }
          }
          actionButton(title: "重载模型", icon: "sparkles", color: Theme.amber) {
            confirmAction = "onroad_cycle"
          }
          actionButton(title: "重启 C4", icon: "power", color: Theme.red) {
            confirmAction = "reboot"
          }
        }
      }
    }
  }

  private func actionButton(title: String, icon: String, color: Color, action: @escaping () -> Void) -> some View {
    Button(action: action) {
      VStack(spacing: 6) {
        Image(systemName: icon)
          .font(.system(size: 17, weight: .semibold))
        Text(title)
          .font(.system(size: 12, weight: .semibold))
      }
      .foregroundStyle(color)
      .frame(maxWidth: .infinity)
      .padding(.vertical, 12)
      .background(RoundedRectangle(cornerRadius: 12, style: .continuous).fill(color.opacity(0.14)))
    }
    .buttonStyle(.plain)
  }
}
