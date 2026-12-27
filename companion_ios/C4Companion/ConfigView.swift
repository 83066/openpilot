import SwiftUI

struct ConfigView: View {
  @EnvironmentObject var store: C4Store
  @State private var modelToDelete: (source: String, item: C4ModelEntry)?

  var body: some View {
    ScrollView {
      VStack(spacing: 14) {
        NavigationLink { DrivingView() } label: {
          GlassCard { HStack { Label("智能限速与驾驶学习", systemImage: "speedometer"); Spacer(); Image(systemName: "chevron.right") } }
        }
        if let cfg = store.config {
          drivingStyleCard(cfg)
          togglesCard(cfg)
        } else {
          GlassCard {
            HStack {
              ProgressView().tint(Theme.accent)
              Text("等待连接 c4 读取配置...")
                .foregroundStyle(Theme.textSecondary)
                .font(.system(size: 14))
            }
            .frame(maxWidth: .infinity, minHeight: 80)
          }
        }
        modelsCard
      }
      .padding(.horizontal, 16)
      .padding(.top, 8)
      .padding(.bottom, 28)
    }
    .refreshable {
      await store.refreshConfig()
      await store.refreshModels()
    }
    .alert("删除缓存模型", isPresented: Binding(get: { modelToDelete != nil }, set: { if !$0 { modelToDelete = nil } })) {
      Button("取消", role: .cancel) { modelToDelete = nil }
      Button("删除释放空间", role: .destructive) {
        if let del = modelToDelete, let fn = del.item.fileName {
          Task { await store.deleteModel(source: del.source, fileName: fn, displayName: del.item.displayName) }
        }
        modelToDelete = nil
      }
    } message: {
      if let del = modelToDelete {
        Text("确定删除「\(del.item.displayName)」吗？可释放约 \(Int(del.item.sizeMb ?? 0)) MB 存储空间。")
      }
    }
  }

  private func drivingStyleCard(_ cfg: C4Config) -> some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 14) {
        Label("特斯拉驾驶调校", systemImage: "slider.horizontal.3")
          .font(.system(size: 15, weight: .semibold))
          .foregroundStyle(Theme.textPrimary)

        configRow("驾驶模式") {
          PillSegmentPicker(options: ["全控", "混控"], selection: cfg.levels.controlMode) { v in
            Task { await store.patchConfig(["control_mode": v], toast: v == 0 ? "已切换：全控" : "已切换：混控") }
          }
        }
        configRow("一键预设") {
          PillSegmentPicker(options: ["城区", "高速", "防塞", "自定"], selection: cfg.levels.presetMode) { v in
            Task { await store.patchConfig(["preset_mode": v], toast: "已应用预设") }
          }
        }
        configRow("堵车跟车起步") {
          PillSegmentPicker(options: ["保守", "标准", "迅捷"], selection: cfg.levels.leadLaunchLevel) { v in
            Task { await store.patchConfig(["lead_launch_level": v]) }
          }
        }
        configRow("绿灯头车起步") {
          PillSegmentPicker(options: ["柔和", "标准", "积极"], selection: cfg.levels.launchLevel) { v in
            Task { await store.patchConfig(["launch_level": v]) }
          }
        }
        configRow("红绿灯刹停") {
          PillSegmentPicker(options: ["柔和", "标准", "积极"], selection: cfg.levels.brakeLevel) { v in
            Task { await store.patchConfig(["brake_level": v]) }
          }
        }
        configRow("低速防加塞") {
          PillSegmentPicker(options: ["柔和", "标准", "积极"], selection: cfg.levels.followLevel) { v in
            Task { await store.patchConfig(["follow_level": v]) }
          }
        }
        configRow("原车限速辅助") {
          PillSegmentPicker(options: ["关闭","原限速","+5","+10%"], selection: cfg.levels.slaMode) { v in
            Task { await store.patchConfig(["sla_mode": v]) }
          }
        }
        configRow("混控转向档位") {
          PillSegmentPicker(options: ["关闭","微调","标准","大角","自由"], selection: cfg.levels.coopMode) { v in
            Task { await store.patchConfig(["coop_mode": v]) }
          }
        }
        configRow("松油滑行") {
          PillSegmentPicker(options: ["柔和", "标准", "积极"], selection: cfg.levels.coastLevel) { v in
            Task { await store.patchConfig(["coast_level": v]) }
          }
        }
      }
    }
  }

  private func togglesCard(_ cfg: C4Config) -> some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 12) {
        Label("功能开关", systemImage: "switch.2")
          .font(.system(size: 15, weight: .semibold))
          .foregroundStyle(Theme.textPrimary)

        toggleRow("红绿灯自动启停", subtitle: "路口红灯平顺刹停与绿灯起步", isOn: cfg.flags.tlssc, key: "tlssc")
        toggleRow("红绿灯语音/弹窗提醒", subtitle: "绿灯起步或红灯接近提示", isOn: cfg.flags.tlsscAlert, key: "tlssc_alert")
        toggleRow("按车速自动切车距", subtitle: "高速 ≥105 km/h 自动切舒适车距", isOn: cfg.flags.autoPersonality, key: "auto_personality")
        toggleRow("近距加塞预减速", subtitle: "识别旁车切入提前轻收油", isOn: cfg.flags.cutin, key: "cutin")
        toggleRow("大车/窄路轻避让", subtitle: "超越大车或窄路时轻微偏置", isOn: cfg.flags.sideAvoid, key: "side_avoid")
        toggleRow("智能切换端到端 (CEM)", subtitle: "低速/弯道/路口自动切 e2e", isOn: cfg.flags.cem, key: "cem")
        toggleRow("平滑变道", subtitle: "变道过程平滑处理", isOn: cfg.flags.autoLcSmooth, key: "auto_lc_smooth")
        toggleRow("转向灯暂停横向", subtitle: "与设备当前设置同步", isOn: cfg.flags.blinkerPause, key: "blinker_pause")
        toggleRow("变道中止保护", subtitle: "保留原车及辅助驾驶保护", isOn: cfg.flags.lcAbort, key: "lc_abort")
        toggleRow("P4 雷达与电池预热联动", subtitle: "极端近距 ≤50cm 防撞 + 停车测距", isOn: cfg.flags.p4Enabled, key: "p4_enabled")
        toggleRow("行车日志自动上传", subtitle: "默认关闭，省随身 Wi-Fi 流量；连家用 Wi-Fi 可开启", isOn: cfg.flags.logUpload, key: "log_upload")
      }
    }
  }

  private var modelsCard: some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 14) {
        Label("已下载模型切换", systemImage: "brain.head.profile")
          .font(.system(size: 15, weight: .semibold))
          .foregroundStyle(Theme.textPrimary)

        if let m = store.models {
          let canManage = m.managerReady ?? true
          let bigs = m.chestnut.filter { $0.isListed || $0.ref == m.activeChestnut }
          let smalls = m.qcom.filter { $0.isListed || $0.ref == m.activeQcom }

          if let hint = m.hint, !hint.isEmpty {
            Text(hint)
              .font(.system(size: 12, weight: .medium))
              .foregroundStyle(Theme.amber)
          }

          VStack(alignment: .leading, spacing: 8) {
            Text("Chestnut GPU 大模型")
              .font(.system(size: 12, weight: .semibold))
              .foregroundStyle(Theme.textSecondary)
            ForEach(bigs) { item in
              modelRow(item: item, active: item.ref == m.activeChestnut, source: "chestnut", canManage: canManage)
            }
          }

          if !smalls.isEmpty {
            Divider().overlay(Theme.border)
            VStack(alignment: .leading, spacing: 8) {
              Text("QCOM 备胎小模型")
                .font(.system(size: 12, weight: .semibold))
                .foregroundStyle(Theme.textSecondary)
              ForEach(smalls) { item in
                modelRow(item: item, active: item.ref == m.activeQcom, source: "qcom", canManage: canManage)
              }
            }
          }
        } else {
          Text("暂未拉取到模型列表")
            .font(.system(size: 13))
            .foregroundStyle(Theme.textSecondary)
        }
        Text("P 档且车辆仍唤醒时可以查看模型。切换、下载或删除需要熄火，等 C4 回到停车主页。本机已选模型会保留，拉取或更新软件不会改成别人的模型。")
          .font(.system(size: 12))
          .foregroundStyle(Theme.textSecondary)
      }
    }
  }

  private func modelRow(item: C4ModelEntry, active: Bool, source: String, canManage: Bool = true) -> some View {
    HStack(spacing: 10) {
      Button {
        if (!active || item.state == "invalid") && canManage {
          Task { await store.selectModel(source: source, ref: item.ref, name: item.displayName) }
        }
      } label: {
        HStack {
          VStack(alignment: .leading, spacing: 2) {
            Text(item.displayName)
              .font(.system(size: 14, weight: active ? .semibold : .regular))
              .foregroundStyle(Theme.textPrimary)
              .lineLimit(1)
            Text("gen \(item.generation ?? 12) · \(Int(item.sizeMb ?? 0)) MB\((item.stateText ?? (active ? "当前使用" : nil)).map { " · " + $0 } ?? "")")
              .font(.system(size: 11))
              .foregroundStyle(item.state == "invalid" ? Theme.red : active ? Theme.accent : Theme.textSecondary)
          }
          Spacer()
          Image(systemName: active ? "checkmark.circle.fill" : "circle")
            .font(.system(size: 18))
            .foregroundStyle(active ? Theme.accent : Theme.textSecondary.opacity(0.5))
        }
      }
      .buttonStyle(.plain)
      .disabled(!canManage && !active)
      .opacity(canManage || active ? 1.0 : 0.55)

      if !active, canManage, item.fileName != nil {
        Button {
          store.hapticLight()
          modelToDelete = (source, item)
        } label: {
          Image(systemName: "trash")
            .font(.system(size: 14))
            .foregroundStyle(Theme.red.opacity(0.85))
            .padding(7)
            .background(Circle().fill(Theme.red.opacity(0.14)))
        }
        .buttonStyle(.plain)
      }
    }
    .padding(.horizontal, 12)
    .padding(.vertical, 10)
    .background(
      RoundedRectangle(cornerRadius: 11, style: .continuous)
        .fill(active ? Theme.accent.opacity(0.12) : Theme.cardElevated.opacity(0.6))
    )
  }

  private func configRow<V: View>(_ title: String, @ViewBuilder trailing: () -> V) -> some View {
    HStack {
      Text(title)
        .font(.system(size: 14, weight: .medium))
        .foregroundStyle(Theme.textPrimary)
      Spacer()
      trailing()
    }
  }

  private func toggleRow(_ title: String, subtitle: String, isOn: Bool, key: String) -> some View {
    HStack {
      VStack(alignment: .leading, spacing: 2) {
        Text(title)
          .font(.system(size: 14, weight: .medium))
          .foregroundStyle(Theme.textPrimary)
        Text(subtitle)
          .font(.system(size: 11))
          .foregroundStyle(Theme.textSecondary)
      }
      Spacer()
      Toggle("", isOn: Binding(
        get: { isOn },
        set: { val in
          Task { await store.patchConfig([key: val]) }
        }
      ))
      .labelsHidden()
      .tint(Theme.accent)
    }
    .padding(.vertical, 2)
  }
}
