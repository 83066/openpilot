import SwiftUI

struct ConnectionSheet: View {
  @EnvironmentObject var store: C4Store
  @Environment(\.dismiss) var dismiss
  @ObservedObject var discovery: BonjourDiscovery
  @State private var pin = ""
  @State private var revoke = false
  @State private var customHost = ""

  var body: some View {
    NavigationStack {
      ZStack {
        Theme.backgroundGradient
        ScrollView {
          VStack(spacing: 14) {
            GlassCard {
              VStack(alignment: .leading, spacing: 12) {
                Text(store.baseURL).font(.caption)
                if store.parked {
                  Toggle("行驶同步", isOn: Binding(get: { store.status?.driveSync == true }, set: { on in
                    Task { await store.access("drive_sync", ["enabled": on]) }
                  }))
                  Text("默认关闭。开启后，所有已配对设备在行驶中只能查看状态和 GPU 诊断。").font(.caption)
                  Button("解除全部设备配对", role: .destructive) { revoke = true }
                    .confirmationDialog("同时关闭行驶同步？", isPresented: $revoke) {
                      Button("全部解除", role: .destructive) { Task { await store.access("unpair") } }
                    }
                } else if store.connected {
                  Text("行驶中只读，停车后可修改同步设置")
                } else {
                  Text(store.pairingHint).font(.caption)
                  Button("停车后重新连接") { store.reconnect() }
                    .disabled(store.accessBusy)
                  Button("让 C4 显示配对码") { Task { await store.access("pair/start") } }
                    .disabled(store.accessBusy)
                  HStack {
                    SecureField("六位配对码", text: $pin).keyboardType(.numberPad)
                    Button("配对") { Task { await store.access("pair", ["code": pin]); pin = "" } }
                      .disabled(store.accessBusy || pin.count != 6)
                  }
                  Text("仅在可信热点配对，局域网传输未加密。").font(.caption)
                }
              }
            }
            GlassCard {
              VStack(alignment: .leading, spacing: 12) {
                HStack {
                  Label("Bonjour 自动发现", systemImage: "bonjour")
                    .font(.system(size: 15, weight: .semibold))
                    .foregroundStyle(Theme.textPrimary)
                  Spacer()
                  ProgressView().tint(Theme.accent).scaleEffect(0.8)
                }

                if discovery.devices.isEmpty {
                  Text("正在搜索局域网内的 c4 设备 (_c4companion._tcp)...")
                    .font(.system(size: 13))
                    .foregroundStyle(Theme.textSecondary)
                } else {
                  ForEach(discovery.devices) { dev in
                    Button {
                      Task {
                        await store.setHost(dev.baseURL)
                        if store.connected { dismiss() }
                      }
                    } label: {
                      HStack {
                        VStack(alignment: .leading, spacing: 2) {
                          Text(dev.name)
                            .font(.system(size: 14, weight: .semibold))
                            .foregroundStyle(Theme.textPrimary)
                          Text("\(dev.host):\(dev.port)")
                            .font(.system(size: 12, design: .monospaced))
                            .foregroundStyle(Theme.textSecondary)
                        }
                        Spacer()
                        Image(systemName: store.baseURL == dev.baseURL ? "checkmark.circle.fill" : "arrow.right.circle")
                          .foregroundStyle(Theme.accent)
                      }
                      .padding(10)
                      .background(RoundedRectangle(cornerRadius: 10).fill(Theme.cardElevated))
                    }
                    .buttonStyle(.plain)
                  }
                }
              }
            }

            GlassCard {
              VStack(alignment: .leading, spacing: 12) {
                Label("快捷连接", systemImage: "bolt.fill")
                  .font(.system(size: 15, weight: .semibold))
                  .foregroundStyle(Theme.textPrimary)

                Button {
                  Task {
                    await store.setHost("http://192.168.43.1:8088")
                    if store.connected { dismiss() }
                  }
                } label: {
                  HStack {
                    VStack(alignment: .leading, spacing: 2) {
                      Text("c4 机身热点 (weedle-fc5d)")
                        .font(.system(size: 14, weight: .semibold))
                        .foregroundStyle(Theme.textPrimary)
                      Text("192.168.43.1:8088")
                        .font(.system(size: 12, design: .monospaced))
                        .foregroundStyle(Theme.textSecondary)
                    }
                    Spacer()
                    Image(systemName: "wifi")
                      .foregroundStyle(Theme.blue)
                  }
                  .padding(10)
                  .background(RoundedRectangle(cornerRadius: 10).fill(Theme.cardElevated))
                }
                .buttonStyle(.plain)
              }
            }

            GlassCard {
              VStack(alignment: .leading, spacing: 12) {
                Label("手动输入 IP（随身 Wi-Fi 同局域网）", systemImage: "network")
                  .font(.system(size: 15, weight: .semibold))
                  .foregroundStyle(Theme.textPrimary)

                TextField("例如 192.168.0.111:8088", text: $customHost)
                  .keyboardType(.URL)
                  .autocorrectionDisabled()
                  .textInputAutocapitalization(.never)
                  .padding(11)
                  .background(RoundedRectangle(cornerRadius: 10).fill(Theme.cardElevated))
                  .foregroundStyle(Theme.textPrimary)

                Button {
                  Task {
                    await store.setHost(customHost)
                    if store.connected { dismiss() }
                  }
                } label: {
                  Text("连接此地址")
                    .font(.system(size: 14, weight: .semibold))
                    .foregroundStyle(.white)
                    .frame(maxWidth: .infinity)
                    .padding(.vertical, 11)
                    .background(RoundedRectangle(cornerRadius: 11).fill(Theme.blue))
                }
                .buttonStyle(.plain)
              }
            }
          }
          .padding(16)
        }
      }
      .navigationTitle("连接 C4")
      .navigationBarTitleDisplayMode(.inline)
      .toolbar {
        ToolbarItem(placement: .topBarTrailing) {
          Button("关闭") { dismiss() }
            .foregroundStyle(Theme.textPrimary)
        }
      }
      .onAppear {
        customHost = store.baseURL.replacingOccurrences(of: "http://", with: "")
      }
    }
    .preferredColorScheme(.dark)
  }
}
