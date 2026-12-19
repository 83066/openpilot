import SwiftUI

@main
struct C4CompanionApp: App {
  @StateObject private var store = C4Store()

  var body: some Scene {
    WindowGroup {
      RootTabView()
        .environmentObject(store)
        .preferredColorScheme(.dark)
        .onAppear {
          store.start()
        }
    }
  }
}

struct RootTabView: View {
  @EnvironmentObject var store: C4Store
  @State private var selectedTab = 0
  @State private var showConnectSheet = false

  var body: some View {
    ZStack(alignment: .top) {
      Theme.backgroundGradient

      TabView(selection: $selectedTab) {
        NavigationStack {
          ZStack {
            Theme.backgroundGradient
            DashboardView(showConnectSheet: $showConnectSheet)
          }
          .navigationTitle("C4 助手")
          .navigationBarTitleDisplayMode(.inline)
          .toolbar { connectToolbar }
        }
        .tabItem {
          Label("仪表盘", systemImage: "gauge.with.dots.needle.67percent")
        }
        .tag(0)

        NavigationStack {
          ZStack {
            Theme.backgroundGradient
            ConfigView()
          }
          .navigationTitle("驾驶配置")
          .navigationBarTitleDisplayMode(.inline)
          .toolbar { connectToolbar }
        }
        .tabItem {
          Label("配置", systemImage: "slider.horizontal.3")
        }
        .tag(1)

        NavigationStack {
          ZStack {
            Theme.backgroundGradient
            DashcamView()
          }
          .navigationTitle("行车记录仪")
          .navigationBarTitleDisplayMode(.inline)
          .toolbar { connectToolbar }
        }
        .tabItem {
          Label("记录仪", systemImage: "video.fill")
        }
        .tag(2)
      }
      .tint(Theme.accent)

      if let toast = store.toastMessage {
        Text(toast)
          .font(.system(size: 13, weight: .semibold))
          .foregroundStyle(.white)
          .padding(.horizontal, 16)
          .padding(.vertical, 9)
          .background(
            Capsule()
              .fill(Color(red: 0.12, green: 0.16, blue: 0.24).opacity(0.96))
              .overlay(Capsule().stroke(Theme.accent.opacity(0.45), lineWidth: 1))
          )
          .shadow(color: .black.opacity(0.45), radius: 12, y: 6)
          .padding(.top, 56)
          .transition(.move(edge: .top).combined(with: .opacity))
      }
    }
    .sheet(isPresented: $showConnectSheet) {
      ConnectionSheet()
        .environmentObject(store)
    }
  }

  @ToolbarContentBuilder
  private var connectToolbar: some ToolbarContent {
    ToolbarItem(placement: .topBarTrailing) {
      Button {
        showConnectSheet = true
      } label: {
        HStack(spacing: 5) {
          Circle()
            .fill(store.connected ? Theme.accent : Theme.amber)
            .frame(width: 7, height: 7)
          Text(store.connected ? "已连 C4" : "连接")
            .font(.system(size: 12, weight: .semibold))
            .foregroundStyle(Theme.textPrimary)
        }
        .padding(.horizontal, 9)
        .padding(.vertical, 5)
        .background(Capsule().fill(Theme.cardElevated))
      }
      .buttonStyle(.plain)
    }
  }
}
