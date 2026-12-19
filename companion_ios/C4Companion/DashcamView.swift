import Combine
import AVKit
import SwiftUI

enum DashcamAngle: String, CaseIterable, Identifiable {
  case front = "fcamera"
  case wide = "ecamera"
  case driver = "dcamera"

  var id: String { rawValue }

  var title: String {
    switch self {
    case .front: return "前摄"
    case .wide: return "广角"
    case .driver: return "车内"
    }
  }

  var icon: String {
    switch self {
    case .front: return "camera.viewfinder"
    case .wide: return "pano.fill"
    case .driver: return "person.crop.rectangle"
    }
  }

  var accentColor: Color {
    switch self {
    case .front: return Theme.accent
    case .wide: return Theme.blue
    case .driver: return Theme.amber
    }
  }
}

struct DashcamView: View {
  @EnvironmentObject var store: C4Store
  @State private var player = AVPlayer()
  @State private var selectedRoute: DashcamRoute?
  @State private var selectedSegment: DashcamSegment?
  @State private var selectedAngle: DashcamAngle = .front
  @State private var isFastPlay = false
  @State private var isSwitchingAngle = false
  @State private var exportMinutes = 1
  @State private var currentPlaySec: Double = 0.0
  @State private var routeToDelete: DashcamRoute?

  private let exportDurations = [1, 2, 3, 5]
  private let playEndPublisher = NotificationCenter.default.publisher(for: .AVPlayerItemDidPlayToEndTime)
  private let timer = Timer.publish(every: 0.5, on: .main, in: .common).autoconnect()

  var body: some View {
    ScrollView {
      VStack(spacing: 14) {
        playerCard
        if let route = selectedRoute, let seg = selectedSegment {
          exportCard(route: route, seg: seg)
        }
        routesCard
      }
      .padding(.horizontal, 16)
      .padding(.top, 8)
      .padding(.bottom, 28)
    }
    .refreshable {
      await store.refreshRoutes()
    }
    .onAppear {
      if store.routes.isEmpty && !store.isLoadingRoutes {
        Task { await store.refreshRoutes() }
      }
    }
    .onDisappear {
      player.pause()
      player.replaceCurrentItem(with: nil)
    }
    .onReceive(timer) { _ in
      let sec = player.currentTime().seconds
      if sec.isFinite && sec >= 0 {
        currentPlaySec = min(59.95, sec)
      }
    }
    .onReceive(playEndPublisher) { note in
      guard let item = note.object as? AVPlayerItem, item == player.currentItem else { return }
      advanceToNextSegment()
    }
    .alert("删除行程录像", isPresented: Binding(get: { routeToDelete != nil }, set: { if !$0 { routeToDelete = nil } })) {
      Button("取消", role: .cancel) { routeToDelete = nil }
      Button("删除释放空间", role: .destructive) {
        if let r = routeToDelete {
          if selectedRoute?.id == r.id {
            player.pause()
            selectedRoute = nil
            selectedSegment = nil
          }
          Task { await store.deleteRoute(r) }
        }
        routeToDelete = nil
      }
    } message: {
      if let r = routeToDelete {
        Text("确定永久删除 \(r.displayTime)（\(r.segmentCount) 分钟，\(String(format: "%.0f MB", r.totalMb))）的所有录像吗？")
      }
    }
  }

  private var playerCard: some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 12) {
        HStack {
          Label(
            selectedSegment != nil
              ? "\(selectedRoute?.displayTime ?? "") · 第 \(selectedSegment!.index) 分"
              : "选择一段行程预览",
            systemImage: "video.fill"
          )
          .font(.system(size: 14, weight: .semibold))
          .foregroundStyle(Theme.textPrimary)
          .lineLimit(1)
          Spacer()
          if selectedSegment != nil {
            Button {
              isFastPlay.toggle()
              player.rate = isFastPlay ? 2.0 : 1.0
              store.hapticLight()
            } label: {
              Text(isFastPlay ? "2× 速" : "1× 速")
                .font(.system(size: 12, weight: .bold).monospacedDigit())
                .foregroundStyle(isFastPlay ? .white : Theme.textSecondary)
                .padding(.horizontal, 10)
                .padding(.vertical, 5)
                .background(Capsule().fill(isFastPlay ? Theme.blue : Theme.cardElevated))
            }
            .buttonStyle(.plain)
          }
        }

        ZStack {
          VideoPlayer(player: player)
            .frame(height: 215)
            .clipShape(RoundedRectangle(cornerRadius: 12, style: .continuous))
          if selectedSegment == nil {
            RoundedRectangle(cornerRadius: 12, style: .continuous)
              .fill(Color.black.opacity(0.65))
              .frame(height: 215)
              .overlay(
                VStack(spacing: 8) {
                  Image(systemName: "play.circle.fill")
                    .font(.system(size: 38))
                    .foregroundStyle(Theme.textSecondary)
                  Text("点击下方行程即可三视角自动连播")
                    .font(.system(size: 13))
                    .foregroundStyle(Theme.textSecondary)
                }
              )
          } else if isSwitchingAngle {
            RoundedRectangle(cornerRadius: 12, style: .continuous)
              .fill(Color.black.opacity(0.45))
              .frame(height: 215)
              .overlay(
                VStack(spacing: 8) {
                  ProgressView().tint(selectedAngle.accentColor).scaleEffect(1.1)
                  Text("正在切换 \(selectedAngle.title) 视角...")
                    .font(.system(size: 12, weight: .medium))
                    .foregroundStyle(.white)
                }
              )
          }
        }

        // 3-Angle Camera Switcher
        HStack(spacing: 8) {
          ForEach(DashcamAngle.allCases) { angle in
            let available = selectedSegment?.cameras.contains(angle.rawValue) ?? (angle == .front)
            let isSelected = selectedAngle == angle && selectedSegment != nil
            Button {
              switchAngle(angle)
            } label: {
              HStack(spacing: 6) {
                Image(systemName: angle.icon)
                  .font(.system(size: 13, weight: .semibold))
                Text(angle.title)
                  .font(.system(size: 13, weight: .semibold))
              }
              .foregroundStyle(
                !available ? Theme.textSecondary.opacity(0.35)
                  : (isSelected ? .white : Theme.textSecondary)
              )
              .frame(maxWidth: .infinity)
              .padding(.vertical, 9)
              .background(
                RoundedRectangle(cornerRadius: 10, style: .continuous)
                  .fill(isSelected ? angle.accentColor : Theme.cardElevated.opacity(available ? 0.85 : 0.35))
              )
            }
            .buttonStyle(.plain)
            .disabled(selectedSegment == nil || !available)
          }
        }
        .animation(.spring(response: 0.25, dampingFraction: 0.85), value: selectedAngle)

        if let route = selectedRoute {
          ScrollView(.horizontal, showsIndicators: false) {
            HStack(spacing: 8) {
              ForEach(route.segments) { seg in
                let isSel = selectedSegment?.id == seg.id
                Button {
                  playSegment(seg, angle: selectedAngle, preserveTime: false)
                } label: {
                  Text("第 \(seg.index) 分")
                    .font(.system(size: 12, weight: isSel ? .semibold : .medium).monospacedDigit())
                    .foregroundStyle(isSel ? .white : Theme.textSecondary)
                    .padding(.horizontal, 11)
                    .padding(.vertical, 6)
                    .background(
                      Capsule().fill(isSel ? Theme.blue : Theme.cardElevated)
                    )
                }
                .buttonStyle(.plain)
              }
            }
          }
        }
      }
    }
  }

  private func exportCard(route: DashcamRoute, seg: DashcamSegment) -> some View {
    let secInt = Int(currentPlaySec)
    let timeTag = String(format: "%02d:%02d", seg.index, secInt)
    return GlassCard {
      VStack(alignment: .leading, spacing: 12) {
        HStack {
          Label("从当前进度向后导出", systemImage: "scissors")
            .font(.system(size: 14, weight: .semibold))
            .foregroundStyle(Theme.textPrimary)
          Spacer()
          let curIdx = exportDurations.firstIndex(of: exportMinutes) ?? 0
          PillSegmentPicker(options: exportDurations.map { "\($0)分" }, selection: curIdx) { idx in
            store.hapticLight()
            exportMinutes = exportDurations[idx]
          }
        }

        if let prog = store.downloadProgress {
          VStack(alignment: .leading, spacing: 6) {
            Text(store.downloadLabel ?? "正在封装并下载...")
              .font(.system(size: 12))
              .foregroundStyle(Theme.textSecondary)
            ProgressView(value: prog)
              .tint(Theme.accent)
          }
        } else {
          Button {
            Task {
              await store.downloadClipAndSaveToPhotos(
                route: route.route,
                startSeg: seg.index,
                offsetSec: currentPlaySec,
                durationMinutes: exportMinutes,
                camera: selectedAngle.rawValue,
                label: "\(selectedAngle.title)后 \(exportMinutes) 分钟（起 \(timeTag)）"
              )
            }
          } label: {
            HStack(spacing: 8) {
              Image(systemName: "square.and.arrow.down.fill")
                .font(.system(size: 15, weight: .semibold))
              Text("从 \(timeTag) 导出后 \(exportMinutes) 分钟「\(selectedAngle.title)」到相册")
                .font(.system(size: 14, weight: .semibold).monospacedDigit())
                .lineLimit(1)
                .minimumScaleFactor(0.85)
            }
            .foregroundStyle(.white)
            .frame(maxWidth: .infinity)
            .padding(.vertical, 12)
            .background(
              RoundedRectangle(cornerRadius: 12, style: .continuous)
                .fill(selectedAngle.accentColor)
            )
          }
          .buttonStyle(.plain)
          .disabled(!seg.cameras.contains(selectedAngle.rawValue))
        }
      }
    }
  }

  private var routesCard: some View {
    GlassCard {
      VStack(alignment: .leading, spacing: 12) {
        HStack {
          Label("行车记录行程", systemImage: "list.bullet.rectangle.portrait")
            .font(.system(size: 15, weight: .semibold))
            .foregroundStyle(Theme.textPrimary)
          Spacer()
          if let newest = store.routes.first, let lastSeg = newest.segments.last, store.downloadProgress == nil {
            Button {
              Task {
                await store.downloadAndSaveToPhotos(
                  segment: lastSeg.name,
                  camera: "fcamera",
                  label: "最新 1 分钟前摄"
                )
              }
            } label: {
              HStack(spacing: 4) {
                Image(systemName: "bolt.fill").font(.system(size: 11))
                Text("快存最新1分").font(.system(size: 12, weight: .semibold))
              }
              .foregroundStyle(Theme.accent)
              .padding(.horizontal, 9)
              .padding(.vertical, 5)
              .background(Capsule().fill(Theme.accent.opacity(0.15)))
            }
            .buttonStyle(.plain)
          }
          if store.isLoadingRoutes {
            ProgressView().tint(Theme.accent).scaleEffect(0.8)
          } else {
            Button("刷新") {
              store.hapticLight()
              Task { await store.refreshRoutes() }
            }
            .font(.system(size: 13, weight: .semibold))
            .foregroundStyle(Theme.blue)
          }
        }

        if store.routes.isEmpty && !store.isLoadingRoutes {
          Text("暂无记录仪行程，请下拉刷新或检查连接")
            .font(.system(size: 13))
            .foregroundStyle(Theme.textSecondary)
            .frame(maxWidth: .infinity, minHeight: 64)
        } else {
          ForEach(store.routes) { route in
            let isCurrent = selectedRoute?.id == route.id
            HStack(spacing: 10) {
              Button {
                selectRoute(route)
              } label: {
                HStack(spacing: 12) {
                  Image(systemName: isCurrent ? "play.circle.fill" : "film")
                    .font(.system(size: 20))
                    .foregroundStyle(isCurrent ? Theme.accent : Theme.blue)
                    .frame(width: 30)
                  VStack(alignment: .leading, spacing: 3) {
                    Text("\(route.displayTime) · \(route.segmentCount) 分钟")
                      .font(.system(size: 14, weight: .semibold))
                      .foregroundStyle(Theme.textPrimary)
                    Text("\(route.route) · \(String(format: "%.1f MB", route.totalMb))")
                      .font(.system(size: 11, design: .monospaced))
                      .foregroundStyle(Theme.textSecondary)
                  }
                  Spacer()
                }
              }
              .buttonStyle(.plain)

              Button {
                store.hapticLight()
                routeToDelete = route
              } label: {
                Image(systemName: "trash")
                  .font(.system(size: 13))
                  .foregroundStyle(Theme.red.opacity(0.85))
                  .padding(7)
                  .background(Circle().fill(Theme.red.opacity(0.14)))
              }
              .buttonStyle(.plain)
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 10)
            .background(
              RoundedRectangle(cornerRadius: 12, style: .continuous)
                .fill(isCurrent ? Theme.blue.opacity(0.16) : Theme.cardElevated.opacity(0.65))
            )
          }
        }
      }
    }
  }

  private func selectRoute(_ route: DashcamRoute) {
    store.hapticLight()
    selectedRoute = route
    if let lastSeg = route.segments.last {
      let angle: DashcamAngle = lastSeg.cameras.contains(selectedAngle.rawValue) ? selectedAngle : .front
      playSegment(lastSeg, angle: angle, preserveTime: false)
    }
  }

  private func switchAngle(_ angle: DashcamAngle) {
    guard let seg = selectedSegment, angle != selectedAngle else { return }
    playSegment(seg, angle: angle, preserveTime: true)
  }

  private func advanceToNextSegment() {
    guard let route = selectedRoute, let cur = selectedSegment else { return }
    if let idx = route.segments.firstIndex(where: { $0.id == cur.id }), idx + 1 < route.segments.count {
      let nextSeg = route.segments[idx + 1]
      playSegment(nextSeg, angle: selectedAngle, preserveTime: false)
    }
  }

  private func playSegment(_ seg: DashcamSegment, angle: DashcamAngle, preserveTime: Bool) {
    store.hapticLight()
    let prevTime = preserveTime ? player.currentTime() : .zero
    selectedSegment = seg
    selectedAngle = angle
    if !preserveTime {
      currentPlaySec = 0.0
    }

    let url: URL?
    if angle == .front && seg.hasQcamera {
      url = store.hlsURL(for: seg.name)
    } else {
      url = store.mp4URL(segment: seg.name, camera: angle.rawValue)
    }
    guard let playURL = url else { return }

    isSwitchingAngle = true
    let cookies = HTTPCookieStorage.shared.cookies(for: playURL) ?? []
    let asset = AVURLAsset(url: playURL, options: [AVURLAssetHTTPCookiesKey: cookies])
    let item = AVPlayerItem(asset: asset)
    player.replaceCurrentItem(with: item)
    if preserveTime && prevTime.isValid && prevTime.seconds > 0.5 {
      player.seek(to: prevTime, toleranceBefore: .init(seconds: 0.5, preferredTimescale: 600),
                  toleranceAfter: .init(seconds: 0.5, preferredTimescale: 600))
    }
    player.play()
    if isFastPlay {
      player.rate = 2.0
    }
    Task {
      try? await Task.sleep(nanoseconds: 450_000_000)
      isSwitchingAngle = false
    }
  }
}
