import Foundation
import Photos
import SwiftUI
import UIKit

@MainActor
final class C4Store: ObservableObject {
  @AppStorage("c4_base_url") var baseURL: String = "http://192.168.43.1:8088"

  @Published var status: C4Status?
  @Published var config: C4Config?
  @Published var models: C4ModelsResponse?
  @Published var routes: [DashcamRoute] = []
  @Published var connected = false
  @Published var lastError: String?
  @Published var toastMessage: String?
  @Published var isLoadingRoutes = false
  @Published var downloadProgress: Double?
  @Published var downloadLabel: String?

  let bonjour = BonjourDiscovery()
  private var pollTask: Task<Void, Never>?
  private var toastTask: Task<Void, Never>?
  private let session: URLSession

  init() {
    let cfg = URLSessionConfiguration.default
    cfg.httpMaximumConnectionsPerHost = 4
    cfg.timeoutIntervalForRequest = 4.0
    cfg.timeoutIntervalForResource = 120.0
    cfg.waitsForConnectivity = false
    self.session = URLSession(configuration: cfg)
  }

  @Published var paused = false
  @Published var diagnostics: GPUReport?
  @Published var active = false
  @Published var connectionHint = ""
  var tab = 0
  var showingGPU = false
  var parked: Bool { active && connected && status?.isOffroad == true && !paused }
  private var pending: [String: Any] = [:]
  private var saving = false
  private var revision = 0
  private var generation = 0
  private var statusID = 0
  private var downloadID: UUID?
  private var transfer: URLSession?

  func companion<T: Decodable>(_ path: String, _ body: [String: Any]? = nil) async throws -> T {
    guard parked, let url = URL(string: baseURL + "/api/" + path) else { throw CompanionError("请停车连接 C4") }
    let id = generation
    var request = URLRequest(url: url, cachePolicy: .reloadIgnoringLocalCacheData, timeoutInterval: 30)
    if let body {
      request.httpMethod = "POST"
      request.setValue("application/json", forHTTPHeaderField: "Content-Type")
      request.httpBody = try JSONSerialization.data(withJSONObject: body)
    }
    let (data, response) = try await session.data(for: request)
    guard id == generation, parked, !Task.isCancelled else { throw CancellationError() }
    guard (response as? HTTPURLResponse)?.statusCode == 200 else {
      if (response as? HTTPURLResponse)?.statusCode == 404 { throw CompanionError("此功能需要同步更新 C4 服务至 1.2") }
      let obj = try? JSONSerialization.jsonObject(with: data) as? [String: Any]
      throw CompanionError(obj?["error"] as? String ?? "请求失败，请结束行程后重试")
    }
    return try JSONDecoder().decode(T.self, from: data)
  }

  private func clear() {
    connected = false
    status = nil
    config = nil
    models = nil
    diagnostics = nil
    routes = []
    pending = [:]
    transfer?.invalidateAndCancel()
  }

  func start() {
    active = true
    guard !paused else { return }
    if !bonjour.isSearching { bonjour.start() }
    pollTask?.cancel()
    pollTask = Task {
      await refreshAll()
      while !Task.isCancelled && !paused {
        let seconds: UInt64 = !connected ? 10 : showingGPU ? 3 : tab == 0 ? 5 : 15
        try? await Task.sleep(nanoseconds: seconds * 1_000_000_000)
        guard !Task.isCancelled, active, !paused else { return }
        if tab == 0 || showingGPU || !connected {
          await refreshStatus()
        } else {
          await checkAccess()
        }
      }
    }
  }

  func stop() {
    active = false
    generation += 1
    pollTask?.cancel()
    bonjour.stop()
    clear()
  }

  func reconnect() {
    paused = false
    connectionHint = ""
    start()
  }

  func changeTab(_ index: Int) {
    tab = index
    if !paused && active { start() }
  }

  private func checkAccess() async {
    guard let url = URL(string: "\(baseURL)/api/status?fields=access") else { return }
    let id = generation
    do {
      let (data, response) = try await session.data(from: url)
      guard id == generation, !Task.isCancelled, accept(response) else { return }
      let obj = try JSONSerialization.jsonObject(with: data) as? [String: Any]
      if (obj?["is_offroad"] as? Bool) != status?.isOffroad { await refreshAll() }
    } catch { if id == generation && !Task.isCancelled { clear() } }
  }

  private func accept(_ response: URLResponse) -> Bool {
    guard let http = response as? HTTPURLResponse else { return false }
    if http.statusCode == 423 || http.statusCode == 401 {
      paused = true
      if http.statusCode == 423 { bonjour.stop() }
      generation += 1
      pollTask?.cancel()
      clear()
      connectionHint = http.statusCode == 423 ? "交互已锁定，停车后重新连接" : "C4 拒绝连接，请检查服务版本"
      lastError = connectionHint
    }
    return http.statusCode == 200
  }

  @Published private(set) var accessBusy = false

  func access(_ action: String, _ body: [String: Any] = [:]) async {
    guard active, !accessBusy, let url = URL(string: "\(baseURL)/api/\(action)") else { return }
    accessBusy = true
    defer { accessBusy = false }
    let id = generation
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: body)
      let (_, response) = try await session.data(for: req)
      guard id == generation else { return }
      guard accept(response) else { showToast("操作失败，请确认停车状态"); return }
      reconnect()
    } catch {
      if id == generation { connectionHint = "未收到 C4 响应，请检查局域网权限和设备地址" }
    }
  }

  func showToast(_ msg: String) {
    toastTask?.cancel()
    withAnimation(.spring(response: 0.3, dampingFraction: 0.85)) {
      toastMessage = msg
    }
    toastTask = Task {
      try? await Task.sleep(nanoseconds: 2_300_000_000)
      if !Task.isCancelled {
        withAnimation(.easeOut(duration: 0.25)) {
          toastMessage = nil
        }
      }
    }
  }

  func hapticLight() {
    UIImpactFeedbackGenerator(style: .light).impactOccurred()
  }

  func hapticSuccess() {
    UINotificationFeedbackGenerator().notificationOccurred(.success)
  }

  func hapticError() {
    UINotificationFeedbackGenerator().notificationOccurred(.error)
  }

  func setHost(_ raw: String) async {
    var trimmed = raw.trimmingCharacters(in: .whitespacesAndNewlines)
    if trimmed.isEmpty { return }
    if !trimmed.hasPrefix("http://") && !trimmed.hasPrefix("https://") {
      trimmed = "http://\(trimmed)"
    }
    guard var parts = URLComponents(string: trimmed), parts.host != nil, parts.user == nil,
          parts.password == nil, parts.query == nil, parts.fragment == nil, ["","/"].contains(parts.path)
    else { connectionHint = "地址格式错误"; return }
    parts.path = ""
    if parts.port == nil { parts.port = 8088 }
    guard let host = parts.string else { return }
    generation += 1
    clear()
    baseURL = host
    reconnect()
  }

  func refreshAll() async {
    await refreshStatus()
    if parked && !Task.isCancelled {
      if tab == 2 { if !isLoadingRoutes { await refreshRoutes() } }
      else if tab == 0 || tab == 1 {
        await refreshConfig()
        if tab == 1 { await refreshModels() }
      }
    }
  }

  private var refreshingEpoch: Int?
  func refreshStatus() async {
    guard refreshingEpoch != generation else { return }
    refreshingEpoch = generation
    let requestGeneration = generation
    defer { if refreshingEpoch == requestGeneration { refreshingEpoch = nil } }
    guard active, !paused, let url = URL(string: "\(baseURL)/api/status") else { return }
    statusID += 1
    let id = statusID, epoch = generation
    do {
      let (data, resp) = try await session.data(from: url)
      guard id == statusID, epoch == generation, !Task.isCancelled else { return }
      guard accept(resp) else { clear(); return }
      let decoded = try JSONDecoder().decode(C4Status.self, from: data)
      guard decoded.driveSync != nil else {
        clear()
        paused = true
        connectionHint = "请先更新 C4 服务"
        return
      }
      if !decoded.isOffroad {
        config = nil
        models = nil
        routes = []
        pending = [:]
        transfer?.invalidateAndCancel()
      }
      status = decoded
      connected = true
      lastError = nil
      if showingGPU { await refreshGPU() }
    } catch {
      guard id == statusID, epoch == generation, !Task.isCancelled else { return }
      clear()
      lastError = error.localizedDescription
    }
  }

  func refreshGPU() async {
    guard active, connected, !paused, let url = URL(string: "\(baseURL)/api/gpu") else { return }
    let id = generation
    do {
      let (data, response) = try await session.data(from: url)
      guard id == generation, accept(response) else { return }
      diagnostics = try JSONDecoder().decode(GPUReport.self, from: data)
    } catch { diagnostics = nil }
  }

  func refreshConfig() async {
    let rev = revision
    let epoch = generation
    guard !saving, parked, let url = URL(string: "\(baseURL)/api/config") else { return }
    do {
      let (data, resp) = try await session.data(from: url)
      guard rev == revision, !saving, epoch == generation, accept(resp), parked else { return }
      config = try JSONDecoder().decode(C4Config.self, from: data)
    } catch {}
  }

  func refreshModels() async {
    let epoch = generation
    guard parked, let url = URL(string: "\(baseURL)/api/models") else { return }
    do {
      let (data, resp) = try await session.data(from: url)
      guard epoch == generation, accept(resp), parked else { return }
      models = try JSONDecoder().decode(C4ModelsResponse.self, from: data)
    } catch {}
  }

  func refreshRoutes() async {
    let epoch = generation
    guard parked, let url = URL(string: "\(baseURL)/api/dashcam/routes") else { return }
    isLoadingRoutes = true
    defer { isLoadingRoutes = false }
    do {
      let (data, resp) = try await session.data(from: url)
      guard epoch == generation, accept(resp), parked else { return }
      let decoded = try JSONDecoder().decode(DashcamRoutesResponse.self, from: data)
      routes = decoded.routes
    } catch {
      showToast("获取记录仪列表失败")
    }
  }

  func patchConfig(_ patch: [String: Any], toast: String = "配置已保存") async {
    guard parked, let url = URL(string: "\(baseURL)/api/config") else { return }
    pending.merge(patch) { _, new in new }
    revision += 1
    guard !saving else { return }
    saving = true
    defer { saving = false }
    let id = generation
    while parked && id == generation && !pending.isEmpty {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      do {
        req.httpBody = try JSONSerialization.data(withJSONObject: pending)
        pending = [:]
        let (data, resp) = try await session.data(for: req)
        guard id == generation, accept(resp), parked else { showToast("未保存"); return }
        config = try JSONDecoder().decode(C4Config.self, from: data)
      } catch {
        guard id == generation else { return }
        showToast("部分设置未保存，请刷新核对")
        if pending.isEmpty { await refreshConfig(); return }
      }
    }
    showToast(toast)
  }

  func selectModel(source: String, ref: String, name: String) async {
    let epoch = generation
    guard parked, let url = URL(string: "\(baseURL)/api/models/select") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["source": source, "ref": ref])
      req.timeoutInterval = 30  // the C4 checks the whole file before it switches
      let (data, resp) = try await session.data(for: req)
      guard epoch == generation, accept(resp), parked else {
        hapticError()
        let err = ((try? JSONSerialization.jsonObject(with: data) as? [String: Any])?["error"] as? String) ?? "切换模型失败"
        showToast(err)
        return
      }
      hapticSuccess()
      // the C4 also answers 200 when the files are missing or damaged: it fetches them and switches afterwards
      let switched = (try? JSONDecoder().decode(C4SelectResponse.self, from: data))?.switched ?? true
      showToast(switched ? "已切换：\(name)" : "\(name) 正在下载，完成后自动切换")
      await refreshModels()
      await refreshStatus()
    } catch {
      hapticError()
      showToast("切换失败")
    }
  }

  func systemAction(_ action: String, label: String) async {
    let epoch = generation
    guard parked, let url = URL(string: "\(baseURL)/api/system/\(action)") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["confirm": true])
      let (_, resp) = try await session.data(for: req)
      if epoch == generation, accept(resp), parked {
        hapticSuccess()
        showToast(label)
      }
    } catch {
      hapticError()
      showToast("指令发送失败")
    }
  }

  func hlsURL(for target: String) -> URL? {
    let enc = target.addingPercentEncoding(withAllowedCharacters: .urlPathAllowed) ?? target
    return URL(string: "\(baseURL)/api/dashcam/hls/\(enc).m3u8")
  }

  func mp4URL(segment: String, camera: String) -> URL? {
    let enc = segment.addingPercentEncoding(withAllowedCharacters: .urlPathAllowed) ?? segment
    return URL(string: "\(baseURL)/api/dashcam/mp4/\(enc)/\(camera).mp4")
  }

  func deleteModel(source: String, fileName: String, displayName: String) async {
    let epoch = generation
    guard parked, let url = URL(string: "\(baseURL)/api/models/delete") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["source": source, "file_name": fileName])
      let (data, resp) = try await session.data(for: req)
      guard epoch == generation, accept(resp), parked else {
        hapticError()
        let err = ((try? JSONSerialization.jsonObject(with: data) as? [String: Any])?["error"] as? String) ?? "删除失败（不能删当前模型）"
        showToast(err)
        return
      }
      let obj = (try? JSONSerialization.jsonObject(with: data) as? [String: Any]) ?? [:]
      let freed = obj["freed_mb"] as? Double ?? 0
      hapticSuccess()
      showToast("已删除 \(displayName)，释放 \(Int(freed)) MB")
      await refreshModels()
      await refreshStatus()
    } catch {
      hapticError()
      showToast("删除失败")
    }
  }

  func deleteRoute(_ route: DashcamRoute) async {
    let epoch = generation
    guard parked, let url = URL(string: "\(baseURL)/api/dashcam/delete_route") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["route": route.route])
      let (data, resp) = try await session.data(for: req)
      guard epoch == generation, accept(resp), parked else {
        hapticError()
        showToast("删除行程失败")
        return
      }
      let obj = (try? JSONSerialization.jsonObject(with: data) as? [String: Any]) ?? [:]
      let freed = obj["freed_mb"] as? Double ?? 0
      hapticSuccess()
      showToast("已删除行程，释放 \(Int(freed)) MB")
      await refreshRoutes()
      await refreshStatus()
    } catch {
      hapticError()
      showToast("删除行程失败")
    }
  }

  func downloadClipAndSaveToPhotos(
    route: String,
    startSeg: Int,
    offsetSec: Double,
    durationMinutes: Int,
    camera: String,
    label: String
  ) async {
    let encRoute = route.addingPercentEncoding(withAllowedCharacters: .urlPathAllowed) ?? route
    let durSec = max(60, min(300, durationMinutes * 60))
    let offInt = max(0, min(59.95, floor(offsetSec * 20) / 20))
    guard let url = URL(string: "\(baseURL)/api/dashcam/clip/\(encRoute)/\(camera).mp4?start_seg=\(startSeg)&offset=\(offInt)&duration=\(durSec)") else {
      return
    }
    await _streamMP4ToPhotos(url: url, label: label)
  }

  func downloadAndSaveToPhotos(segment: String, camera: String, label: String) async {
    let encSeg = segment.addingPercentEncoding(withAllowedCharacters: .urlPathAllowed) ?? segment
    guard let url = URL(string: "\(baseURL)/api/dashcam/mp4/\(encSeg)/\(camera).mp4") else { return }
    await _streamMP4ToPhotos(url: url, label: label)
  }

  private func _streamMP4ToPhotos(url: URL, label: String) async {
    guard parked, downloadID == nil else { return }
    let epoch = generation
    let auth = await PHPhotoLibrary.requestAuthorization(for: .addOnly)
    guard auth == .authorized || auth == .limited else {
      hapticError()
      showToast("请在系统设置中允许访问相册")
      return
    }

    guard parked, epoch == generation, downloadID == nil else { return }
    let id = UUID()
    downloadID = id
    downloadLabel = "正在封装并下载 \(label)..."
    downloadProgress = 0
    let cfg = URLSessionConfiguration.default
    cfg.httpMaximumConnectionsPerHost = 4
    cfg.timeoutIntervalForRequest = 90
    cfg.timeoutIntervalForResource = 900
    let client = URLSession(configuration: cfg)
    transfer = client
    let tmpURL = FileManager.default.temporaryDirectory.appendingPathComponent(id.uuidString + ".mp4")
    defer {
      client.invalidateAndCancel()
      transfer = nil
      downloadID = nil
      downloadLabel = nil
      downloadProgress = nil
      try? FileManager.default.removeItem(at: tmpURL)
    }
    do {
      let progress = VideoProgress { [weak self] value in
        Task { @MainActor in
          if self?.downloadID == id { self?.downloadProgress = value }
        }
      }
      let (file, response) = try await client.download(from: url, delegate: progress)
      defer { try? FileManager.default.removeItem(at: file) }
      guard epoch == generation, accept(response), parked, response.mimeType == "video/mp4",
            response.expectedContentLength > 0,
            Int64(try file.resourceValues(forKeys: [.fileSizeKey]).fileSize ?? 0) == response.expectedContentLength
      else { showToast("录像缺段、时长不足或停车状态已改变"); return }
      try FileManager.default.moveItem(at: file, to: tmpURL)
      downloadLabel = "正在写入 iPhone 相册..."
      downloadProgress = 0.98
      try await PHPhotoLibrary.shared().performChanges {
        PHAssetChangeRequest.creationRequestForAssetFromVideo(atFileURL: tmpURL)
      }

      hapticSuccess()
      showToast("\(label) 已保存到相册")
    } catch {
      hapticError()
      showToast("保存失败：\(error.localizedDescription)")
    }
  }
}

private final class VideoProgress: NSObject, URLSessionDownloadDelegate, @unchecked Sendable {
  private let update: @Sendable (Double) -> Void
  private var last = 0.0
  init(_ update: @escaping @Sendable (Double) -> Void) { self.update = update }
  func urlSession(_ session: URLSession, downloadTask: URLSessionDownloadTask, didFinishDownloadingTo location: URL) {}
  func urlSession(_ session: URLSession, downloadTask: URLSessionDownloadTask, didWriteData bytesWritten: Int64,
                  totalBytesWritten: Int64, totalBytesExpectedToWrite: Int64) {
    let now = ProcessInfo.processInfo.systemUptime
    guard totalBytesExpectedToWrite > 0, now - last > 0.2 else { return }
    last = now
    update(min(0.95, Double(totalBytesWritten) / Double(totalBytesExpectedToWrite)))
  }
}
