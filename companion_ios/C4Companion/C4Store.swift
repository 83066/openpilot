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
    cfg.timeoutIntervalForRequest = 4.0
    cfg.timeoutIntervalForResource = 120.0
    cfg.waitsForConnectivity = false
    self.session = URLSession(configuration: cfg)
  }

  func start() {
    bonjour.start()
    pollTask?.cancel()
    pollTask = Task {
      await refreshAll()
      while !Task.isCancelled {
        try? await Task.sleep(nanoseconds: 3_000_000_000)
        await refreshStatus()
        if !connected, let first = bonjour.devices.first, first.baseURL != baseURL {
          if await probe(urlString: first.baseURL) {
            baseURL = first.baseURL
            showToast("已通过 Bonjour 自动连接 \(first.host)")
            await refreshAll()
          }
        }
      }
    }
  }

  func stop() {
    pollTask?.cancel()
    bonjour.stop()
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

  func probe(urlString: String) async -> Bool {
    guard let url = URL(string: "\(urlString)/api/status") else { return false }
    do {
      let (_, resp) = try await session.data(from: url)
      return (resp as? HTTPURLResponse)?.statusCode == 200
    } catch {
      return false
    }
  }

  func setHost(_ raw: String) async {
    var trimmed = raw.trimmingCharacters(in: .whitespacesAndNewlines)
    if trimmed.isEmpty { return }
    if !trimmed.hasPrefix("http://") && !trimmed.hasPrefix("https://") {
      trimmed = "http://\(trimmed)"
    }
    if !trimmed.dropFirst(7).contains(":") {
      trimmed += ":8088"
    }
    while trimmed.hasSuffix("/") { trimmed.removeLast() }
    baseURL = trimmed
    hapticLight()
    await refreshAll()
    if connected {
      hapticSuccess()
      showToast("已连接到 \(trimmed)")
    } else {
      hapticError()
      showToast("无法连接到 \(trimmed)")
    }
  }

  func refreshAll() async {
    async let s: () = refreshStatus()
    async let c: () = refreshConfig()
    async let m: () = refreshModels()
    _ = await (s, c, m)
  }

  func refreshStatus() async {
    guard let url = URL(string: "\(baseURL)/api/status") else { return }
    do {
      let (data, resp) = try await session.data(from: url)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else {
        connected = false
        return
      }
      let decoded = try JSONDecoder().decode(C4Status.self, from: data)
      status = decoded
      connected = true
      lastError = nil
    } catch {
      connected = false
      lastError = error.localizedDescription
    }
  }

  func refreshConfig() async {
    guard let url = URL(string: "\(baseURL)/api/config") else { return }
    do {
      let (data, resp) = try await session.data(from: url)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else { return }
      config = try JSONDecoder().decode(C4Config.self, from: data)
    } catch {}
  }

  func refreshModels() async {
    guard let url = URL(string: "\(baseURL)/api/models") else { return }
    do {
      let (data, resp) = try await session.data(from: url)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else { return }
      models = try JSONDecoder().decode(C4ModelsResponse.self, from: data)
    } catch {}
  }

  func refreshRoutes() async {
    guard let url = URL(string: "\(baseURL)/api/dashcam/routes") else { return }
    isLoadingRoutes = true
    defer { isLoadingRoutes = false }
    do {
      let (data, resp) = try await session.data(from: url)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else { return }
      let decoded = try JSONDecoder().decode(DashcamRoutesResponse.self, from: data)
      routes = decoded.routes
    } catch {
      showToast("获取记录仪列表失败")
    }
  }

  func patchConfig(_ patch: [String: Any], toast: String = "配置已保存") async {
    guard let url = URL(string: "\(baseURL)/api/config") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: patch)
      let (data, resp) = try await session.data(for: req)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else {
        hapticError()
        showToast("保存失败")
        return
      }
      config = try JSONDecoder().decode(C4Config.self, from: data)
      hapticSuccess()
      showToast(toast)
      await refreshStatus()
    } catch {
      hapticError()
      showToast("网络错误")
    }
  }

  func selectModel(source: String, ref: String, name: String) async {
    guard let url = URL(string: "\(baseURL)/api/models/select") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["source": source, "ref": ref])
      let (_, resp) = try await session.data(for: req)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else {
        hapticError()
        showToast("切换模型失败")
        return
      }
      hapticSuccess()
      showToast("已切换：\(name)")
      await refreshModels()
      await refreshStatus()
    } catch {
      hapticError()
      showToast("切换失败")
    }
  }

  func systemAction(_ action: String, label: String) async {
    guard let url = URL(string: "\(baseURL)/api/system/\(action)") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["confirm": true])
      let (_, resp) = try await session.data(for: req)
      if (resp as? HTTPURLResponse)?.statusCode == 200 {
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
    guard let url = URL(string: "\(baseURL)/api/models/delete") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["source": source, "file_name": fileName])
      let (data, resp) = try await session.data(for: req)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else {
        hapticError()
        showToast("删除失败（不能删当前模型）")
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
    guard let url = URL(string: "\(baseURL)/api/dashcam/delete_route") else { return }
    hapticLight()
    do {
      var req = URLRequest(url: url)
      req.httpMethod = "POST"
      req.setValue("application/json", forHTTPHeaderField: "Content-Type")
      req.httpBody = try JSONSerialization.data(withJSONObject: ["route": route.route])
      let (data, resp) = try await session.data(for: req)
      guard (resp as? HTTPURLResponse)?.statusCode == 200 else {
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
    let offInt = max(0, min(59, Int(offsetSec)))
    guard let url = URL(string: "\(baseURL)/api/dashcam/clip/\(encRoute)/\(camera).mp4?start_seg=\(startSeg)&offset=\(offInt)&duration=\(durSec)") else {
      return
    }
    await _streamMP4ToPhotos(url: url, fileName: "\(route)_s\(startSeg)_\(durationMinutes)m_\(camera).mp4", label: label)
  }

  func downloadAndSaveToPhotos(segment: String, camera: String, label: String) async {
    let encSeg = segment.addingPercentEncoding(withAllowedCharacters: .urlPathAllowed) ?? segment
    guard let url = URL(string: "\(baseURL)/api/dashcam/mp4/\(encSeg)/\(camera).mp4") else { return }
    await _streamMP4ToPhotos(url: url, fileName: "\(segment)_\(camera).mp4", label: label)
  }

  private func _streamMP4ToPhotos(url: URL, fileName: String, label: String) async {
    let auth = await PHPhotoLibrary.requestAuthorization(for: .addOnly)
    guard auth == .authorized || auth == .limited else {
      hapticError()
      showToast("请在系统设置中允许访问相册")
      return
    }

    hapticLight()
    downloadLabel = "正在封装并下载 \(label)..."
    downloadProgress = 0.05

    do {
      let (asyncBytes, resp) = try await session.bytes(from: url)
      guard let http = resp as? HTTPURLResponse, http.statusCode == 200 else {
        throw URLError(.badServerResponse)
      }
      let expected = Double(max(http.expectedContentLength, 1))
      let tmpURL = FileManager.default.temporaryDirectory.appendingPathComponent(fileName)
      if FileManager.default.fileExists(atPath: tmpURL.path) {
        try? FileManager.default.removeItem(at: tmpURL)
      }
      FileManager.default.createFile(atPath: tmpURL.path, contents: nil)
      let handle = try FileHandle(forWritingTo: tmpURL)
      var received: Double = 0
      var buf = Data()
      buf.reserveCapacity(256 * 1024)
      for try await byte in asyncBytes {
        buf.append(byte)
        if buf.count >= 128 * 1024 {
          try handle.write(contentsOf: buf)
          received += Double(buf.count)
          buf.removeAll(keepingCapacity: true)
          downloadProgress = min(0.95, received / expected)
        }
      }
      if !buf.isEmpty {
        try handle.write(contentsOf: buf)
      }
      try handle.close()

      downloadLabel = "正在写入 iPhone 相册..."
      downloadProgress = 0.98
      try await PHPhotoLibrary.shared().performChanges {
        PHAssetChangeRequest.creationRequestForAssetFromVideo(atFileURL: tmpURL)
      }
      try? FileManager.default.removeItem(at: tmpURL)
      downloadProgress = nil
      downloadLabel = nil
      hapticSuccess()
      showToast("\(label) 已保存到相册")
    } catch {
      downloadProgress = nil
      downloadLabel = nil
      hapticError()
      showToast("保存失败：\(error.localizedDescription)")
    }
  }
}
