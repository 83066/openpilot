import SwiftUI
import Charts
import CryptoKit
import AVKit

struct CompanionError: LocalizedError {
  let message: String
  init(_ message: String) { self.message = message }
  var errorDescription: String? { message }
}

private struct Reply: Decodable { let ok: Bool }
private func sizeText(_ bytes: Int64) -> String {
  ByteCountFormatter.string(fromByteCount: bytes, countStyle: .file)
}
private func number(_ value: Double?, unit: String = "") -> String {
  guard let value else { return "—" }
  return value.formatted(.number.precision(.fractionLength(0...2))) + unit
}
private func shareJSON<T: Encodable>(_ value: T, _ name: String) throws -> URL {
  let url = FileManager.default.temporaryDirectory.appendingPathComponent(name + ".json")
  let enc = JSONEncoder()
  enc.outputFormatting = [.prettyPrinted, .sortedKeys]
  try enc.encode(value).write(to: url, options: [.atomic, .completeFileProtection])
  return url
}

struct ProbeView: View {
  let radar: P4Status
  var body: some View {
    GlassCard {
      VStack(spacing: 12) {
        HStack {
          Label("十二探头", systemImage: "sensor.tag.radiowaves.forward")
          Spacer()
          Text(number(radar.hz, unit: " Hz") + " · " + number(radar.gap, unit: " ms"))
        }.font(.subheadline)
        probes("前", radar.front)
        Image(systemName: "car.top.fill").font(.title).foregroundStyle(Theme.accent)
        probes("后", radar.rear)
        Text("单位 cm · — 表示失效或未上报，仅供记录回顾").font(.caption).foregroundStyle(.secondary)
      }
    }
  }
  private func probes(_ label: String, _ list: [Int?]?) -> some View {
    HStack {
      Text(label)
      ForEach(0..<6, id: \.self) { i in
        let value: Int? = (list?.count == 6) ? list?[i] : nil
        Text(value.map(String.init) ?? "—").monospacedDigit().frame(maxWidth: .infinity)
          .padding(.vertical, 8).background((value == nil ? Color.gray : (value! < 60 ? .orange : Theme.accent)).opacity(0.2), in: RoundedRectangle(cornerRadius: 8))
      }
    }.font(.caption)
  }
}

private struct RouteList: Decodable { let rows: [Trip]; let more: Bool }
private struct Trip: Decodable, Identifiable {
  let route: String
  var id: String { route }
  let start, end, count: Int
  let size: Int64
  let mtime: Double
  let gaps: Bool
}
private struct Point: Decodable { let second: Int; let speed: Double }
private struct Event: Decodable { let second: Int; let kind: String }
private struct Segment: Decodable {
  let complete: Bool
  let seconds, peak, meters, opSeconds, manualSeconds: Double?
  let series: [Point]
  let events: [Event]
}
private struct Job: Decodable {
  let id, state: String
  let done, total: Int
  let size: Int64?
  let sha256, error: String?
  let missing: [String]?
}

private struct LogPreview: Decodable {
  let token: String
  let routes, files, skipped: Int
  let size: Int64
}

private struct LogResult: Decodable {
  let routes, removed, skipped: Int
  let freed: Int64
}

struct LogsView: View {
  @EnvironmentObject var store: C4Store
  @State private var rows: [Trip] = []
  @State private var more = false
  @State private var loading = false
  @State private var search = ""
  @State private var message = ""
  @State private var selecting = false
  @State private var selected = Set<String>()
  @State private var preview: LogPreview?
  @State private var confirm = false
  @State private var all = false
  @State private var host = ""
  @State private var result = ""

  private var visible: [Trip] {
    rows.filter { search.isEmpty || $0.route.localizedCaseInsensitiveContains(search) }
  }

  var body: some View {
    List {
      Section {
        if (store.status?.companionAPI ?? 0) >= 15 {
          Button {
            selecting.toggle()
            selected.removeAll()
            result = ""
          } label: {
            Label(selecting ? "取消选择" : "选择行程",systemImage:selecting ? "xmark.circle" : "checkmark.circle")
          }.disabled(loading)
          if selecting { controls }
        }
        Label("仅显示已结束的日志，按行程编号倒序", systemImage:"lock.shield").font(.footnote)
        if !message.isEmpty { Text(message).foregroundStyle(.orange) }
        if !result.isEmpty { Text(result).font(.callout) }
        if rows.isEmpty && !loading && message.isEmpty { Text("没有可读取的行程") }
      }
      ForEach(visible) { row in
        if selecting {
          Button {
            if !selected.insert(row.id).inserted { selected.remove(row.id) }
          } label: {
            HStack {
              Image(systemName:selected.contains(row.id) ? "checkmark.circle.fill" : "circle")
                .foregroundStyle(Theme.accent)
              tripLabel(row)
            }.contentShape(Rectangle())
          }.buttonStyle(.plain).disabled(loading)
        } else {
          NavigationLink { TripView(trip:row) } label: { tripLabel(row) }
        }
      }
      if loading { ProgressView() }
      if more { Button("加载更多") { Task { await load(false) } }.disabled(loading) }
      Text("时间取自设备文件，校时前可能不准。导出不会上传到云端。").font(.footnote).foregroundStyle(.secondary)
    }
    .searchable(text:$search,prompt:"搜索已加载的行程编号")
    .task(id:store.baseURL) {
      rows = []
      selected.removeAll()
      selecting = false
      confirm = false
      result = ""
      await load(true)
    }
    .refreshable { await load(true) }
    .alert(all ? "永久删除全部可清理日志？" : "永久删除选中日志？", isPresented:$confirm, presenting:preview) { p in
      Button("删除 \(p.routes) 趟日志",role:.destructive) { Task { await remove(p) } }
      Button("取消",role:.cancel) {}
    } message: { p in
      Text("\(all ? "包括所有未加载的分页。" : "")共 \(p.files) 个文件，约 \(sizeText(p.size))，已排除 \(p.skipped) 趟。仅删除 C4 的 rlog 和 qlog，保留视频及其他记录。删除后无法恢复。")
    }
  }

  private var controls: some View {
    Group {
      Button(selected.isEmpty ? "全选当前列表" : "清空选择") {
        if selected.isEmpty { selected = Set(visible.map(\.id)) } else { selected.removeAll() }
      }.disabled(loading || (visible.isEmpty && selected.isEmpty))
      Button("删除已选 · \(selected.count) 趟",role:.destructive) {
        Task { await prepare(false) }
      }.disabled(loading || selected.isEmpty)
      Button("删除全部行驶日志（含所有分页）",role:.destructive) {
        Task { await prepare(true) }
      }.disabled(loading || rows.isEmpty || !search.isEmpty)
      Text("只删除 rlog 和 qlog。跳过当前行程、锁定、受保护和最近两分钟内更新的日志。清空搜索后可删除全部。")
        .font(.footnote).foregroundStyle(.secondary)
    }
  }

  private func tripLabel(_ row:Trip) -> some View {
    VStack(alignment:.leading,spacing:6) {
      HStack {
        Text(String(row.route.prefix(8)).uppercased()).font(.headline.monospaced())
        if row.gaps { Image(systemName:"exclamationmark.triangle.fill").foregroundStyle(.orange) }
        Spacer()
        Text(sizeText(row.size)).font(.subheadline)
      }
      Text(Date(timeIntervalSince1970:row.mtime).formatted() + " · \(row.count) 段").font(.caption).foregroundStyle(.secondary)
    }.padding(.vertical,4)
  }

  private func prepare(_ everything:Bool) async {
    guard !loading, store.parked, everything ? search.isEmpty : !selected.isEmpty else { return }
    loading = true
    defer { loading = false }
    message = ""
    result = ""
    host = store.baseURL
    all = everything
    do {
      var body: [String:Any] = ["scope":everything ? "all" : "selected"]
      if !everything { body["routes"] = Array(selected) }
      let p: LogPreview = try await store.companion("logs/delete-preview",body)
      guard p.routes > 0 else { message = "暂无可删除的日志，已跳过 \(p.skipped) 趟。"; return }
      preview = p
      confirm = true
    } catch { message = error.localizedDescription }
  }

  private func remove(_ p:LogPreview) async {
    guard !loading, store.parked, host == store.baseURL else { return }
    loading = true
    do {
      let r:LogResult = try await store.companion("logs/delete",["token":p.token,"confirm":true])
      result = "已删除 \(r.routes) 趟、\(r.removed) 个文件，共 \(sizeText(r.freed))。跳过或未完成 \(r.skipped + p.skipped) 趟。"
      selected.removeAll()
      selecting = false
      await store.refreshStatus()
    } catch {
      result = error.localizedDescription + " 请刷新核对已删除的行程。"
    }
    loading = false
    await load(true)
  }

  private func load(_ reset:Bool) async {
    guard !loading else { return }
    loading = true
    defer { loading = false }
    do {
      let page:RouteList = try await store.companion("logs/routes?offset=\(reset ? 0 : rows.count)")
      let known = Set(rows.map(\.id))
      rows = reset ? page.rows : rows + page.rows.filter { !known.contains($0.id) }
      more = page.more
      message = ""
    } catch { message = error.localizedDescription }
  }
}

// A verified file stays local. Each request covers a bounded range, so a
// dropped Wi-Fi connection never requires a second multi-GB allocation.
private actor ArchiveDownload {
  func run(_ base: String, _ job: Job, progress: @Sendable (Double) async -> Void) async throws -> URL {
    guard let size = job.size, size > 0, let checksum = job.sha256,
          job.id.range(of: "^[a-f0-9]{32}$", options: .regularExpression) != nil,
          let url = URL(string: base + "/api/logs/file?id=" + job.id) else { throw CompanionError("导出信息无效") }
    let dest = FileManager.default.temporaryDirectory.appendingPathComponent("C4-" + job.id + ".zip")
    guard FileManager.default.createFile(atPath: dest.path, contents: nil, attributes: [.protectionKey: FileProtectionType.complete]) else { throw CompanionError("无法创建本地文件") }
    var ok = false
    defer { if !ok { try? FileManager.default.removeItem(at: dest) } }
    let out = try FileHandle(forWritingTo: dest)
    defer { try? out.close() }
    var hash = SHA256()
    var offset: Int64 = 0
    var retries = 0
    let session = URLSession(configuration: .ephemeral)
    defer { session.invalidateAndCancel() }
    while offset < size {
      try Task.checkCancellation()
      let end = min(size-1, offset + 2097151)
      var req = URLRequest(url: url, timeoutInterval: 20)
      req.setValue("bytes=\(offset)-\(end)", forHTTPHeaderField: "Range")
      do {
        let (file, response) = try await session.download(for: req)
        defer { try? FileManager.default.removeItem(at: file) }
        guard let http = response as? HTTPURLResponse, http.statusCode == 206,
              http.value(forHTTPHeaderField: "Content-Range") == "bytes \(offset)-\(end)/\(size)" else { throw CompanionError("传输已锁定或任务已过期") }
        let data = try Data(contentsOf: file)
        guard data.count == end-offset+1 else { throw URLError(.networkConnectionLost) }
        try out.write(contentsOf: data)
        hash.update(data: data)
        offset = end+1
        retries = 0
        await progress(Double(offset)/Double(size))
      } catch let e as URLError where retries < 3 && e.code != .cancelled {
        retries += 1
        try await Task.sleep(nanoseconds: UInt64(retries)*1_000_000_000)
      }
    }
    guard hash.finalize().map({String(format:"%02x",$0)}).joined() == checksum else { throw CompanionError("校验失败，已丢弃不完整文件") }
    ok = true
    return dest
  }
}

private struct TripView: View {
  @EnvironmentObject var store: C4Store
  let trip: Trip
  @State private var start: Int
  @State private var end: Int
  @State private var mode = "quick"
  @State private var selected: Set<String> = ["qlog","shadow","speed"]
  @State private var detail: Segment?
  @State private var notice = ""
  @State private var progress = 0.0
  @State private var work: Task<Void,Never>?
  @State private var file: URL?
  @State private var token = ""
  @State private var showMovie = false
  @State private var video: AVPlayer?
  private let names = ["qlog":"精简日志", "rlog":"详细日志", "speed":"限速", "shadow":"驾驶影子", "light":"红绿灯", "p4":"P4 测距"]
  init(trip: Trip) {
    self.trip = trip
    _start = State(initialValue: trip.start)
    _end = State(initialValue: min(trip.start+239,trip.end))
  }
  var body: some View {
    Form {
      Section("选择分段 · 每段约一分钟") {
        Stepper("起始段 \(start)",value:$start,in:trip.start...trip.end)
        Stepper("结束段 \(end)",value:$end,in:start...min(trip.end,start+239))
        if trip.gaps { Label("检测到缺段或缺少日志", systemImage:"exclamationmark.triangle").foregroundStyle(.orange) }
      }.disabled(work != nil)
      if let detail { review(detail) }
      Section("导出到 iPhone") {
        Picker("内容",selection:$mode) {
          Text("快速诊断").tag("quick")
          Text("驾驶分析").tag("drive")
          Text("完整分段（已过滤）").tag("full")
          Text("自定义").tag("custom")
        }
        if mode == "custom" {
          ForEach(names.keys.sorted(), id:\.self) { key in
            Toggle(names[key]!, isOn: Binding(get: { selected.contains(key) }, set: { if $0 { selected.insert(key) } else { selected.remove(key) } }))
          }
        }
        Text("所有包包含行程摘要及导出时设备诊断。不含录像、音频、原始 CAN、精确坐标。完整分段使用消息白名单。").font(.footnote).foregroundStyle(.secondary)
      }.disabled(work != nil)
      Section {
        if work != nil {
          ProgressView(value: progress)
          Button("取消导出", role:.destructive) { cancel() }
        } else {
          Button { work = Task { await export() } } label: { Label("生成并下载", systemImage:"arrow.down.circle") }.disabled(mode == "custom" && selected.isEmpty)
        }
        if !notice.isEmpty { Text(notice).font(.footnote) }
        if let file { ShareLink(item:file) { Label("保存到文件或隔空投送",systemImage:"square.and.arrow.up") } }
      }
    }.navigationTitle(trip.route).navigationBarTitleDisplayMode(.inline)
    .onChange(of:start) { end = max($0,min(end,$0+239)) }
    .task(id:start) {
      detail = nil
      do { detail = try await store.companion("logs/segment?route=\(trip.route)&index=\(start)") }
      catch { if !Task.isCancelled { notice = error.localizedDescription } }
    }
    .sheet(isPresented:$showMovie) { VideoPlayer(player:video).onDisappear { video?.pause(); video=nil } }
    .onDisappear { cancel() }
  }
  @ViewBuilder private func review(_ d: Segment) -> some View {
    Section("起始段回顾") {
      if !d.complete { Text("日志未正常结束或缺少 qlog").foregroundStyle(.orange) }
      LabeledContent("距离 / 峰值",value:number(d.meters,unit:" m") + " · " + number(d.peak,unit:" km/h"))
      LabeledContent("辅助 / 人工时长",value:number(d.opSeconds,unit:" s")+" / "+number(d.manualSeconds,unit:" s"))
      if !d.series.isEmpty {
        Chart(d.series,id:\.second) { p in
          LineMark(x:.value("秒",p.second),y:.value("km/h",p.speed)).foregroundStyle(Theme.accent)
        }.frame(height:125)
      }
      ForEach(Array(d.events.enumerated()),id:\.offset) { _, event in
        Button { Task { await play(event.second) } } label: {
          Label("\(event.second)s · \(event.kind)",systemImage:"play.circle")
        }
      }
      Button("查看对应前摄录像") { Task { await play(0) } }
    }
  }
  private func play(_ second: Int) async {
    guard let url = store.mp4URL(segment:"\(trip.route)--\(start)",camera:"fcamera") else { return }
    let player = AVPlayer(url:url)
    video = player
    showMovie = true
    _ = await player.seek(to:CMTime(seconds:Double(second),preferredTimescale:600))
    player.play()
  }
  private func cancel() {
    work?.cancel()
    if !token.isEmpty {
      let id = token
      Task { let _: Job? = try? await store.companion("logs/cancel",["id":id]) }
    }
  }
  private func export() async {
    defer { work=nil; token="" }
    file = nil
    progress = 0
    notice = "正在生成诊断包…"
    do {
      var job: Job = try await store.companion("logs/export",["route":trip.route,"start":start,"end":end,"mode":mode,"sources":Array(selected)])
      token = job.id
      while job.state == "working" {
        try await Task.sleep(nanoseconds:1_000_000_000)
        job = try await store.companion("logs/status?id=" + token)
        progress = Double(job.done)/Double(max(job.total,1))*0.5
        notice = "整理分段 \(job.done) / \(job.total)"
      }
      guard job.state == "ready" else { throw CompanionError(job.error ?? "导出失败") }
      notice = "正在下载 " + sizeText(job.size ?? 0)
      let result = try await ArchiveDownload().run(store.baseURL,job) { fraction in
        await MainActor.run { progress = 0.5+fraction*0.5 }
      }
      try Task.checkCancellation()
      file = result
      let missing = job.missing ?? []
      notice = "SHA-256 校验通过" + (missing.isEmpty ? "" : " · 缺失或不完整 " + missing.prefix(6).joined(separator:"、"))
    } catch { notice = Task.isCancelled ? "已取消" : error.localizedDescription }
  }
}


private struct GPS: Codable {
  let state: String
  let remaining, messages: Int
  let available, fresh, fix: Bool
  let used, visible, signal, accuracy, first, lastUsed, lastVisible, lastSignal: Double?
}
private struct Fault: Codable {
  let kind, route: String
  let ts: Double
}
private struct Device: Codable {
  let branch, commit, version, update: String?
  let available, clock, ntp, backup: Bool
  let wlan0, wlan1: String
  let processes: [String:String]
  let incidents: [Fault]
  let gps: GPS
}

struct DeviceView: View {
  @EnvironmentObject var store: C4Store
  @State private var device: Device?
  @State private var error = ""
  @State private var busy = false
  @State private var confirm: String?
  @State private var report: URL?
  var body: some View {
    List {
      if !error.isEmpty { Text(error).foregroundStyle(.orange) }
      if let d = device {
        Section("设备健康") {
          LabeledContent("系统时间",value:d.ntp ? "网络已同步" : (d.clock ? "GPS 已同步" : "等待校时"))
          LabeledContent("互联网 Wi-Fi",value:d.wlan0)
          LabeledContent("专用热点接口",value:d.wlan1)
          NavigationLink { GPSView(gps:d.gps) } label: {
            LabeledContent("GPS 独立测试",value:d.gps.fix ? "已定位" : (d.gps.fresh ? "搜星中" : "未采样"))
          }
          NavigationLink("Chestnut GPU 诊断") { GPUDiagnostics() }
          if let s = store.status { LabeledContent("存储可用",value:number(s.diskFreeGb,unit:" GB")) }
        }
        Section("核心进程") {
          ForEach(d.processes.keys.sorted(),id:\.self) { name in
            let state = d.processes[name] ?? ""
            LabeledContent(name,value:state == "running" ? "运行中" : (state == "idle" ? "按需待机" : "异常"))
              .foregroundStyle(state == "failed" ? Color.orange : Color.primary)
          }
        }
        Section("本次服务启动后的事件") {
          if d.incidents.isEmpty { Text("暂无事件").foregroundStyle(.secondary) }
          ForEach(Array(d.incidents.enumerated()),id:\.offset) { _, event in
            VStack(alignment:.leading) {
              Text(event.kind)
              Text(Date(timeIntervalSince1970:event.ts).formatted() + " " + event.route).font(.caption).foregroundStyle(.secondary)
            }
          }
          Button("生成设备报告") {
            do { report = try shareJSON(d,"C4-device") } catch { self.error = error.localizedDescription }
          }
          if let report { ShareLink(item:report) }
        }
        Section("软件更新") {
          LabeledContent("Git 基线",value:(d.branch ?? "—") + " · " + String((d.commit ?? "—").prefix(9)))
          LabeledContent("版本",value:d.version ?? "—")
          LabeledContent("更新状态",value:d.update ?? "未知")
          Button("检查更新") { Task { await perform("check") } }
          if d.available { Button("下载更新") { confirm = "download" } }
          Text("仅请求检查或下载，安装与重启请在 C4 确认。Git 基线不含本机文件修改。").font(.caption)
        }
        Section("驾驶配置快照") {
          Button(d.backup ? "覆盖设备备份" : "备份到 C4") { confirm = "save" }
          if d.backup { Button("恢复上次备份") { confirm = "restore" } }
          Text("保存调校档位及驾驶开关。独立限速、预热、日志上传和 P4 开关不包含在内。").font(.caption)
        }
      } else if error.isEmpty { ProgressView() }
    }.disabled(busy)
    .confirmationDialog("确认在 C4 执行此操作？",isPresented:Binding(get:{confirm != nil},set:{if !$0 {confirm=nil}})) {
      if let action = confirm { Button("确认") { Task { await perform(action) } } }
    }.task {
      while !Task.isCancelled {
        await load()
        try? await Task.sleep(nanoseconds:5_000_000_000)
      }
    }.refreshable { await load() }
  }
  private func load() async {
    do { device = try await store.companion("device"); error = "" }
    catch { if !Task.isCancelled { device = nil; self.error = error.localizedDescription } }
  }
  private func perform(_ action: String) async {
    busy = true
    defer { busy = false }
    do {
      let _: Reply = try await store.companion(["save","restore"].contains(action) ? "backup" : "software",["action":action,"confirm":true])
      store.showToast("操作请求已完成")
      await load()
      if action == "restore" { await store.refreshConfig() }
    } catch { store.showToast(error.localizedDescription) }
  }
}

private struct GPSView: View {
  @EnvironmentObject var store: C4Store
  @State var gps: GPS
  @State private var seconds = 300
  @State private var message = ""
  @State private var report: URL?
  var body: some View {
    Form {
      Section {
        Label(gps.fix ? "已定位" : (gps.fresh ? "正在搜星" : "等待接收器数据"), systemImage:"location.north.circle.fill").font(.title3.bold())
        LabeledContent("接收器",value:gps.available ? "u-blox" : "不可用")
        LabeledContent("可见 / 参与定位",value:number(gps.visible)+" / "+number(gps.used))
        LabeledContent("最强信号",value:number(gps.signal,unit:" dB-Hz"))
        LabeledContent("水平精度",value:number(gps.accuracy,unit:" m"))
        LabeledContent("首次定位",value:number(gps.first,unit:" s"))
        LabeledContent("已采样定位消息",value:"\(gps.messages)")
      }
      Section("独立测试") {
        if gps.state == "running" {
          LabeledContent("剩余",value:"\(gps.remaining) 秒")
          Button("停止测试",role:.destructive) { Task { await request(0) } }
        } else {
          Picker("时长",selection:$seconds) {
            Text("1 分钟").tag(60); Text("5 分钟").tag(300); Text("10 分钟").tag(600)
          }.pickerStyle(.segmented)
          Button("开始独立 GPS 测试") { Task { await request(seconds) } }.disabled(!gps.available)
          if gps.state != "idle" {
            Text(gps.state == "finished" ? "测试已结束" : "测试已停止")
            LabeledContent("末次可见 / 使用",value:number(gps.lastVisible)+" / "+number(gps.lastUsed))
          }
        }
        Text("请保持停车供电并尽量靠近开阔天空。无需 P4。测试由 C4 计时，行程开始时自动交还接收器。").font(.footnote)
        if !message.isEmpty { Text(message).foregroundStyle(.orange) }
        Button("生成无坐标 GPS 报告") {
          do { report = try shareJSON(gps,"C4-GPS") } catch { message = error.localizedDescription }
        }
        if let report { ShareLink(item:report) }
      }
    }.navigationTitle("GPS 诊断").task {
      while !Task.isCancelled {
        await request(nil)
        try? await Task.sleep(nanoseconds:1_000_000_000)
      }
    }
  }
  private func request(_ duration: Int?) async {
    do {
      gps = try await store.companion("gps",duration.map { ["seconds":$0] })
      if duration != nil { report=nil; message="" }
    } catch { if !Task.isCancelled { message = error.localizedDescription } }
  }
}

private struct SpeedSettings: Codable {
  var enabled, sync, manual, protect, ahead: Bool
  var source, mode, style, offset, maximum: Int
}
private struct ProgressCell: Decodable { let samples, trips, percent: Int }
private struct Habit: Decodable { let median: Double }
private struct LiveLimit: Decodable {
  let car, stock_kph, effective_limit, target, plan_kph: Double?
  let sync_state, state: String?
}
private struct Driving: Decodable {
  var speed: SpeedSettings
  var shadow, learning: Bool
  let progress: [String:[String:ProgressCell]]
  let habits: [String:[String:Habit]]
  let live: LiveLimit
}

struct DrivingView: View {
  @EnvironmentObject var store: C4Store
  @State private var draft: Driving?
  @State private var message = ""
  @State private var saving = false
  @State private var confirm = false
  var body: some View {
    Form {
      if !message.isEmpty { Text(message).foregroundStyle(.orange) }
      if let binding = Binding($draft) {
        SpeedForm(draft: binding)
        Button("保存至 C4") { confirm = true }
        learning(binding.wrappedValue)
      } else if message.isEmpty { ProgressView() }
    }.navigationTitle("限速与学习").disabled(saving)
    .confirmationDialog("按原车限速保存？设置可能影响下一次行程的巡航目标。",isPresented:$confirm) {
      Button("确认保存") { Task { await save() } }
    }
    .task {
      do { draft = try await store.companion("driving") }
      catch { message = error.localizedDescription }
    }
  }
  @ViewBuilder private func learning(_ d:Driving) -> some View {
    ForEach(["city","express","highway"],id:\.self) { kind in
      Section(["city":"城区","express":"快速路","highway":"高速"][kind]!) {
        ForEach(["response","following","lift"],id:\.self) { task in
          let label = ["response":"起步响应","following":"跟车时距","lift":"提前收油"][task]!
          let cell = d.progress[kind]?[task]
          VStack(alignment:.leading,spacing:6) {
            LabeledContent(label,value:cell.map {"\($0.percent)%"} ?? "等待样本")
            ProgressView(value:Double(cell?.percent ?? 0),total:100)
            Text("\(cell?.trips ?? 0) 趟 · \(cell?.samples ?? 0) 样本 · 中位数 " + number(d.habits[kind]?[task]?.median,unit:task == "following" ? " s" : " m/s²"))
              .font(.caption).foregroundStyle(.secondary)
          }
        }
      }
    }
  }
  private func save() async {
    guard var d = draft else { return }
    saving = true
    defer { saving = false }
    do {
      d.speed.source = 3
      let speed = try JSONSerialization.jsonObject(with: JSONEncoder().encode(d.speed))
      draft = try await store.companion("driving",["speed":speed,"learning":d.learning,"shadow":d.shadow])
      message = ""
      store.showToast("已保存，下一行程前请核对 C4 设置")
    } catch { message = error.localizedDescription }
  }
}

private struct SpeedForm: View {
  @Binding var draft: Driving
  var body: some View {
    Section("智能道路限速") {
      Toggle("限速辅助",isOn:$draft.speed.enabled)
      LabeledContent("限速来源",value:"仅原车 CAN")
      if draft.speed.source != 3 { Text("当前设备使用旧来源，保存后切换为仅原车。").foregroundStyle(.orange) }
      Picker("控制模式",selection:$draft.speed.mode) {
        Text("仅显示").tag(0); Text("仅降速").tag(1); Text("自动升降").tag(2); Text("提速需在 C4 确认").tag(3)
      }
      Picker("自动提速节奏",selection:$draft.speed.style) {
        Text("舒适").tag(0); Text("标准").tag(1); Text("灵敏").tag(2)
      }
      Stepper("偏移 +\(draft.speed.offset) km/h",value:$draft.speed.offset,in:0...10)
      Stepper("提速上限 \(draft.speed.maximum) km/h",value:$draft.speed.maximum,in:30...130,step:5)
      Toggle("原车巡航同步",isOn:$draft.speed.sync)
      Toggle("前方预告提前减速",isOn:$draft.speed.ahead)
      Text("预告仅用于提前减速。保留驾驶员优先、异常保护及 Panda 校验。").font(.caption)
    }
    Section("限速快照 · km/h") {
      LabeledContent("原车道路限速",value:number(draft.live.car))
      LabeledContent("原车巡航设定",value:number(draft.live.stock_kph))
      LabeledContent("限速加偏移",value:number(draft.live.effective_limit))
      LabeledContent("OP 上限 / 规划目标",value:number(draft.live.target)+" / "+number(draft.live.plan_kph))
      LabeledContent("同步状态",value:draft.live.sync_state ?? "无新鲜数据")
    }
    Section("手动驾驶学习") {
      Toggle("驾驶影子记录",isOn:$draft.shadow)
      Toggle("个性化驾驶学习",isOn:$draft.learning)
      Text("关闭影子记录后暂停样本采集。进度表示样本积累，不自动改变驾驶控制。").font(.footnote)
    }
  }
}

private struct StoragePlan: Decodable {
  struct Group: Decodable { let count: Int; let size: Int64 }
  let video, cache: Group
  let token: String
}

private struct Cleared: Decodable {
  let removed, skipped: Int
  let freed: Int64
}

struct StorageView: View {
  @EnvironmentObject var store: C4Store
  @State private var plan: StoragePlan?
  @State private var message = ""
  @State private var busy = false
  @State private var choice = ""
  @State private var confirm = false
  @State private var device = ""

  var body: some View {
    List {
      Section {
        if let s = store.status { LabeledContent("当前剩余", value: String(format:"%.1f GB",s.diskFreeGb)) }
        if busy { ProgressView("正在处理，请保持停车") }
        if !message.isEmpty { Text(message).font(.callout) }
        Button("刷新可清理空间") { Task { await load() } }.disabled(busy)
      }
      if let plan, device == store.baseURL {
        Section("可清理内容") {
          row("行车记录仪录像", "video", plan.video)
          row("已转换的 MP4 缓存", "cache", plan.cache)
        }
      }
      Section("保留内容") {
        Text("保留行驶日志、故障记录、模型和配置。跳过当前行程、有锁或标记保护的行程，以及最近两分钟内修改的文件。")
        Text("录像包含前摄、广角、车内和低清预览。清理后无法恢复，重要片段请先保存。")
      }.font(.footnote)
    }
    .navigationTitle("存储管理")
    .task(id:store.baseURL) { await load() }
    .confirmationDialog("确定永久删除所选文件？", isPresented:$confirm, titleVisibility:.visible) {
      Button(choice == "video" ? "删除所有可清理录像" : "清除 MP4 缓存",role:.destructive) {
        let group = choice
        Task { await load(group) }
      }
      Button("取消",role:.cancel) {}
    } message: {
      if let plan {
        let item = choice == "video" ? plan.video : plan.cache
        Text("\(item.count) 个文件，约 \(sizeText(item.size))。删除后无法恢复。")
      }
    }
  }

  private func row(_ title:String, _ group:String, _ item:StoragePlan.Group) -> some View {
    VStack(alignment:.leading,spacing:8) {
      LabeledContent(title,value:sizeText(item.size))
      Button("清理 \(item.count) 个文件",role:.destructive) { choice = group; confirm = true }
        .disabled(item.count == 0 || busy || !store.parked)
    }
  }

  private func load(_ group:String? = nil) async {
    guard !busy else { return }
    busy = true
    defer { busy = false }
    message = ""
    do {
      if let group {
        guard let preview = plan, device == store.baseURL else { return }
        plan = nil
        let r: Cleared = try await store.companion("storage/clear",["group":group,"token":preview.token])
        message = "已清理 \(r.removed) 个文件，共 \(sizeText(r.freed))，跳过 \(r.skipped) 个。"
        await store.refreshStatus()
      }
      device = store.baseURL
      plan = try await store.companion("storage")
    } catch {
      plan = nil
      message += " " + error.localizedDescription + " 请刷新确认实际剩余空间。"
    }
  }
}

private struct CloudHealth: Codable {
  struct Event: Codable {
    let seconds: Double
    let label, interface: String
  }
  let stage, interface, boot: String?
  let dns: [String:Bool]?
  let events: [Event]?
  let uptime: Double
  let heartbeats: [String:Double]

  func heartbeat(_ key:String) -> String {
    guard let age = heartbeats[key] else { return "尚未收到心跳" }
    return age <= 90 ? "心跳正常 · " + String(Int(age)) + " 秒前" : "心跳已过期"
  }

  func status(_ event:FaultArchive.Item) -> String? {
    if event.kind.contains("WebSocket") {
      let key = event.detail.contains("sunnylinkd") ? "sunny" :
                event.detail.contains("athenad") ? "athena" : ""
      let ages = key.isEmpty ? ["sunny","athena"].compactMap { heartbeats[$0] } : [heartbeats[key]].compactMap { $0 }
      let fresh = ages.count == (key.isEmpty ? 2 : 1) && ages.allSatisfy { $0 <= 90 }
      if fresh && event.boot == boot && ages.allSatisfy({ uptime - $0 > (event.mono ?? uptime) }) {
        return "已恢复 · 已收到后续心跳"
      }
      return fresh ? "当前心跳正常" : "等待心跳确认"
    }
    if event.kind.contains("域名解析") {
      let model = event.detail.contains("fetcher") || event.detail.contains("thread.py") || event.detail.contains("models_manager")
      let keys = model ? ["models","mirror"] : ["comma"]
      if keys.allSatisfy({ dns?[$0] == true }) {
        return model ? "当前模型源探测正常" : "当前 API 解析正常"
      }
      return "等待域名验证"
    }
    return nil
  }
}

private struct FaultArchive: Codable {
  let network: CloudHealth?
  struct Item: Codable {
    let kind, detail, route: String
    let boot: String?
    let mono: Double?
    let ts, last: Double
    let count: Int
  }
  let events: [Item]
  let device: Device
}

struct FaultHistoryView: View {
  @EnvironmentObject var store: C4Store
  @State private var archive: FaultArchive?
  @State private var file: URL?
  @State private var message = ""

  var body: some View {
    List {
      if !message.isEmpty { Text(message).foregroundStyle(.orange) }
      if let archive {
        Section {
          if let file { ShareLink(item:file) { Label("导出精简诊断报告",systemImage:"square.and.arrow.up") } }
          Text("保留最近 80 组异常，相同故障短时间内合并。报告附带导出时设备状态，不含视频、原始定位或完整行车日志。").font(.footnote)
        }
        if let net = archive.network {
          Section("网络诊断") {
            LabeledContent("互联网接口",value:net.interface?.isEmpty == false ? (net.interface ?? "") : "暂无路由")
            LabeledContent("域名解析",value:net.stage ?? "等待采样")
            LabeledContent("手机直连",value:"已连接")
            LabeledContent("P4 热点接口",value:archive.device.wlan1 == "up" ? "已启用" : "未就绪")
            LabeledContent("Sunnylink",value:net.heartbeat("sunny"))
            LabeledContent("Athena",value:net.heartbeat("athena"))
            ForEach(["comma","athena","sunny","models","mirror"],id:\.self) { key in
              let title = ["comma":"comma API","athena":"Athena","sunny":"Sunnylink","models":"GitHub","mirror":"jsDelivr"][key] ?? key
              LabeledContent(title + " DNS",value:net.dns?[key].map { $0 ? "可解析" : "解析失败" } ?? "等待")
            }
          }
          Section("启动与网络变化 · 开机后秒数") {
            ForEach(Array((net.events ?? []).enumerated()),id:\.offset) { _, item in
              LabeledContent(item.label + " " + item.interface, value:String(format:"%.1f s",item.seconds))
            }
            Text("下拉刷新。域名探测只验证解析，云端连接以心跳为准。").font(.footnote).foregroundStyle(.secondary)
          }
        }
        if let net = archive.network, let boot = net.boot {
          Section("本次启动") {
            let count = archive.events.filter { $0.boot == boot }.count
            LabeledContent("本次记录",value:"\(count) 组")
            if count == 0 { Text("本次启动尚未记录异常。").foregroundStyle(.secondary) }
          }
        }
        Section("全部故障记录") {
          if archive.events.isEmpty { Text("暂未记录异常") }
          ForEach(Array(archive.events.enumerated()),id:\.offset) { _, item in
            VStack(alignment:.leading,spacing:6) {
              LabeledContent(item.kind,value:"\(item.count) 次").font(.headline)
              if let status = archive.network?.status(item) {
                Text(status).foregroundStyle(.secondary)
              }
              if let boot = item.boot, let mono = item.mono {
                Text((boot == archive.network?.boot ? "本次启动" : "历史启动 " + boot) + String(format:" · 最近 %.1f s",mono)).foregroundStyle(.secondary)
              }
              Text(Date(timeIntervalSince1970:item.ts).formatted(date:.numeric,time:.standard))
              if item.count > 1 { Text("最近 " + Date(timeIntervalSince1970:item.last).formatted(date:.numeric,time:.standard)) }
              if !item.detail.isEmpty { Text(item.detail).font(.callout.monospaced()) }
              if !item.route.isEmpty { Text(item.route).foregroundStyle(.secondary) }
            }.font(.footnote).textSelection(.enabled)
          }
        }
      } else if message.isEmpty { ProgressView() }
    }
    .navigationTitle("故障记录")
    .task(id:store.baseURL) { await load() }
    .refreshable { await load() }
  }

  private func load() async {
    archive = nil
    file = nil
    message = ""
    do {
      let a: FaultArchive = try await store.companion("faults")
      archive = a
      file = try shareJSON(a,"C4-faults")
    } catch { message = error.localizedDescription }
  }
}
