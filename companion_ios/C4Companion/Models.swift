import Foundation

struct C4Status: Codable, Equatable {
  let ok: Bool
  let ts: Double
  let companionAPI: Int?
  let faultCount: Int?
  let latestFault: String?
  let driveSync: Bool?
  let isOffroad: Bool
  let chestnutPresent: Bool
  let chestnutActive: Bool
  let chestnutLoading: Bool
  let activeBigModel: String?
  let activeSmallModel: String?
  let cpuTempC: Double?
  let gpuTempC: Double?
  let memUsedPct: Int
  let diskFreeGb: Double
  let diskFreePct: Double
  let gpu: GpuTelemetry?
  let p4: P4Status

  enum CodingKeys: String, CodingKey {
    case ok, ts, gpu, p4
    case companionAPI = "companion_api"
    case faultCount = "fault_count"
    case latestFault = "latest_fault"
    case driveSync = "drive_sync"
    case isOffroad = "is_offroad"
    case chestnutPresent = "chestnut_present"
    case chestnutActive = "chestnut_active"
    case chestnutLoading = "chestnut_loading"
    case activeBigModel = "active_big_model"
    case activeSmallModel = "active_small_model"
    case cpuTempC = "cpu_temp_c"
    case gpuTempC = "gpu_temp_c"
    case memUsedPct = "mem_used_pct"
    case diskFreeGb = "disk_free_gb"
    case diskFreePct = "disk_free_pct"
  }
}

struct GpuTelemetry: Codable, Equatable {
  let online: Bool
  let tempC: Double?
  let memTempC: Double?
  let usagePct: Double?
  let clockMhz: Int?
  let fanRpm: Int?
  let powerW: Double?
  let powerLimitW: Double?
  let vramUsedGb: Double?
  let vramTotalGb: Double?
  let modelExecMs: Double?
  let estimatedGb, p95Ms, sampleTs: Double?
  let c4FanRpm: Int?

  enum CodingKeys: String, CodingKey {
    case online
    case tempC = "temp_c"
    case memTempC = "mem_temp_c"
    case usagePct = "usage_pct"
    case clockMhz = "clock_mhz"
    case fanRpm = "fan_rpm"
    case powerW = "power_w"
    case powerLimitW = "power_limit_w"
    case vramUsedGb = "vram_used_gb"
    case vramTotalGb = "vram_total_gb"
    case modelExecMs = "model_exec_ms"
    case estimatedGb = "estimated_gb", p95Ms = "p95_ms", sampleTs = "sample_ts"
    case c4FanRpm = "c4_fan_rpm"
  }
}

struct P4Status: Codable, Equatable {
  let enabled: Bool
  let online: Bool
  let front, rear: [Int?]?
  let hz, gap: Double?
  let frontMinCm: Int
  let rearMinCm: Int
  let packTempC: Double?
  let ambientTempC: Double?
  let preheatEnabled: Bool
  let preheatHeating: Bool
  let preheatTargetC: Double

  enum CodingKeys: String, CodingKey {
    case enabled, online, front, rear, hz, gap
    case frontMinCm = "front_min_cm"
    case rearMinCm = "rear_min_cm"
    case packTempC = "pack_temp_c"
    case ambientTempC = "ambient_temp_c"
    case preheatEnabled = "preheat_enabled"
    case preheatHeating = "preheat_heating"
    case preheatTargetC = "preheat_target_c"
  }
}

struct C4Config: Codable, Equatable {
  var levels: C4Levels
  var flags: C4Flags
  var p4PreheatTargetC: Double

  enum CodingKeys: String, CodingKey {
    case levels, flags
    case p4PreheatTargetC = "p4_preheat_target_c"
  }
}

struct C4Levels: Codable, Equatable {
  var presetMode: Int
  var controlMode: Int
  var launchLevel: Int
  var leadLaunchLevel: Int
  var brakeLevel: Int
  var followLevel: Int
  var coastLevel: Int
  var slaMode: Int
  var coopMode: Int

  enum CodingKeys: String, CodingKey {
    case presetMode = "preset_mode"
    case controlMode = "control_mode"
    case launchLevel = "launch_level"
    case leadLaunchLevel = "lead_launch_level"
    case brakeLevel = "brake_level"
    case followLevel = "follow_level"
    case coastLevel = "coast_level"
    case slaMode = "sla_mode"
    case coopMode = "coop_mode"
  }
}

struct C4Flags: Codable, Equatable {
  var tlssc: Bool
  var tlsscAlert: Bool
  var autoPersonality: Bool
  var autoLcSmooth: Bool
  var cutin: Bool
  var sideAvoid: Bool
  var blinkerPause: Bool
  var cem: Bool
  var lcAbort: Bool
  var p4Enabled: Bool
  var p4PreheatEnabled: Bool
  var logUpload: Bool

  enum CodingKeys: String, CodingKey {
    case tlssc, cutin, cem
    case tlsscAlert = "tlssc_alert"
    case autoPersonality = "auto_personality"
    case autoLcSmooth = "auto_lc_smooth"
    case sideAvoid = "side_avoid"
    case blinkerPause = "blinker_pause"
    case lcAbort = "lc_abort"
    case p4Enabled = "p4_enabled"
    case p4PreheatEnabled = "p4_preheat_enabled"
    case logUpload = "log_upload"
  }
}

struct C4ModelsResponse: Codable, Equatable {
  let chestnut: [C4ModelEntry]
  let qcom: [C4ModelEntry]
  let activeChestnut: String?
  let activeQcom: String?
  let managerReady: Bool?
  let hint: String?

  enum CodingKeys: String, CodingKey {
    case chestnut, qcom, hint
    case activeChestnut = "active_chestnut"
    case activeQcom = "active_qcom"
    case managerReady = "manager_ready"
  }
}

struct C4SelectResponse: Decodable {
  let switched: Bool?
}

struct C4ModelEntry: Codable, Identifiable, Equatable {
  var id: String { ref.isEmpty ? (fileName ?? displayName) : ref }
  let ref: String
  let displayName: String
  let generation: Int?
  let fileName: String?
  let downloaded: Bool
  let sizeMb: Double?
  let state: String?

  /// Older C4 software sends no state.
  var stateText: String? {
    switch state {
    case "downloading": return "正在下载"
    case "downloaded": return "已下载"
    case "verified": return "校验通过"
    case "invalid": return "文件异常，点按重新下载"
    case "incomplete": return "文件不完整"
    case "selected": return "已选择"
    case "active": return "正在运行"
    case "fallback": return "临时顶替"
    default: return nil
    }
  }

  var isListed: Bool { downloaded || state == "downloading" || state == "invalid" }

  enum CodingKeys: String, CodingKey {
    case ref, generation, downloaded, state
    case displayName = "display_name"
    case fileName = "file_name"
    case sizeMb = "size_mb"
  }
}

struct DashcamRoutesResponse: Codable {
  let routes: [DashcamRoute]
}

struct DashcamRoute: Codable, Identifiable, Equatable {
  var id: String { route }
  let route: String
  let timeStr: String
  let earliestMtime: Double?
  let latestMtime: Double
  let segmentCount: Int
  let totalMb: Double
  let segments: [DashcamSegment]

  var displayTime: String {
    guard let ts = earliestMtime, ts > 1_000_000_000 else { return timeStr }
    let fmt = DateFormatter()
    fmt.timeZone = .current
    fmt.dateFormat = "MM-dd HH:mm"
    return fmt.string(from: Date(timeIntervalSince1970: ts))
  }

  enum CodingKeys: String, CodingKey {
    case route, segments
    case timeStr = "time_str"
    case earliestMtime = "earliest_mtime"
    case latestMtime = "latest_mtime"
    case segmentCount = "segment_count"
    case totalMb = "total_mb"
  }
}

struct DashcamSegment: Codable, Identifiable, Equatable {
  var id: String { name }
  let name: String
  let index: Int
  let mtime: Double
  let hasQcamera: Bool
  let cameras: [String]
  let sizeBytes: Int

  enum CodingKeys: String, CodingKey {
    case name, index, mtime, cameras
    case hasQcamera = "has_qcamera"
    case sizeBytes = "size_bytes"
  }
}

struct DiscoveredDevice: Identifiable, Equatable {
  var id: String { "\(host):\(port)" }
  let name: String
  let host: String
  let port: Int
  var baseURL: String { "http://\(host):\(port)" }
}

struct GPUReport: Decodable {
  struct USB: Decodable { let mbps, errors: Int? }
  struct Event: Decodable { let ts: Double; let kind: String }
  struct Sample: Decodable { let ts: Double; let temp, power, ms: Double? }
  let history: [Sample]
  let events: [Event]
  let usb: USB
  let counts: [String: Int]
  let last_drop: Double?
}
