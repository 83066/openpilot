import Foundation
import Network

@MainActor
final class BonjourDiscovery: NSObject, ObservableObject {
  @Published var devices: [DiscoveredDevice] = []
  @Published var isSearching = false

  private var browser: NWBrowser?
  private var resolving: [NetService] = []
  private var netBrowser: NetServiceBrowser?

  func start() {
    stop()
    isSearching = true

    // Use NetServiceBrowser for reliable IPv4 address resolution on local Wi-Fi / hotspot
    let b = NetServiceBrowser()
    b.delegate = self
    b.searchForServices(ofType: "_c4companion._tcp.", inDomain: "local.")
    self.netBrowser = b

    // Also run NWBrowser so iOS triggers the Local Network permission prompt cleanly
    let params = NWParameters()
    params.includePeerToPeer = true
    let nw = NWBrowser(for: .bonjour(type: "_c4companion._tcp", domain: "local."), using: params)
    nw.start(queue: .main)
    self.browser = nw
  }

  func stop() {
    browser?.cancel()
    browser = nil
    netBrowser?.stop()
    netBrowser = nil
    resolving.forEach { $0.stop() }
    resolving.removeAll()
    devices.removeAll()
    isSearching = false
  }
}

extension BonjourDiscovery: NetServiceBrowserDelegate, NetServiceDelegate {
  nonisolated func netServiceBrowser(_ browser: NetServiceBrowser, didFind service: NetService, moreComing: Bool) {
    Task { @MainActor in
      guard browser === self.netBrowser else { return }
      service.delegate = self
      self.resolving.append(service)
      service.resolve(withTimeout: 5.0)
    }
  }

  nonisolated func netServiceBrowser(_ browser: NetServiceBrowser, didRemove service: NetService, moreComing: Bool) {
    Task { @MainActor in
      guard browser === self.netBrowser else { return }
      self.resolving.filter { $0.name == service.name }.forEach { $0.stop() }
      self.resolving.removeAll { $0.name == service.name }
      self.devices.removeAll { $0.name == service.name }
    }
  }

  nonisolated func netServiceDidResolveAddress(_ sender: NetService) {
    let name = sender.name
    let port = sender.port > 0 ? sender.port : 8088
    var resolvedIP: String?
    if let addresses = sender.addresses {
      for addrData in addresses {
        addrData.withUnsafeBytes { rawBuf in
          guard let sa = rawBuf.baseAddress?.assumingMemoryBound(to: sockaddr.self) else { return }
          if sa.pointee.sa_family == UInt8(AF_INET) {
            var addr = rawBuf.baseAddress!.assumingMemoryBound(to: sockaddr_in.self).pointee.sin_addr
            var buf = [CChar](repeating: 0, count: Int(INET_ADDRSTRLEN))
            if inet_ntop(AF_INET, &addr, &buf, socklen_t(INET_ADDRSTRLEN)) != nil {
              resolvedIP = String(cString: buf)
            }
          }
        }
        if resolvedIP != nil { break }
      }
    }
    let host = resolvedIP ?? sender.hostName?.trimmingCharacters(in: CharacterSet(charactersIn: "."))
    guard let finalHost = host, !finalHost.isEmpty else { return }
    let dev = DiscoveredDevice(name: name, host: finalHost, port: port)
    Task { @MainActor in
      guard self.resolving.contains(where: { $0 === sender }) else { return }
      self.devices.removeAll { $0.name == name }
      if !self.devices.contains(dev) {
        self.devices.append(dev)
      }
    }
  }
}
