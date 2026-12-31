import MapLibre
import SwiftUI

/// Trial A: a map with no network, from files in the app plus tiles made here (`TileServer`).
@MainActor final class OfflineMap: NSObject, ObservableObject, MLNMapViewDelegate {
  struct Region: Decodable { let name: String, center: [Double], bounds: [Double] }

  @Published private(set) var report: [String] = []
  @Published private(set) var busy = false
  @Published var slope = false { didSet { showSlope() } }
  let region: Region
  let view: MLNMapView
  private let files: URL, server: TileServer, requests = Requests()
  private var idle: CheckedContinuation<Bool, Never>?, errors: [String: Int] = [:], left: Date?

  static var available: Bool { folder != nil }
  private static var folder: URL? { Bundle.main.url(forResource: "region", withExtension: "json", subdirectory: "Region")?.deletingLastPathComponent() }

  /// `place`: "lon,lat,zoom", and ",1" to show slopes.
  init(at place: String? = nil) throws {
    guard let files = Self.folder else { throw CocoaError(.fileNoSuchFile) }
    self.files = files
    region = try JSONDecoder().decode(Region.self, from: Data(contentsOf: files.appending(path: "region.json")))
    server = try TileServer(dem: files.appending(path: "dem.pmtiles").path)
    MLNNetworkConfiguration.sharedManager.delegate = requests
    view = MLNMapView(frame: .zero, styleURL: try Self.style(files, server.address()))
    super.init()
    view.delegate = self
    let p = (place ?? "").split(separator: ",").compactMap { Double($0) }
    move(p.count > 2 ? (p[0], p[1], p[2]) : (region.center[0], region.center[1], 10.5))
    slope = p.count > 3
  }

  /// The style with this phone's addresses filled in. It changes when the server has to move.
  private static func style(_ files: URL, _ server: String) throws -> URL {
    let map = Bundle.main.bundleURL.appending(path: "map", directoryHint: .notDirectory)
    var s = try String(contentsOf: map.appending(path: "style.json"), encoding: .utf8)
    for (name, value) in ["region": URL(filePath: files.path, directoryHint: .notDirectory).absoluteString, "map": map.absoluteString, "server": server] { s = s.replacingOccurrences(of: "{\(name)}", with: value) }
    let out = FileManager.default.temporaryDirectory.appending(path: "style-\(UUID().uuidString).json")
    try s.write(to: out, atomically: true, encoding: .utf8)
    return out
  }
  private func move(_ p: (Double, Double, Double)) { view.setCenter(.init(latitude: p.1, longitude: p.0), zoomLevel: p.2, animated: false) }
  private func showSlope() { view.style?.layer(withIdentifier: "slope")?.isVisible = slope }

  // MARK: Leaving and coming back

  func phase(_ p: ScenePhase) {
    if p == .background, left == nil { left = .now; server.pause() }
    if p == .active, let since = left {
      left = nil
      do {
        let start = Date.now, moved = try server.resume()
        if moved { view.styleURL = try Self.style(files, server.address()) }
        report.append("back after \(Int(start.timeIntervalSince(since))) s: server up in \(ms(start)) ms, address \(moved ? "changed" : "kept")")
      } catch { report.append("back: server failed, \(error)") }
    }
  }

  // MARK: Check

  /// Visits places at several zooms, some of them past the region's edge, and times each until the map is complete.
  func check() async {
    busy = true; errors = [:]; defer { busy = false }
    let before = server.stats(), b = region.bounds, (w, s, e, n) = (b[0], b[1], b[2], b[3]), was = slope
    slope = true
    var times: [Int] = [], late = 0
    // Other places on each run, so that nothing is left over from the last one.
    let shift = Double.random(in: 0...0.04)
    for (fx, fy, zoom) in [(0.5, 0.5, 9.0), (0.3, 0.4, 11), (0.3, 0.4, 13), (0.6, 0.7, 12), (0.6, 0.7, 14.5), (0.8, 0.3, 13.2), (0.2, 0.8, 14), (1.05, 0.5, 12)] {
      let start = Date.now
      move((w + (fx + shift) * (e - w), s + (fy + shift) * (n - s), zoom))
      if await settled(within: 15) { times.append(ms(start)) } else { late += 1 }
    }
    slope = was
    let now = server.stats(), made = now.tiles - before.tiles
    report.append("""
    \(times.count) of \(times.count + late) places complete, \(times.map(String.init).joined(separator: " ")) ms; \
    \(made) tiles made, \(String(format: "%.0f", (now.busyMs - before.busyMs) / Double(max(made, 1)))) ms each, slowest ever \(Int(now.slowestMs)) ms; \
    tile errors \(errors.isEmpty ? "0" : "\(errors)"); refused \(now.refused); internet requests \(requests.away); \
    memory \(BenchView.memory()) MB, heat \(BenchView.heat())
    """)
  }
  private func ms(_ since: Date) -> Int { Int(Date.now.timeIntervalSince(since) * 1000) }
  private func settled(within seconds: Double) async -> Bool {
    let timer = Task { try await Task.sleep(for: .seconds(seconds)); finish(false) }
    defer { timer.cancel() }
    return await withCheckedContinuation { idle = $0 }
  }
  private func finish(_ complete: Bool) { idle?.resume(returning: complete); idle = nil }

  func mapViewDidBecomeIdle(_ mapView: MLNMapView) { finish(true) }
  func mapView(_ mapView: MLNMapView, didFinishLoading style: MLNStyle) { showSlope() }
  func mapViewDidFailLoadingMap(_ mapView: MLNMapView, withError error: Error) { report.append("map: \(error.localizedDescription)") }
  func mapView(_ mapView: MLNMapView, tileDidTriggerAction operation: MLNTileOperation, x: Int, y: Int, z: Int, wrap: Int, overscaledZ: Int, sourceID: String) {
    if operation == .error { errors[sourceID, default: 0] += 1 }
  }
}

/// Counts what the map asks of anything but this phone.
private final class Requests: NSObject, MLNNetworkConfigurationDelegate, @unchecked Sendable {
  private let lock = NSLock()
  private var count = 0
  var away: Int { lock.withLock { count } }
  func willSend(_ request: NSMutableURLRequest) -> NSMutableURLRequest {
    if request.url?.host() != "127.0.0.1" { lock.withLock { count += 1 } }
    return request
  }
}

struct OfflineMapView: View {
  let place: String?
  @State private var map: OfflineMap?
  @State private var failure: String?

  var body: some View {
    Group {
      if let map { OfflineMapScreen(map: map) } else { Text(failure ?? "Loading…") }
    }.task { if map == nil { do { map = try OfflineMap(at: place) } catch { failure = "\(error)" } } }
  }
}

private struct OfflineMapScreen: View {
  @ObservedObject var map: OfflineMap
  @Environment(\.scenePhase) private var phase

  var body: some View {
    VStack(spacing: 0) {
      Holder(view: map.view).accessibilityIdentifier("offline_map")
      VStack(alignment: .leading, spacing: 8) {
        if !map.report.isEmpty {
          ScrollView { Text(map.report.joined(separator: "\n")).font(.caption.monospaced()).textSelection(.enabled).frame(maxWidth: .infinity, alignment: .leading).accessibilityIdentifier("map_report") }.frame(maxHeight: 150)
        }
        HStack {
          Button(map.busy ? "Checking…" : "Check") { Task { await map.check() } }.disabled(map.busy).accessibilityIdentifier("map_check")
          Spacer()
          if !map.report.isEmpty { ShareLink("Share", item: map.report.joined(separator: "\n")) }
          Spacer()
          Toggle("Slope", isOn: $map.slope).fixedSize().accessibilityIdentifier("map_slope")
        }
      }.padding()
    }
    .navigationTitle(map.region.name).navigationBarTitleDisplayMode(.inline)
    .onChange(of: phase) { _, p in map.phase(p) }
  }
}

private struct Holder: UIViewRepresentable {
  let view: MLNMapView
  func makeUIView(context: Context) -> MLNMapView { view }
  func updateUIView(_ v: MLNMapView, context: Context) {}
}
