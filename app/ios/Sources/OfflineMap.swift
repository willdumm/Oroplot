import SwiftUI

/// Trial A: the map without a network, from a saved area that comes with the app.
@MainActor final class OfflineCheck: ObservableObject {
  @Published private(set) var report: [String] = []
  @Published private(set) var busy = false
  @Published var slope = false { didSet { ground.shown["slope"] = slope } }
  let ground: GroundMap
  private let app = Oroplot.shared, server: TileServer
  private var idle: CheckedContinuation<Bool, Never>?, errors: [String: Int] = [:], left: Date?, before: Int?
  /// West, south, east, north of Region/.
  private static let bounds = (-153.6196, 57.3752, -152.7804, 57.8248)

  static var available: Bool { folder != nil }
  private static var folder: URL? { Bundle.main.url(forResource: "area", withExtension: "json", subdirectory: "Region")?.deletingLastPathComponent() }

  /// `place`: "lon,lat,zoom", and ",1" to show slopes.
  init(at place: String? = nil) throws {
    guard let files = Self.folder else { throw CocoaError(.fileNoSuchFile) }
    let home = Oroplot.areasFolder.appending(path: "trial-kodiak")
    if !FileManager.default.fileExists(atPath: home.path) { try FileManager.default.copyItem(at: files, to: home); try app.open() }
    guard let server = app.server else { throw CocoaError(.featureUnsupported) }
    self.server = server
    let p = (place ?? "").split(separator: ",").compactMap { Double($0) }
    ground = app.newMap(at: p.count > 2 ? (p[0], p[1], p[2]) : (-153.2, 57.6, 10.5))
    slope = p.count > 3; ground.shown["slope"] = slope
    before = port
    ground.idle = { [weak self] in self?.finish(true) }
    ground.failed = { [weak self] in self?.report.append($0) }
    ground.missed = { [weak self] in self?.errors[$0, default: 0] += 1 }
  }

  private var port: Int? { URL(string: server.address())?.port }
  /// Notes what leaving the app did to the server. `Oroplot` stops and starts it.
  func phase(_ p: ScenePhase) {
    if p == .background, left == nil { left = .now }
    if p == .active, let since = left {
      left = nil
      report.append("back after \(Int(Date.now.timeIntervalSince(since))) s, address \(port == before ? "kept" : "changed")")
      before = port
    }
  }

  // MARK: Check

  /// Visits places at several zooms, some past the region's edge, one far away and then back, and times each until the map is complete.
  func check() async {
    busy = true; errors = [:]; app.cutOff = true; defer { busy = false; app.cutOff = false }
    let asked = app.online.count
    let before = server.stats(), (w, s, e, n) = Self.bounds, was = slope
    slope = true
    var times: [Int] = [], late = 0
    // Other places on each run, so that nothing is left over from the last one.
    let shift = Double.random(in: 0...0.04)
    for (fx, fy, zoom) in [(0.5, 0.5, 9.0), (0.3, 0.4, 11), (0.3, 0.4, 13), (0.6, 0.7, 12), (0.6, 0.7, 14.5), (0.8, 0.3, 13.2), (0.2, 0.8, 14), (1.05, 0.5, 12), (12, 0.5, 12), (0.4, 0.6, 12.5)] {
      let start = Date.now
      ground.move((w + (fx + shift) * (e - w), s + (fy + shift) * (n - s), zoom))
      if await settled(within: 15) { times.append(ms(start)) } else { late += 1 }
    }
    slope = was
    let now = server.stats(), made = now.tiles - before.tiles
    report.append("""
    \(times.count) of \(times.count + late) places complete, \(times.map(String.init).joined(separator: " ")) ms; \
    \(made) tiles made, \(String(format: "%.0f", (now.busyMs - before.busyMs) / Double(max(made, 1)))) ms each, slowest ever \(Int(now.slowestMs)) ms; \
    tile errors \(errors.isEmpty ? "0" : "\(errors)"); refused \(now.refused); internet requests \(app.online.count - asked); \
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
}

struct OfflineMapView: View {
  let place: String?
  @State private var map: OfflineCheck?
  @State private var failure: String?

  var body: some View {
    Group {
      if let map { OfflineMapScreen(map: map) } else { Text(failure ?? "Loading…") }
    }.task { if map == nil { do { map = try OfflineCheck(at: place) } catch { failure = "\(error)" } } }
  }
}

private struct OfflineMapScreen: View {
  @ObservedObject var map: OfflineCheck
  @Environment(\.scenePhase) private var phase

  var body: some View {
    VStack(spacing: 0) {
      Holder(view: map.ground.view).accessibilityIdentifier("offline_map")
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
    .navigationTitle("Kodiak").navigationBarTitleDisplayMode(.inline)
    .onChange(of: phase) { _, p in map.phase(p) }
  }
}
