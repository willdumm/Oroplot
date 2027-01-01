import Network
import SwiftUI

/// What lives as long as the app: saved areas, named maps, their downloads, the tile server, and which screen is open.
@MainActor @Observable final class Oroplot {
  static let shared = Oroplot()
  enum Tab: String { case map, pictures, settings }

  var tab = Tab.map
  /// The screen for choosing an area, while it is open.
  private(set) var choosing: LiveScreen?
  /// Why there is no map, if starting failed.
  private(set) var failure: String?
  private(set) var settings: LiveScreen?
  private(set) var mapScreen: LiveScreen?
  /// The map of the Map tab.
  @ObservationIgnored private(set) var map: GroundMap?
  @ObservationIgnored let online = Online()
  @ObservationIgnored private(set) var areas: Areas?
  @ObservationIgnored private var named: Maps?
  @ObservationIgnored private(set) var server: TileServer?
  @ObservationIgnored private(set) var downloads: Downloads?
  @ObservationIgnored private let recorder = Recorder()
  @ObservationIgnored private let path = NWPathMonitor()
  @ObservationIgnored private let grounds = NSHashTable<GroundMap>.weakObjects()
  @ObservationIgnored private var network = Signal.none
  /// Set by the offline check, which must not reach the internet, and by tests.
  @ObservationIgnored var cutOff = ProcessInfo.processInfo.environment["TERRAPIC_OFFLINE"] != nil { didSet { lookAround(); if !cutOff { fillMaps() } } }
  static let areasFolder = URL.applicationSupportDirectory.appending(path: "areas")

  private init() {
    do {
      Tokens.load(Files.json("tokens"))
      var folder = Self.areasFolder, keep = URLResourceValues()
      try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
      keep.isExcludedFromBackup = true; try folder.setResourceValues(keep) // it can be downloaded again
      try open()
    } catch { failure = "\(error)" }
  }
  /// Opens the saved areas. Again after the trial region was copied in.
  func open() throws {
    let areas = try Areas(folder: Self.areasFolder.path, layers: String(decoding: Files.data("layers", in: "map"), as: UTF8.self), fetcher: online)
    let server = try TileServer(areas: areas)
    self.areas = areas; self.server = server
    if let downloads { downloads.areas = areas } else {
      downloads = Downloads(areas) { finished in Task { @MainActor in Oroplot.shared.came(finished) } }
      path.pathUpdateHandler = { p in
        let now: Signal = p.status != .satisfied ? .none : p.isExpensive || p.usesInterfaceType(.cellular) ? .mobile : .wifi
        Task { @MainActor in Oroplot.shared.reached(now) }
      }
      path.start(queue: .main)
    }
    if map == nil { map = newMap(at: lastPlace) } else { redrawMaps() }
    let named = try self.named ?? Maps(folder: URL.applicationSupportDirectory.appending(path: "maps").path)
    self.named = named
    settings = screen("settings", areas.settingsScreen(maps: named))
    if let map { mapScreen = screen(for: map, areas, named) }
    lookAround()
    downloads?.sync()
  }

  // MARK: The phone

  private func reached(_ now: Signal) {
    let before = network
    network = now; lookAround()
    if before == .none, now != .none { fillMaps() }
  }
  /// Tells the core about network, space and day, and the open screens that something changed.
  func lookAround() {
    let space = try? URL.homeDirectory.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey, .volumeAvailableCapacityKey])
    // The first counts what the system would clear for us; the simulator says 0.
    let free = max(space?.volumeAvailableCapacityForImportantUsage ?? 0, Int64(space?.volumeAvailableCapacity ?? 0))
    let day = DateFormatter(); day.locale = Locale(identifier: "en_US_POSIX"); day.dateFormat = "yyyy-MM-dd"
    areas?.setPhone(network: cutOff ? .none : network, free: UInt64(max(free, 0)), today: day.string(from: .now))
    for s in [mapScreen, settings, choosing] { s?.dispatch("look") }
  }
  private func came(_ finished: Bool) {
    if finished { fillMaps() }
    lookAround()
  }
  func phase(_ p: ScenePhase) {
    recorder.unseen = p == .background
    if p == .background { remember(); server?.pause() }
    if p == .active {
      if (try? server?.resume()) == true { redrawMaps() }
      lookAround(); downloads?.sync()
    }
  }

  // MARK: Maps

  func newMap(at place: (Double, Double, Double)) -> GroundMap {
    let m = GroundMap(server: server?.address() ?? "", at: place); grounds.add(m); return m
  }
  /// What the maps didn't get may be there now.
  private func fillMaps() { server?.forgetAbsent(); redrawMaps() }
  private func redrawMaps() { if let server { for m in grounds.allObjects { m.style(server.address()) } } }
  /// Where the map was when the app was left; at first Mount Rainier.
  private var lastPlace: (Double, Double, Double) {
    let p = UserDefaults.standard.array(forKey: "place") as? [Double] ?? []
    return p.count == 3 ? (p[0], p[1], p[2]) : (-121.76, 46.85, 8.5)
  }
  private func remember() {
    guard let v = map?.view else { return }
    UserDefaults.standard.set([v.centerCoordinate.longitude, v.centerCoordinate.latitude, v.zoomLevel], forKey: "place")
  }

  // MARK: Screens

  private func screen(_ layout: String, _ logic: Screen, canvases: [String: UIView] = [:]) -> LiveScreen {
    let s = LiveScreen(layout, logic, canvases: canvases)
    s.perform = { [weak self, weak s] in if let s { self?.perform($0, for: s) } }
    return s
  }
  private func screen(for map: GroundMap, _ areas: Areas, _ named: Maps) -> LiveScreen {
    let canvas = MapCanvas(map), s = screen("map", areas.mapScreen(maps: named), canvases: ["MapView": canvas])
    canvas.send = { [weak s] in s?.dispatch($0, $1) }
    recorder.send = { [weak s] in s?.dispatch("fix", $0) }
    s.extras = { [weak s] name in
      guard let s, ["finish", "keep", "done"].contains(name) else { return [:] }
      let between = J.str(s.text("map.track_between"))
      if name == "done" { return ["called": .str(s.text("new_thing.\(s.resolve.model["view"]["drawing"].string ?? "")")), "between": between] }
      let day = Date.now.formatted(date: .abbreviated, time: .omitted)
      return ["called": .str(s.text("map.track_called").replacingOccurrences(of: "{d}", with: day)), "between": between]
    }
    let kept = UserDefaults.standard.string(forKey: "kept-map") ?? ""
    s.dispatch("begin", .obj(["kept": (try? J.parse(Data(kept.utf8))) ?? .null, "called": .str(s.text("maps.first"))]))
    return s
  }
  private func perform(_ e: J, for s: LiveScreen) {
    switch e["do"].string {
    case "open": if e["screen"].string == "area" { choose(e["id"].string) }
    case "leave":
      choosing = nil
      if let to = e["to"].string.flatMap(Tab.init) { tab = to }
      lookAround()
    case "fetch": downloads?.sync()
    case "map": fillMaps()
    case "look": lookAround()
    case "keep": UserDefaults.standard.set(e["state"].text, forKey: "kept-\(e["screen"].string ?? "")")
    case "ask_position": (s.canvas("MapView") as? MapCanvas)?.askForPosition()
    case "record": recorder.on = e["on"].truthy
    case "trail": (s.canvas("MapView") as? MapCanvas)?.trail(e)
    case "fit": (s.canvas("MapView") as? MapCanvas)?.fit(e["corners"])
    case "phone_settings": if let u = URL(string: UIApplication.openSettingsURLString) { UIApplication.shared.open(u) }
    case "name":
      let id = e["id"].string ?? ""
      Dialogs.name(s.text(id.isEmpty ? "maps.new" : "common.rename"), e["name"].string ?? "", save: s.word("save"), cancel: s.word("cancel")) { s.dispatch("renamed", .obj(["id": .str(id), "to": .str($0)])) }
    case "pick": Dialogs.pick { [weak self] in self?.bring($0) }
    case "give": Dialogs.give(URL(filePath: e["path"].string ?? "")) { s.dispatch("given", .obj(["went": .bool($0)])) }
    default: break
    }
  }
  /// Takes a file to import, chosen here or sent by another app or phone: an area for the settings, all else for the map.
  /// It is ours: a copy that iOS made.
  func bring(_ file: URL) {
    let folder = FileManager.default.temporaryDirectory.appending(path: UUID().uuidString), mine = folder.appending(path: file.lastPathComponent)
    try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
    try? FileManager.default.moveItem(at: file, to: mine)
    lookAround() // the space that is free now
    let area = file.pathExtension.lowercased() == "oroplotarea"
    tab = area ? .settings : .map
    (area ? settings : mapScreen)?.dispatch("file", .obj(["path": .str(mine.path), "called": .str(file.lastPathComponent)]))
  }
  private func choose(_ id: String?) {
    guard let areas, let start = map?.centre else { return }
    let ground = newMap(at: (start[0].number ?? 0, start[1].number ?? 0, 8)), canvas = AreaCanvas(ground)
    let s = screen("area", areas.areaScreen(id: id), canvases: ["MapView": canvas])
    canvas.send = { [weak s] in s?.dispatch($0, $1) }
    s.extras = { [weak s] name in
      guard name == "save" else { return [:] }
      return ["places": ground.places(), "called": s?.resolve.strings["area.called"] ?? .str(""), "random": .num(Double(UInt64.random(in: 0..<1 << 53)))]
    }
    s.dispatch("begin", .obj(["at": start]))
    choosing = s
  }
}

/// Needed only to be woken when downloads end while the app is closed.
final class Delegate: NSObject, UIApplicationDelegate {
  func application(_ app: UIApplication, didFinishLaunchingWithOptions options: [UIApplication.LaunchOptionsKey: Any]? = nil) -> Bool { _ = Oroplot.shared; return true }
  func application(_ app: UIApplication, handleEventsForBackgroundURLSession id: String, completionHandler: @escaping () -> Void) { Oroplot.shared.downloads?.sleep = completionHandler }
}
