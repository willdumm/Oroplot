import MapLibre
import SwiftUI
import os

/// The map with our style, whose tiles all come from this phone (`TileServer`).
@MainActor final class GroundMap: NSObject, MLNMapViewDelegate {
  let view = MLNMapView(frame: .zero)
  private static let log = Logger(subsystem: "dev.dummthings.oroplot", category: "online")
  /// Our names for layers of the style that can be switched.
  static let layers = ["contours": ["contours", "contours_index", "contours_label"], "slope": ["slope"], "shade": ["hillshade"],
    "tracks": ["items_casing", "items_line"], "places": ["items_area", "items_area_line", "items_place", "items_name"]]
  /// Which of `layers` show. What isn't named is as the style has it.
  var shown: [String: Bool] = [:] { didSet { if shown != oldValue { showLayers() } } }
  /// The named map that is shown: its GeoJSON `file`, which changed if `stamp` did, and the ID of the `chosen` thing in it.
  var own = J.null { didSet { if own["file"] != oldValue["file"] || own["stamp"] != oldValue["stamp"] { drawOwn() }; if own["chosen"] != oldValue["chosen"] { highlight() } } }
  /// The user's own layers that show, as `app_core::layers` has them: `id` and `tiles`.
  var added = J.null { didSet { if added != oldValue { drawAdded() } } }
  /// Rings where the saved map ends.
  var edge: [[CLLocationCoordinate2D]] = [] { didSet { drawEdge() } }
  /// The track that is being recorded, a part for each stretch without a gap.
  var trail: [[CLLocationCoordinate2D]] = [] { didSet { drawTrail() } }
  /// The place that the panel is about, if it isn't in the named map.
  var mark: CLLocationCoordinate2D? { didSet { drawMark() } }
  var moved: (_ byUser: Bool, _ going: Bool) -> Void = { _, _ in }
  /// The position, as long as the map shows it.
  var located: (CLLocation) -> Void = { _ in }
  /// The map no longer follows the position.
  var letGo: () -> Void = {}
  var idle: () -> Void = {}
  var failed: (String) -> Void = { _ in }
  /// A tile of this source didn't come.
  var missed: (String) -> Void = { _ in }

  init(server: String, at place: (Double, Double, Double)) {
    super.init()
    view.delegate = self
    style(server)
    move(place)
  }
  /// The style with this phone's addresses filled in. Call again when the server had to move, or what it serves has changed.
  func style(_ server: String) {
    let map = Bundle.main.bundleURL.appending(path: "map", directoryHint: .notDirectory)
    guard var s = try? String(contentsOf: map.appending(path: "style.json"), encoding: .utf8) else { return failed("there is no map style") }
    for (name, value) in ["map": map.absoluteString, "server": server] { s = s.replacingOccurrences(of: "{\(name)}", with: value) }
    let out = FileManager.default.temporaryDirectory.appending(path: "style-\(UUID().uuidString).json")
    do { try s.write(to: out, atomically: true, encoding: .utf8); view.styleURL = out } catch { failed("\(error)") }
  }
  func move(_ p: (Double, Double, Double)) { view.setCenter(.init(latitude: p.1, longitude: p.0), zoomLevel: p.2, animated: false) }
  /// Moves the map so that these points fill it up to the margins `around`, but not closer than a house needs. Worked out here because the map's own way needs its first layout.
  func show(_ all: [CLLocationCoordinate2D], around: UIEdgeInsets, animated: Bool) {
    // Web Mercator, the whole world from 0 to 1, which is 512 points wide at zoom 0.
    let xs = all.map { $0.longitude / 360 + 0.5 }, ys = all.map { 0.5 - asinh(tan($0.latitude * .pi / 180)) / (2 * .pi) }
    guard let w = xs.min(), let e = xs.max(), let n = ys.min(), let s = ys.max() else { return }
    let size = view.bounds.inset(by: around).size
    guard size.width > 0, size.height > 0 else { return }
    let world = min(512 * exp2(15), min(size.width / max(e - w, 1e-9), size.height / max(s - n, 1e-9))) // its width in points
    let x = (w + e) / 2 + (around.right - around.left) / 2 / world, y = (n + s) / 2 + (around.bottom - around.top) / 2 / world
    let middle = CLLocationCoordinate2D(latitude: atan(sinh(.pi * (1 - 2 * y))) * 180 / .pi, longitude: (x - 0.5) * 360)
    view.setCenter(middle, zoomLevel: log2(world / 512), animated: animated)
  }
  var centre: J { .point(view.centerCoordinate) }
  private func showLayers() {
    for (name, on) in shown { for id in Self.layers[name] ?? [] { view.style?.layer(withIdentifier: id)?.isVisible = on } }
  }
  private func drawOwn() {
    guard let source = view.style?.source(withIdentifier: "items") as? MLNShapeSource, let file = own["file"].string, !file.isEmpty else { return }
    do { source.shape = try MLNShape(data: Data(contentsOf: URL(filePath: file)), encoding: String.Encoding.utf8.rawValue) } catch { failed("named map: \(error)") }
  }
  /// Own layers lie over our map, the last one on top, but under what the user made. Their servers are asked by the map itself.
  private func drawAdded() {
    guard let style = view.style, let above = style.layer(withIdentifier: "items_area") else { return }
    for l in style.layers where l.identifier.hasPrefix("added:") { style.removeLayer(l) }
    for s in style.sources where s.identifier.hasPrefix("added:") { style.removeSource(s) }
    for a in added.array {
      let id = "added:\(a["id"].string ?? "")", tiles = a["tiles"], file = URL(string: "pmtiles://\(tiles["url"].string ?? "")")
      switch tiles["kind"].string {
      case "pictures":
        let rows: MLNTileCoordinateSystem = tiles["tms"].truthy ? .TMS : .XYZ
        let source = MLNRasterTileSource(identifier: id, tileURLTemplates: tiles["addresses"].array.compactMap(\.string), options: [.tileSize: 256, .tileCoordinateSystem: NSNumber(value: rows.rawValue)])
        style.addSource(source); style.insertLayer(MLNRasterStyleLayer(identifier: id, source: source), below: above)
      case "raster":
        guard let file else { continue }
        let source = MLNRasterTileSource(identifier: id, configurationURL: file, tileSize: 256)
        style.addSource(source); style.insertLayer(MLNRasterStyleLayer(identifier: id, source: source), below: above)
      case "vector":
        guard let file else { continue }
        let source = MLNVectorTileSource(identifier: id, configurationURL: file); style.addSource(source)
        for name in tiles["names"].array.compactMap(\.string) { for l in Self.plain("\(id):\(name)", source, name) { style.insertLayer(l, below: above) } }
      default: break
      }
    }
  }
  /// How shapes look that come without a style: areas, lines and points in one color.
  private static func plain(_ id: String, _ source: MLNSource, _ name: String) -> [MLNVectorStyleLayer] {
    let color = NSExpression(forConstantValue: UIColor(red: 0.42, green: 0.18, blue: 0.64, alpha: 1))
    let area = MLNFillStyleLayer(identifier: id + ":area", source: source), line = MLNLineStyleLayer(identifier: id + ":line", source: source), point = MLNCircleStyleLayer(identifier: id + ":point", source: source)
    area.fillColor = color; area.fillOpacity = NSExpression(forConstantValue: 0.15); area.predicate = NSPredicate(format: "$geometryType == 'Polygon'")
    line.lineColor = color; line.lineWidth = NSExpression(forConstantValue: 2); line.predicate = NSPredicate(format: "$geometryType != 'Point'")
    point.circleColor = color; point.circleRadius = NSExpression(forConstantValue: 4); point.predicate = NSPredicate(format: "$geometryType == 'Point'")
    for l in [area, line, point] { l.sourceLayerIdentifier = name }
    return [area, line, point]
  }
  private func highlight() {
    let id = own["chosen"].string ?? ""
    (view.style?.layer(withIdentifier: "items_chosen") as? MLNVectorStyleLayer)?.predicate = NSPredicate(format: "$featureIdentifier == %@", id)
    (view.style?.layer(withIdentifier: "items_chosen_place") as? MLNVectorStyleLayer)?.predicate = NSPredicate(format: "$geometryType == 'Point' AND $featureIdentifier == %@", id)
  }
  /// The thing of the shown map at or near this point.
  func item(at p: CGPoint) -> String? {
    let near = CGRect(x: p.x - 16, y: p.y - 16, width: 32, height: 32)
    // A place or a line on an area is meant rather than the area.
    for id in ["items_place", "items_line", "items_area"] {
      if let found = view.visibleFeatures(in: near, styleLayerIdentifiers: [id]).lazy.compactMap({ $0.identifier as? String }).first { return found }
    }
    return nil
  }
  /// The name of the map that stands at or near this point, as the event `tapped` wants it.
  func name(at p: CGPoint) -> [String: J] {
    let near = CGRect(x: p.x - 16, y: p.y - 16, width: 32, height: 32), layers: Set = ["pois", "places_locality", "places_subplace", "earth_label_islands", "water_label_lakes"]
    for case let f as MLNPointFeature in view.visibleFeatures(in: near, styleLayerIdentifiers: layers) {
      if let name = f.attribute(forKey: "name") as? String { return ["called": .str(name), "kind": .str(f.attribute(forKey: "kind") as? String ?? ""), "at": .point(f.coordinate)] }
    }
    return [:]
  }
  private func drawEdge() { draw("edge", edge.map { $0 + $0.prefix(1) }, width: 3, dashes: [2, 1]) }
  private func drawTrail() { draw("trail", trail.filter { $0.count > 1 }, width: 4) }
  /// Lines that aren't in the style, over everything else.
  private func draw(_ id: String, _ lines: [[CLLocationCoordinate2D]], width: Double, dashes: [Double]? = nil) {
    let shape = lines.isEmpty ? nil : MLNMultiPolyline(polylines: lines.map { MLNPolyline(coordinates: $0, count: UInt($0.count)) })
    guard let source = fill(id, shape) else { return }
    let line = MLNLineStyleLayer(identifier: id, source: source)
    line.lineColor = accent
    line.lineWidth = NSExpression(forConstantValue: width); line.lineJoin = NSExpression(forConstantValue: "round")
    if let dashes { line.lineDashPattern = NSExpression(forConstantValue: dashes) } else { line.lineCap = NSExpression(forConstantValue: "round") }
    view.style?.addLayer(line)
  }
  private func drawMark() {
    let point = mark.map { at in let p = MLNPointFeature(); p.coordinate = at; return p }
    guard let source = fill("mark", point) else { return }
    let ring = MLNCircleStyleLayer(identifier: "mark", source: source)
    ring.circleColor = accent; ring.circleRadius = NSExpression(forConstantValue: 8)
    ring.circleStrokeColor = NSExpression(forConstantValue: UIColor.white); ring.circleStrokeWidth = NSExpression(forConstantValue: 3)
    view.style?.addLayer(ring)
  }
  private var accent: NSExpression { NSExpression(forConstantValue: Tokens.color("accent").resolvedColor(with: UITraitCollection(userInterfaceStyle: .light))) } // the map is never dark
  /// Puts a shape into the source `id`. Returns the source if it is new, and so needs a layer.
  private func fill(_ id: String, _ shape: MLNShape?) -> MLNShapeSource? {
    guard let style = view.style else { return nil }
    if let old = style.source(withIdentifier: id) as? MLNShapeSource { old.shape = shape; return nil }
    guard shape != nil else { return nil }
    let new = MLNShapeSource(identifier: id, shape: shape, options: nil)
    style.addSource(new); return new
  }

  /// Towns and islands on the screen, as `places` for the screen logic.
  func places() -> J {
    let names = view.visibleFeatures(in: view.bounds, styleLayerIdentifiers: ["places_locality", "places_subplace", "earth_label_islands"])
    return .arr(names.compactMap { f in (f.attribute(forKey: "name") as? String).map { .obj(["name": .str($0), "at": .point(f.coordinate)]) } })
  }

  private static let gestures: MLNCameraChangeReason = [.gesturePan, .gesturePinch, .gestureZoomIn, .gestureZoomOut, .gestureOneFingerZoom]
  func mapView(_ mapView: MLNMapView, regionIsChangingWith reason: MLNCameraChangeReason) { moved(!reason.isDisjoint(with: Self.gestures), true) }
  func mapView(_ mapView: MLNMapView, regionDidChangeWith reason: MLNCameraChangeReason, animated: Bool) { moved(!reason.isDisjoint(with: Self.gestures), false) }
  func mapViewDidBecomeIdle(_ mapView: MLNMapView) { idle() }
  func mapView(_ mapView: MLNMapView, didFinishLoading style: MLNStyle) { showLayers(); drawAdded(); drawOwn(); highlight(); drawEdge(); drawTrail(); drawMark() }
  func mapView(_ mapView: MLNMapView, didUpdate userLocation: MLNUserLocation?) { if let l = userLocation?.location { located(l) } }
  func mapView(_ mapView: MLNMapView, didChange mode: MLNUserTrackingMode, animated: Bool) { if mode == .none { letGo() } }
  func mapView(_ mapView: MLNMapView, tileDidTriggerAction operation: MLNTileOperation, x: Int, y: Int, z: Int, wrap: Int, overscaledZ: Int, sourceID: String) {
    if operation == .error { Self.log.notice("map: no \(sourceID, privacy: .public) \(z)/\(x)/\(y)"); missed(sourceID) }
  }
  func mapViewDidFailLoadingMap(_ mapView: MLNMapView, withError error: Error) { failed("map: \(error.localizedDescription)") }
}

extension J {
  static func point(_ c: CLLocationCoordinate2D) -> J { .arr([.num(c.longitude), .num(c.latitude)]) }
  var coordinate: CLLocationCoordinate2D { .init(latitude: self[1].number ?? 0, longitude: self[0].number ?? 0) }
}

/// Any UIKit view in SwiftUI.
struct Holder: UIViewRepresentable {
  let view: UIView
  var label: String?, show = J.null
  func makeUIView(context: Context) -> UIView { view }
  func updateUIView(_ v: UIView, context: Context) {
    if let label { v.accessibilityLabel = label }
    (v as? Shown)?.show(show)
  }
}
