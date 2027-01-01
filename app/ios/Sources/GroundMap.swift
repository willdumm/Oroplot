import MapLibre
import SwiftUI

/// The map with our style, whose tiles all come from this phone (`TileServer`).
@MainActor final class GroundMap: NSObject, MLNMapViewDelegate {
  let view = MLNMapView(frame: .zero)
  var slope = false { didSet { showSlope() } }
  var moved: (_ byUser: Bool, _ going: Bool) -> Void = { _, _ in }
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
  /// Centres these points and zooms so that they fill `size`. Worked out here because the map's own way needs its first layout.
  func show(_ all: [CLLocationCoordinate2D], in size: CGSize, animated: Bool) {
    // Web Mercator, the whole world from 0 to 1, which is 512 points wide at zoom 0.
    let xs = all.map { $0.longitude / 360 + 0.5 }, ys = all.map { 0.5 - asinh(tan($0.latitude * .pi / 180)) / (2 * .pi) }
    guard let w = xs.min(), let e = xs.max(), let n = ys.min(), let s = ys.max(), e > w, s > n else { return }
    let middle = CLLocationCoordinate2D(latitude: atan(sinh(.pi * (1 - n - s))) * 180 / .pi, longitude: ((w + e) / 2 - 0.5) * 360)
    view.setCenter(middle, zoomLevel: log2(min(size.width / (e - w), size.height / (s - n)) / 512), animated: animated)
  }
  var centre: J { .point(view.centerCoordinate) }
  private func showSlope() { view.style?.layer(withIdentifier: "slope")?.isVisible = slope }

  /// Towns and islands on the screen, as `places` for the screen logic.
  func places() -> J {
    let names = view.visibleFeatures(in: view.bounds, styleLayerIdentifiers: ["places_locality", "places_subplace", "earth_label_islands"])
    return .arr(names.compactMap { f in (f.attribute(forKey: "name") as? String).map { .obj(["name": .str($0), "at": .point(f.coordinate)]) } })
  }

  private static let gestures: MLNCameraChangeReason = [.gesturePan, .gesturePinch, .gestureZoomIn, .gestureZoomOut, .gestureOneFingerZoom]
  func mapView(_ mapView: MLNMapView, regionIsChangingWith reason: MLNCameraChangeReason) { moved(!reason.isDisjoint(with: Self.gestures), true) }
  func mapView(_ mapView: MLNMapView, regionDidChangeWith reason: MLNCameraChangeReason, animated: Bool) { moved(!reason.isDisjoint(with: Self.gestures), false) }
  func mapViewDidBecomeIdle(_ mapView: MLNMapView) { idle() }
  func mapView(_ mapView: MLNMapView, didFinishLoading style: MLNStyle) { showSlope() }
  func mapView(_ mapView: MLNMapView, tileDidTriggerAction operation: MLNTileOperation, x: Int, y: Int, z: Int, wrap: Int, overscaledZ: Int, sourceID: String) {
    if operation == .error { missed(sourceID) }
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
