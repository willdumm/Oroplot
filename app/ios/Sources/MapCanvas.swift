import CoreLocation
import MapLibre
import UIKit

/// The map of the Map tab, with the position and where the saved map ends. Only draws and reports; what follows from that is decided
/// in `app_core::screens::map`.
@MainActor final class MapCanvas: UIView, Shown, @preconcurrency CLLocationManagerDelegate {
  let ground: GroundMap
  var send: (String, J) -> Void = { _, _ in }
  private let permission = CLLocationManager()
  private var drawn = J.null, last: CLLocation?

  init(_ ground: GroundMap) {
    self.ground = ground
    super.init(frame: .zero)
    ground.view.frame = bounds; ground.view.autoresizingMask = [.flexibleWidth, .flexibleHeight]; addSubview(ground.view)
    ground.view.tintColor = .systemBlue // the position; our accent is red and would look like a pin
    ground.view.compassViewPosition = .topLeft // our buttons are at the right
    ground.moved = { [weak self] byUser, going in if !going { self?.rest(byUser) } }
    ground.located = { [weak self] l in
      guard let self, l !== self.last, l.horizontalAccuracy >= 0 else { return } // also called when only the compass turned
      self.last = l
      self.tell("position", ["at": .point(l.coordinate), "error_m": .num(l.horizontalAccuracy)])
    }
    ground.letGo = { [weak self] in if self?.drawn["follow"].truthy == true { self?.tell("let_go") } }
    permission.delegate = self // and this reports at once what is allowed
    accessibilityIdentifier = "main_map"
  }
  required init?(coder: NSCoder) { fatalError() }

  func show(_ j: J) {
    guard j != drawn else { return }
    let was = drawn; drawn = j
    ground.shown = Dictionary(uniqueKeysWithValues: GroundMap.layers.keys.map { ($0, j[$0].truthy) })
    if j["edge"] != was["edge"] { ground.edge = j["edge"].array.map { $0.array.map(\.coordinate) } }
    // Only when it changes: the map itself stops following when it is pulled, a moment before the logic knows.
    // The direction only with the position: switching it on alone would switch on the position too, and the phone would ask.
    if j["locate"].truthy != was["locate"].truthy { ground.view.showsUserHeadingIndicator = j["locate"].truthy; ground.view.showsUserLocation = j["locate"].truthy }
    if j["follow"] != was["follow"] { ground.view.setUserTrackingMode(j["follow"].truthy ? .follow : .none, animated: true, completionHandler: nil) }
  }
  override func layoutSubviews() { super.layoutSubviews(); rest(false) }
  private func rest(_ byUser: Bool) { tell("moved", ["at": ground.centre, "zoom": .num(ground.view.zoomLevel), "by_user": .bool(byUser)]) }
  /// A moment later, because the map also reports while `show` runs, which must not change what is shown.
  private func tell(_ name: String, _ context: [String: J] = [:]) { Task { send(name, .obj(context)) } }

  func askForPosition() { permission.requestWhenInUseAuthorization() }
  func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
    let now = manager.authorizationStatus
    tell("gps", ["allowed": now == .notDetermined ? .null : .bool(now == .authorizedWhenInUse || now == .authorizedAlways)])
  }
}
