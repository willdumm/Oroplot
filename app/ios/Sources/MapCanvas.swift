import CoreLocation
import MapLibre
import UIKit

/// The map of the Map tab, with the position and where the saved map ends. Only draws and reports; what follows from that is decided
/// in `app_core::screens::map`.
@MainActor final class MapCanvas: UIView, Shown, @preconcurrency CLLocationManagerDelegate {
  let ground: GroundMap
  var send: (String, J) -> Void = { _, _ in }
  private let marks: Marks
  private let permission = CLLocationManager()
  private var drawn = J.null, last: CLLocation?

  init(_ ground: GroundMap) {
    self.ground = ground; marks = Marks(ground); marks.dims = false
    super.init(frame: .zero)
    clipsToBounds = true
    for v in [ground.view, marks] { v.frame = bounds; v.autoresizingMask = [.flexibleWidth, .flexibleHeight]; addSubview(v) }
    marks.send = { [weak self] in self?.send($0, $1) }
    ground.view.tintColor = .systemBlue // the position; our accent is red and would look like a pin
    ground.view.compassViewPosition = .topLeft // our buttons are at the right
    ground.moved = { [weak self] byUser, going in
      self?.marks.draw()
      if !going { self?.rest(byUser) }
    }
    ground.located = { [weak self] l in
      guard let self, l !== self.last, l.horizontalAccuracy >= 0 else { return } // also called when only the compass turned
      self.last = l
      self.tell("position", ["at": .point(l.coordinate), "error_m": .num(l.horizontalAccuracy)])
    }
    ground.letGo = { [weak self] in if self?.drawn["follow"].truthy == true { self?.tell("let_go") } }
    permission.delegate = self // and this reports at once what is allowed
    accessibilityIdentifier = "main_map"
    let tap = UITapGestureRecognizer(target: self, action: #selector(tapped))
    for g in ground.view.gestureRecognizers ?? [] where g is UITapGestureRecognizer { tap.require(toFail: g) } // those for zooming
    ground.view.addGestureRecognizer(tap)
    ground.view.addGestureRecognizer(UILongPressGestureRecognizer(target: self, action: #selector(held)))
  }
  required init?(coder: NSCoder) { fatalError() }

  func show(_ j: J) {
    guard j != drawn else { return }
    let was = drawn, own = j["items"]; drawn = j
    ground.shown = Dictionary(uniqueKeysWithValues: GroundMap.layers.keys.map { ($0, (own.has($0) ? own : j)[$0].truthy) })
    ground.own = own; ground.added = j["added"]
    marks.shape = j["drawing"]
    if j["mark"] != was["mark"] { ground.mark = j["mark"].array.count == 2 ? j["mark"].coordinate : nil }
    if j["edge"] != was["edge"] { ground.edge = j["edge"].array.map { $0.array.map(\.coordinate) } }
    // Only when it changes: the map itself stops following when it is pulled, a moment before the logic knows.
    // The direction only with the position: switching it on alone would switch on the position too, and the phone would ask.
    if j["locate"].truthy != was["locate"].truthy { ground.view.showsUserHeadingIndicator = j["locate"].truthy; ground.view.showsUserLocation = j["locate"].truthy }
    if j["follow"] != was["follow"] { ground.view.setUserTrackingMode(j["follow"].truthy ? .follow : .none, animated: true, completionHandler: nil) }
  }
  override func layoutSubviews() { super.layoutSubviews(); marks.draw(); rest(false) }
  private func rest(_ byUser: Bool) { tell("moved", ["at": ground.centre, "zoom": .num(ground.view.zoomLevel), "by_user": .bool(byUser)]) }
  /// A moment later, because the map also reports while `show` runs, which must not change what is shown.
  private func tell(_ name: String, _ context: [String: J] = [:]) { Task { send(name, .obj(context)) } }

  @objc private func tapped(_ g: UITapGestureRecognizer) {
    if drawn["drawing"] != .null { return marks.point(g, grip: nil) }
    let p = g.location(in: ground.view)
    tell("tapped", ground.item(at: p).map { ["id": .str($0)] } ?? ground.name(at: p))
  }
  @objc private func held(_ g: UILongPressGestureRecognizer) {
    guard g.state == .began, drawn["drawing"] == .null else { return }
    UIImpactFeedbackGenerator(style: .light).impactOccurred()
    tell("held", ["at": .point(ground.view.convert(g.location(in: ground.view), toCoordinateFrom: ground.view))])
  }
  /// Moves the map so that it shows what is between these two corners.
  func fit(_ corners: J) {
    let side = bounds.width * 0.12, most = bounds.height * 0.3 // for a low map, above a panel
    // Below the buttons, with room for a name under the lowest place. The map may still lose some height to a notice, half of it at each end.
    ground.show(corners.array.map(\.coordinate), around: UIEdgeInsets(top: min(most, 100), left: side, bottom: min(most, 64), right: side), animated: true)
  }
  /// The recorded line: all of it, or one more point.
  func trail(_ e: J) {
    if e.has("all") { ground.trail = e["all"].array.map { $0.array.map(\.coordinate) } } else if !ground.trail.isEmpty { ground.trail[ground.trail.count - 1].append(e["add"].coordinate) }
  }
  func askForPosition() { permission.requestWhenInUseAuthorization() }
  func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
    let now = manager.authorizationStatus
    tell("gps", ["allowed": now == .notDetermined ? .null : .bool(now == .authorizedWhenInUse || now == .authorizedAlways)])
  }
}
