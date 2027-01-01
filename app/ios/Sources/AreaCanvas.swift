import MapLibre
import UIKit

/// The map on which an area is chosen: everything outside is dimmed, and its grips can be dragged. Only draws and reports; what a
/// drag or a tap means is decided in `app_core::screens::area`.
@MainActor final class AreaCanvas: UIView, Shown {
  let ground: GroundMap
  var send: (String, J) -> Void = { _, _ in }
  private let marks: Marks, around: UIEdgeInsets = .init(top: 44, left: 36, bottom: 44, right: 36)
  private var shape = J.null
  /// The size that the shape was last fitted into. The first layouts are smaller than the last.
  private var fitted = CGSize.zero

  init(_ ground: GroundMap) {
    self.ground = ground; marks = Marks(ground)
    super.init(frame: .zero)
    clipsToBounds = true // the dimming reaches past the map
    for v in [ground.view, marks] { v.frame = bounds; v.autoresizingMask = [.flexibleWidth, .flexibleHeight]; addSubview(v) }
    ground.view.isRotateEnabled = false; ground.view.isPitchEnabled = false
    ground.moved = { [weak self] byUser, going in
      guard let self else { return }
      if byUser, !self.marks.busy { self.send("moved", .obj(["at": self.ground.centre, "moving": .bool(going)])) }
      self.marks.draw()
    }
    marks.send = { [weak self] in self?.send($0, $1) }
    marks.released = { [weak self] in if let self, self.shape["centre"] != .null { self.fit(animated: true) } } // the rectangle stays in the middle of the screen
    let tap = UITapGestureRecognizer(target: self, action: #selector(tapped))
    for g in ground.view.gestureRecognizers ?? [] { if let g = g as? UITapGestureRecognizer, g.numberOfTapsRequired == 2 { tap.require(toFail: g) } }
    ground.view.addGestureRecognizer(tap)
    accessibilityIdentifier = "area_map"
  }
  required init?(coder: NSCoder) { fatalError() }

  func show(_ j: J) {
    guard j != shape else { return }
    shape = j; marks.shape = j
    if fitted == .zero { fit(animated: false) }
  }
  override func layoutSubviews() {
    super.layoutSubviews()
    if fitted != bounds.size { fit(animated: false) }
    marks.draw()
  }
  /// Brings the whole shape onto the screen.
  private func fit(animated: Bool) {
    let all = shape["corners"].array.map(\.coordinate)
    guard all.count > 2, bounds.width > 100, bounds.height > 100 else { return }
    fitted = bounds.size
    ground.show(all, in: bounds.inset(by: around).size, animated: animated)
  }

  @objc private func tapped(_ g: UITapGestureRecognizer) { marks.point(g, grip: nil) }
}
