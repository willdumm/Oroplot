import MapLibre
import UIKit

/// The map on which an area is chosen: everything outside is dimmed, and its grips can be dragged. Only draws and reports; what a
/// drag or a tap means is decided in `app_core::screens::area`.
@MainActor final class AreaCanvas: UIView, Shown {
  let ground: GroundMap
  var send: (String, J) -> Void = { _, _ in }
  private let marks = Marks(), around: UIEdgeInsets = .init(top: 44, left: 36, bottom: 44, right: 36)
  private var shape = J.null, held: Int?
  /// The size that the shape was last fitted into. The first layouts are smaller than the last.
  private var fitted = CGSize.zero

  init(_ ground: GroundMap) {
    self.ground = ground
    super.init(frame: .zero)
    clipsToBounds = true // the dimming reaches past the map
    for v in [ground.view, marks] { v.frame = bounds; v.autoresizingMask = [.flexibleWidth, .flexibleHeight]; addSubview(v) }
    ground.view.isRotateEnabled = false; ground.view.isPitchEnabled = false
    ground.moved = { [weak self] byUser, going in
      guard let self else { return }
      if byUser, self.held == nil { self.send("moved", .obj(["at": self.ground.centre, "moving": .bool(going)])) }
      self.draw()
    }
    let drag = UIPanGestureRecognizer(target: self, action: #selector(dragged)), press = UITapGestureRecognizer(target: self, action: #selector(tappedGrip))
    marks.addGestureRecognizer(drag); marks.addGestureRecognizer(press)
    let tap = UITapGestureRecognizer(target: self, action: #selector(tapped))
    for g in ground.view.gestureRecognizers ?? [] { if let g = g as? UITapGestureRecognizer, g.numberOfTapsRequired == 2 { tap.require(toFail: g) } }
    ground.view.addGestureRecognizer(tap)
    accessibilityIdentifier = "area_map"
  }
  required init?(coder: NSCoder) { fatalError() }

  func show(_ j: J) {
    guard j != shape else { return }
    shape = j; draw()
    if fitted == .zero { fit(animated: false) }
  }
  override func layoutSubviews() {
    super.layoutSubviews()
    if fitted != bounds.size { fit(animated: false) }
    draw()
  }
  /// Brings the whole shape onto the screen.
  private func fit(animated: Bool) {
    let all = shape["corners"].array.map(\.coordinate)
    guard all.count > 2, bounds.width > 100, bounds.height > 100 else { return }
    fitted = bounds.size
    let lon = all.map(\.longitude), lat = all.map(\.latitude)
    let box = MLNCoordinateBounds(sw: .init(latitude: lat.min()!, longitude: lon.min()!), ne: .init(latitude: lat.max()!, longitude: lon.max()!))
    ground.view.setVisibleCoordinateBounds(box, edgePadding: around, animated: animated, completionHandler: nil)
  }
  private func draw() {
    let at = { (c: J) in self.ground.view.convert(c.coordinate, toPointTo: self.marks) }
    marks.set(ring: shape["corners"].array.map(at), grips: shape["grips"].array.map(at), open: shape["open"].truthy, warn: shape["warn"].truthy)
  }

  @objc private func dragged(_ g: UIPanGestureRecognizer) {
    let p = g.location(in: marks)
    if g.state == .began { let t = g.translation(in: marks); held = marks.grip(at: CGPoint(x: p.x - t.x, y: p.y - t.y)) }
    guard let i = held else { return }
    let going = g.state == .began || g.state == .changed
    send("grip", .obj(["i": .num(Double(i)), "at": .point(ground.view.convert(p, toCoordinateFrom: marks)), "moving": .bool(going)]))
    guard !going else { return }
    held = nil
    if shape["centre"] != .null { fit(animated: true) } // the rectangle stays in the middle of the screen
  }
  @objc private func tappedGrip(_ g: UITapGestureRecognizer) { point(g, grip: marks.grip(at: g.location(in: marks))) }
  @objc private func tapped(_ g: UITapGestureRecognizer) { point(g, grip: nil) }
  private func point(_ g: UITapGestureRecognizer, grip: Int?) {
    send("point", .obj(["at": .point(ground.view.convert(g.location(in: marks), toCoordinateFrom: marks)), "grip": grip.map { .num(Double($0)) } ?? .null]))
  }
}

/// The lines and grips over the map. Takes only the touches near a grip, so that the map keeps the others.
private final class Marks: UIView {
  private let dim = CAShapeLayer(), line = CAShapeLayer(), dots = CAShapeLayer()
  private var grips: [CGPoint] = []

  override init(frame: CGRect) {
    super.init(frame: frame)
    dim.fillRule = .evenOdd; dim.fillColor = UIColor.black.withAlphaComponent(0.4).cgColor
    line.fillColor = nil; line.lineWidth = 3; line.lineJoin = .round
    dots.fillColor = UIColor.white.cgColor; dots.lineWidth = 3
    for l in [dim, line, dots] { layer.addSublayer(l) }
  }
  required init?(coder: NSCoder) { fatalError() }

  func set(ring: [CGPoint], grips: [CGPoint], open: Bool, warn: Bool) {
    self.grips = grips
    let path = UIBezierPath()
    for (i, p) in ring.enumerated() { if i == 0 { path.move(to: p) } else { path.addLine(to: p) } }
    if !open, !ring.isEmpty { path.close() }
    let out = UIBezierPath(rect: bounds.insetBy(dx: -50, dy: -50)); if !open { out.append(path) }
    let round = UIBezierPath()
    for (i, p) in grips.enumerated() { let r: CGFloat = open && i == 0 ? 13 : 9; round.append(UIBezierPath(ovalIn: CGRect(x: p.x - r, y: p.y - r, width: 2 * r, height: 2 * r))) }
    let color = Tokens.color(warn ? "warn" : "accent").resolvedColor(with: traitCollection).cgColor
    CATransaction.begin(); CATransaction.setDisableActions(true)
    dim.path = open ? nil : out.cgPath; line.path = path.cgPath; dots.path = round.cgPath; line.strokeColor = warn ? color : UIColor.white.cgColor; dots.strokeColor = color
    CATransaction.commit()
  }
  func grip(at p: CGPoint) -> Int? {
    let near = grips.enumerated().min { hypot($0.element.x - p.x, $0.element.y - p.y) < hypot($1.element.x - p.x, $1.element.y - p.y) }
    return near.flatMap { hypot($0.element.x - p.x, $0.element.y - p.y) <= 24 ? $0.offset : nil }
  }
  override func point(inside p: CGPoint, with event: UIEvent?) -> Bool { grip(at: p) != nil }
}
