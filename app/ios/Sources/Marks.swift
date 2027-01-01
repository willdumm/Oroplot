import UIKit

/// The corners of something drawn by hand, or of an area, over a map. Each can be dragged. Takes only the touches near one, so that the map keeps the others.
/// What a drag or a touch means is decided in `app_core::screens`, from the events `grip` and `point`.
@MainActor final class Marks: UIView {
  var send: (String, J) -> Void = { _, _ in }
  /// A drag is over.
  var released: () -> Void = {}
  /// `corners`, `grips`, `open` (not closed to an area) and `warn` of the view.
  var shape = J.null { didSet { draw() } }
  /// Darkens what is outside a closed shape, instead of coloring it.
  var dims = true
  var busy: Bool { held != nil }
  private let ground: GroundMap
  private var held: Int?
  private let dim = CAShapeLayer(), line = CAShapeLayer(), dots = CAShapeLayer()
  private var grips: [CGPoint] = []

  init(_ ground: GroundMap) {
    self.ground = ground
    super.init(frame: .zero)
    addGestureRecognizer(UIPanGestureRecognizer(target: self, action: #selector(dragged))); addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(tappedGrip)))
    dim.fillRule = .evenOdd; dim.fillColor = UIColor.black.withAlphaComponent(0.4).cgColor
    line.fillColor = nil; line.lineWidth = 3; line.lineJoin = .round
    dots.fillColor = UIColor.white.cgColor; dots.lineWidth = 3
    for l in [dim, line, dots] { layer.addSublayer(l) }
  }
  required init?(coder: NSCoder) { fatalError() }

  /// Again whenever the map moved.
  func draw() {
    let at = { (c: J) in self.ground.view.convert(c.coordinate, toPointTo: self) }
    let ring = shape["corners"].array.map(at), open = shape["open"].truthy, warn = shape["warn"].truthy
    grips = shape["grips"].array.map(at)
    let path = UIBezierPath()
    for (i, p) in ring.enumerated() { if i == 0 { path.move(to: p) } else { path.addLine(to: p) } }
    if !open, !ring.isEmpty { path.close() }
    let out = UIBezierPath(rect: bounds.insetBy(dx: -50, dy: -50)); if !open { out.append(path) }
    let round = UIBezierPath()
    for (i, p) in grips.enumerated() { let r: CGFloat = dims && open && i == 0 ? 13 : 9; round.append(UIBezierPath(ovalIn: CGRect(x: p.x - r, y: p.y - r, width: 2 * r, height: 2 * r))) }
    let tint = Tokens.color(warn ? "warn" : "accent").resolvedColor(with: traitCollection), color = tint.cgColor
    CATransaction.begin(); CATransaction.setDisableActions(true)
    dim.path = open || !dims ? nil : out.cgPath; line.fillColor = open || dims ? nil : tint.withAlphaComponent(0.2).cgColor; line.path = path.cgPath; dots.path = round.cgPath; line.strokeColor = warn || !dims ? color : UIColor.white.cgColor; dots.strokeColor = color
    CATransaction.commit()
  }
  func grip(at p: CGPoint) -> Int? {
    let near = grips.enumerated().min { hypot($0.element.x - p.x, $0.element.y - p.y) < hypot($1.element.x - p.x, $1.element.y - p.y) }
    return near.flatMap { hypot($0.element.x - p.x, $0.element.y - p.y) <= 24 ? $0.offset : nil }
  }
  override func point(inside p: CGPoint, with event: UIEvent?) -> Bool { grip(at: p) != nil }

  @objc private func dragged(_ g: UIPanGestureRecognizer) {
    let p = g.location(in: self)
    if g.state == .began { let t = g.translation(in: self); held = grip(at: CGPoint(x: p.x - t.x, y: p.y - t.y)) }
    guard let i = held else { return }
    let going = g.state == .began || g.state == .changed
    send("grip", .obj(["i": .num(Double(i)), "at": .point(ground.view.convert(p, toCoordinateFrom: self)), "moving": .bool(going)]))
    if !going { held = nil; released() }
  }
  @objc private func tappedGrip(_ g: UITapGestureRecognizer) { point(g, grip: grip(at: g.location(in: self))) }
  /// A touch on the map or on a grip.
  func point(_ g: UITapGestureRecognizer, grip: Int?) {
    send("point", .obj(["at": .point(ground.view.convert(g.location(in: self), toCoordinateFrom: self)), "grip": grip.map { .num(Double($0)) } ?? .null]))
  }
}
