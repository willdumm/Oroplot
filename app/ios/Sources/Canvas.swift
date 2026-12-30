import UIKit

/// What a picture view shows: the world point in its middle, points per world unit, and turn.
struct Look: Equatable {
  var x = 0.0, y = 0.0, s = 1.0, r = 0.0
}

struct Pin {
  var id: Int?, label: String, at: CGPoint, color: UIColor, off = false, ringed = false
}

/// A picture laid out in a world, with the marks on it. `flip` is 1 if the world's y points down (a photo),
/// -1 if it points up (the ground). The lens is a second, smaller one.
final class Canvas: UIView {
  let flip: Double
  private let picture = CALayer(), draped = CALayer(), marks = Marks()
  private let origin: CGPoint, unit: Double
  var look = Look() { didSet { place() } }

  /// `origin`: world position of the picture's top left corner; `unit`: world units per picture pixel.
  init(image: UIImage, origin: CGPoint, unit: Double, flip: Double) {
    self.flip = flip; self.origin = origin; self.unit = unit
    super.init(frame: .zero)
    clipsToBounds = true
    picture.contents = image.cgImage
    picture.anchorPoint = .zero
    picture.bounds = CGRect(x: 0, y: 0, width: image.cgImage?.width ?? 1, height: image.cgImage?.height ?? 1)
    picture.minificationFilter = .trilinear
    layer.addSublayer(picture)
    draped.anchorPoint = .zero; draped.minificationFilter = .trilinear; draped.isHidden = true
    layer.addSublayer(draped)
    marks.canvas = self; marks.backgroundColor = .clear; marks.isUserInteractionEnabled = false
    marks.contentMode = .redraw
    addSubview(marks)
  }
  required init?(coder: NSCoder) { fatalError("not used") }

  override func layoutSubviews() { super.layoutSubviews(); marks.frame = bounds; place() }

  func toScreen(_ p: CGPoint) -> CGPoint {
    let a = cos(look.r) * look.s, b = sin(look.r) * look.s, dx = p.x - look.x, dy = (p.y - look.y) * flip
    return CGPoint(x: bounds.midX + a * dx - b * dy, y: bounds.midY + b * dx + a * dy)
  }
  func toWorld(_ q: CGPoint) -> CGPoint {
    let a = cos(look.r) / look.s, b = sin(look.r) / look.s, dx = q.x - bounds.midX, dy = q.y - bounds.midY
    return CGPoint(x: look.x + a * dx + b * dy, y: look.y + (-b * dx + a * dy) * flip)
  }
  private func place() {
    CATransaction.begin(); CATransaction.setDisableActions(true)
    lay(picture, origin, unit)
    if let overlay { lay(draped, overlay.origin, overlay.unit) }
    CATransaction.commit()
    marks.setNeedsDisplay()
  }

  private func lay(_ l: CALayer, _ origin: CGPoint, _ unit: Double) {
    l.position = toScreen(origin)
    l.setAffineTransform(CGAffineTransform(rotationAngle: look.r).scaledBy(x: look.s * unit, y: look.s * unit))
  }

  /// A second picture over the first, under the marks.
  var overlay: Overlay? {
    didSet {
      CATransaction.begin(); CATransaction.setDisableActions(true)
      draped.contents = overlay?.image; draped.isHidden = overlay == nil
      draped.bounds = CGRect(x: 0, y: 0, width: overlay?.image.width ?? 0, height: overlay?.image.height ?? 0)
      CATransaction.commit()
      place()
    }
  }
  var overlayStrength = 1.0 {
    didSet { CATransaction.begin(); CATransaction.setDisableActions(true); draped.opacity = Float(overlayStrength); CATransaction.commit() }
  }
  /// The user's own position.
  var here: CGPoint? { didSet { marks.setNeedsDisplay() } }

  var pins: [Pin] = [] { didSet { marks.setNeedsDisplay() } }
  /// Where the fit puts each point, as lines from the pins.
  var misfits: [(CGPoint, CGPoint)] = [] { didSet { marks.setNeedsDisplay() } }
  var crosshair: (color: UIColor, dim: Bool)? { didSet { marks.setNeedsDisplay() } }

  private final class Marks: UIView {
    weak var canvas: Canvas?
    override func draw(_ rect: CGRect) {
      guard let v = canvas, let c = UIGraphicsGetCurrentContext() else { return }
      c.setLineCap(.round)
      c.setStrokeColor(Tokens.color("pair").cgColor); c.setLineWidth(2)
      for (a, b) in v.misfits { c.move(to: v.toScreen(a)); c.addLine(to: v.toScreen(b)) }
      c.strokePath()
      if let here = v.here.map(v.toScreen) {
        c.setFillColor(UIColor(red: 0.11, green: 0.45, blue: 0.91, alpha: 1).cgColor); c.setStrokeColor(UIColor.white.cgColor); c.setLineWidth(2.5)
        c.addEllipse(in: CGRect(x: here.x - 7, y: here.y - 7, width: 14, height: 14)); c.drawPath(using: .fillStroke)
      }
      if let x = v.crosshair { cross(c, x.color, x.dim ? 0.45 : 1) }
      for p in v.pins { pin(c, p, v.toScreen(p.at)) }
    }
    private func cross(_ c: CGContext, _ color: UIColor, _ alpha: CGFloat) {
      let m = CGPoint(x: bounds.midX, y: bounds.midY)
      c.setAlpha(alpha)
      for (col, w) in [(UIColor.white, 4.5), (color, 2.0)] {
        c.setStrokeColor(col.cgColor); c.setLineWidth(w)
        for (dx, dy) in [(1.0, 0.0), (-1, 0), (0, 1), (0, -1)] {
          c.move(to: CGPoint(x: m.x + dx * 6, y: m.y + dy * 6)); c.addLine(to: CGPoint(x: m.x + dx * 22, y: m.y + dy * 22))
        }
        c.strokePath()
      }
      for (col, r) in [(UIColor.white, 2.6), (color, 1.5)] {
        c.setFillColor(col.cgColor); c.fillEllipse(in: CGRect(x: m.x - r, y: m.y - r, width: 2 * r, height: 2 * r))
      }
      c.setAlpha(1)
    }
    /// A numbered pin whose tip is the point, so that the point itself stays visible.
    private func pin(_ c: CGContext, _ p: Pin, _ at: CGPoint) {
      let x = at.x, y = at.y, path = CGMutablePath()
      path.move(to: at)
      path.addCurve(to: CGPoint(x: x - 11, y: y - 22), control1: CGPoint(x: x - 4, y: y - 10), control2: CGPoint(x: x - 11, y: y - 12))
      path.addArc(center: CGPoint(x: x, y: y - 22), radius: 11, startAngle: .pi, endAngle: 0, clockwise: false)
      path.addCurve(to: at, control1: CGPoint(x: x + 11, y: y - 12), control2: CGPoint(x: x + 4, y: y - 10))
      c.setAlpha(p.off ? 0.5 : 1)
      c.setFillColor(p.color.cgColor); c.setStrokeColor(UIColor.white.cgColor); c.setLineWidth(2)
      c.addPath(path); c.drawPath(using: .fillStroke)
      if p.ringed {
        c.setStrokeColor(UIColor(red: 1, green: 0.69, blue: 0.13, alpha: 1).cgColor); c.setLineWidth(3)
        c.strokeEllipse(in: CGRect(x: x - 16, y: y - 38, width: 32, height: 32))
      }
      let s = NSAttributedString(string: p.label, attributes: [.font: UIFont.boldSystemFont(ofSize: 12), .foregroundColor: UIColor.white])
      let z = s.size(); s.draw(at: CGPoint(x: x - z.width / 2, y: y - 22 - z.height / 2))
      if p.off {
        c.setStrokeColor(UIColor.white.cgColor); c.setLineWidth(2.5)
        c.move(to: CGPoint(x: x - 8, y: y - 14)); c.addLine(to: CGPoint(x: x + 8, y: y - 30)); c.strokePath()
      }
      c.setAlpha(1)
    }
  }
}
