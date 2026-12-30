import UIKit

/// A picture to move, zoom, turn and pick from. Gestures only: what a pick means is up to `Picker`.
final class Pane: UIView, UIGestureRecognizerDelegate {
  static let holdSeconds = 0.35 // long enough that a slow drag doesn't open the lens
  let canvas: Canvas
  private let lens: Canvas, home: Look, zoom: ClosedRange<Double>, limits: CGRect
  private var fitted = false, link: CADisplayLink?
  /// World size that fills the view at first.
  private let span: CGSize

  var moved: () -> Void = {}
  var picked: (CGPoint) -> Void = { _ in }
  var tappedPin: (Int) -> Void = { _ in }

  init(image: UIImage, origin: CGPoint, unit: Double, flip: Double, home: Look, span: CGSize, zoom: ClosedRange<Double>, limits: CGRect) {
    canvas = Canvas(image: image, origin: origin, unit: unit, flip: flip)
    lens = Canvas(image: image, origin: origin, unit: unit, flip: flip)
    self.home = home; self.span = span; self.zoom = zoom; self.limits = limits
    super.init(frame: .zero)
    clipsToBounds = true
    canvas.look = home
    addSubview(canvas)
    lens.frame = CGRect(x: 0, y: 0, width: 132, height: 132)
    lens.layer.cornerRadius = 66; lens.layer.borderWidth = 3; lens.layer.borderColor = UIColor.white.cgColor
    lens.crosshair = (UIColor(red: 0.72, green: 0.23, blue: 0.13, alpha: 1), false)

    let hold = UILongPressGestureRecognizer(target: self, action: #selector(onHold))
    hold.minimumPressDuration = Self.holdSeconds; hold.allowableMovement = 7
    let twice = UITapGestureRecognizer(target: self, action: #selector(onDoubleTap)); twice.numberOfTapsRequired = 2
    for g in [UIPanGestureRecognizer(target: self, action: #selector(onPan)), UIPinchGestureRecognizer(target: self, action: #selector(onPinch)),
              UIRotationGestureRecognizer(target: self, action: #selector(onTurn)), hold, twice,
              UITapGestureRecognizer(target: self, action: #selector(onTap))] as [UIGestureRecognizer] {
      g.delegate = self; addGestureRecognizer(g)
    }
    isAccessibilityElement = true
  }
  required init?(coder: NSCoder) { fatalError("not used") }

  override func layoutSubviews() {
    super.layoutSubviews()
    canvas.frame = bounds
    if !fitted, bounds.width > 0, bounds.height > 0 {
      fitted = true; canvas.look.s = max(bounds.width / span.width, bounds.height / span.height)
    }
  }
  func goHome() { stop(); canvas.look = home; fitted = false; setNeedsLayout() }

  func show(_ to: Look) {
    var v = to
    v.s = min(zoom.upperBound, max(zoom.lowerBound, v.s))
    v.x = min(limits.maxX, max(limits.minX, v.x)); v.y = min(limits.maxY, max(limits.minY, v.y))
    v.r = remainder(v.r, 2 * .pi)
    canvas.look = v
  }

  // MARK: gliding
  private var from = Look(), to = Look(), began = 0.0, tells = false
  func glide(_ target: Look, byUser: Bool = false) {
    stop()
    if UIAccessibility.isReduceMotionEnabled { show(target); if byUser { moved() }; return }
    from = canvas.look; to = target; to.r = from.r + remainder(target.r - from.r, 2 * .pi)
    tells = byUser; began = CACurrentMediaTime()
    link = CADisplayLink(target: self, selector: #selector(tick)); link?.add(to: .main, forMode: .common)
  }
  private func stop() { link?.invalidate(); link = nil }
  @objc private func tick() {
    let k = min(1, (CACurrentMediaTime() - began) / 0.22), e = 1 - pow(1 - k, 3)
    show(Look(x: from.x + (to.x - from.x) * e, y: from.y + (to.y - from.y) * e, s: from.s * pow(to.s / from.s, e), r: from.r + (to.r - from.r) * e))
    if tells { moved() }
    if k >= 1 { stop() }
  }

  // MARK: gestures
  /// Changes the look so that world point `w` stays under `q`.
  private func keep(_ w: CGPoint, under q: CGPoint) {
    let n = canvas.toWorld(q); var v = canvas.look
    v.x += w.x - n.x; v.y += w.y - n.y
    show(v); moved()
  }
  @objc private func onPan(_ g: UIPanGestureRecognizer) {
    if g.state == .began { stop() }
    let d = g.translation(in: self), q = g.location(in: self); g.setTranslation(.zero, in: self)
    keep(canvas.toWorld(CGPoint(x: q.x - d.x, y: q.y - d.y)), under: q)
  }
  @objc private func onPinch(_ g: UIPinchGestureRecognizer) {
    guard g.state == .began || g.state == .changed else { return }
    stop()
    let q = g.location(in: self), w = canvas.toWorld(q)
    canvas.look.s = min(zoom.upperBound, max(zoom.lowerBound, canvas.look.s * g.scale)); g.scale = 1
    keep(w, under: q)
  }
  @objc private func onTurn(_ g: UIRotationGestureRecognizer) {
    guard g.state == .began || g.state == .changed else { return }
    stop()
    let q = g.location(in: self), w = canvas.toWorld(q)
    canvas.look.r += g.rotation; g.rotation = 0
    keep(w, under: q)
  }
  @objc private func onTap(_ g: UITapGestureRecognizer) {
    let q = g.location(in: self)
    if let p = canvas.pins.first(where: { let s = canvas.toScreen($0.at); return $0.id != nil && abs(s.x - q.x) < 22 && q.y > s.y - 42 && q.y < s.y + 8 }), let id = p.id { tappedPin(id); return }
    centre(on: q, zoom: 1)
  }
  @objc private func onDoubleTap(_ g: UITapGestureRecognizer) {
    var v = link == nil ? canvas.look : to
    v.s = min(zoom.upperBound, v.s * 2); glide(v, byUser: true)
  }
  private func centre(on q: CGPoint, zoom k: Double) {
    let w = canvas.toWorld(q); var v = canvas.look
    v.x = w.x; v.y = w.y; v.s *= k; glide(v, byUser: true)
  }
  @objc private func onHold(_ g: UILongPressGestureRecognizer) {
    let q = g.location(in: self)
    switch g.state {
    case .began, .changed:
      if g.state == .began { stop(); UIImpactFeedbackGenerator(style: .light).impactOccurred(); window?.addSubview(lens) }
      let w = canvas.toWorld(q)
      lens.pins = canvas.pins
      lens.look = Look(x: w.x, y: w.y, s: canvas.look.s * 2.5, r: canvas.look.r)
      guard let window else { return }
      let p = convert(q, to: window), above = p.y - 176 > window.safeAreaInsets.top
      let x = above ? p.x : p.x < window.bounds.midX ? p.x + 116 : p.x - 116
      lens.center = CGPoint(x: min(window.bounds.maxX - 70, max(70, x)), y: above ? p.y - 110 : max(70 + window.safeAreaInsets.top, p.y))
    case .ended: lens.removeFromSuperview(); picked(canvas.toWorld(q))
    default: lens.removeFromSuperview()
    }
  }
  func gestureRecognizer(_ a: UIGestureRecognizer, shouldRecognizeSimultaneouslyWith b: UIGestureRecognizer) -> Bool {
    !(a is UILongPressGestureRecognizer) && !(b is UILongPressGestureRecognizer)
  }
}
