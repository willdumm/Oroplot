import JavaScriptCore
import Observation
import UIKit

/// The pair picker: joins the screen logic (core.js for now, Rust later), the layout file and the two picture views.
@MainActor @Observable final class Picker {
  struct Files: Sendable { var screen, strings, tokens: J; var core: String }

  private(set) var components: [String: J] = [:]
  private(set) var resolve = Resolver(model: .null, strings: [:])
  /// A word every screen uses: back, close, cancel.
  func word(_ k: String) -> String { resolve.strings["common.\(k)"]?.string ?? k }
  private(set) var note: String? // a problem in a reloaded file
  var done: String? // what was accepted, in words, until the user answers
  private var ui: [String: J] = ["show": .str("both"), "sheet": .bool(false), "linked": .bool(true), "overlay": .num(0.7)]
  @ObservationIgnored private var js = JSContext()!
  @ObservationIgnored private var state = J.null
  @ObservationIgnored private var view = J.null
  @ObservationIgnored private var lines = J.null
  @ObservationIgnored private weak var leader: Pane? // the picture moved first; the other follows
  @ObservationIgnored private var flattener: Flattener? // only while the preview is open
  @ObservationIgnored private var fitChanged = true
  @ObservationIgnored let photo: Pane
  @ObservationIgnored let ground: Pane
  @ObservationIgnored var leave: () -> Void = {}
  private static let here = CGPoint(x: -330, y: -880)

  init(files: Files = .bundled()) {
    photo = Pane(image: UIImage(named: "board.jpg")!, origin: .zero, unit: 1, flip: 1, home: Look(x: 1200, y: 880), span: CGSize(width: 2150, height: 1350),
                 zoom: 0.08...6, limits: CGRect(x: 0, y: 0, width: 2400, height: 1800))
    ground = Pane(image: UIImage(named: "map.jpg")!, origin: CGPoint(x: -2600, y: 2200), unit: 1 / 0.7, flip: -1, home: Look(x: 0, y: 120), span: CGSize(width: 3400, height: 2600),
                  zoom: 0.06...4, limits: CGRect(x: -2600, y: -2200, width: 5200, height: 4400))
    ground.canvas.here = Self.here
    load(files)
    for (pane, event) in [(photo, "pickImage"), (ground, "pickGround")] {
      pane.moved = { [weak self, unowned pane] in self?.follow(pane) }
      pane.tappedPin = { [weak self] id in self?.dispatch("select", .obj(["id": .num(Double(id))])) }
      pane.picked = { [weak self, unowned pane] w in
        guard let self else { return }
        let isPhoto = pane === self.photo, s = 2 / pane.canvas.look.s * (isPhoto ? self.metresPerPixel(w) : 1)
        self.send(["type": .str(event), isPhoto ? "px" : "m": .point(w), "s": .num(s)])
      }
    }
    photo.accessibilityIdentifier = "photo_pane"; ground.accessibilityIdentifier = "map_pane"
  }

  /// Takes new files while running; the pairs stay.
  func load(_ f: Files) {
    let next = JSContext()!; var problem: String?
    next.exceptionHandler = { _, e in problem = e?.toString() }
    next.evaluateScript(f.core.replacingOccurrences(of: "(?m)^export ", with: "", options: .regularExpression))
    next.evaluateScript((try? String(contentsOf: Bundle.main.url(forResource: "glue", withExtension: "js")!, encoding: .utf8)) ?? "")
    if problem == nil, state != .null { next.objectForKeyedSubscript("restore").call(withArguments: [state.text]) }
    let list = f.screen["updateComponents"]["components"].array
    if list.isEmpty { problem = "the screen file has no components" }
    if let problem { note = problem; return }
    note = nil; js = next; Tokens.load(f.tokens)
    components = Dictionary(list.map { ($0["id"].string ?? "?", $0) }, uniquingKeysWith: { a, _ in a })
    resolve.strings = f.strings.object
    take(js.evaluateScript("out()"))
  }
  func replay(_ events: J) {
    take(js.objectForKeyedSubscript("replay").call(withArguments: [events.text]))
    if let p = view["pairs"].array.first(where: { $0["selected"].truthy }) { centre(on: p, glide: false) }
    else { leader = photo; follow(photo) }
  }

  // MARK: events
  func dispatch(_ name: String, _ context: J = .null) {
    switch name {
    case "set":
      ui[context["key"].string ?? ""] = context["value"]
      if context["key"].string == "linked", context["value"].truthy { leader = photo; follow(photo) }
      redraw()
      if context["key"].string == "show", ui["show"]?.string == "second" { showWholeBoard() }
    case "locate": var v = ground.canvas.look; v.x = Self.here.x; v.y = Self.here.y; v.s = max(v.s, 0.25); ground.glide(v, byUser: true)
    case "cancel": leave()
    case "primary": primary()
    case "accept":
      send(["type": .str("accept")])
      let used = view["pairs"].array.filter { !$0["off"].truthy }.count, error = view["fit"]["error_m"]
      let off = resolve(.obj(["@call": .str("distance"), "args": .obj(["metres": error])]), scope: .null).string ?? ""
      if view["accepted"].truthy { done = "\(used) pairs, \(error == .null ? "not checked" : "about \(off) off")." }
    default:
      send(context.object.merging(["type": .str(name)]) { a, _ in a })
      if name == "select", let p = view["pairs"].array.first(where: { $0["selected"].truthy }) { centre(on: p, glide: true) }
    }
  }
  /// Moves the map so that the preview shows all of the board, once the map has the whole screen.
  private func showWholeBoard() {
    guard var v = matching(photo, photo.canvas.look), let c = js.objectForKeyedSubscript("boardCentre").call(withArguments: [])?.toArray() as? [Double], c.count == 2 else { return }
    v.x = c[0]; v.y = c[1]
    Task {
      repeat { try? await Task.sleep(for: .milliseconds(60)) } while ground.bounds.isEmpty && ui["show"]?.string == "second"
      guard !ground.bounds.isEmpty else { return }
      let size = ground.bounds.size; v.s = min(size.width / 4300, size.height / 2600)
      ground.glide(v)
    }
  }
  private func drapePhoto() {
    guard ui["show"]?.string == "second" else { flattener = nil; ground.canvas.overlay = nil; fitChanged = true; return }
    ground.canvas.overlayStrength = ui["overlay"]?.number ?? 0.7
    guard fitChanged else { return }
    fitChanged = false
    if flattener == nil { flattener = Flattener(photo: UIImage(named: "board.jpg")!, limits: CGRect(x: -2600, y: -2200, width: 5200, height: 4400)) }
    let nodes = js.objectForKeyedSubscript("mesh").call(withArguments: [40, 30])?.toArray() as? [Double]
    ground.canvas.overlay = nodes.flatMap { flattener?.overlay(nodes: $0, columns: 40) }
  }
  /// Adds or moves a pair from what is under the crosshairs. If one side is held already, only the other is taken.
  private func primary() {
    let a = photo.canvas.look, b = ground.canvas.look, px = CGPoint(x: a.x, y: a.y), m = CGPoint(x: b.x, y: b.y)
    let sa = 2 / a.s * metresPerPixel(px), sb = 2 / b.s, pending = view["pending"]
    if pending["px"] != .null { send(["type": .str("pickGround"), "m": .point(m), "s": .num(sb)]) }
    else if pending["m"] != .null { send(["type": .str("pickImage"), "px": .point(px), "s": .num(sa)]) }
    else { send(["type": view["primary"]["key"], "id": state["selected"], "px": .point(px), "m": .point(m), "s": .num(hypot(sa, sb))]) }
  }
  private func send(_ e: [String: J]) {
    take(js.objectForKeyedSubscript("step").call(withArguments: [J.obj(e).text]))
    leader = nil
  }

  // MARK: state to screen
  private func take(_ v: JSValue?) {
    guard let s = v?.toString(), let j = try? J.parse(Data(s.utf8)), j.has("view") else { note = "the screen logic gave no answer"; return }
    state = j["state"]; view = j["view"]; lines = j["lines"]; fitChanged = true
    redraw()
  }
  private func redraw() {
    let picked = state["pairs"].array.first { $0["id"] == state["selected"] }
    ui["selected"] = picked?["id"] ?? .null; ui["selected_off"] = .bool(picked?["off"].truthy ?? false)
    ui["fit_key"] = .str(view["fit"]["error_m"] == .null ? "fit_unchecked" : "fit_error")
    if !view["can"]["preview"].truthy { ui["show"] = .str("both") }
    resolve.model = .obj(["view": view, "ui": .obj(ui)])
    let accent = Tokens.color("accent"), both = ui["show"]?.string == "both"
    for (pane, key) in [(photo, "px"), (ground, "m")] {
      var pins = view["pairs"].array.map { p in
        Pin(id: p["id"].number.map(Int.init), label: String(format: "%g", p["n"].number ?? 0), at: p[key].cgPoint,
            color: p["selected"].truthy ? accent : Tokens.color("pair"), off: p["off"].truthy, ringed: p["flagged"].truthy)
      }
      let held = view["pending"][key]
      if held != .null { pins.append(Pin(id: nil, label: "?", at: held.cgPoint, color: accent)) }
      pane.canvas.pins = pins
      pane.canvas.crosshair = both ? (color: accent, dim: held != .null) : nil
    }
    drapePhoto()
    ground.canvas.misfits = view["pairs"].array.compactMap { p in
      guard both, p["error_m"] != .null, let id = p["id"].number, lines["\(Int(id))"] != .null else { return nil }
      return (p["m"].cgPoint, lines["\(Int(id))"].cgPoint)
    }
  }

  // MARK: the two views together
  private func metresPerPixel(_ p: CGPoint) -> Double {
    js.objectForKeyedSubscript("metresPerPixel").call(withArguments: [p.x, p.y])?.toDouble() ?? 1.6
  }
  private func matching(_ from: Pane, _ v: Look) -> Look? {
    let f = js.objectForKeyedSubscript(from === photo ? "toGround" : "toPhoto").call(withArguments: [v.x, v.y, v.s, v.r])
    guard let a = f?.toArray() as? [Double], a.count == 4 else { return nil }
    return Look(x: a[0], y: a[1], s: a[2], r: a[3])
  }
  private func follow(_ pane: Pane) {
    guard ui["linked"]?.truthy == true, ui["show"]?.string == "both" else { return }
    if leader == nil { leader = pane }
    if leader === pane, let v = matching(pane, pane.canvas.look) { (pane === photo ? ground : photo).show(v) }
  }
  private func centre(on p: J, glide: Bool) {
    leader = nil
    let a = p["px"].cgPoint, b = p["m"].cgPoint
    let v = Look(x: a.x, y: a.y, s: max(photo.canvas.look.s, 0.7), r: photo.canvas.look.r)
    var w = matching(photo, v) ?? ground.canvas.look; w.x = b.x; w.y = b.y
    if glide { photo.glide(v); ground.glide(w) } else { photo.show(v); ground.show(w) }
  }
}

extension J {
  static func point(_ p: CGPoint) -> J { .arr([.num(p.x), .num(p.y)]) }
  var cgPoint: CGPoint { CGPoint(x: self[0].number ?? 0, y: self[1].number ?? 0) }
}

extension Picker.Files {
  static func bundled() -> Self {
    func data(_ n: String, _ e: String) -> Data { (try? Data(contentsOf: Bundle.main.url(forResource: n, withExtension: e)!)) ?? Data() }
    func json(_ n: String) -> J { (try? J.parse(data(n, "json"))) ?? .null }
    return Self(screen: json("pair-picker"), strings: json("en"), tokens: json("tokens"), core: String(decoding: data("core", "js"), as: UTF8.self))
  }
}
