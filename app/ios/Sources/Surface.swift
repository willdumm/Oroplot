import Observation
import UIKit

/// What `ScreenView` draws: a layout file from ui/screens, the texts, and the data that fills it. Subclasses bring the logic.
@MainActor @Observable class Surface {
  var components: [String: J] = [:]
  var resolve = Resolver(model: .null, strings: [:])
  var note: String? // a problem in a reloaded file, for developers
  /// A word every screen uses: back, close, cancel.
  func word(_ k: String) -> String { text("common.\(k)") }
  func text(_ k: String) -> String { resolve.strings[k]?.string ?? k }

  /// Takes a layout and the texts. False if the file can't be used.
  func lay(_ screen: J, _ strings: J) -> Bool {
    let list = screen["updateComponents"]["components"].array
    if list.isEmpty { note = "the screen file has no components"; return false }
    components = Dictionary(list.map { ($0["id"].string ?? "?", $0) }, uniquingKeysWith: { a, _ in a })
    resolve.strings = strings.object
    return true
  }
  /// What the user did: an event of the layout.
  func dispatch(_ name: String, _ context: J = .null) {}
  /// The view for one of the catalog's NATIVE components.
  func canvas(_ component: String) -> UIView? { nil }
}

/// A native view that draws the `show` value of its component.
@MainActor protocol Shown: UIView { func show(_ j: J) }

enum Files {
  static func data(_ name: String, _ ext: String = "json", in folder: String? = nil) -> Data {
    Bundle.main.url(forResource: name, withExtension: ext, subdirectory: folder).flatMap { try? Data(contentsOf: $0) } ?? Data()
  }
  static func json(_ name: String, in folder: String? = nil) -> J { (try? J.parse(data(name, in: folder))) ?? .null }
}

/// A screen with its logic in Rust (`app_core::screens`).
@MainActor final class LiveScreen: Surface, Identifiable {
  private let logic: Screen
  private let canvases: [String: UIView]
  /// Does what the logic asks of the app.
  var perform: (J) -> Void = { _ in }
  /// What an event needs from the phone: names on the map, chance.
  var extras: (String) -> [String: J] = { _ in [:] }

  init(_ layout: String, _ logic: Screen, canvases: [String: UIView] = [:]) {
    self.logic = logic; self.canvases = canvases
    super.init()
    _ = lay(Files.json(layout, in: "Screens"), Files.json("en"))
  }
  override func canvas(_ component: String) -> UIView? { canvases[component] }
  override func dispatch(_ name: String, _ context: J = .null) {
    send(.obj(context.object.merging(extras(name)) { a, _ in a }.merging(["name": .str(name)]) { _, b in b }))
  }
  private func send(_ event: J) {
    let step = logic.handle(event: event.text)
    resolve.model = .obj(["view": (try? J.parse(Data(step.view.utf8))) ?? .null])
    for e in ((try? J.parse(Data(step.effects.utf8))) ?? .null).array { perform(e) }
    guard let work = step.work else { return }
    Task { [weak self] in
      let answer = await Task.detached(priority: .userInitiated) { work.run() }.value
      if let event = try? J.parse(Data(answer.utf8)) { self?.send(event) }
    }
  }
}
