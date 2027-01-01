import Foundation

/// Loads the screen files from a computer (app/tools/dev-server.mjs) and again whenever they change there.
@MainActor final class DevLink {
  private var task: Task<Void, Never>?

  func start(_ address: String, apply: @escaping (Picker.Source) -> String?) {
    task?.cancel()
    guard let base = URL(string: address.contains("://") ? address : "http://\(address)"), !address.isEmpty else { return }
    task = Task {
      var seen = ""
      while !Task.isCancelled {
        if let v = try? await get(base, "version"), v != seen {
          do {
            async let screen = json(base, "pair-picker.json"), strings = json(base, "en.json"), tokens = json(base, "tokens.json"), core = get(base, "core.js")
            let problem = apply(try await Picker.Source(screen: screen, strings: strings, tokens: tokens, core: core))
            _ = try? await get(base, "applied?\(v)&\(problem == nil ? "ok" : "problem")")
          } catch { _ = try? await get(base, "applied?\(v)&unreadable") }
          seen = v
        }
        try? await Task.sleep(for: .milliseconds(400))
      }
    }
  }
  func stop() { task?.cancel() }

  private func get(_ base: URL, _ path: String) async throws -> String {
    var r = URLRequest(url: URL(string: path, relativeTo: base.appending(path: "/"))!); r.cachePolicy = .reloadIgnoringLocalCacheData; r.timeoutInterval = 5
    return String(decoding: try await URLSession.shared.data(for: r).0, as: UTF8.self)
  }
  private func json(_ base: URL, _ path: String) async throws -> J { try J.parse(Data(try await get(base, path).utf8)) }
}
