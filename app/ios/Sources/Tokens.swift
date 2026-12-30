import SwiftUI

/// Colours by role from ui/tokens.json, reloadable while the app runs.
@MainActor enum Tokens {
  private static var colors: [String: UIColor] = [:]

  static func load(_ j: J) {
    colors = j["color"].object.compactMapValues { v in
      guard let light = v["$value"].string.flatMap(hex) else { return nil }
      let dark = v["$extensions"]["dark"].string.flatMap(hex) ?? light
      return UIColor { $0.userInterfaceStyle == .dark ? dark : light }
    }
  }
  static func color(_ name: String) -> UIColor { colors[name] ?? .magenta }

  private static func hex(_ s: String) -> UIColor? {
    guard s.hasPrefix("#"), let n = Int(s.dropFirst(), radix: 16) else { return nil }
    return UIColor(red: Double(n >> 16 & 255) / 255, green: Double(n >> 8 & 255) / 255, blue: Double(n & 255) / 255, alpha: 1)
  }
}

@MainActor extension Color {
  static func token(_ name: String) -> Color { Color(uiColor: Tokens.color(name)) }
}
