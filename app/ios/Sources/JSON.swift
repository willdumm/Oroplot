import Foundation

/// Any JSON value.
enum J: Equatable, Codable, Sendable {
  case null, bool(Bool), num(Double), str(String), arr([J]), obj([String: J])

  init(from decoder: Decoder) throws {
    let c = try decoder.singleValueContainer()
    if c.decodeNil() { self = .null }
    else if let v = try? c.decode(Bool.self) { self = .bool(v) }
    else if let v = try? c.decode(Double.self) { self = .num(v) }
    else if let v = try? c.decode(String.self) { self = .str(v) }
    else if let v = try? c.decode([J].self) { self = .arr(v) }
    else { self = .obj(try c.decode([String: J].self)) }
  }
  func encode(to encoder: Encoder) throws {
    var c = encoder.singleValueContainer()
    switch self {
    case .null: try c.encodeNil()
    case .bool(let v): try c.encode(v)
    case .num(let v): try c.encode(v)
    case .str(let v): try c.encode(v)
    case .arr(let v): try c.encode(v)
    case .obj(let v): try c.encode(v)
    }
  }
  static func parse(_ data: Data) throws -> J { try JSONDecoder().decode(J.self, from: data) }
  var text: String { (try? JSONEncoder().encode(self)).map { String(decoding: $0, as: UTF8.self) } ?? "null" }

  subscript(_ key: String) -> J { if case .obj(let o) = self { return o[key] ?? .null }; return .null }
  subscript(_ i: Int) -> J { if case .arr(let a) = self, a.indices.contains(i) { return a[i] }; return .null }
  func has(_ key: String) -> Bool { if case .obj(let o) = self { return o[key] != nil }; return false }
  var array: [J] { if case .arr(let a) = self { return a }; return [] }
  var object: [String: J] { if case .obj(let o) = self { return o }; return [:] }
  var string: String? { if case .str(let s) = self { return s }; return nil }
  var number: Double? { if case .num(let n) = self { return n }; return nil }
  /// As in JavaScript: null, false, 0 and "" are false.
  var truthy: Bool {
    switch self {
    case .null: false
    case .bool(let b): b
    case .num(let n): n != 0
    case .str(let s): !s.isEmpty
    default: true
    }
  }
}

/// Fills in bindings ({"@path"}) and calls ({"@call"}) of an A2UI 1.0 value. Same rules as proto/pair-picker/render.js.
struct Resolver {
  var model: J
  var strings: [String: J]

  func callAsFunction(_ v: J, scope: J = .null) -> J {
    switch v {
    case .arr(let a): return .arr(a.map { self($0, scope: scope) })
    case .obj(let o):
      if let path = o["@path"]?.string {
        return path.split(separator: "/").reduce(path.hasPrefix("/") ? model : scope) { $0[String($1)] }
      }
      if let name = o["@call"]?.string { return call(name, self(o["args"] ?? .null, scope: scope)) }
      return .obj(o.mapValues { self($0, scope: scope) })
    default: return v
    }
  }

  private func call(_ name: String, _ a: J) -> J {
    switch name {
    case "t":
      let key = "\(a["group"].string ?? "?").\(a["key"].string ?? "?")"
      guard var s = strings[key]?.string else { return .str("[\(key)]") }
      for (k, v) in a.object {
        s = s.replacingOccurrences(of: "{\(k)}", with: v.string ?? v.number.map { String(format: "%g", $0) } ?? "")
      }
      return .str(s)
    case "distance": return .str(metres(a["metres"].number))
    case "height": return .str(a["metres"].number.map { "\(Int($0.rounded()).formatted()) m" } ?? "")
    case "size":
      guard let b = a["bytes"].number else { return .str("…") }
      return .str(b < 1e9 ? "\(Int((b / 1e6).rounded())) MB" : "\(Int((b / 1e9).rounded())) GB")
    case "date": return .str(a["day"].string.flatMap { try? Date($0, strategy: Date.ISO8601FormatStyle(timeZone: .current).year().month().day()) }?.formatted(date: .abbreviated, time: .omitted) ?? "")
    case "eq": return .bool(a["value"] == a["to"])
    case "has": return .bool(a["value"] != .null)
    case "not": return .bool(!a["value"].truthy)
    case "all": return .bool(a["values"].array.allSatisfy(\.truthy))
    default: return .str("[unknown function \(name)]")
    }
  }
}

func metres(_ m: Double?) -> String {
  guard let m else { return "" }
  if m < 100 { return "\(Int(m.rounded())) m" }
  if m < 1000 { return "\(Int((m / 10).rounded()) * 10) m" }
  return String(format: "%.1f km", m / 1000)
}
