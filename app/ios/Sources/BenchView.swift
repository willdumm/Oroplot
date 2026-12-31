import SwiftUI

/// Runs the recorded solves (trial B) and shows time, memory and heat beside the laptop's answers.
struct BenchView: View {
  @State private var lines: [String] = []
  @State private var busy = false
  @State private var copied: Bool?
  private let files = Bundle.main.urls(forResourcesWithExtension: "json", subdirectory: "Bench") ?? []

  var body: some View {
    List {
      if files.isEmpty { Text("This build has no recorded solves in it.") }
      Button(busy ? "Solving…" : "Run") { run() }.disabled(busy || files.isEmpty)
      ForEach(lines, id: \.self) { Text($0).font(.footnote.monospaced()).textSelection(.enabled) }
      if !lines.isEmpty, !busy {
        let all = lines.joined(separator: "\n")
        Button(copied == nil ? "Copy results" : copied == true ? "Copied" : "Couldn't copy: use Share") {
          UIPasteboard.general.string = all; copied = UIPasteboard.general.string == all
        }.accessibilityIdentifier("copy")
        ShareLink("Share results", item: all)
      }
    }.navigationTitle("Engine speed")
  }

  private func run() {
    busy = true; copied = nil; lines = ["\(Self.device()), iOS \(UIDevice.current.systemVersion), heat before: \(Self.heat())"]
    Task {
      for f in files {
        let result = await Task.detached(priority: .userInitiated) { Result { try bench(path: f.path, repeats: 2) } }.value
        switch result {
        case .success(let rows):
          for r in rows {
            lines.append("\(r.name): \(r.solveMs.map { String(format: "%.1f", $0 / 1000) }.joined(separator: ", ")) s, terrain \(String(format: "%.1f", r.loadMs / 1000)) s, yaw \(String(format: "%.3f", r.yaw)), alt \(String(format: "%.2f", r.alt)), misfit \(String(format: "%.3f", r.misfitPx)), missing \(r.missing), \(r.threads) cores")
          }
        case .failure(let e): lines.append("\(f.lastPathComponent): \(e)")
        }
      }
      lines.append("heat after: \(Self.heat()), memory now \(Self.memory()) MB"); busy = false
    }
  }
  static func heat() -> String { ["normal", "fair", "serious", "critical"][ProcessInfo.processInfo.thermalState.rawValue] }
  private static func device() -> String {
    var u = utsname(); uname(&u)
    return withUnsafeBytes(of: &u.machine) { String(decoding: $0.prefix { $0 != 0 }, as: UTF8.self) }
  }
  static func memory() -> Int {
    var i = task_vm_info_data_t(), n = mach_msg_type_number_t(MemoryLayout<task_vm_info_data_t>.size / MemoryLayout<natural_t>.size)
    let ok = withUnsafeMutablePointer(to: &i) { $0.withMemoryRebound(to: integer_t.self, capacity: Int(n)) { task_info(mach_task_self_, task_flavor_t(TASK_VM_INFO), $0, &n) } }
    return ok == KERN_SUCCESS ? Int(i.phys_footprint / 1_048_576) : -1
  }
}
