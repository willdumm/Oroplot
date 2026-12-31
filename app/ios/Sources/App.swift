import SwiftUI

@main struct TerrapicApp: App {
  init() {
    // Unattended: run the recorded solves, print them and quit.
    if let path = ProcessInfo.processInfo.environment["TERRAPIC_BENCH"] {
      func say(_ s: String) { FileHandle.standardOutput.write(Data("BENCH \(s)\n".utf8)) }
      do { for r in try bench(path: path, repeats: 2) { say("\(r)") } } catch { say("failed \(error)") }
      exit(0)
    }
  }
  var body: some Scene { WindowGroup { Home() } }
}

struct Home: View {
  @State private var picker: Picker?
  @State private var link = DevLink()
  @AppStorage("computer") private var computer = ""
  private let env = ProcessInfo.processInfo.environment
  private let scenarios = (Bundle.main.urls(forResourcesWithExtension: "json", subdirectory: "scenarios/pair-picker") ?? []).sorted { $0.lastPathComponent < $1.lastPathComponent }

  var body: some View {
    NavigationStack {
      List {
        Section { Button("Match a trail board to the map") { open(nil) }.accessibilityIdentifier("start") }
        Section {
          NavigationLink("Engine speed on this phone") { BenchView() }
          if OfflineMap.available { NavigationLink("Offline map") { OfflineMapView(place: nil) } }
        }
        Section {
          TextField("192.168.1.20:8940", text: $computer).keyboardType(.URL).textInputAutocapitalization(.never).autocorrectionDisabled()
        } header: { Text("Load screens from a computer") } footer: { Text("Run app/tools/dev-server.mjs there. Changes then show here within a second.") }
        Section("Every state of the screen") { ForEach(scenarios, id: \.self) { u in Button(u.deletingPathExtension().lastPathComponent) { open(u) } } }
      }
      .navigationTitle("Oroplot trial")
    }
    .fullScreenCover(isPresented: .constant(env["TERRAPIC_MAP"] != nil)) { NavigationStack { OfflineMapView(place: env["TERRAPIC_MAP"]) } }
    .fullScreenCover(isPresented: Binding(get: { picker != nil }, set: { if !$0 { close() } })) { if let picker { ScreenView(picker: picker) } }
    .task {
      if let s = env["TERRAPIC_SCENARIO"] { open(scenarios.first { $0.lastPathComponent == "\(s).json" }, still: true) }
      // For pictures of the preview: how strong the photo is over the map.
      if let k = env["TERRAPIC_PREVIEW"].flatMap(Double.init) {
        picker?.dispatch("set", .obj(["key": .str("overlay"), "value": .num(k)])); picker?.dispatch("set", .obj(["key": .str("show"), "value": .str("second")]))
      }
    }
  }

  private func open(_ scenario: URL?, still: Bool = false) {
    if still { UIView.setAnimationsEnabled(false) }
    let p = Picker()
    p.leave = { close() }
    if let scenario, let j = try? J.parse(Data(contentsOf: scenario)) { p.replay(j["events"]) }
    picker = p
    let address = env["TERRAPIC_DEV"] ?? computer
    if !address.isEmpty { link.start(address) { [weak p] f in p?.load(f); return p?.note } }
  }
  private func close() { link.stop(); picker = nil }
}
