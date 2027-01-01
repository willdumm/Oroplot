import SwiftUI

@main struct TerrapicApp: App {
  @UIApplicationDelegateAdaptor private var delegate: Delegate

  init() {
    // Unattended: run the recorded solves, print them and quit.
    if let path = ProcessInfo.processInfo.environment["TERRAPIC_BENCH"] {
      func say(_ s: String) { FileHandle.standardOutput.write(Data("BENCH \(s)\n".utf8)) }
      do { for r in try bench(path: path, repeats: 2) { say("\(r)") } } catch { say("failed \(error)") }
      exit(0)
    }
  }
  var body: some Scene { WindowGroup { Home(app: .shared) } }
}

/// The three places, and what opens over them.
struct Home: View {
  @Bindable var app: Oroplot
  @Environment(\.scenePhase) private var phase
  private let env = ProcessInfo.processInfo.environment

  var body: some View {
    let word = { (k: String) in app.settings?.resolve.strings[k]?.string ?? k }
    TabView(selection: $app.tab) {
      Group { if let map = app.map { Holder(view: map.view, label: word("tab.map")).ignoresSafeArea(edges: .top) } else { Text(app.failure ?? "") } }
        .tabItem { Label(word("tab.map"), systemImage: "map") }.tag(Oroplot.Tab.map)
      Trials().tabItem { Label(word("tab.pictures"), systemImage: "photo") }.tag(Oroplot.Tab.pictures)
      Group { if let s = app.settings { ScreenView(surface: s) } else { Text(app.failure ?? "") } }
        .tabItem { Label(word("tab.settings"), systemImage: "gearshape") }.tag(Oroplot.Tab.settings)
    }
    .tint(Color.token("accent"))
    .fullScreenCover(isPresented: Binding(get: { app.choosing != nil }, set: { _ in })) { if let s = app.choosing { ScreenView(surface: s) } }
    .alert(word("common.rename"), isPresented: Binding(get: { app.naming != nil }, set: { if !$0 { app.naming = nil } }), presenting: app.naming) { n in
      TextField(word("common.name"), text: Binding(get: { app.naming?.name ?? "" }, set: { app.naming?.name = $0 }))
      Button(word("common.save")) { app.settings?.dispatch("renamed", .obj(["id": .str(n.id), "to": .str(app.naming?.name ?? n.name)])) }
      Button(word("common.cancel"), role: .cancel) {}
    }
    .onChange(of: phase) { _, p in app.phase(p) }
    .task { if env["TERRAPIC_SCENARIO"] != nil || env["TERRAPIC_MAP"] != nil { app.tab = .pictures } else if let t = env["TERRAPIC_TAB"].flatMap(Oroplot.Tab.init) { app.tab = t } }
  }
}

/// In place of the pictures until they are built: what there is to try.
struct Trials: View {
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
          if OfflineCheck.available { NavigationLink("Offline map") { OfflineMapView(place: nil) } }
        }
        Section {
          TextField("192.168.1.20:8940", text: $computer).keyboardType(.URL).textInputAutocapitalization(.never).autocorrectionDisabled()
        } header: { Text("Load screens from a computer") } footer: { Text("Run app/tools/dev-server.mjs there. Changes then show here within a second.") }
        Section("Every state of the screen") { ForEach(scenarios, id: \.self) { u in Button(u.deletingPathExtension().lastPathComponent) { open(u) } } }
      }
      .navigationTitle("Oroplot trial")
    }
    .fullScreenCover(isPresented: .constant(env["TERRAPIC_MAP"] != nil)) { NavigationStack { OfflineMapView(place: env["TERRAPIC_MAP"]) } }
    .fullScreenCover(isPresented: Binding(get: { picker != nil }, set: { if !$0 { close() } })) { if let picker { PickerView(picker: picker) } }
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

private struct PickerView: View {
  @Bindable var picker: Picker

  var body: some View {
    ScreenView(surface: picker)
      .alert("Match accepted", isPresented: Binding(get: { picker.done != nil }, set: { if !$0 { picker.done = nil } }), presenting: picker.done) { _ in
        Button("See it on the map") { picker.dispatch("set", .obj(["key": .str("show"), "value": .str("second")])) }
        Button("Back to start") { picker.leave() }
      } message: { Text("\($0) The finished app will add the photo to your map here.") }
  }
}
