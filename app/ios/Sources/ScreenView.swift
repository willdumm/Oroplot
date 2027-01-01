import SwiftUI

/// Draws an A2UI screen file with SwiftUI controls. Covers what ui/catalog.json has, no more.
struct ScreenView: View {
  @Bindable var picker: Picker

  var body: some View {
    node("root", .null)
      .overlay(alignment: .top) {
        if let note = picker.note { Text(note).font(.footnote).padding(8).background(.yellow).foregroundStyle(.black).padding(.top, 60) }
      }
      .alert("Match accepted", isPresented: Binding(get: { picker.done != nil }, set: { if !$0 { picker.done = nil } }), presenting: picker.done) { _ in
        Button("See it on the map") { picker.dispatch("set", .obj(["key": .str("show"), "value": .str("second")])) }
        Button("Back to start") { picker.leave() }
      } message: { Text("\($0) The finished app will add the photo to your map here.") }
  }

  private func node(_ id: String, _ scope: J) -> AnyView {
    guard let c = picker.components[id] else { return AnyView(Text("[\(id)]")) }
    let get = { (k: String) in picker.resolve(c[k], scope: scope) }
    if c.has("visible"), !get("visible").truthy { return AnyView(EmptyView()) }
    let text = { (k: String) in get(k).string ?? "" }
    let send = { (k: String) in picker.dispatch(c[k]["event"]["name"].string ?? "", picker.resolve(c[k]["event"]["context"], scope: scope)) }, act = { send("action") }
    let enabled = !c.has("enabled") || get("enabled").truthy

    switch c["component"].string {
    case "Screen":
      return AnyView(NavigationStack {
        VStack(spacing: 0) { children(c, scope) }
          .background(Color.token("surface"))
          .navigationTitle(text("title")).navigationBarTitleDisplayMode(.inline)
          .toolbar {
            ToolbarItem(placement: .cancellationAction) {
              if c.has("back") {
                Button { send("back") } label: { if c["cancels"].truthy { Text(picker.word("cancel")) } else { Image(systemName: "chevron.left") } }
                  .accessibilityLabel(picker.word(c["cancels"].truthy ? "cancel" : "back"))
              } else { one(c, "leading", scope).fixedSize() }
            }
            ToolbarItem(placement: .confirmationAction) { one(c, "trailing", scope).fixedSize() }
          }
      })
    case "PanePair":
      return AnyView(PanePair(only: text("only"), first: one(c, "first", scope), second: one(c, "second", scope)))
    case "PicturePane", "GroundPane":
      let pane = c["component"].string == "PicturePane" ? picker.photo : picker.ground
      return AnyView(PaneHolder(pane: pane, label: text("label"))
        .overlay(alignment: .topLeading) {
          Text(text("label")).font(.footnote.weight(.semibold)).foregroundStyle(.white)
            .padding(.horizontal, 9).padding(.vertical, 4).background(.black.opacity(0.7), in: .rect(cornerRadius: 7)).padding(8)
            .allowsHitTesting(false).accessibilityHidden(true)
        }
        .overlay(alignment: .topTrailing) { HStack(spacing: 8) { children(c, scope) }.padding(8) })
    case "Strip":
      let items = list(c, scope)
      if items.isEmpty { return AnyView(EmptyView()) }
      let chosen = items.firstIndex { $0.scope["selected"].truthy }
      return AnyView(ScrollViewReader { reader in
        ScrollView(.horizontal, showsIndicators: false) {
          HStack(spacing: 8) { ForEach(items.indices, id: \.self) { i in node(items[i].id, items[i].scope).id(i) } }.padding(.horizontal, 12)
        }
        .padding(.top, 10)
        .onChange(of: items.count, initial: true) { reader.scrollTo(chosen ?? items.count - 1) }
        .onChange(of: chosen) { if let chosen { withAnimation { reader.scrollTo(chosen, anchor: .center) } } }
      })
    case "List": return AnyView(VStack(spacing: 0) { children(c, scope) })
    case "PairChip":
      let on = get("selected").truthy, off = get("off").truthy, flagged = get("flagged").truthy, detail = text("detail")
      return AnyView(Button(action: act) {
        HStack(spacing: 8) {
          Text(String(format: "%g", get("number").number ?? 0)).fontWeight(.bold)
            .foregroundStyle(on ? Color.token("on-accent") : .white)
            .frame(minWidth: 30, minHeight: 30).background(Color.token(on ? "accent" : "pair"), in: .circle)
          if !detail.isEmpty { Text(detail).monospacedDigit().strikethrough(off).foregroundStyle(Color.token(flagged ? "warn" : "ink")) }
        }
        .font(.subheadline).padding(.leading, 6).padding(.trailing, detail.isEmpty ? 6 : 13).frame(minHeight: 44)
        .background(Color.token("raised"), in: .capsule)
        .overlay { Capsule().strokeBorder(Color.token(on ? "accent" : "warn"), lineWidth: on || flagged ? 2 : 0) }
        .opacity(off ? 0.55 : 1)
      }
      .buttonStyle(.plain).accessibilityLabel("\(text("label")) \(detail)").accessibilityAddTraits(on ? .isSelected : []))
    case "Prompt":
      let tone = text("tone")
      return AnyView(HStack(spacing: 10) {
        Text(text("text")).font(.subheadline.weight(tone == "plain" ? .regular : .semibold))
          .foregroundStyle(Color.token(tone == "warn" ? "warn" : tone == "good" ? "good" : "ink"))
          .frame(maxWidth: .infinity, alignment: .leading)
          .accessibilityIdentifier(id)
          .onChange(of: text("text")) { _, now in AccessibilityNotification.Announcement(now).post() }
        one(c, "trailing", scope)
      }.padding(.horizontal, 14).padding(.vertical, 6).frame(minHeight: 60))
    case "ActionBar": return AnyView(HStack(spacing: 8) { children(c, scope) }.padding(.horizontal, 12).padding(.vertical, 8))
    case "Button": return AnyView(button(c, id, text("label"), pressed: get("pressed").truthy, act).disabled(!enabled))
    case "Sheet":
      return AnyView(Color.clear.frame(height: 0).sheet(isPresented: Binding(
        get: { get("open").truthy }, set: { if !$0 { send("close") } })) {
        ScrollView {
          VStack(alignment: .leading, spacing: 8) {
            HStack { Text(text("title")).font(.headline); Spacer(); Button { send("close") } label: { Image(systemName: "xmark").frame(width: 44, height: 44) }.accessibilityLabel(picker.word("close")) }
            children(c, scope)
          }.padding(16)
        }
        .foregroundStyle(Color.token("ink")).presentationDetents([.medium, .large]).presentationBackground(Color.token("surface"))
      })
    case "ChoiceRow":
      let on = get("selected").truthy
      return AnyView(Button(action: act) {
        HStack {
          VStack(alignment: .leading, spacing: 2) { Text(text("label")).fontWeight(.semibold); Text(text("detail")).font(.subheadline).foregroundStyle(Color.token("ink-soft")) }
          Spacer()
          if on { Image(systemName: "checkmark").fontWeight(.bold).foregroundStyle(Color.token("accent")) }
        }.padding(.vertical, 10).frame(minHeight: 56).contentShape(.rect)
      }
      .buttonStyle(.plain).disabled(!enabled).opacity(enabled ? 1 : 0.45).accessibilityAddTraits(on ? .isSelected : [])
      .overlay(alignment: .top) { Divider() })
    case "Slider":
      let event = c["action"]["event"]
      return AnyView(HStack {
        Text(text("label")).font(.subheadline)
        Slider(value: Binding(get: { get("value").number ?? 0 }, set: { v in
          picker.dispatch(event["name"].string ?? "", .obj(event["context"].object.merging(["value": .num(v)]) { _, b in b }))
        })).accessibilityLabel(text("label"))
      })
    case "Text": return AnyView(Text(text("text")).font(.subheadline).foregroundStyle(Color.token("ink-soft")).fixedSize(horizontal: false, vertical: true))
    default: return AnyView(Text("[no view for \(c["component"].string ?? "?")]"))
    }
  }

  private func button(_ c: J, _ id: String, _ label: String, pressed: Bool, _ act: @escaping () -> Void) -> some View {
    let icon = c["icon"].string.map { Self.icons[$0] ?? "questionmark" }, only = c["iconOnly"].truthy, variant = c["variant"].string ?? "plain"
    return Button(action: act) {
      HStack(spacing: 7) {
        if let icon { Image(systemName: icon) }
        if !only { Text(label).underline(variant == "quiet").lineLimit(1) }
      }
      .modifier(ButtonLook(variant: variant, pressed: pressed, iconOnly: only))
    }
    .buttonStyle(.plain).accessibilityLabel(label).accessibilityIdentifier(id).accessibilityAddTraits(pressed ? .isSelected : [])
  }
  private struct ButtonLook: ViewModifier {
    let variant: String, pressed: Bool, iconOnly: Bool
    @Environment(\.isEnabled) private var enabled
    func body(content: Content) -> some View {
      let filled = variant == "primary" || variant == "plain"
      let back = variant == "primary" ? "accent" : pressed ? "ink" : "raised", ink = variant == "primary" ? "on-accent" : pressed ? "surface" : variant == "text" ? "accent" : "ink"
      content.fontWeight(.semibold).font(variant == "quiet" ? .subheadline : .body)
        .padding(.horizontal, iconOnly || !filled ? 4 : 14)
        .frame(minWidth: iconOnly ? 48 : nil, maxWidth: variant == "primary" ? .infinity : nil, minHeight: 44)
        .foregroundStyle(Color.token(ink)).background(filled ? Color.token(back) : .clear, in: .rect(cornerRadius: 12))
        .contentShape(.rect).opacity(enabled ? 1 : 0.38)
    }
  }
  private static let icons = ["undo": "arrow.uturn.backward", "redo": "arrow.uturn.forward", "layers": "square.3.layers.3d", "locate": "location", "link": "link", "trash": "trash", "eye": "eye"]

  private func one(_ c: J, _ key: String, _ scope: J) -> AnyView { c[key].string.map { node($0, scope) } ?? AnyView(EmptyView()) }
  private func list(_ c: J, _ scope: J) -> [(id: String, scope: J)] {
    if let row = c["children"]["componentId"].string { return picker.resolve(.obj(["@path": c["children"]["path"]]), scope: scope).array.map { (id: row, scope: $0) } }
    return c["children"].array.compactMap { $0.string.map { (id: $0, scope: scope) } }
  }
  private func children(_ c: J, _ scope: J) -> some View {
    let items = list(c, scope)
    return ForEach(items.indices, id: \.self) { node(items[$0].id, items[$0].scope) }
  }
}

/// Two views with a divider to drag: stacked when tall, side by side when wide.
private struct PanePair: View {
  let only: String, first: AnyView, second: AnyView
  @State private var share = 0.5

  var body: some View {
    GeometryReader { g in
      let wide = g.size.width > g.size.height * 1.15, full = wide ? g.size.width : g.size.height, a: CGFloat = (full - 14) * CGFloat(share)
      let stack = wide ? AnyLayout(HStackLayout(spacing: 0)) : AnyLayout(VStackLayout(spacing: 0))
      stack {
        if only != "second" {
          first.frame(width: wide ? a : nil, height: wide ? nil : a)
          Capsule().fill(Color.token("line")).frame(width: wide ? 4 : 40, height: wide ? 40 : 4)
            .frame(maxWidth: wide ? 14 : .infinity, maxHeight: wide ? .infinity : 14).contentShape(.rect)
            .gesture(DragGesture(minimumDistance: 1, coordinateSpace: .named("panes")).onChanged { share = min(0.75, max(0.25, (wide ? $0.location.x : $0.location.y) / full)) })
            .accessibilityElement().accessibilityLabel("Resize").accessibilityValue("\(Int(share * 100)) percent")
            .accessibilityAdjustableAction { share = min(0.75, max(0.25, share + ($0 == .increment ? 0.05 : -0.05))) }
        }
        second
      }
      .coordinateSpace(.named("panes"))
    }
  }
}

private struct PaneHolder: UIViewRepresentable {
  let pane: Pane, label: String
  func makeUIView(context: Context) -> Pane { pane }
  func updateUIView(_ v: Pane, context: Context) { v.accessibilityLabel = label }
}
