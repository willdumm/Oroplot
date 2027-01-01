import SwiftUI

/// Draws an A2UI screen file with SwiftUI controls. Covers what ui/catalog.json has, no more.
struct ScreenView: View {
  let surface: Surface

  var body: some View {
    node("root", .null)
      .overlay(alignment: .top) {
        if let note = surface.note { Text(note).font(.footnote).padding(8).background(.yellow).foregroundStyle(.black).padding(.top, 60) }
      }
  }

  private func node(_ id: String, _ scope: J) -> AnyView {
    guard let c = surface.components[id] else { return AnyView(Text("[\(id)]")) }
    let get = { (k: String) in surface.resolve(c[k], scope: scope) }
    if c.has("visible"), !get("visible").truthy { return AnyView(EmptyView()) }
    let text = { (k: String) in get(k).string ?? "" }
    let send = { (k: String) in surface.dispatch(c[k]["event"]["name"].string ?? "", surface.resolve(c[k]["event"]["context"], scope: scope)) }, act = { send("action") }
    let enabled = !c.has("enabled") || get("enabled").truthy

    switch c["component"].string {
    case "Screen":
      return AnyView(NavigationStack {
        VStack(spacing: 0) { children(c, scope) }
          .background(Color.token("surface"))
          .modifier(openSheet(c, scope))
          .navigationTitle(c.has("leading") ? "" : text("title")).navigationBarTitleDisplayMode(.inline)
          .toolbar {
            ToolbarItem(placement: .cancellationAction) {
              if c.has("back") {
                Button { send("back") } label: { if c["cancels"].truthy { Text(surface.word("cancel")) } else { Image(systemName: "chevron.left") } }
                  .accessibilityLabel(surface.word(c["cancels"].truthy ? "cancel" : "back"))
              } else { one(c, "leading", scope).fixedSize() }
            }
            ToolbarItem(placement: .confirmationAction) { one(c, "trailing", scope).fixedSize() }
          }
      })
    case "PanePair":
      return AnyView(PanePair(only: text("only"), first: one(c, "first", scope), second: one(c, "second", scope)))
    case "PicturePane", "GroundPane":
      guard let pane = surface.canvas(c["component"].string ?? "") else { break }
      return AnyView(Holder(view: pane, label: text("label"))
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
    case "ActionBar": return AnyView(HStack(spacing: 8) { children(c, scope) }.padding(.horizontal, margin(id)).padding(.vertical, 8))
    case "Panel":
      return AnyView(VStack(alignment: .leading, spacing: 4) {
        heading(text("title"), text("detail"), close: c.has("close") ? { send("close") } : nil)
        children(c, scope)
      }.foregroundStyle(Color.token("ink")).padding(.horizontal, margin(id)).padding(.top, 8))
    case "Button": return AnyView(button(c, id, text("label"), pressed: get("pressed").truthy, act).disabled(!enabled))
    case "Sheet": return AnyView(EmptyView()) // the screen shows it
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
      .overlay(alignment: .top) { rule })
    case "Slider":
      let event = c["action"]["event"]
      return AnyView(HStack {
        Text(text("label")).font(.subheadline)
        Slider(value: Binding(get: { get("value").number ?? 0 }, set: { v in
          surface.dispatch(event["name"].string ?? "", .obj(event["context"].object.merging(["value": .num(v)]) { _, b in b }))
        })).accessibilityLabel(text("label"))
      })
    case "Field":
      let event = c["action"]["event"]
      return AnyView(TextField(text("label"), text: Binding(get: { text("value") }, set: { v in
        guard v != text("value") else { return } // SwiftUI also sets it when nothing changed
        surface.dispatch(event["name"].string ?? "", .obj(event["context"].object.merging(["value": .str(v)]) { _, b in b }))
      })).autocorrectionDisabled().keyboardType(text("kind") == "address" ? .URL : .default).textInputAutocapitalization(text("kind") == "address" ? .never : .sentences).submitLabel(.done).padding(.horizontal, 12).frame(minHeight: 44)
        .background(Color.token("raised"), in: .rect(cornerRadius: 12)).accessibilityLabel(text("label")).accessibilityIdentifier(id))
    case "Text": return AnyView(Text(text("text")).font(.subheadline).foregroundStyle(Color.token("ink-soft")).fixedSize(horizontal: false, vertical: true).padding(.horizontal, margin(id)).padding(.bottom, margin(id) / 2))
    case "MapView":
      guard let map = surface.canvas("MapView") else { break }
      return AnyView(Holder(view: map, label: text("label"), show: get("show")).frame(maxWidth: .infinity, maxHeight: .infinity)
        .overlay(alignment: .topTrailing) { HStack(spacing: 8) { children(c, scope) }.padding(8) })
    case "Page": return AnyView(ScrollView { VStack(alignment: .leading, spacing: 12) { children(c, scope) }.padding(16) }.frame(maxHeight: .infinity))
    case "Section":
      return AnyView(VStack(alignment: .leading, spacing: 0) {
        Text(text("title")).font(.subheadline.weight(.semibold)).foregroundStyle(Color.token("ink-soft")).padding(.bottom, 4).accessibilityAddTraits(.isHeader)
        children(c, scope)
      })
    case "Row": return AnyView(row(c, id, get, act, leads: c.has("action")))
    case "AreaRow": return AnyView(HStack(spacing: 4) { row(c, id, get, act, leads: false); one(c, "trailing", scope).fixedSize() })
    case "Switch":
      return AnyView(Toggle(isOn: Binding(get: { get("on").truthy }, set: { _ in act() })) { lines(text("label"), text("detail")) }
        .tint(Color.token("accent")).padding(.vertical, 8).frame(minHeight: 56).accessibilityIdentifier("\(id)_\(scope["id"].string ?? "")"))
    case "Segments":
      let parts = list(c, scope).map { (c: surface.components[$0.id] ?? .null, scope: $0.scope) }
      let chosen = parts.firstIndex { surface.resolve($0.c["selected"], scope: $0.scope).truthy } ?? 0
      return AnyView(SwiftUI.Picker(text("label"), selection: Binding(get: { chosen }, set: { i in
        let e = parts[i].c["action"]["event"]
        surface.dispatch(e["name"].string ?? "", surface.resolve(e["context"], scope: parts[i].scope))
      })) { ForEach(parts.indices, id: \.self) { Text(surface.resolve(parts[$0].c["label"], scope: parts[$0].scope).string ?? "").tag($0) } }
        .pickerStyle(.segmented).padding(.horizontal, 12).padding(.vertical, 6))
    case "Notice":
      return AnyView(HStack(spacing: 10) {
        Text(text("text")).font(.subheadline).foregroundStyle(Color.token(text("tone") == "warn" ? "warn" : "ink")).frame(maxWidth: .infinity, alignment: .leading).accessibilityIdentifier(id)
          .onChange(of: text("text"), initial: true) { _, now in AccessibilityNotification.Announcement(now).post() }
        one(c, "trailing", scope)
      }.padding(12).background(Color.token("raised"), in: .rect(cornerRadius: 12)).padding(.horizontal, margin(id)).padding(.vertical, 4))
    case "Empty":
      return AnyView(VStack(spacing: 8) {
        Image(systemName: Self.icons[text("icon")] ?? "map").font(.largeTitle).foregroundStyle(Color.token("ink-soft"))
        Text(text("title")).font(.headline)
        Text(text("text")).font(.subheadline).foregroundStyle(Color.token("ink-soft")).multilineTextAlignment(.center)
        children(c, scope)
      }.frame(maxWidth: .infinity).padding(.vertical, 24))
    default: break
    }
    return AnyView(Text("[no view for \(c["component"].string ?? "?")]"))
  }

  /// The screen's sheet that is open. All of them share one, so that from one to the next only the content changes.
  private func openSheet(_ screen: J, _ scope: J) -> SheetHost {
    for (id, scope) in list(screen, scope) {
      guard let c = surface.components[id], c["component"].string == "Sheet", surface.resolve(c["open"], scope: scope).truthy else { continue }
      let close = {
        // SwiftUI also says so when the logic closed the sheet, and then a second close would end what came after it.
        guard surface.resolve(c["open"], scope: scope).truthy else { return }
        surface.dispatch(c["close"]["event"]["name"].string ?? "", surface.resolve(c["close"]["event"]["context"], scope: scope))
      }
      return SheetHost(open: AnyView(ScrollView {
        VStack(alignment: .leading, spacing: 8) {
          heading(surface.resolve(c["title"], scope: scope).string ?? "", close: close)
          children(c, scope)
        }.padding(16)
      }.id(id)), close: close)
    }
    return SheetHost(open: nil, close: {})
  }

  /// The top of a sheet or panel.
  private func heading(_ title: String, _ detail: String = "", close: (() -> Void)?) -> some View {
    HStack {
      VStack(alignment: .leading, spacing: 2) {
        Text(title).font(.headline).accessibilityAddTraits(.isHeader)
        if !detail.isEmpty { Text(detail).font(.subheadline).foregroundStyle(Color.token("ink-soft")) }
      }
      Spacer()
      if let close { Button(action: close) { Image(systemName: "xmark").frame(width: 44, height: 44).contentShape(.rect) }.accessibilityLabel(surface.word("close")) }
    }
  }

  /// What stands directly on the screen needs the margin that pages and sheets give to their parts.
  private func margin(_ id: String) -> CGFloat { (surface.components["root"] ?? J.null)["children"].array.contains(J.str(id)) ? 12 : 0 }

  /// The line above each row. A `Divider` would stand upright in a row that is part of an HStack.
  private var rule: some View { Color.token("line").frame(height: 1) }

  private func lines(_ title: String, _ detail: String) -> some View {
    VStack(alignment: .leading, spacing: 2) {
      Text(title).fontWeight(.semibold)
      if !detail.isEmpty { Text(detail).font(.subheadline).foregroundStyle(Color.token("ink-soft")) }
    }
  }
  /// A line in a list, with what there is of icon, second line, progress and value.
  private func row(_ c: J, _ id: String, _ get: @escaping (String) -> J, _ act: @escaping () -> Void, leads: Bool) -> some View {
    let text = { (k: String) in get(k).string ?? "" }, warn = text("tone") == "warn"
    return Button(action: act) {
      HStack(spacing: 12) {
        if let icon = get("icon").string { Image(systemName: Self.icons[icon] ?? "questionmark").frame(width: 26) }
        VStack(alignment: .leading, spacing: 4) {
          lines(text("title"), text("detail"))
          if let done = get("progress").number { ProgressView(value: min(max(done, 0), 1)).tint(Color.token(warn ? "warn" : "accent")) }
        }
        Spacer(minLength: 8)
        if !text("value").isEmpty { Text(text("value")).font(.subheadline).foregroundStyle(Color.token("ink-soft")) }
        if leads { Image(systemName: "chevron.right").font(.footnote).foregroundStyle(Color.token("ink-soft")) }
      }
      .foregroundStyle(Color.token(warn ? "warn" : "ink")).padding(.vertical, 8).frame(minHeight: 52).contentShape(.rect)
    }
    .buttonStyle(.plain).disabled(!c.has("action")).accessibilityIdentifier(id)
    .overlay(alignment: .top) { rule }
    .padding(.horizontal, margin(id))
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
        .frame(minWidth: iconOnly ? 48 : nil, maxWidth: variant == "primary" ? .infinity : variant == "title" ? 230 : nil, minHeight: 44)
        .foregroundStyle(Color.token(ink)).background(filled ? Color.token(back) : .clear, in: .rect(cornerRadius: 12))
        .contentShape(.rect).opacity(enabled ? 1 : 0.38)
    }
  }
  private static let icons = ["undo": "arrow.uturn.backward", "redo": "arrow.uturn.forward", "layers": "square.3.layers.3d", "locate": "location", "link": "link", "trash": "trash", "eye": "eye",
    "map": "map", "plus": "plus", "rect": "rectangle.dashed", "share": "square.and.arrow.up", "draw": "pencil", "import": "square.and.arrow.down", "file": "doc", "more": "ellipsis", "pin": "mappin", "record": "record.circle", "check": "checkmark", "search": "magnifyingglass", "area": "pentagon",
    "line": "point.topleft.down.curvedto.point.bottomright.up"]

  private func one(_ c: J, _ key: String, _ scope: J) -> AnyView { c[key].string.map { node($0, scope) } ?? AnyView(EmptyView()) }
  private func list(_ c: J, _ scope: J) -> [(id: String, scope: J)] {
    if let row = c["children"]["componentId"].string { return surface.resolve(.obj(["@path": c["children"]["path"]]), scope: scope).array.map { (id: row, scope: $0) } }
    return c["children"].array.compactMap { $0.string.map { (id: $0, scope: scope) } }
  }
  private func children(_ c: J, _ scope: J) -> some View {
    let items = list(c, scope)
    return ForEach(items.indices, id: \.self) { node(items[$0].id, items[$0].scope) }
  }
}

/// Shows `open` in a sheet. While that slides away it keeps its last content, whose data is gone by then.
private struct SheetHost: ViewModifier {
  let open: AnyView?, close: () -> Void
  private final class Last { var view: AnyView? }
  @State private var last = Last()

  init(open: AnyView?, close: @escaping () -> Void) { self.open = open; self.close = close }
  func body(content: Content) -> some View {
    if let open { last.view = open }
    let shown = last.view
    return content.sheet(isPresented: Binding(get: { open != nil }, set: { if !$0, open != nil { close() } })) {
      shown.foregroundStyle(Color.token("ink")).presentationDetents([.medium, .large]).presentationBackground(Color.token("surface"))
    }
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
