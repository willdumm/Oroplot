import CoreLocation
import XCTest

/// Real touches in the simulator, mirroring the web prototype's touch test.
@MainActor final class GestureTests: XCTestCase {
  func testBothWaysOfPicking() {
    continueAfterFailure = false
    let app = trials(); app.buttons["start"].tap()
    let photo = app.otherElements["photo_pane"], map = app.otherElements["map_pane"], add = app.buttons["primary"]
    XCTAssert(photo.waitForExistence(timeout: 10))
    // crosshair
    add.tap(); XCTAssert(add.label.hasSuffix("2"), add.label)
    // drags don't pick
    photo.coordinate(withNormalizedOffset: .init(dx: 0.7, dy: 0.5)).press(forDuration: 0.05, thenDragTo: photo.coordinate(withNormalizedOffset: .init(dx: 0.3, dy: 0.5)))
    XCTAssert(add.label.hasSuffix("2"), add.label)
    // hold on both sides
    photo.coordinate(withNormalizedOffset: .init(dx: 0.4, dy: 0.7)).press(forDuration: 0.8)
    let prompt = app.staticTexts["prompt"]
    XCTAssert(prompt.label.contains("map"), prompt.label)
    let shot = XCTAttachment(screenshot: app.screenshot()); shot.lifetime = .keepAlways; add_(shot)
    map.coordinate(withNormalizedOffset: .init(dx: 0.6, dy: 0.6)).press(forDuration: 0.8)
    XCTAssert(add.label.hasSuffix("3"), add.label)
    // hold on one side, crosshair on the other
    map.coordinate(withNormalizedOffset: .init(dx: 0.3, dy: 0.7)).press(forDuration: 0.8); add.tap()
    XCTAssert(add.label.hasSuffix("4"), add.label)
    // undo drops a half-made pair first
    photo.coordinate(withNormalizedOffset: .init(dx: 0.5, dy: 0.3)).press(forDuration: 0.8); app.buttons["undo"].tap()
    XCTAssert(add.label.hasSuffix("4"), add.label)
    app.buttons["undo"].tap(); XCTAssert(add.label.hasSuffix("3"), add.label)
    // pinch and turn must not pick or crash
    photo.pinch(withScale: 2, velocity: 2); photo.rotate(0.5, withVelocity: 1)
    XCTAssert(add.label.hasSuffix("3"), add.label)
  }
  /// Done answers, the preview draws the photo, and the slider changes it.
  func testDoneAndPreview() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launchEnvironment["TERRAPIC_SCENARIO"] = "good"; app.launch()
    let done = app.buttons["done"], map = app.otherElements["map_pane"]
    XCTAssert(done.waitForExistence(timeout: 10)); done.tap()
    let see = app.alerts.buttons["See it on the map"]; XCTAssert(see.waitForExistence(timeout: 5)); see.tap()
    let slider = app.sliders.firstMatch; XCTAssert(slider.waitForExistence(timeout: 5)); sleep(2)
    let strong = map.screenshot().pngRepresentation
    let before = slider.value as? String
    slider.adjust(toNormalizedSliderPosition: 0.05); sleep(1); shot(app, "weak photo")
    XCTAssertNotEqual(before, slider.value as? String, "the slider didn't move")
    XCTAssertNotEqual(strong, map.screenshot().pngRepresentation)
    app.buttons["back"].tap(); XCTAssert(app.buttons["primary"].waitForExistence(timeout: 5))
    done.tap(); app.alerts.buttons["Back to start"].tap(); XCTAssert(app.buttons["start"].waitForExistence(timeout: 5))
  }
  func testCopyResults() {
    let app = trials(); app.buttons["Engine speed on this phone"].tap(); app.buttons["Run"].tap()
    let copy = app.buttons["copy"]; XCTAssert(copy.waitForExistence(timeout: 90)); copy.tap()
    XCTAssert(app.buttons["Copied"].waitForExistence(timeout: 5), copy.label)
  }
  /// The map completes from local files alone, before and after a stay in the background.
  func testOfflineMap() {
    continueAfterFailure = false
    let app = trials(); app.buttons["Offline map"].tap()
    let check = app.buttons["map_check"], report = app.staticTexts["map_report"]; XCTAssert(check.waitForExistence(timeout: 15)); sleep(3)
    func run(_ times: Int) {
      check.tap()
      let done = XCTNSPredicateExpectation(predicate: NSPredicate { _, _ in report.exists && report.label.components(separatedBy: "places complete").count == times + 1 }, object: nil)
      XCTAssertEqual(XCTWaiter.wait(for: [done], timeout: 130), .completed, report.exists ? report.label : "no report")
    }
    run(1); XCUIDevice.shared.press(.home); sleep(25); app.activate(); XCTAssert(check.waitForExistence(timeout: 10)); run(2)
    let text = report.label, a = XCTAttachment(string: text); a.lifetime = .keepAlways; add(a); print("MAP \(text)")
    XCTAssertEqual(text.components(separatedBy: "10 of 10 places").count, 3, text)
    XCTAssertEqual(text.components(separatedBy: "internet requests 0").count, 3, text)
    XCTAssert(text.contains("address kept"), text)
  }
  /// The map follows the position until it is pulled away, its layers stay switched, and it offers to save what isn't saved.
  func testTheMap() {
    continueAfterFailure = false
    XCUIDevice.shared.location = XCUILocation(location: CLLocation(latitude: 46.786, longitude: -121.735)) // Paradise
    let app = XCUIApplication(); app.resetAuthorizationStatus(for: .location); app.launch()
    let map = app.otherElements["main_map"], locate = app.buttons["b_locate"], notice = app.staticTexts["notice"]
    XCTAssert(locate.waitForExistence(timeout: 10)); sleep(5); shot(app, "map")
    sleep(10); shot(app, "map later")
    XCTAssertFalse(question.exists, "asked without being asked to")
    XCTAssert(app.buttons["current"].exists, "no map from the start")
    follow(app); sleep(8); shot(app, "map here")
    XCTAssert(notice.waitForExistence(timeout: 5)); XCTAssert(notice.label.contains("saved"), notice.label)
    map.swipeLeft(); wait(locate, "isSelected == false"); shot(app, "map pulled away")

    app.buttons["b_layers"].tap(); let slope = app.switches["layer_slope"]; XCTAssert(slope.waitForExistence(timeout: 5)); sleep(1)
    XCTAssertEqual(slope.value as? String, "0"); slope.switches.firstMatch.tap(); wait(slope, "value == '1'"); sleep(4); shot(app, "map layers")
    app.buttons["Close"].tap(); sleep(2); shot(app, "map steepness")
    app.buttons["notice_do"].tap(); XCTAssert(app.buttons["save"].waitForExistence(timeout: 10)); shot(app, "map to area"); app.buttons["Cancel"].tap()

    app.terminate(); app.launch(); app.buttons["b_layers"].tap(); XCTAssert(slope.waitForExistence(timeout: 5))
    XCTAssertEqual(slope.value as? String, "1", "after a restart"); slope.switches.firstMatch.tap(); wait(slope, "value == '0'")
  }
  /// A layer is added by its address, shown, switched off, and deleted in the settings.
  func testOwnLayer() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launch(); let layers = app.buttons["b_layers"]; XCTAssert(layers.waitForExistence(timeout: 15)); layers.tap()
    let add = app.buttons["layer_add"], name = app.textFields["layer_name"], address = app.textFields["address"], save = app.buttons["layer_save"], own = app.switches.matching(NSPredicate(format: "identifier BEGINSWITH 'own_layer_'")).firstMatch
    XCTAssert(add.waitForExistence(timeout: 5)); app.swipeUp(); add.tap(); XCTAssert(address.waitForExistence(timeout: 5)); sleep(1); XCTAssertFalse(save.isEnabled)
    name.tap(); name.typeText("Topo"); address.tap(); address.typeText("https://basemap.nationalmap.gov/arcgis/rest/services/USGSTopo/MapServer"); save.tap()
    let wrong = app.staticTexts.matching(NSPredicate(format: "label CONTAINS 'curly brackets'")).firstMatch; XCTAssert(wrong.waitForExistence(timeout: 5)); shot(app, "layer refused")
    address.coordinate(withNormalizedOffset: .init(dx: 0.98, dy: 0.5)).tap(); address.typeText("/tile/{z}/{y}/{x}") // at the end of what is there
    XCTAssertEqual(address.value as? String, "https://basemap.nationalmap.gov/arcgis/rest/services/USGSTopo/MapServer/tile/{z}/{y}/{x}"); save.tap()
    XCTAssert(own.waitForExistence(timeout: 5)); XCTAssertEqual(own.value as? String, "1"); sleep(1); shot(app, "layer added")
    app.buttons["Close"].tap(); sleep(8); shot(app, "map own layer")
    app.tabBars.buttons["Settings"].tap(); let row = app.buttons["own_layer"]; XCTAssert(row.waitForExistence(timeout: 5)); row.tap()
    let bin = app.buttons["layer_delete"]; XCTAssert(bin.waitForExistence(timeout: 5)); sleep(1); shot(app, "layer changed"); bin.tap()
    let sure = app.buttons["sure_do"]; XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); sure.tap(); XCTAssert(row.waitForNonExistence(timeout: 5))
  }
  /// A walk is recorded, also in the background and over a restart, then named and saved.
  func testRecordATrack() {
    continueAfterFailure = false
    let walk = { (i: Int) in XCUIDevice.shared.location = XCUILocation(location: CLLocation(coordinate: .init(latitude: 46.786 + Double(i) * 0.0003, longitude: -121.735), altitude: 1650 + Double(i) * 4, horizontalAccuracy: 5, verticalAccuracy: 5, timestamp: .now)); sleep(1) }
    walk(0)
    let app = XCUIApplication(); app.launch(); let record = app.buttons["b_track"]; XCTAssert(record.waitForExistence(timeout: 15)); follow(app)
    let pause = app.buttons["pause"], metres = { () -> Int in
      let line = app.staticTexts.matching(NSPredicate(format: "label MATCHES '[0-9]+:[0-9][0-9], .* up'")).firstMatch.label.split(separator: ", ")
      return line.count > 1 ? Int(line[1].filter(\.isNumber)) ?? 0 : 0
    }
    record.tap(); XCTAssert(pause.waitForExistence(timeout: 5)); XCTAssertFalse(record.exists)
    (1...6).forEach(walk); sleep(2); shot(app, "recording"); let seen = metres(); XCTAssertGreaterThan(seen, 100)
    XCUIDevice.shared.press(.home); sleep(2); (7...12).forEach(walk); app.activate(); sleep(3); shot(app, "recorded unseen"); let unseen = metres(); XCTAssertGreaterThan(unseen, seen + 100, "nothing came in the background")
    app.terminate(); app.launch(); XCTAssert(pause.waitForExistence(timeout: 15), "forgotten"); XCTAssertGreaterThanOrEqual(metres(), unseen - 40)
    (13...16).forEach(walk); pause.tap(); XCTAssert(app.buttons["resume"].waitForExistence(timeout: 5)); app.buttons["finish"].tap()
    let name = app.textFields["track_name"]; XCTAssert(name.waitForExistence(timeout: 5))
    let named = XCTNSPredicateExpectation(predicate: NSPredicate { _, _ in !((name.value as? String) ?? "").isEmpty && name.value as? String != "Name" }, object: nil)
    XCTAssertEqual(XCTWaiter.wait(for: [named], timeout: 20), .completed, "no name was suggested"); sleep(3); shot(app, "track finished")
    name.tap(); name.typeText(" walk"); sleep(1); shot(app, "track named")
    XCTAssert((name.value as? String ?? "").hasSuffix(" walk"), name.value as? String ?? "")
    app.buttons["keep"].tap(); XCTAssert(app.buttons["item_move"].waitForExistence(timeout: 5)); XCTAssert(record.exists); sleep(1); shot(app, "track saved")
    app.buttons["item_delete"].tap(); app.buttons["sure_do"].tap(); XCTAssert(app.buttons["item_move"].waitForNonExistence(timeout: 5))
  }
  /// A point held on the map, and a place found by its coordinates, are saved; the search then finds the saved one.
  func testPlaces() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launch(); let more = app.buttons["b_more"], map = app.otherElements["main_map"], save = app.buttons["place_save"], item = app.buttons["item_move"]
    XCTAssert(more.waitForExistence(timeout: 15)); sleep(3)
    map.coordinate(withNormalizedOffset: .init(dx: 0.4, dy: 0.5)).press(forDuration: 1); XCTAssert(save.waitForExistence(timeout: 5)); sleep(3); shot(app, "point held")
    app.buttons["Close"].tap(); XCTAssert(save.waitForNonExistence(timeout: 5))
    let field = app.textFields["field"], hit = app.buttons["hit"].firstMatch
    func find(_ text: String) { more.tap(); let s = app.buttons["m_search"]; XCTAssert(s.waitForExistence(timeout: 5)); s.tap(); XCTAssert(field.waitForExistence(timeout: 5)); field.tap(); field.typeText(text); sleep(1) }
    find("46.8022, -121.7288"); XCTAssert(hit.waitForExistence(timeout: 10)); shot(app, "coordinates"); hit.tap()
    XCTAssert(save.waitForExistence(timeout: 5)); sleep(6); shot(app, "place"); save.tap()
    XCTAssert(item.waitForExistence(timeout: 5)); app.buttons["item_edit"].tap()
    let name = app.alerts.textFields.firstMatch; XCTAssert(name.waitForExistence(timeout: 5)); name.buttons.firstMatch.tap(); name.typeText("The bench"); app.alerts.buttons["Save"].tap(); sleep(1); shot(app, "place saved")
    app.buttons["Close"].tap(); find("ben"); XCTAssert(hit.waitForExistence(timeout: 10)); XCTAssert(hit.label.contains("The bench"), hit.label); shot(app, "found"); hit.tap()
    XCTAssert(item.waitForExistence(timeout: 5)); sleep(1); app.buttons["item_delete"].tap(); let sure = app.buttons["sure_do"]; XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); sure.tap(); XCTAssert(item.waitForNonExistence(timeout: 5))
    find("zzzz"); XCTAssert(app.buttons["to_areas"].waitForExistence(timeout: 10)); shot(app, "nothing found")
  }
  /// An area is drawn with four touches, one corner dragged, one step undone, and saved.
  func testDrawing() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launch(); let more = app.buttons["b_more"], map = app.otherElements["main_map"], done = app.buttons["d_done"], item = app.buttons["item_move"]
    XCTAssert(more.waitForExistence(timeout: 15)); sleep(3); more.tap(); let draw = app.buttons["m_draw"]; XCTAssert(draw.waitForExistence(timeout: 5)); draw.tap()
    XCTAssert(done.waitForExistence(timeout: 5)); sleep(1); XCTAssertFalse(done.isEnabled); app.buttons["d_area"].tap()
    let at = { (x: Double, y: Double) in map.coordinate(withNormalizedOffset: .init(dx: x, dy: y)) }
    for (x, y) in [(0.25, 0.4), (0.7, 0.4), (0.7, 0.75), (0.3, 0.8)] { at(x, y).tap(); sleep(1) } // two quick ones would zoom
    XCTAssert(done.isEnabled); shot(app, "drawing")
    at(0.25, 0.4).press(forDuration: 0.1, thenDragTo: at(0.45, 0.3)); sleep(1); shot(app, "corner dragged"); app.buttons["d_undo"].tap(); sleep(1); shot(app, "drag undone")
    app.buttons["Close"].tap(); let sure = app.buttons["sure_do"]; XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); shot(app, "discard drawing"); app.buttons["Close"].firstMatch.tap(); sleep(1)
    done.tap(); XCTAssert(item.waitForExistence(timeout: 5)); sleep(2); shot(app, "area drawn")
    app.buttons["item_delete"].tap(); XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); sure.tap(); XCTAssert(item.waitForNonExistence(timeout: 5))
  }
  /// A file from another app becomes a map; its track is found in the list and on the map, moved, given away; the maps are deleted.
  func testNamedMaps() {
    continueAfterFailure = false
    let app = XCUIApplication()
    app.launchEnvironment["TERRAPIC_GPX"] = """
      <gpx><metadata><name>North loop</name></metadata>
      <wpt lat="46.8049" lon="-121.7293"><ele>2070</ele><name>Panorama Point</name></wpt><wpt lat="46.7925" lon="-121.7290"><name>Alta Vista</name></wpt>
      <trk><name>Skyline</name><trkseg><trkpt lat="46.7860" lon="-121.7360"><ele>1650</ele><time>2026-07-04T17:00:00Z</time></trkpt>
      <trkpt lat="46.7925" lon="-121.7340"><ele>1800</ele><time>2026-07-04T17:40:00Z</time></trkpt><trkpt lat="46.8049" lon="-121.7300"><ele>2070</ele><time>2026-07-04T18:41:00Z</time></trkpt></trkseg></trk>
      <trk><name>Meadow</name><type>area</type><trkseg><trkpt lat="46.787" lon="-121.730"/><trkpt lat="46.787" lon="-121.722"/><trkpt lat="46.792" lon="-121.724"/></trkseg></trk></gpx>
      """
    app.launch()
    let new = app.buttons["as_new"], current = app.buttons["current"], more = app.buttons["b_more"], map = app.otherElements["main_map"], panel = app.buttons["item_move"]
    XCTAssert(new.waitForExistence(timeout: 15)); sleep(1); shot(app, "import"); new.tap()
    wait(current, "label == 'North loop'"); sleep(6); shot(app, "imported map")

    more.tap(); let line = app.buttons["line"]; XCTAssert(line.waitForExistence(timeout: 5)); sleep(1); shot(app, "map more"); line.tap()
    XCTAssert(panel.waitForExistence(timeout: 5)); sleep(3); shot(app, "track panel")
    XCTAssert(app.staticTexts["1:41, 2.2 km, 420 m up"].exists, "the track's numbers")
    app.buttons["Close"].tap(); XCTAssert(panel.waitForNonExistence(timeout: 5)); sleep(1)
    // the whole track fills the map, so its middle point is near the middle
    map.coordinate(withNormalizedOffset: .init(dx: 0.5, dy: 0.5)).tap(); _ = panel.waitForExistence(timeout: 5); shot(app, "tapped"); XCTAssert(panel.exists, "the track can't be tapped")

    panel.tap(); let other = app.buttons["new_map"]; XCTAssert(other.waitForExistence(timeout: 5)); sleep(1); shot(app, "move"); other.tap()
    let name = app.alerts.textFields.firstMatch; XCTAssert(name.waitForExistence(timeout: 5)); name.typeText("Winter ideas"); shot(app, "new map"); app.alerts.buttons["Save"].tap()
    XCTAssert(panel.waitForNonExistence(timeout: 5)); sleep(2); shot(app, "moved away")
    current.tap(); let winter = app.buttons.matching(NSPredicate(format: "label BEGINSWITH 'Winter ideas'")).firstMatch
    XCTAssert(winter.waitForExistence(timeout: 5)); sleep(1); shot(app, "maps"); winter.tap(); wait(current, "label == 'Winter ideas'")

    more.tap(); let share = app.buttons["m_share"]; XCTAssert(share.waitForExistence(timeout: 5)); share.tap()
    let gpx = app.buttons.matching(identifier: "format").element(boundBy: 1); XCTAssert(gpx.waitForExistence(timeout: 5)); sleep(1); shot(app, "share map"); gpx.tap()
    shared(app, "share sheet")

    app.launchEnvironment["TERRAPIC_GPX"] = nil
    for title in ["Winter ideas", "North loop"] {
      app.terminate(); app.launch()
      XCTAssert(current.waitForExistence(timeout: 10)); current.tap()
      let row = app.buttons.matching(NSPredicate(format: "label BEGINSWITH %@ AND identifier != 'current'", title)).firstMatch; XCTAssert(row.waitForExistence(timeout: 5), "kept over a restart"); sleep(1); row.tap()
      wait(current, "label == '\(title)'"); more.tap(); let delete = app.buttons["m_delete"]; XCTAssert(delete.waitForExistence(timeout: 5)); delete.tap()
      let sure = app.buttons["sure_do"]; XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); shot(app, "delete \(title)"); sure.tap(); wait(current, "label != '\(title)'")
    }
    XCTAssertEqual(current.label, "My map")
  }
  /// Without signal: what the map says where nothing is saved, and the line at the end of the trial region.
  func testTheMapsEdge() {
    continueAfterFailure = false
    XCUIDevice.shared.location = XCUILocation(location: CLLocation(latitude: 57.62, longitude: -152.777)) // 200 m east of the region
    let app = XCUIApplication(); app.launchEnvironment["TERRAPIC_OFFLINE"] = "1"; app.launch()
    app.tabBars.buttons["Pictures"].tap(); app.buttons["Offline map"].tap(); XCTAssert(app.buttons["map_check"].waitForExistence(timeout: 15)) // brings the region
    app.tabBars.buttons["Map"].tap(); follow(app)
    let notice = app.staticTexts["notice"]; XCTAssert(notice.waitForExistence(timeout: 10)); wait(notice, "label CONTAINS 'saved here'"); sleep(6); shot(app, "map edge")
    app.buttons["notice_do"].tap(); XCTAssert(app.buttons["save_area"].waitForExistence(timeout: 5))
  }
  /// The phone's question whether the app may know the position.
  private var question: XCUIElement { XCUIApplication(bundleIdentifier: "com.apple.springboard").alerts.firstMatch }
  private func follow(_ app: XCUIApplication) {
    app.buttons["b_locate"].tap()
    let allow = question.buttons.element(boundBy: 1) // Once, While Using, Don't
    if allow.waitForExistence(timeout: 5) { allow.tap() }
    wait(app.buttons["b_locate"], "isSelected == true")
  }
  private func wait(_ e: XCUIElement, _ what: String) {
    XCTAssertEqual(XCTWaiter.wait(for: [XCTNSPredicateExpectation(predicate: NSPredicate(format: what), object: e)], timeout: 10), .completed, "\(e): \(what)")
  }
  /// An area is chosen, resized, downloaded from the real servers, and deleted again.
  func testSaveAnArea() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launch()
    app.tabBars.buttons["Settings"].tap()
    let new = app.buttons["save_area"]; XCTAssert(new.waitForExistence(timeout: 10)); new.tap()
    let save = app.buttons["save"]; XCTAssert(save.waitForExistence(timeout: 10))
    func sized(_ what: String, not old: String = "") -> String {
      let done = XCTNSPredicateExpectation(predicate: NSPredicate { _, _ in save.isEnabled && save.label.contains("MB") && save.label != old }, object: nil)
      XCTAssertEqual(XCTWaiter.wait(for: [done], timeout: 60), .completed, "\(what): \(save.label)"); shot(app, what)
      return save.label
    }
    let whole = sized("area"), map = app.otherElements["area_map"]
    let light = app.buttons["Light"]; light.tap(); let small = sized("light", not: whole)
    // the grip at the right: inwards
    map.coordinate(withNormalizedOffset: .init(dx: 1, dy: 0.5)).withOffset(.init(dx: -36, dy: 0)).press(forDuration: 0.1, thenDragTo: map.coordinate(withNormalizedOffset: .init(dx: 0.55, dy: 0.5)))
    let less = sized("resized", not: small), megabytes = { (s: String) in s.split(separator: " ").compactMap { Int($0) }.first ?? 0 }
    // Moving the map by mistake changes the size by less.
    XCTAssertLessThan(Double(megabytes(less)), 0.9 * Double(megabytes(small)), "the grip wasn't dragged")
    save.tap()
    // not the one that the offline check brings along
    let row = app.buttons.matching(NSPredicate(format: "identifier == 'area' AND NOT label BEGINSWITH 'Kodiak'")).firstMatch; XCTAssert(row.waitForExistence(timeout: 15)); shot(app, "downloading")
    let ready = XCTNSPredicateExpectation(predicate: NSPredicate { _, _ in row.label.contains("saved") }, object: nil)
    XCTAssertEqual(XCTWaiter.wait(for: [ready], timeout: 180), .completed, row.label); shot(app, "saved")
    row.tap(); let give = app.buttons["a_share"]; XCTAssert(give.waitForExistence(timeout: 5)); sleep(1); shot(app, "area sheet"); give.tap()
    let sheet = shared(app, "share area")
    // it has no button to close it: beside it, or pulled down
    app.coordinate(withNormalizedOffset: .init(dx: 0.5, dy: 0.08)).tap()
    if !sheet.waitForNonExistence(timeout: 3) { sheet.coordinate(withNormalizedOffset: .init(dx: 0.5, dy: 0.02)).press(forDuration: 0.1, thenDragTo: app.coordinate(withNormalizedOffset: .init(dx: 0.5, dy: 0.98))) }
    XCTAssert(sheet.waitForNonExistence(timeout: 5)); shot(app, "area after sharing"); wait(app.buttons["a_delete"], "isHittable == true"); app.buttons["a_delete"].tap()
    let sure = app.buttons["sure_do"]; XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); shot(app, "delete"); XCTAssert(sure.exists, "the question closed by itself"); sure.tap()
    XCTAssert(row.waitForNonExistence(timeout: 10)); shot(app, "empty")
  }
  @discardableResult private func shared(_ app: XCUIApplication, _ name: String) -> XCUIElement {
    let sheet = app.otherElements["ActivityListView"]; _ = sheet.waitForExistence(timeout: 10); sleep(2); shot(app, name); XCTAssert(sheet.exists, "no share sheet")
    return sheet
  }
  private func trials() -> XCUIApplication { let app = XCUIApplication(); app.launch(); app.tabBars.buttons["Pictures"].tap(); return app }
  private func shot(_ app: XCUIApplication, _ name: String) { let a = XCTAttachment(screenshot: app.screenshot()); a.name = name; a.lifetime = .keepAlways; add(a) }
  private func add_(_ a: XCTAttachment) { add(a) }
}
