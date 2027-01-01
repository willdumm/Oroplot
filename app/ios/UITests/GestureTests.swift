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
    row.tap(); shot(app, "area sheet"); app.buttons["a_delete"].tap()
    let sure = app.buttons["sure_do"]; XCTAssert(sure.waitForExistence(timeout: 5)); sleep(1); shot(app, "delete"); XCTAssert(sure.exists, "the question closed by itself"); sure.tap()
    XCTAssert(row.waitForNonExistence(timeout: 10)); shot(app, "empty")
  }
  private func trials() -> XCUIApplication { let app = XCUIApplication(); app.launch(); app.tabBars.buttons["Pictures"].tap(); return app }
  private func shot(_ app: XCUIApplication, _ name: String) { let a = XCTAttachment(screenshot: app.screenshot()); a.name = name; a.lifetime = .keepAlways; add(a) }
  private func add_(_ a: XCTAttachment) { add(a) }
}
