import XCTest

/// Real touches in the simulator, mirroring the web prototype's touch test.
@MainActor final class GestureTests: XCTestCase {
  func testBothWaysOfPicking() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launch(); app.buttons["start"].tap()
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
    slider.adjust(toNormalizedSliderPosition: 0.05); sleep(1)
    XCTAssertNotEqual(strong, map.screenshot().pngRepresentation)
    app.buttons["back"].tap(); XCTAssert(app.buttons["primary"].waitForExistence(timeout: 5))
    done.tap(); app.alerts.buttons["Back to start"].tap(); XCTAssert(app.buttons["start"].waitForExistence(timeout: 5))
  }
  func testCopyResults() {
    let app = XCUIApplication(); app.launch(); app.buttons["Engine speed on this phone"].tap(); app.buttons["Run"].tap()
    let copy = app.buttons["copy"]; XCTAssert(copy.waitForExistence(timeout: 90)); copy.tap()
    XCTAssert(app.buttons["Copied"].waitForExistence(timeout: 5), copy.label)
  }
  /// The map completes from local files alone, before and after a stay in the background.
  func testOfflineMap() {
    continueAfterFailure = false
    let app = XCUIApplication(); app.launch(); app.buttons["Offline map"].tap()
    let check = app.buttons["map_check"], report = app.staticTexts["map_report"]; XCTAssert(check.waitForExistence(timeout: 15)); sleep(3)
    func run(_ times: Int) {
      check.tap()
      let done = XCTNSPredicateExpectation(predicate: NSPredicate { _, _ in report.exists && report.label.components(separatedBy: "places complete").count == times + 1 }, object: nil)
      XCTAssertEqual(XCTWaiter.wait(for: [done], timeout: 130), .completed, report.exists ? report.label : "no report")
    }
    run(1); XCUIDevice.shared.press(.home); sleep(25); app.activate(); XCTAssert(check.waitForExistence(timeout: 10)); run(2)
    let text = report.label, a = XCTAttachment(string: text); a.lifetime = .keepAlways; add(a); print("MAP \(text)")
    XCTAssertEqual(text.components(separatedBy: "8 of 8 places").count, 3, text)
    XCTAssertEqual(text.components(separatedBy: "internet requests 0").count, 3, text)
    XCTAssert(text.contains("address kept"), text)
  }
  private func add_(_ a: XCTAttachment) { add(a) }
}
