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
  private func add_(_ a: XCTAttachment) { add(a) }
}
