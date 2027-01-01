import CoreLocation

/// Sends the positions for a track, also while the app is in the background. What becomes of them is decided in `app_core::maps::record`.
@MainActor final class Recorder: NSObject, @preconcurrency CLLocationManagerDelegate {
  var send: (J) -> Void = { _ in }
  private var manager: CLLocationManager?
  private var since = Date.now
  /// Nobody looks: then every few metres is enough, which saves battery.
  var unseen = false { didSet { manager?.distanceFilter = unseen ? 5 : kCLDistanceFilterNone } }

  var on: Bool {
    get { manager != nil }
    set {
      // Again when it already runs, because the permission may have come since.
      if !newValue { manager?.stopUpdatingLocation(); manager = nil; return }
      let m = manager ?? CLLocationManager()
      if manager == nil {
        since = .now; manager = m; m.delegate = self
        m.desiredAccuracy = kCLLocationAccuracyBest; m.activityType = .fitness
        m.pausesLocationUpdatesAutomatically = false // it wouldn't start again by itself
        m.allowsBackgroundLocationUpdates = true; m.showsBackgroundLocationIndicator = true
        unseen = false
      }
      m.startUpdatingLocation()
    }
  }

  func locationManager(_ manager: CLLocationManager, didUpdateLocations all: [CLLocation]) {
    for l in all where l.timestamp >= since { // the first may be an old one
      send(.obj(["at": .point(l.coordinate), "error_m": .num(l.horizontalAccuracy), "height": l.verticalAccuracy > 0 ? .num(l.altitude) : .null,
        "time": .num((l.timestamp.timeIntervalSince1970 * 1000).rounded())]))
    }
  }
  /// No position for the moment; the next may come.
  func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {}
}
