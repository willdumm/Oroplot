import Foundation
import os

private func request(_ url: String, _ offset: UInt64, _ length: UInt64) -> URLRequest? {
  guard let url = URL(string: url) else { return nil }
  var r = URLRequest(url: url)
  r.setValue("bytes=\(offset)-\(offset + length - 1)", forHTTPHeaderField: "Range")
  r.setValue("identity", forHTTPHeaderField: "Accept-Encoding") // a packed part would have another length and version
  r.cachePolicy = .reloadIgnoringLocalCacheData
  return r
}
private func answer(_ r: URLResponse?) -> (status: UInt16, etag: String?) {
  let h = r as? HTTPURLResponse
  return (UInt16(clamping: h?.statusCode ?? 0), h?.value(forHTTPHeaderField: "ETag"))
}

/// Fetches small parts of the online maps for the core, which waits for them on its own threads.
final class Online: Fetcher, @unchecked Sendable {
  private let session = URLSession(configuration: .ephemeral), lock = NSLock()
  private static let log = Logger(subsystem: "dev.dummthings.oroplot", category: "online")
  private var asked = 0
  /// Requests since the start, for the offline check.
  var count: Int { lock.withLock { asked } }

  func fetch(url: String, offset: UInt64, length: UInt64) -> Reply {
    lock.withLock { asked += 1 }
    guard var r = request(url, offset, length) else { return Reply(status: 0, etag: nil, bytes: Data()) }
    r.timeoutInterval = 10 // without a byte; the map waits for it once (`Gate` in the core)
    let box = Box(), done = DispatchSemaphore(value: 0), start = Date.now
    session.dataTask(with: r) { data, response, error in
      let (status, etag) = answer(response)
      if error == nil { box.reply = Reply(status: status, etag: etag, bytes: data ?? Data()) }
      let took = Date.now.timeIntervalSince(start)
      if error != nil || status != 206 || took > 3 {
        Self.log.error("\(url, privacy: .public) from \(offset), \(length) bytes: status \(status) after \(took) s, \(error.map { "\($0 as NSError)" } ?? "no error", privacy: .public)")
      }
      done.signal()
    }.resume()
    done.wait()
    return box.reply
  }
  func missed(what: String) { Self.log.notice("no tile \(what, privacy: .public)") }
  private final class Box: @unchecked Sendable { var reply = Reply(status: 0, etag: nil, bytes: Data()) }
}

/// Fetches the parts of saved areas, also while the app is closed. What to fetch is the core's decision (`Areas.due`).
final class Downloads: NSObject, URLSessionDownloadDelegate, @unchecked Sendable {
  var areas: Areas { get { current.withLock { kept } } set { current.withLock { kept = newValue } } }
  private static let log = Logger(subsystem: "dev.dummthings.oroplot", category: "downloads")
  private let current = NSLock()
  private var kept: Areas
  private let queue = OperationQueue() // one at a time; everything below happens on it
  private var session: URLSession!
  private var running: [String: URLSessionTask]?
  /// Called after each part; true when an area is finished.
  private let changed: @Sendable (Bool) -> Void
  /// Tells the system that the app, woken for the downloads, may sleep again.
  @MainActor var sleep: (() -> Void)?

  init(_ areas: Areas, changed: @escaping @Sendable (Bool) -> Void) {
    kept = areas; self.changed = changed
    super.init()
    queue.maxConcurrentOperationCount = 1
    let c = URLSessionConfiguration.background(withIdentifier: "dev.dummthings.oroplot.areas")
    c.sessionSendsLaunchEvents = true; c.httpMaximumConnectionsPerHost = 6
    session = URLSession(configuration: c, delegate: self, delegateQueue: queue)
  }

  /// Starts what should be on its way and isn't, and ends the rest.
  func sync() {
    session.getAllTasks { [self] tasks in
      // After that this list is newer than the system's.
      var now = running ?? Dictionary(tasks.filter { $0.state != .completed }.compactMap { t in t.taskDescription.map { ($0, t) } }, uniquingKeysWith: { a, _ in a })
      let due = Dictionary(areas.due().map { ($0.key, $0) }, uniquingKeysWith: { a, _ in a })
      for (key, task) in now where due[key] == nil { task.cancel(); now[key] = nil }
      for (key, part) in due where now[key] == nil {
        guard var r = request(part.url, part.offset, part.length) else { continue }
        r.allowsCellularAccess = part.mobile; r.allowsExpensiveNetworkAccess = part.mobile
        let task = session.downloadTask(with: r)
        task.taskDescription = key; now[key] = task; task.resume()
      }
      running = now
    }
  }

  func urlSession(_ session: URLSession, downloadTask: URLSessionDownloadTask, didFinishDownloadingTo location: URL) {
    guard let key = downloadTask.taskDescription else { return }
    let (status, etag) = answer(downloadTask.response)
    Self.log.notice("part \(key, privacy: .public): status \(status), version \(etag ?? "none", privacy: .public), \(downloadTask.countOfBytesReceived) bytes")
    changed(areas.take(key: key, status: status, etag: etag, file: location.path))
  }
  func urlSession(_ session: URLSession, task: URLSessionTask, didCompleteWithError error: Error?) {
    guard let key = task.taskDescription else { return }
    running?[key] = nil
    if (error as? URLError)?.code == .cancelled { return }
    if error != nil { changed(areas.take(key: key, status: 0, etag: nil, file: "")) }
    // A part that failed is still due; not at once, so that a server in trouble gets a rest.
    let status = answer(task.response).status
    if error != nil || status != 206 {
      Self.log.error("part \(key, privacy: .public): status \(status), \(error.map { "\($0 as NSError)" } ?? "no error", privacy: .public)")
      DispatchQueue.global().asyncAfter(deadline: .now() + 5) { [weak self] in self?.sync() }
    }
  }
  func urlSessionDidFinishEvents(forBackgroundURLSession session: URLSession) {
    Task { @MainActor in sleep?(); sleep = nil }
  }
}
