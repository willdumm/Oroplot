import UIKit
import UniformTypeIdentifiers

/// The phone's own dialogs. They open over what is there, also over a sheet, where SwiftUI's would not show.
@MainActor enum Dialogs {
  private static var top: UIViewController? {
    var v = UIApplication.shared.connectedScenes.compactMap { ($0 as? UIWindowScene)?.keyWindow?.rootViewController }.first
    while let next = v?.presentedViewController, !next.isBeingDismissed { v = next }
    return v
  }

  static func name(_ title: String, _ now: String, save: String, cancel: String, done: @escaping (String) -> Void) {
    let a = UIAlertController(title: title, message: nil, preferredStyle: .alert)
    a.addTextField { $0.text = now; $0.autocapitalizationType = .sentences; $0.clearButtonMode = .whileEditing }
    a.addAction(UIAlertAction(title: cancel, style: .cancel))
    let keep = UIAlertAction(title: save, style: .default) { [weak a] _ in done(a?.textFields?.first?.text ?? "") }
    a.addAction(keep); a.preferredAction = keep
    top?.present(a, animated: true)
  }

  private final class Picked: NSObject, UIDocumentPickerDelegate {
    var done: (URL) -> Void = { _ in }
    func documentPicker(_ controller: UIDocumentPickerViewController, didPickDocumentsAt urls: [URL]) { if let u = urls.first { done(u) } }
  }
  private static let picked = Picked()
  /// A copy of a file that the user chooses.
  static func pick(done: @escaping (URL) -> Void) {
    let types = ["oroplotmap", "oroplotarea", "gpx", "kml", "kmz", "geojson"].compactMap { UTType(filenameExtension: $0) } + [.json, .xml]
    let p = UIDocumentPickerViewController(forOpeningContentTypes: types, asCopy: true)
    picked.done = done; p.delegate = picked
    top?.present(p, animated: true)
  }

  /// The share sheet; `done` says at its end whether the file went somewhere.
  static func give(_ file: URL, done: @escaping (Bool) -> Void) {
    let a = UIActivityViewController(activityItems: [file], applicationActivities: nil)
    a.completionWithItemsHandler = { _, went, _, _ in done(went) }
    top?.present(a, animated: true)
  }
}
