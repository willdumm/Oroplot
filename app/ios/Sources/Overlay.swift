import UIKit

/// The photo flattened onto the ground, for the preview: made once per fit, then moved like any other picture.
struct Overlay {
  let image: CGImage, origin: CGPoint, unit: Double
}

/// Holds the photo's pixels while the preview is open.
final class Flattener {
  private let context: CGContext, limits: CGRect
  private static let longest = 2000.0 // pixels along the result's longer side

  /// `limits`: the ground there is a map for; a wild fit is cut off there.
  init?(photo: UIImage, limits: CGRect) {
    guard let image = photo.cgImage, let c = Self.bitmap(image.width, image.height, nil) else { return nil }
    c.draw(image, in: CGRect(x: 0, y: 0, width: image.width, height: image.height))
    context = c; self.limits = limits
  }
  func overlay(nodes: [Double], columns: Int) -> Overlay? {
    let xs = stride(from: 2, to: nodes.count, by: 4).map { nodes[$0] }, ys = stride(from: 3, to: nodes.count, by: 4).map { nodes[$0] }
    guard !xs.isEmpty, (xs + ys).allSatisfy(\.isFinite), let data = context.data else { return nil }
    let box = CGRect(x: xs.min()!, y: ys.min()!, width: xs.max()! - xs.min()!, height: ys.max()! - ys.min()!).intersection(limits)
    guard !box.isNull, box.width > 0, box.height > 0 else { return nil }
    let unit = max(box.width, box.height) / Self.longest, w = Int((box.width / unit).rounded(.up)), h = Int((box.height / unit).rounded(.up))
    let count = context.width * context.height
    var pixels = flatten(source: UnsafeBufferPointer(start: data.bindMemory(to: UInt32.self, capacity: count), count: count), sourceWidth: context.width, sourceHeight: context.height,
                         nodes: nodes, columns: columns, left: box.minX, top: box.maxY, unit: unit, width: w, height: h)
    let image = pixels.withUnsafeMutableBytes { Self.bitmap(w, h, $0.baseAddress)?.makeImage() }
    return image.map { Overlay(image: $0, origin: CGPoint(x: box.minX, y: box.maxY), unit: unit) }
  }
  private static func bitmap(_ w: Int, _ h: Int, _ data: UnsafeMutableRawPointer?) -> CGContext? {
    CGContext(data: data, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4, space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)
  }
}
