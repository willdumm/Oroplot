/// Flattens a photo onto the ground through a grid of matching points. Plain Swift, so it can be tested on Linux.
/// `nodes` holds photo x, photo y, ground x, ground y for each grid corner, row by row, `columns + 1` to a row.
/// The result has `width` pixels to a row, starts at ground (`left`, `top`) and is clear where the photo doesn't reach.
func flatten(source: UnsafeBufferPointer<UInt32>, sourceWidth: Int, sourceHeight: Int, nodes: [Double], columns: Int,
             left: Double, top: Double, unit: Double, width: Int, height: Int) -> [UInt32] {
  var out = [UInt32](repeating: 0, count: width * height)
  let across = columns + 1, rows = nodes.count / 4 / across - 1
  func corner(_ k: Int) -> (x: Double, y: Double, u: Double, v: Double) {
    ((nodes[4 * k + 2] - left) / unit, (top - nodes[4 * k + 3]) / unit, nodes[4 * k], nodes[4 * k + 1])
  }
  /// The four pixels around (u, v), mixed by distance.
  func sample(_ u: Double, _ v: Double) -> UInt32 {
    let u = min(max(u - 0.5, 0), Double(sourceWidth - 1)), v = min(max(v - 0.5, 0), Double(sourceHeight - 1))
    let i = min(Int(u), sourceWidth - 2), j = min(Int(v), sourceHeight - 2), fu = UInt32((u - Double(i)) * 256), fv = UInt32((v - Double(j)) * 256)
    let k = j * sourceWidth + i, a = source[k], b = source[k + 1], c = source[k + sourceWidth], d = source[k + sourceWidth + 1]
    var mixed: UInt32 = 0
    for shift in stride(from: UInt32(0), to: 32, by: 8) {
      let upper = (a >> shift & 255) * (256 - fu) + (b >> shift & 255) * fu, lower = (c >> shift & 255) * (256 - fu) + (d >> shift & 255) * fu
      mixed |= ((upper * (256 - fv) + lower * fv + 32768) >> 16) << shift
    }
    return mixed
  }
  out.withUnsafeMutableBufferPointer { out in
    for row in 0..<max(rows, 0) { for column in 0..<columns {
      let k = row * across + column
      for (p, q, r) in [(k, k + 1, k + across), (k + across + 1, k + across, k + 1)] {
        let a = corner(p), b = corner(q), c = corner(r)
        let area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)
        guard area.isFinite, abs(area) > 1e-9 else { continue }
        let lowX = min(a.x, b.x, c.x), highX = max(a.x, b.x, c.x), lowY = min(a.y, b.y, c.y), highY = max(a.y, b.y, c.y)
        guard highX > 0, highY > 0, lowX < Double(width), lowY < Double(height) else { continue }
        let x0 = Int(max(0, lowX)), x1 = Int(min(Double(width - 1), highX)), y0 = Int(max(0, lowY)), y1 = Int(min(Double(height - 1), highY))
        for y in y0...y1 { for x in x0...x1 {
          let dx = Double(x) + 0.5 - a.x, dy = Double(y) + 0.5 - a.y
          let s = (dx * (c.y - a.y) - (c.x - a.x) * dy) / area, t = ((b.x - a.x) * dy - dx * (b.y - a.y)) / area
          guard s >= -1e-9, t >= -1e-9, s + t <= 1 + 1e-9 else { continue }
          out[y * width + x] = sample(a.u + s * (b.u - a.u) + t * (c.u - a.u), a.v + s * (b.v - a.v) + t * (c.v - a.v))
        } }
      }
    } }
  }
  return out
}
