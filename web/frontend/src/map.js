export function parsePgm(buffer, meta) {
  const bytes = new Uint8Array(buffer)
  let offset = 0
  const token = () => {
    while (offset < bytes.length) {
      if (bytes[offset] === 35) {
        while (offset < bytes.length && bytes[offset] !== 10) offset++
      } else if (bytes[offset] <= 32) offset++
      else break
    }
    const start = offset
    while (offset < bytes.length && bytes[offset] > 32 && bytes[offset] !== 35) offset++
    const value = new TextDecoder().decode(bytes.subarray(start, offset))
    if (bytes[offset] === 13 && bytes[offset + 1] === 10) offset += 2
    else if (offset < bytes.length) offset++
    return value
  }

  const format = token()
  const width = Number(token())
  const height = Number(token())
  const maxValue = Number(token())
  const pixels = []
  if (format === 'P2') {
    for (let i = 0; i < width * height; i++) pixels.push(Number(token()))
  } else {
    for (let i = 0; i < width * height; i++) {
      pixels.push(maxValue < 256 ? bytes[offset + i] : bytes[offset + i * 2] * 256 + bytes[offset + i * 2 + 1])
    }
  }

  const data = new Array(width * height)
  for (let row = 0; row < height; row++) {
    for (let col = 0; col < width; col++) {
      const pixel = pixels[row * width + col]
      data[(height - row - 1) * width + col] = pixel < maxValue * 0.2 ? 100 : pixel > maxValue * 0.9 ? 0 : -1
    }
  }
  return {
    ready: true,
    width,
    height,
    resolution: meta.resolution,
    origin: { x: meta.origin[0], y: meta.origin[1], yaw: meta.origin[2] },
    data,
  }
}
