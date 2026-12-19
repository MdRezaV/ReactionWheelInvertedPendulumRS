import { ARM_LENGTH, arm, partIds, rotor, type Part } from '../model/geometry'
import profiles from '../model/profiles.json'
import type { Viewer } from './viewer'
import { defaultLayers, type Frame } from './settings'

// Front elevation. The beam and the five spoke openings are sections through
// the original prints. Cache all paths, redraw only when something changes.
export function createDrawing(canvas: HTMLCanvasElement, overlay: HTMLCanvasElement,
  labels: Record<Part, HTMLElement>, onReady: () => void): Viewer {
  const ctx = canvas.getContext('2d')!
  const beam = new Path2D(profiles.arm)
  const wheel = new Path2D(profiles.pockets)
  wheel.moveTo(rotor.outer_radius_mm, 0)
  wheel.arc(0, 0, rotor.outer_radius_mm, 0, 2 * Math.PI)
  let width = 1, height = 1, cx = 0, cy = 0, scale = 1, zoom = 1
  let focus: Part | null = null
  let layers = defaultLayers
  let frame: Frame = { theta: 0, phi: 0, sample: null, limit: 12, energyScale: 1 }
  let drag: number | null = null
  let id = 0
  const trail: number[] = []
  const teal = '#0c756c'
  const TAU = Math.PI * 2
  const at = (theta: number, radius: number) => [radius * Math.sin(theta), -radius * Math.cos(theta)] as const

  function line(x: number, y: number, xx: number, yy: number, color: string, pixels = 1) {
    ctx.strokeStyle = color
    ctx.lineWidth = pixels / scale
    ctx.beginPath()
    ctx.moveTo(x, y)
    ctx.lineTo(xx, yy)
    ctx.stroke()
  }
  function text(value: string, x: number, y: number, color: string) {
    ctx.fillStyle = color
    ctx.font = '500 ' + 11 / scale + 'px "IBM Plex Mono", monospace'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    ctx.fillText(value, x, y)
  }
  function gradient(radius: number, metal = false) {
    const g = ctx.createLinearGradient(-radius, -radius, radius, radius)
    g.addColorStop(0, metal ? '#7c8890' : '#f8fafb')
    g.addColorStop(.38, '#ffffff')
    g.addColorStop(.74, metal ? '#626970' : '#e8ecee')
    g.addColorStop(1, metal ? '#bac3c8' : '#f6f7f8')
    return g
  }
  function disk(x: number, y: number, r: number, fill: string | CanvasGradient, stroke = '#758087') {
    ctx.beginPath()
    ctx.arc(x, y, r, 0, TAU)
    ctx.fillStyle = fill
    ctx.fill()
    ctx.lineWidth = .9 / scale
    ctx.strokeStyle = stroke
    ctx.stroke()
  }
  function hardware(radius: number) {
    disk(0, 0, radius, gradient(radius, true))
    disk(0, 0, radius * .66, '#454f54')
    disk(0, 0, radius * .48, gradient(radius, true))
    ctx.fillStyle = '#303638'
    ctx.beginPath()
    for (let i = 0; i < 6; i++) ctx.lineTo(...at(i * TAU / 6, radius * .31))
    ctx.fill()
  }
  function plastic(path: Path2D, r: number) {
    ctx.save()
    ctx.translate(1.6, 2)
    ctx.fillStyle = '#9ca7ac'
    ctx.fill(path, 'evenodd')
    ctx.restore()
    ctx.fillStyle = gradient(r)
    ctx.fill(path, 'evenodd')
    ctx.lineWidth = 1 / scale
    ctx.strokeStyle = '#717e84'
    ctx.stroke(path)
  }
  function bracket() {
    ctx.save()
    if (!focus) {
      ctx.fillStyle = '#eef1f2'
      ctx.strokeStyle = '#a0acaf'
      ctx.lineWidth = 1 / scale
      ctx.fillRect(-18, 30, 36, 184)
      ctx.strokeRect(-18, 30, 36, 184)
      for (const x of [-14, 14]) line(x, 41, x, 214, '#bec6c7')
      ctx.fillRect(-76, 214, 152, 12)
      ctx.strokeRect(-76, 214, 152, 12)
      line(-79, 228, 79, 228, '#a3aeb1', 1.8)
    }
    const mount = new Path2D()
    mount.roundRect(-22, -21.56, 44, 99.66, [21, 21, 1, 1])
    plastic(mount, 50)
    for (const x of [-10.85, 10.85]) for (const y of [38.31, 63.86]) disk(x, y, 5, '#b8c2c6')
    line(-22, 24, 22, 24, '#adb7ba')
    disk(0, 0, 15, '#c5ced1')
    disk(0, 0, 5, '#fff')
    ctx.restore()
  }

  function draw() {
    id = 0
    const theta = focus ? 0 : drag ?? frame.theta
    const phi = focus ? 0 : frame.phi
    scale = Math.max(.1, Math.min((height - 105) / 483, (width - 50) / 480)) * zoom
    cx = width / 2
    cy = (height + 45) / 2
    ctx.setTransform(canvas.width / width, 0, 0, canvas.height / height, 0, 0)
    ctx.clearRect(0, 0, width, height)
    if (layers.grid) {
      ctx.fillStyle = '#9eafb349'
      for (let y = cy % 20; y < height; y += 20) {
        for (let x = cx % 20; x < width; x += 20) ctx.fillRect(x, y, 1.3, 1.3)
      }
    }
    ctx.translate(cx, cy)
    ctx.scale(scale, scale)
    if (focus === 'arm') ctx.translate(0, 30)
    if (focus === 'mount') ctx.translate(0, -28)
    if (!focus) {
      for (let i = -176; i <= 176; i += 2) {
        const a = i * TAU / 360
        const large = i % 30 === 0
        line(...at(a, 210), ...at(a, large ? 221 : i % 10 === 0 ? 216 : 213), large ? '#859397' : '#c8d1d1')
        if (large) text(i + '°', ...at(a, 236), '#657376')
      }
      ctx.setLineDash([4, 5])
      line(0, -208, 0, 196, '#8a9b9e')
      line(-204, 0, 204, 0, '#acb9ba')
      ctx.setLineDash([])
      if (layers.hardware) bracket()
      if (layers.trail && trail.length) {
        trail.forEach((v, i) => { if (i) line(...at(trail[i-1], ARM_LENGTH), ...at(v, ARM_LENGTH), teal + '70', 2) })
      }
      if (frame.sample?.ghost_theta != null) {
        const ghostTheta = Math.atan2(Math.sin(frame.sample.ghost_theta), Math.cos(frame.sample.ghost_theta))
        const pos = at(ghostTheta, ARM_LENGTH)
        ctx.setLineDash([4, 4])
        line(0, 0, ...pos, '#77888a', 2)
        disk(...pos, 70, '#5165680c')
        ctx.setLineDash([])
      }
      ctx.beginPath()
      ctx.arc(0, 0, 210, -TAU / 4, theta - TAU / 4, theta < 0)
      ctx.strokeStyle = teal
      ctx.lineWidth = 2.4 / scale
      ctx.stroke()
      disk(...at(theta, 210), 3.8 / scale, teal, '#fff')
    }
    if (focus === 'mount') bracket()
    ctx.save()
    ctx.rotate(theta)
    if (!focus || focus === 'arm') {
      plastic(beam, 30)
      if (!focus && layers.hardware) {
        hardware(11)
        ctx.save()
        ctx.translate(0, arm.pin_spacing_mm)
        hardware(15)
        ctx.restore()
      } else {
        disk(0, 0, arm.pivot_bore_diameter_mm / 2, '#fff')
        disk(0, -ARM_LENGTH, arm.motor_bore_diameter_mm / 2, '#fff')
        disk(0, arm.pin_spacing_mm, arm.pin_diameter_mm / 2, '#edf0f1')
      }
    }
    if (!focus || focus === 'rotor') {
      if (!focus) ctx.translate(0, -ARM_LENGTH)
      ctx.rotate(phi)
      plastic(wheel, 70)
      disk(0, 0, 16, gradient(16))
      if (layers.hardware && !focus) hardware(8)
      else disk(0, 0, rotor.shaft_diameter_mm / 2, '#fff')
      line(0, -69, 0, -65, teal, 3)
    }
    ctx.restore()
    if (focus) return
    if (layers.labels && width >= 495) {
      const r = Math.min(290, width / (2 * scale) - 46 / scale)
      const [x, y] = at(theta, ARM_LENGTH)
      const side = x < 0 ? -1 : 1
      const endX = (r - 28 / scale) * side
      const edgeX = x + side * (rotor.outer_radius_mm - 1)
      line(edgeX, y, endX, y, '#808f91')
      disk(edgeX, y, 2.8 / scale, teal, '#fff')
      text('R ' + rotor.outer_radius_mm + ' mm', endX, y - 11 / scale, '#415457')
      const a = at(theta, ARM_LENGTH * .33)
      line(a[0], a[1], -endX, a[1], '#808f91')
      text('L ' + ARM_LENGTH.toFixed(2) + ' mm', -endX, a[1] - 11 / scale, '#415457')
      disk(...a, 2.8 / scale, teal, '#fff')
    }
    if (layers.vectors || drag !== null) {
      line(0, 0, ...at(theta, 203), teal, 1.3)
      const [x, y] = at(theta, ARM_LENGTH)
      const v = (frame.sample?.theta_dot ?? 0) * 7
      line(x, y, x + v * Math.cos(theta), y + v * Math.sin(theta), '#a66939', 3)
      text((theta * 360 / TAU).toFixed(2) + '°', 51, 15, teal)
    }
    if (layers.gauges) {
      const x = (width / 2 - 16) / scale
      for (const [pos, value, unit] of [[-x, (frame.sample?.energy ?? 0)/frame.energyScale, 'J'],
        [x, (frame.sample?.voltage ?? 0) / frame.limit, 'V']] as const) {
        line(pos, -70, pos, 70, '#e1e6e6', 5)
        line(pos, 0, pos, -70 * Math.min(1, Math.max(-1, value)), teal, 5)
        text(unit, pos, 88, '#526364')
      }
    }
  }

  const schedule = () => { if (!id) id = requestAnimationFrame(draw) }
  const resize = new ResizeObserver(() => {
    width = Math.max(1, canvas.clientWidth)
    height = Math.max(1, canvas.clientHeight)
    const dpr = Math.min(2, Math.max(1.5, devicePixelRatio))
    canvas.width = width * dpr
    canvas.height = height * dpr
    schedule()
  })
  resize.observe(canvas)
  overlay.width = 1
  for (const key of partIds) labels[key].hidden = true
  onReady()
  return {
    orbit() {},
    setCamera() { zoom = focus === 'arm' ? 1.5 : focus ? 2.7 : 1; schedule() },
    changeZoom(amount) { zoom = Math.max(.65, Math.min(4, zoom * amount)); schedule() },
    update(next) {
      if (!next.sample?.time) trail.length = 0
      else if (frame.sample?.time !== next.sample.time) {
        trail.push(next.theta)
        if (trail.length > 35) trail.shift()
      }
      frame = next
      if (!focus) schedule()
    },
    setLayers(next) { layers = next; schedule() },
    explode() {},
    isolate(part) { focus = part; zoom = part === 'arm' ? 1.5 : part ? 2.7 : 1; schedule() },
    hit(x, y) {
      const u = (x-cx)/scale, v = (y-cy)/scale
      const c = Math.cos(frame.theta), s = Math.sin(frame.theta)
      const a = u*c + v*s, b = -u*s + v*c
      return Math.hypot(a, b + ARM_LENGTH) < 70 || (Math.abs(a) < 20 && b > -ARM_LENGTH && b < 94)
    },
    angleAt(x, y) { return Math.atan2(x-cx, cy-y) },
    drag(a) { drag = a; schedule() },
    save() {
      const a = document.createElement('a')
      const png = document.createElement('canvas')
      png.width = canvas.width
      png.height = canvas.height
      const image = png.getContext('2d')!
      image.fillStyle = '#fafbfb'
      image.fillRect(0, 0, png.width, png.height)
      image.drawImage(canvas, 0, 0)
      a.href = png.toDataURL()
      a.download = 'rwip-drawing.png'
      a.click()
    },
    dispose() { resize.disconnect(); cancelAnimationFrame(id) },
  }
}
