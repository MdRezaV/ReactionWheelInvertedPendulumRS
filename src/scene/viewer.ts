import * as THREE from 'three'
import { makeAssembly, type Assembly } from './assembly'
import { type Part, ARM_LENGTH, partIds } from '../model/geometry'
import { studio, disposeScene } from './studio'

import { cameras, defaultLayers, type CameraName, type Layers, type Frame } from './settings'
const rad = Math.PI / 180
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a))
type XY = { x: number; y: number }
export function createViewer(canvas: HTMLCanvasElement, overlay: HTMLCanvasElement,
  labels: Record<Part, HTMLElement>, onReady: (error?: string) => void) {
  const scene = new THREE.Scene()
  const camera = new THREE.PerspectiveCamera(31, 1, 15, 4500)
  const ctx = overlay.getContext('2d')!
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: false, alpha: true, powerPreference: 'high-performance' })
  const lighting = studio(renderer, scene)
  let model: Assembly | undefined
  let frame: Frame = { theta: 0, phi: 0, sample: null, limit: 12, energyScale: 1 }
  let layers = defaultLayers
  let width = 1, height = 1, pixelRatio = 1
  let lastRenderAt = 0, liveQuality = false
  let disposed = false, drawId = 0
  let grabbed: number | null = null
  let focus: Part | null = null
  const view = { azimuth: -26 * rad, elevation: 13 * rad, zoom: 1, spread: 0, x: 0, y: 0, z: 0 }
  const target = { ...view }
  const trail: number[] = []
  const ray = new THREE.Raycaster()
  const motion = matchMedia('(prefers-reduced-motion: reduce)')
  const v3 = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z)
  function project(p: THREE.Vector3) {
    p.project(camera)
    return { x: (p.x + 1) * width / 2, y: (1 - p.y) * height / 2 }
  }
  function worldPoint(group: THREE.Object3D, x: number, y: number, z: number) {
    return project(v3(x, y, z).applyMatrix4(group.matrixWorld))
  }

  function locate() {
    const { azimuth: az, elevation: el, zoom, spread } = view
    const vertical = Math.max(505 * height / Math.max(1, height - 72), 475 * height / width)
    const size = vertical * (1 + spread * .16) / zoom
    const dist = size / (2 * Math.tan(camera.fov * rad / 2))
    const center = v3(view.x, view.y - 21, view.z + 34 + spread * 68)
    camera.position.copy(center).addScaledVector(v3(Math.sin(az) * Math.cos(el), Math.sin(el),
      Math.cos(az) * Math.cos(el)), dist)
    camera.lookAt(center)
    camera.updateMatrixWorld()
  }

  function schedule() {
    if (!disposed && !drawId) drawId = requestAnimationFrame(render)
  }

  function line(a: XY, b: XY, color: string, thickness = 1) {
    ctx.beginPath()
    ctx.moveTo(a.x, a.y)
    ctx.lineTo(b.x, b.y)
    ctx.strokeStyle = color
    ctx.lineWidth = thickness
    ctx.stroke()
  }

  function dot(p: XY, r: number, color: string) {
    ctx.beginPath()
    ctx.arc(p.x, p.y, r, 0, Math.PI * 2)
    ctx.fillStyle = color
    ctx.fill()
  }

  function drawAxes() {
    if (width < 460) return
    const origin = { x: 49, y: height - 57 }
    const axes = [
      { p: v3(1, 0, 0), name: 'X', color: '#9d7163' },
      { p: v3(0, 1, 0), name: 'Y', color: '#04756b' },
      { p: v3(0, 0, 1), name: 'Z', color: '#566b78' },
    ]
    ctx.font = '600 10px Inter, sans-serif'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    for (const { p, name, color } of axes) {
      p.transformDirection(camera.matrixWorldInverse)
      if (Math.hypot(p.x, p.y) < .15) continue
      const point = { x: origin.x + 26 * p.x, y: origin.y - 26 * p.y }
      line(origin, point, color, 1.7)
      dot(point, 2.3, color)
      ctx.fillStyle = color
      ctx.fillText(name, point.x + 10 * p.x, point.y - 10 * p.y + (name === 'Z' ? 7 : 0))
    }
    dot(origin, 3, '#8993a3')
  }

  function annotate(assembly: Assembly) {
    const { rotor, arm, mount } = assembly
    const show = layers.labels && width >= 415 && height >= 510 && !focus && grabbed === null
    const anchors = {
      rotor: worldPoint(arm, -66, ARM_LENGTH + 14, rotor.position.z + 7),
      arm: worldPoint(arm, 8, 41, 60),
      mount: worldPoint(mount, -21, -16, 8),
    }
    const occupied: number[] = []
    for (const id of partIds) {
      const label = labels[id]
      if (!show) { label.hidden = true; continue }
      label.hidden = false
      const point = anchors[id]
      const dir = id === 'rotor' ? -1 : id === 'arm' ? 1 : -1
      const left = dir < 0
      const margin = width < 500 ? 6 : width * .056
      const x = left ? margin : width - margin
      const end = x + (left ? 1 : -1) * (label.offsetWidth + 4)
      let y = point.y + (id === 'rotor' ? -30 : id === 'arm' ? -13 : 43)
      y = Math.round(Math.max(100, Math.min(height - 102, y)))
      const visible = (left ? point.x > end + 26 : point.x < end - 26) &&
        point.x > 0 && point.x < width && point.y > 62 && point.y < height - 100 &&
        !occupied.some(v => Math.abs(v - y) < 38 && left)
      label.hidden = !visible
      if (!visible) continue
      if (left) occupied.push(y)
      label.style.transform = 'translate(' + Math.round(left ? x : x - label.offsetWidth) + 'px,' + (y - 19) + 'px)'
      const elbow = point.x + dir * Math.min(Math.abs(point.x - end) - 15, Math.abs(point.y - y) + 22)
      ctx.strokeStyle = '#839497'
      ctx.lineWidth = .92
      ctx.beginPath()
      ctx.moveTo(point.x, point.y)
      ctx.lineTo(elbow, y + .5)
      ctx.lineTo(end, y + .5)
      ctx.stroke()
      dot(point, 5, '#ffffffea')
      dot(point, 3, '#007369')
    }
  }

  function instruments(assembly: Assembly, theta: number) {
    const { sample } = frame
    const z = assembly.rotor.position.z + assembly.arm.position.z
    const at = (a: number) => project(v3(ARM_LENGTH * Math.sin(a), ARM_LENGTH * Math.cos(a), z))
    const pivot = project(v3(0, 0, z))
    const tip = at(theta)
    if (layers.trail && trail.length) {
      let prev = at(trail[0])
      trail.forEach((angle, i) => {
        const to = at(angle)
        line(prev, to, 'rgba(0,116,106,' + .55 * i / trail.length + ')', 2)
        prev = to
      })
    }
    if (sample?.ghost_theta != null) {
      const wheel = at(wrap(sample.ghost_theta))
      ctx.setLineDash([6, 5])
      line(pivot, wheel, '#75849f', 2)
      ctx.beginPath()
      ctx.arc(wheel.x, wheel.y, Math.hypot(wheel.x - pivot.x, wheel.y - pivot.y) * .54, 0, 2 * Math.PI)
      ctx.stroke()
      ctx.setLineDash([])
    }
    if (sample?.theta_hat != null && layers.vectors) {
      line(pivot, at(wrap(sample.theta_hat)), '#986233', 2)
    }
    if (layers.vectors || grabbed !== null) {
      ctx.setLineDash([4, 4])
      line(pivot, at(0), '#566a74')
      ctx.setLineDash([])
      line(pivot, tip, '#006e66c7', 1.6)
      const velocity = sample?.theta_dot ?? 0
      if (Math.abs(velocity) > .005) {
        const dest = project(v3(ARM_LENGTH * Math.sin(theta) + Math.cos(theta) * velocity * 8,
          ARM_LENGTH * Math.cos(theta) - Math.sin(theta) * velocity * 8, z))
        line(tip, dest, '#28786d', 2)
        const a = Math.atan2(dest.y - tip.y, dest.x - tip.x)
        for (const d of [-.5, .5]) line(dest, {
          x: dest.x - Math.cos(a + d) * 9, y: dest.y - Math.sin(a + d) * 9,
        }, '#28786d', 2)
      }
      const torque = sample?.wheel_torque ?? 0
      if (Math.abs(torque) > .001) {
        ctx.beginPath()
        ctx.strokeStyle = '#e89224'
        ctx.arc(tip.x, tip.y, 36, 0, Math.max(-6, Math.min(6, torque * 5)), torque < 0)
        ctx.stroke()
      }
      ctx.fillStyle = '#0a6057'
      ctx.font = '600 13px Inter, sans-serif'
      ctx.textAlign = 'left'
      ctx.fillText((theta / rad).toFixed(2) + '°', pivot.x + 15, pivot.y - 12)
    }
    if (layers.gauges) {
      const bars = [{ value: (sample?.energy ?? 0) / frame.energyScale, name: 'J', x: 15 },
        { value: (sample?.voltage ?? 0) / frame.limit, name: 'V', x: width - 15 }]
      for (const { value, name, x } of bars) {
        const mid = height / 2
        line({ x, y: mid - 75 }, { x, y: mid + 75 }, '#d5dbe5', 5)
        line({ x, y: mid }, { x, y: mid - 75 * THREE.MathUtils.clamp(value, -1, 1) }, '#00776b', 5)
        line({ x: x - 5, y: mid }, { x: x + 5, y: mid }, '#8292a8')
        ctx.font = '500 11px Inter, sans-serif'
        ctx.fillStyle = '#5c6780'
        ctx.textAlign = 'center'
        ctx.fillText(name, x, mid + 92)
      }
    }
  }

  function render(now: number) {
    drawId = 0
    if (!model || disposed) return
    // Keep instrument text sharp. Limit 3D fill cost during playback and
    // reduce only the scene resolution if the device repeatedly misses frames.
    const live = !!frame.playing && !focus
    if (live && lastRenderAt && now - lastRenderAt < 30) {
      drawId = requestAnimationFrame(render)
      return
    }
    lastRenderAt = now
    const resolution = live ? Math.min(pixelRatio, 1) : pixelRatio
    if (renderer.getPixelRatio() !== resolution) renderer.setPixelRatio(resolution)
    if (live !== liveQuality) {
      liveQuality = live
      renderer.shadowMap.enabled = !live
      lighting.floor.visible = !live && !focus && layers.hardware
      scene.environmentIntensity = live ? .12 : .43
      model.root.traverse(object => {
        if (object instanceof THREE.Mesh) {
          object.castShadow = !live
          object.receiveShadow = !live
          if (live) object.visible = object.name === 'arm' || object.name === 'rotor' || object.name === 'mount'
        }
      })
      if (!live) setVisibility()
    }

    for (const k of Object.keys(view) as (keyof typeof view)[]) {
      const delta = target[k] - view[k]
      if (motion.matches || Math.abs(delta) < .0005) view[k] = target[k]
      else {
        view[k] += delta * .2
        schedule()
      }
    }
    const theta = grabbed ?? frame.theta
    // Isolate each print in its own local frame, even when the lab is running.
    model.pose(focus ? 0 : theta, focus ? 0 : frame.phi, view.spread)
    model.root.updateMatrixWorld()
    if (focus) {
      const p = model[focus].getWorldPosition(new THREE.Vector3())
      view.x = target.x = p.x
      view.y = target.y = p.y + (focus === 'arm' ? 28 : focus === 'mount' ? -23 : 8) + 21
      view.z = target.z = p.z + (focus === 'arm' ? 55 : 0) - 34 - view.spread * 68
    }
    locate()
    lighting.floor.visible = !focus && layers.hardware && !live
    lighting.floor.material.uniforms.showGrid.value = layers.grid
    lighting.floor.material.uniforms.offset.value = -35 * view.spread
    renderer.render(scene, camera)
    ctx.clearRect(0, 0, width, height)
    drawAxes()
    if (!focus) instruments(model, theta)
    annotate(model)
  }

  const resize = new ResizeObserver(() => {
    width = Math.max(1, canvas.clientWidth)
    height = Math.max(1, canvas.clientHeight)
    camera.aspect = width / height
    camera.updateProjectionMatrix()
    const dpr = pixelRatio = Math.min(1.5, Math.max(1.25, devicePixelRatio), Math.sqrt(2600000 / (width * height)))
    renderer.setPixelRatio(dpr)
    renderer.setSize(width, height, false)
    overlay.width = Math.round(width * dpr)
    overlay.height = Math.round(height * dpr)
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
    schedule()
  })
  resize.observe(canvas)
  document.fonts.ready.then(schedule)

  function setVisibility() {
    if (model) model.mounted.value = !focus && layers.hardware
    model?.root.traverse(o => {
      if (o instanceof THREE.Mesh) o.visible = focus ? o.name === focus : layers.hardware || !!o.name
    })
  }
  makeAssembly().then(assembly => {
    if (disposed) return disposeScene(assembly.root)
    scene.add(assembly.root)
    model = assembly
    setVisibility()
    schedule()
    onReady()
  }).catch(() => { if (!disposed) onReady('Could not load the printed components.') })

  function cast(x: number, y: number) {
    ray.setFromCamera(new THREE.Vector2(x / width * 2 - 1, 1 - y / height * 2), camera)
  }
  function setCamera(name: CameraName) {
    const [az, el] = cameras[name]
    target.azimuth = view.azimuth + wrap(az * rad - view.azimuth)
    target.elevation = el * rad
    target.zoom = focus ? focus === 'arm' ? 1.63 : focus === 'mount' ? 3.2 : 2.65 : 1
    schedule()
  }
  function changeZoom(factor: number) {
    target.zoom = THREE.MathUtils.clamp(target.zoom * factor, .6, 4.5)
    schedule()
  }
  function orbit(dx: number, dy: number) {
    target.azimuth = view.azimuth -= dx * .008
    target.elevation = view.elevation = THREE.MathUtils.clamp(view.elevation + dy * .006, 0, 1.55)
    schedule()
  }
  return {
    orbit, setCamera, changeZoom,
    update(next: Frame) {
      if (!next.sample || !next.sample.time) trail.length = 0
      else if (frame.sample?.time !== next.sample.time) {
        trail.push(next.theta)
        if (trail.length > 35) trail.shift()
      }
      const moved = frame.theta !== next.theta || frame.phi !== next.phi || frame.playing !== next.playing
      frame = next
      if (!focus && (moved || layers.gauges || layers.vectors || layers.trail ||
        next.sample?.ghost_theta != null || next.sample?.theta_hat != null || !next.sample?.time)) schedule()
    },
    setLayers(next: Layers) { layers = next; setVisibility(); schedule() },
    explode(active: boolean) {
      target.spread = active ? 1 : 0
      target.azimuth = view.azimuth + wrap((active ? -58 : -26) * rad - view.azimuth)
      target.zoom = 1
      target.elevation = 13 * rad
      schedule()
    },
    isolate(part: Part | null) {
      focus = part
      setVisibility()
      target.x = target.y = target.z = 0
      setCamera('Perspective')
    },
    hit(x: number, y: number) {
      if (focus || !model || target.spread) return false
      cast(x, y)
      return ray.intersectObject(model.arm, true).some(hit => hit.object.visible)
    },
    angleAt(x: number, y: number) {
      cast(x, y)
      const p = ray.ray.intersectPlane(new THREE.Plane(v3(0, 0, 1), -67), new THREE.Vector3())
      return p && Math.hypot(p.x, p.y) > 5 ? Math.atan2(p.x, p.y) : (grabbed ?? frame.theta)
    },
    drag(angle: number | null) { grabbed = angle; schedule() },
    save() {
      const result = document.createElement('canvas')
      const currentRatio = renderer.getPixelRatio()
      renderer.setPixelRatio(pixelRatio)
      result.width = canvas.width
      result.height = canvas.height
      const image = result.getContext('2d')!
      image.fillStyle = '#f6f8fb'
      image.fillRect(0, 0, result.width, result.height)
      renderer.render(scene, camera)
      image.drawImage(canvas, 0, 0)
      if (pixelRatio !== currentRatio) {
        renderer.setPixelRatio(currentRatio)
        schedule()
      }
      const a = document.createElement('a')
      a.href = result.toDataURL('image/png')
      a.download = 'rwip-' + (focus || 'assembly') + '.png'
      a.click()
    },
    dispose() {
      disposed = true
      resize.disconnect()
      cancelAnimationFrame(drawId)
      lighting.dispose()
      disposeScene(scene)
      renderer.dispose()
      renderer.forceContextLoss()
    },
  }
}
export type Viewer = ReturnType<typeof createViewer>
