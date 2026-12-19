import { useEffect, useRef, useState, type PointerEvent } from 'react'
import { Box, Camera, Check, ChevronDown, Expand, Focus, Layers2, Minimize, Minus, Plus,
  Scan, Settings2, TriangleAlert, X } from 'lucide-react'
import { api } from '../api/tauri'
import type { TelemetrySample } from '../types/simulation'
import type { useSimulation } from '../hooks/useSimulation'
import { cameras, defaultLayers, type CameraName, type Layers } from '../scene/settings'
import type { Viewer } from '../scene/viewer'
import { createDrawing } from '../scene/drawing'
import { partIds, parts, type Part } from '../model/geometry'
import Popover from './Popover'
import Transport from './Transport'
import { signedAngleRadians } from '../utils/angles'

const layerNames: Record<keyof Layers, string> = {
  labels: 'Part labels', grid: 'Ground grid', hardware: 'Stand & hardware',
  vectors: 'Motion vectors', gauges: 'Energy & voltage', trail: 'Motion trail',
}

export default function PendulumViewport({ sim, hardware, connected }: {
  sim: ReturnType<typeof useSimulation>
  hardware: boolean
  connected: boolean
}) {
  const view = useRef<Viewer | null>(null)
  const canvas = useRef<HTMLCanvasElement>(null)
  const overlay = useRef<HTMLCanvasElement>(null)
  const labels = useRef({} as Record<Part, HTMLButtonElement>)
  const [dimension, setDimension] = useState<'3D' | '2D'>(() => {
    try { if (localStorage.getItem('rwip_dimension') === '2D') return '2D' } catch {}
    return '3D'
  })
  const spatial = dimension === '3D'
  const [camera, setCamera] = useState<CameraName | 'Custom'>('Perspective')
  const [layers, setLayers] = useState(defaultLayers)
  const [expanded, setExpanded] = useState(false)
  const [exploded, setExploded] = useState(false)
  const [focus, setFocus] = useState<Part | null>(null)
  const [failure, setFailure] = useState('')
  const [loading, setLoading] = useState(true)
  const [iteration, setIteration] = useState(0)
  const [dragging, setDragging] = useState(false)
  const pointers = useRef(new Map<number, { x: number; y: number }>())
  const drag = useRef<{ offset: number; lastTime: number; lastAngle: number; speed: number; sent: number } | null>(null)
  const p = sim.params?.simulation
  const { latestRef, onFrame } = sim
  const playing = connected || sim.status?.status === 'running'
  const interactive = !hardware && !connected && !focus && !exploded
  const warnings = sim.status?.warnings ?? []
  const { pushToast } = sim

  function switchView(mode: '3D' | '2D') {
    if (mode === dimension) return
    setFocus(null)
    setExploded(false)
    setCamera('Perspective')
    setDragging(false)
    setFailure('')
    setLoading(true)
    setDimension(mode)
    try { localStorage.setItem('rwip_dimension', mode) } catch {}
  }

  useEffect(() => {
    let disposed = false
    const el = canvas.current!
    const onContextLost = () => ready('3D graphics were interrupted. Retry or switch to 2D.')
    el.addEventListener('webglcontextlost', onContextLost)
    const ready = (error?: string) => {
      if (disposed) return
      setLoading(false)
      if (error) setFailure(error)
    }
    const init = async () => {
      try {
        const create = spatial ? (await import('../scene/viewer')).createViewer : createDrawing
        if (!disposed) view.current = create(el, overlay.current!, labels.current, ready)
      } catch {
        ready(spatial ? 'Unable to start 3D. Check WebGL 2 support or use 2D.' : 'Unable to open the drawing.')
      }
    }
    init()
    const wheel = (e: WheelEvent) => {
      e.preventDefault()
      view.current?.changeZoom(Math.exp(-Math.max(-120, Math.min(120, e.deltaY)) * .0016))
    }
    el.addEventListener('wheel', wheel, { passive: false })
    return () => {
      disposed = true
      pointers.current.clear()
      el.removeEventListener('wheel', wheel)
      el.removeEventListener('webglcontextlost', onContextLost)
      view.current?.dispose()
      view.current = null
      if (drag.current) {
        drag.current = null
        api.grabEnd(0).catch(() => {})
      }
    }
  }, [iteration, spatial])

  useEffect(() => {
    view.current?.setLayers(layers)
  }, [layers, iteration, spatial, loading])

  useEffect(() => {
    const energyScale = p ? 2 * p.gravity * (p.pendulum_mass * (p.pendulum_com_length ?? p.pendulum_length / 2)
      + p.wheel_mass * p.pendulum_length) : 1
    const offline = hardware && !connected
    const update = (sample: TelemetrySample | null) => {
      const theta = signedAngleRadians(sample?.theta ?? (hardware ? 0 : p?.initial_theta ?? 0))
      view.current?.update({
        sample, playing, energyScale, limit: p?.max_voltage ?? 12, theta,
        phi: sample?.phi ?? p?.initial_phi ?? 0,
      })
    }
    update(offline ? null : latestRef.current)
    if (!offline) return onFrame(update)
  }, [p, latestRef, onFrame, iteration, spatial, loading, hardware, connected, playing])

  useEffect(() => {
    const keydown = (e: KeyboardEvent) => {
      if (e.key !== 'Escape' || connected || document.querySelector('dialog[open]')) return
      if (focus) isolate(null)
      else setExpanded(false)
    }
    window.addEventListener('keydown', keydown)
    return () => window.removeEventListener('keydown', keydown)
  }, [connected, focus])

  function isolate(part: Part | null) {
    setFocus(part)
    setCamera('Perspective')
    if (exploded) {
      view.current?.explode(false)
      setExploded(false)
    }
    view.current?.isolate(part)
  }

  function pointer(e: PointerEvent<HTMLCanvasElement>) {
    const r = e.currentTarget.getBoundingClientRect()
    return { x: e.clientX - r.left, y: e.clientY - r.top }
  }
  function finishGrab(cancel = false) {
    const d = drag.current
    if (!d) return
    drag.current = null
    const velocity = cancel || performance.now() - d.lastTime > 85 ? 0 : d.speed
    setDragging(false)
    view.current?.drag(null)
    sim.clearManualOverride()
    api.grabUpdate(d.lastAngle, velocity).then(() => api.grabEnd(velocity))
      .catch(() => api.grabEnd(0).catch(e => pushToast(String(e))))
  }
  function start(e: PointerEvent<HTMLCanvasElement>) {
    if (!view.current || e.button !== 0) return
    const pt = pointer(e)
    e.currentTarget.setPointerCapture(e.pointerId)
    pointers.current.set(e.pointerId, pt)
    if (pointers.current.size > 1) return finishGrab(true)
    if (interactive && !e.shiftKey && view.current.hit(pt.x, pt.y)) {
      const now = performance.now()
      const theta = latestRef.current?.theta ?? p?.initial_theta ?? 0
      drag.current = { offset: theta - view.current.angleAt(pt.x, pt.y), lastTime: now,
        lastAngle: theta, speed: 0, sent: 0 }
      setDragging(true)
      view.current.drag(theta)
      api.grabBegin().catch(e => pushToast(String(e)))
    }
  }
  function move(e: PointerEvent<HTMLCanvasElement>) {
    const v = view.current
    if (!v) return
    const pt = pointer(e)
    const previous = pointers.current.get(e.pointerId)
    if (!previous) {
      e.currentTarget.style.cursor = interactive && v.hit(pt.x, pt.y) ? 'grab' : spatial ? 'move' : 'default'
      return
    }
    pointers.current.set(e.pointerId, pt)
    const d = drag.current
    if (pointers.current.size === 2) {
      const other = [...pointers.current.values()].find(x => x !== pt)!
      const distance = (a: typeof pt) => Math.max(1, Math.hypot(a.x - other.x, a.y - other.y))
      v.changeZoom(distance(pt) / distance(previous))
    } else if (d) {
      const a = v.angleAt(pt.x, pt.y) + d.offset
      const now = performance.now()
      const delta = a - d.lastAngle
      const speed = 1000 * Math.atan2(Math.sin(delta), Math.cos(delta)) / Math.max(1, now - d.lastTime)
      d.speed = Math.max(-20, Math.min(20, .6 * d.speed + .4 * speed))
      d.lastAngle = Math.atan2(Math.sin(a), Math.cos(a))
      d.lastTime = now
      v.drag(d.lastAngle)
      if (now - d.sent > 28) {
        d.sent = now
        api.grabUpdate(d.lastAngle, d.speed).catch(e => pushToast(String(e)))
      }
    } else if (spatial) {
      setCamera('Custom')
      v.orbit(pt.x - previous.x, pt.y - previous.y)
    }
  }
  function end(e: PointerEvent<HTMLCanvasElement>) {
    if (pointers.current.delete(e.pointerId)) finishGrab(e.type === 'pointercancel')
  }
  const choose = (name: CameraName) => {
    setCamera(name)
    view.current?.setCamera(name)
  }
  return <section className={'stage' + (expanded ? ' expanded' : '')} aria-label="Pendulum assembly">
    <canvas key={dimension + iteration} className="assembly" ref={canvas} aria-label="Interactive reaction wheel pendulum"
      onPointerDown={start} onPointerMove={move} onPointerUp={end} onPointerCancel={end}
      onLostPointerCapture={end} onDoubleClick={() => choose('Perspective')}/>
    <canvas key={dimension + iteration + 'overlay'} className="overlay" ref={overlay} aria-hidden="true"/>
    {partIds.map(id => <button key={dimension + id} className="part-label" hidden
      ref={el => { if (el) labels.current[id] = el }} title={'Inspect ' + parts[id].file}
      onClick={() => isolate(id)}>{parts[id].name}<small>{parts[id].dimension}</small></button>)}
    {loading && <div className="load-state">Loading assembly…</div>}
    {failure && <div className="load-state" role="alert">{failure}
      {spatial && <button className="button primary" onClick={() => switchView('2D')}>Switch to 2D</button>}
      <button className="button" onClick={() => {
        setFocus(null)
        setCamera('Perspective')
        setExploded(false)
        setFailure('')
        setLoading(true)
        setIteration(i => i + 1)
      }}>Retry</button>
    </div>}
    <div className="view-tools">
      <div className="view-selection">
      <div className="mode-switch" role="group" aria-label="Model view">
        {(['3D', '2D'] as const).map(mode => <button key={mode} aria-pressed={dimension === mode}
          onClick={() => switchView(mode)}>{mode}</button>)}
      </div>
      <Popover label="Camera view" className="button tool" align="left"
        button={<><Box size={16}/> <span>{spatial ? camera : 'Parts'}</span><ChevronDown size={14}/></>}>
        {close => <div className="view-menu">{spatial && (Object.keys(cameras) as CameraName[]).map(name =>
          <button key={name} onClick={() => { choose(name); close() }}>{name}{name === camera && <Check size={14}/>}</button>)}
          {spatial && <hr/>}{partIds.map(id => <button key={id} onClick={() => { isolate(id); close() }}>{parts[id].name}</button>)}
        </div>}
      </Popover>
      </div>
      <div className="tool-cluster">
        {spatial && <button title="Exploded view" className="icon-btn" aria-pressed={exploded} onClick={() => {
          if (focus) isolate(null)
          view.current?.explode(!exploded)
          setCamera(exploded ? 'Perspective' : 'Custom')
          setExploded(!exploded)
        }}><Layers2 size={17}/></button>}
        <Popover label="Display layers" className="icon-btn" button={<Settings2 size={18}/>}>
          {() => <div className="layers">{(Object.keys(layerNames) as (keyof Layers)[]).map(key =>
            <label key={key}>{!spatial && key === 'labels' ? 'Dimensions' : layerNames[key]}<input type="checkbox" checked={layers[key]}
              onChange={() => setLayers(s => ({ ...s, [key]: !s[key] }))}/></label>)}</div>}
        </Popover>
        <button title="Save PNG snapshot" className="icon-btn" onClick={() => view.current?.save()}><Camera size={17}/></button>
        <div className="vr"/>
        <button title={expanded ? 'Exit full view' : 'Expand view'} className="icon-btn" onClick={() => setExpanded(!expanded)}>
          {expanded ? <Minimize size={17}/> : <Expand size={17}/>}</button>
      </div>
    </div>
    {warnings.length > 0 && <div role="alert" className="warning"><TriangleAlert size={16}/>{warnings.join(' ')}</div>}
    {dragging && <div className="drag-label">Holding pendulum</div>}
    <div className="zoom-tools tool-cluster">
      <button className="icon-btn" title="Zoom in" onClick={() => view.current?.changeZoom(1.2)}><Plus size={18}/></button>
      <button className="icon-btn" title="Zoom out" onClick={() => view.current?.changeZoom(1 / 1.2)}><Minus size={18}/></button>
      <hr/>
      <button className="icon-btn" title="Reset camera" onClick={() => choose('Perspective')}><Scan size={17}/></button>
    </div>
    {focus ? <div className="part-info"><Focus size={19}/><div>
      <b>{parts[focus].name}</b>
      <p>{parts[focus].file} · {parts[focus].size}</p></div>
      <button className="icon-btn" title="Show assembly" onClick={() => isolate(null)}><X size={17}/></button>
    </div> : hardware || connected ? <div className="hardware-caption">
      {connected ? 'Hardware telemetry' : 'Waiting for hardware'}</div> : expanded && <Transport sim={sim}/>}
  </section>
}
