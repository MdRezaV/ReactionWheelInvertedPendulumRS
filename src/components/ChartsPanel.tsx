import { memo, useEffect, useMemo, useRef, useState } from 'react'
import { Check, ChevronDown, Clock3, Info, Maximize2, Minimize2 } from 'lucide-react'
import { previewRun } from '../api/browser'
import type { useSimulation } from '../hooks/useSimulation'
import Popover from './Popover'
import type { TelemetrySample } from '../types/simulation'
import { signedAngleDegrees } from '../utils/angles'

const RAD2DEG = 180 / Math.PI

type ChannelId = 'kinematics' | 'electrical' | 'energy' | 'observer' | 'phase'

interface SignalDef {
  id: string
  label: string
  unit: string
  color: string
  decimals: number
  extract: (s: TelemetrySample) => number
  extractSecondary?: (s: TelemetrySample) => number | null
  secondaryLabel?: string
}

const STACKED_CHANNELS: Record<Exclude<ChannelId, 'phase'>, { label: string; signals: SignalDef[] }> = {
  kinematics: {
    label: 'Kinematics',
    signals: [
      {
        id: 'theta',
        label: 'Pendulum angle',
        unit: '°',
        color: '#00796f',
        decimals: 2,
        extract: (s) => s.theta * RAD2DEG,
        extractSecondary: (s) => (s.ghost_theta != null ? s.ghost_theta * RAD2DEG : null),
        secondaryLabel: 'Ghost',
      },
      {
        id: 'theta_dot',
        label: 'Angular velocity',
        unit: '°/s',
        color: '#495967',
        decimals: 1,
        extract: (s) => s.theta_dot * RAD2DEG,
        extractSecondary: (s) => (s.ghost_theta_dot != null ? s.ghost_theta_dot * RAD2DEG : null),
      },
    ],
  },
  electrical: {
    label: 'Electrical',
    signals: [
      {
        id: 'voltage',
        label: 'Applied voltage',
        unit: 'V',
        color: '#00796f',
        decimals: 2,
        extract: (s) => s.voltage,
        extractSecondary: (s) => (s.ghost_voltage != null ? s.ghost_voltage : null),
      },
      {
        id: 'current',
        label: 'Armature current',
        unit: 'A',
        color: '#495967',
        decimals: 3,
        extract: (s) => s.current,
      },
      {
        id: 'phi_dot',
        label: 'Wheel speed ωw',
        unit: 'rad/s',
        color: '#a56f3d',
        decimals: 1,
        extract: (s) => s.phi_dot,
      },
    ],
  },
  energy: {
    label: 'Energy',
    signals: [
      { id: 'energy', label: 'Total energy', unit: 'J', color: '#00796f', decimals: 3, extract: (s) => s.energy },
      { id: 'ke', label: 'Kinetic energy', unit: 'J', color: '#495967', decimals: 3, extract: (s) => s.kinetic_energy },
      { id: 'pe', label: 'Potential energy', unit: 'J', color: '#a56f3d', decimals: 3, extract: (s) => s.potential_energy },
    ],
  },
  observer: {
    label: 'Observer',
    signals: [
      {
        id: 'obs_theta',
        label: 'Angle θ vs θ̂',
        unit: '°',
        color: '#00796f',
        decimals: 2,
        extract: (s) => s.theta * RAD2DEG,
        extractSecondary: (s) => (s.theta_hat != null ? s.theta_hat * RAD2DEG : null),
      },
      {
        id: 'obs_theta_dot',
        label: 'Velocity θ̇ vs θ̇̂',
        unit: '°/s',
        color: '#495967',
        decimals: 1,
        extract: (s) => s.theta_dot * RAD2DEG,
        extractSecondary: (s) => (s.theta_dot_hat != null ? s.theta_dot_hat * RAD2DEG : null),
      },
      {
        id: 'obs_err',
        label: 'Estimation error θ − θ̂',
        unit: '°',
        color: '#a56f3d',
        decimals: 3,
        extract: (s) => (s.theta_hat != null ? (s.theta - s.theta_hat) * RAD2DEG : 0),
      },
    ],
  },
}

const phase: SignalDef = {
  id: 'phase', label: 'Phase portrait', unit: '°/s', decimals: 1, color: '#00796f',
  extract: s => s.theta_dot * RAD2DEG,
}

function roundStep(n: number) {
  const base = 10 ** Math.floor(Math.log10(n))
  return ([1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10].find(v => v * base >= n) ?? 10) * base
}

// Keep theta signed. The solver wraps it at each integration step, so the
// instrument and chart stay inside the same [-180°, 180°] range.
function series(data: TelemetrySample[], extract: (s: TelemetrySample) => number | null, angle: boolean) {
  return data.map(s => {
    const value = extract(s)
    return value == null ? NaN : angle ? signedAngleDegrees(value) : value
  })
}

const Plot = memo(function Plot({ signal, data, duration, hover, setHover, expand, expanded, params }: {
  signal: SignalDef
  data: TelemetrySample[]
  duration: number
  hover: number | null
  setHover: (fraction: number | null) => void
  expand: () => void
  expanded: boolean
  params: ReturnType<typeof useSimulation>['params']
}) {
  const ref = useRef<HTMLCanvasElement>(null)
  const [dimension, setDimension] = useState([0, 0])
  const isPhase = signal.id === 'phase'
  const pad = 39
  const [width, height] = dimension
  const plotW = width - pad - 14
  const plotH = height - 33
  const end = Math.max(duration, data[data.length - 1]?.time ?? 0)
  const start = end - duration
  const time = hover === null ? null : start + hover * duration
  const index = time === null ? -1 : data.findIndex(s => s.time >= time)
  const selected = data[index]
  const angle = signal.id === 'theta' || signal.id === 'obs_theta'
  const value = selected && (angle ? series(data.slice(0, index + 1), signal.extract, true)[index] : signal.extract(selected))
  useEffect(() => {
    const canvas = ref.current!
    const observer = new ResizeObserver(() => setDimension([canvas.clientWidth, canvas.clientHeight]))
    observer.observe(canvas)
    return () => observer.disconnect()
  }, [])

  useEffect(() => {
    const el = ref.current
    if (!el || width < 100 || height < 55) return
    const ratio = Math.min(1.25, Math.max(1, devicePixelRatio))
    if (el.width !== Math.round(width * ratio) || el.height !== Math.round(height * ratio)) {
      el.width = Math.round(width * ratio)
      el.height = Math.round(height * ratio)
    }
    const ctx = el.getContext('2d')!
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
    ctx.clearRect(0, 0, width, height)
    const values = series(data, signal.extract, angle)
    const secondary = signal.extractSecondary
    const other = secondary && data.some(s => secondary(s) != null) && series(data, secondary, angle)
    let low = 0, high = 0
    for (const list of [values, other || []]) for (const y of list) {
      if (isFinite(y)) { low = Math.min(low, y); high = Math.max(high, y) }
    }
    const symmetric = isPhase || (low < 0 && high > 0 && Math.min(-low, high) > .3 * Math.max(-low, high))
    const rows = plotH > 80 ? 4 : 2
    const step = roundStep((symmetric ? 2 * Math.max(high, -low, isPhase ? 400 : 0) : high - low) / rows || 1)
    const min = symmetric ? -rows * step / 2 : Math.floor(low / step) * step
    const max = Math.max(min + step * rows, Math.ceil(high / step) * step)
    const ticks = Math.round((max - min) / step)
    const toX = (s: TelemetrySample) => pad + (isPhase
      ? (signedAngleDegrees(s.theta * RAD2DEG) / 360 + .5)
      : (s.time - start) / duration) * plotW
    const toY = (v: number) => 10 + plotH * (max - v) / (max - min)
    const bottom = 10 + plotH
    ctx.lineWidth = 1
    ctx.font = '450 10.5px "Inter Variable", sans-serif'
    ctx.textBaseline = 'middle'
    ctx.textAlign = 'right'
    ctx.fillStyle = '#687779'
    for (let i = 0; i <= ticks; i++) {
      const val = min + step * i
      const y = toY(val)
      const short = Math.abs(val) < 1e-10 ? '0' : Math.abs(val) >= 1e4 || Math.abs(val) < .001
        ? val.toExponential(0) : String(Number(val.toPrecision(4)))
      ctx.fillText(short, pad - 8, y, pad - 9)
      ctx.strokeStyle = Math.abs(val) < 1e-10 ? '#ccd7d7' : '#e3e9e9'
      ctx.beginPath()
      ctx.moveTo(pad, y)
      ctx.lineTo(width - 14, y)
      ctx.stroke()
    }
    const count = isPhase ? 4 : 5
    for (let i = 0; i <= count; i++) {
      const x = pad + plotW * i / count
      ctx.strokeStyle = '#e3e9e9'
      ctx.beginPath()
      ctx.moveTo(x, 10)
      ctx.lineTo(x, bottom)
      ctx.stroke()
      ctx.textAlign = i === count ? 'right' : 'center'
      const t = start + i * duration / count
      ctx.fillText(isPhase ? (i * 90 - 180) + '°' : Number(t.toFixed(start || duration < 1 ? 2 : 1)) + 's',
        x + (i === count ? 9 : 0), bottom + 15)
    }
    if (isPhase && params) {
      const dx = plotW * params.control.upright_angle_threshold / (2 * Math.PI)
      const dy = toY(0) - toY(params.control.upright_velocity_threshold * RAD2DEG)
      ctx.fillStyle = '#0ab8871a'
      ctx.fillRect(pad + plotW / 2 - dx, toY(0) - dy, dx * 2, dy * 2)
    }
    if (!data.length) return
    const draw = (ys: number[], secondary = false) => {
      const path = new Path2D()
      let started = false
      for (let i = 0; i < data.length; i++) {
        if (!isFinite(ys[i])) { started = false; continue }
        if (isPhase && i && Math.abs(data[i].theta - data[i - 1].theta) > Math.PI) started = false
        if (!started) path.moveTo(toX(data[i]), toY(ys[i]))
        else path.lineTo(toX(data[i]), toY(ys[i]))
        started = true
      }
      if (!isPhase && !secondary) {
        const fill = new Path2D(path)
        fill.lineTo(toX(data[data.length - 1]), bottom)
        fill.lineTo(toX(data[0]), bottom)
        const gradient = ctx.createLinearGradient(0, 10, 0, bottom)
        gradient.addColorStop(0, signal.color + '1f')
        gradient.addColorStop(1, signal.color + '02')
        ctx.fillStyle = gradient
        ctx.fill(fill)
      }
      ctx.strokeStyle = secondary ? '#8893a3' : signal.color
      ctx.setLineDash(secondary ? [4, 3] : [])
      ctx.lineWidth = secondary ? 1.45 : 2
      ctx.lineJoin = 'round'
      ctx.stroke(path)
    }
    if (other) draw(other, true)
    draw(values)
    const idx = index < 0 ? data.length - 1 : index
    const x = toX(data[idx])
    if (selected) {
      ctx.beginPath()
      ctx.moveTo(x, 10)
      ctx.lineTo(x, bottom)
      ctx.lineWidth = 1
      ctx.strokeStyle = '#8693a7'
      ctx.stroke()
    }
    ctx.beginPath()
    ctx.arc(x, toY(values[idx]), 3.6, 0, 2 * Math.PI)
    ctx.strokeStyle = '#fff'
    ctx.lineWidth = 1.4
    ctx.fillStyle = signal.color
    ctx.fill()
    ctx.stroke()
  }, [width, height, signal, data, index, isPhase, selected, plotH, plotW, start, duration, params, angle])

  return <div className={'plot' + (expanded ? ' big-plot' : '')}>
    <div className="plot-title">
      <i style={{ background: signal.color }}/>
      <h3 title={angle ? 'Signed pendulum angle in the range −180° to +180°' : undefined}>{signal.label} <span>({signal.unit})</span></h3>
      {selected && <span className="readout">{value.toFixed(signal.decimals)} {signal.unit} · {selected.time.toFixed(2)}s</span>}
      <button className="icon-btn" title={expanded ? 'Restore chart' : 'Expand chart'} onClick={expand}>
        {expanded ? <Minimize2 size={14}/> : <Maximize2 size={14}/>}
      </button>
    </div>
    <canvas ref={ref} aria-label={signal.label} onPointerMove={e => {
      if (isPhase) return
      const f = (e.clientX - e.currentTarget.getBoundingClientRect().left - pad) / plotW
      setHover(f >= 0 && f <= 1 ? f : null)
    }} onPointerLeave={() => setHover(null)}/>
  </div>
})

export default function ChartsPanel({ sim, hardware, connected }: {
  sim: ReturnType<typeof useSimulation>
  hardware: boolean
  connected: boolean
}) {
  const [channel, setChannel] = useState<ChannelId>('kinematics')
  const [seconds, setSeconds] = useState(5)
  const [hover, setHover] = useState<number | null>(null)
  const [expanded, setExpanded] = useState<string | null>(null)
  const [forecast, setForecast] = useState<TelemetrySample[]>([])
  const { latest, status, params, getBuffer, manualOverride } = sim
  const [chartLatest, setChartLatest] = useState<TelemetrySample | null>(latest)
  const pendingChartLatest = useRef<TelemetrySample | null>(latest)
  const chartTimer = useRef<number | null>(null)
  const preview = !hardware && status?.status === 'stopped' && !latest?.time && !status.time &&
    (!latest || Math.abs(latest.theta - (params?.simulation.initial_theta ?? 0)) < 1e-7)
  const signals = channel === 'phase' ? [phase] : STACKED_CHANNELS[channel].signals
  useEffect(() => {
    if (!preview || !params || !status) return
    let cancel: (() => void) | undefined
    const timeout = setTimeout(() => {
      const setup = manualOverride == null ? params :
        { ...params, control: { ...params.control, manual_voltage: manualOverride } }
      const job = previewRun(setup, status, seconds)
      cancel = job.cancel
      job.result.then(data => {
        if (cancel) setForecast(data)
      }).catch(() => {
        if (cancel) setForecast([])
      })
    }, 80)
    return () => { clearTimeout(timeout); cancel?.(); cancel = undefined }
  }, [preview, params, status, seconds, manualOverride])
  useEffect(() => {
    pendingChartLatest.current = latest
    if (chartTimer.current !== null) return
    chartTimer.current = window.setTimeout(() => {
      setChartLatest(pendingChartLatest.current)
      chartTimer.current = null
    }, 90)
  }, [latest])
  useEffect(() => () => {
    if (chartTimer.current !== null) window.clearTimeout(chartTimer.current)
    chartTimer.current = null
  }, [])
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => { if (e.key === 'Escape') setExpanded(null) }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [])
  const data = useMemo(() => {
    if (preview) return forecast
    if (hardware && !connected) return []
    const buffer = getBuffer()
    const begin = (chartLatest?.time ?? 0) - seconds
    let lower = 0, upper = buffer.length
    while (lower < upper) {
      const middle = (lower + upper) >>> 1
      if (buffer[middle].time < begin) lower = middle + 1
      else upper = middle
    }
    const result = buffer.slice(lower)
    return result
  }, [getBuffer, chartLatest, seconds, preview, forecast, hardware, connected])
  const ranges = [0.5, 1, 2, 5, 10]
  const compare = hardware ? null : channel === 'observer' ? status?.observer_config.mode !== 'none' && 'Estimate'
    : channel === 'kinematics' || channel === 'electrical' ? status?.ghost_mode && 'Ghost' : null

  return <section className={'plots' + (expanded ? ' full-plots' : '')}>
    <div className="plots-menu">
      <Popover label="Signal group" align="left" className="button plain signal-select"
        button={<>{channel === 'phase' ? 'Phase' : STACKED_CHANNELS[channel].label} <ChevronDown size={15}/></>}>
        {close => <div className="view-menu">{[...Object.keys(STACKED_CHANNELS), 'phase'].map(key =>
          <button key={key} onClick={() => { setChannel(key as ChannelId); setExpanded(null); close() }}>
            {key.charAt(0).toUpperCase() + key.slice(1)}{key === channel && <Check size={14}/>}
          </button>)}</div>}
      </Popover>
      {preview && <span className="preview" title="Predicted from the initial conditions. Start the simulation for recorded data.">Preview <Info size={12}/></span>}
      <Popover label="Plot duration" className="button duration" button={<><Clock3 size={14}/> {seconds} s <ChevronDown size={13}/></>}>
        {close => ranges.map(v => <button key={v} onClick={() => { setSeconds(v); close() }}>{v} s {v === seconds && <Check size={14}/>}</button>)}
      </Popover>
    </div>
    {compare && <div className="compare"><i/>{compare}</div>}
    <div className="plot-stack" onWheel={e => {
      if (e.currentTarget.closest('.telemetry')?.scrollHeight !== e.currentTarget.closest('.telemetry')?.clientHeight) return
      setSeconds(ranges[Math.min(ranges.length - 1, Math.max(0, ranges.indexOf(seconds) + Math.sign(e.deltaY)))])
    }}>
      {signals.filter(s => !expanded || s.id === expanded).map(signal =>
        <Plot key={signal.id} {...{ data, signal, hover, setHover, params }} duration={seconds}
          expand={() => { setHover(null); setExpanded(expanded ? null : signal.id) }} expanded={!!expanded}/>)}
    </div>
  </section>
}
