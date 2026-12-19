import { useState } from 'react'
import { Activity, ChevronDown, Gauge } from 'lucide-react'
import type { useSimulation } from '../hooks/useSimulation'
import type { TelemetrySample } from '../types/simulation'
import ChartsPanel from './ChartsPanel'
import { signedAngleDegrees } from '../utils/angles'

const deg = 180 / Math.PI

const SECONDARY_METRICS: Array<{
  label: string
  unit: string
  format: (s: TelemetrySample) => string
}> = [
  { label: 'Current', unit: 'A', format: (s) => s.current.toFixed(3) },
  { label: 'Torque', unit: 'N·m', format: (s) => s.motor_torque.toFixed(4) },
  { label: 'Energy', unit: 'J', format: (s) => s.energy.toFixed(3) },
  { label: 'Momentum', unit: 'N·m·s', format: (s) => s.angular_momentum.toFixed(4) },
]

function computeStepMetrics(buf: TelemetrySample[]) {
  if (buf.length < 5) {
    return { settling: '—', overshoot: '—', peakV: '—', rmsPower: '—' }
  }
  const initTheta = Math.abs(buf[0].theta)
  let peakV = 0
  let sumPower2 = 0
  let maxOpposite = 0
  const initSign = Math.sign(buf[0].theta) || 1

  let lastOutOfBandIdx = 0
  const band = 0.035 // ~2 deg
  for (let i = 0; i < buf.length; i++) {
    const s = buf[i]
    const av = Math.abs(s.voltage)
    if (av > peakV) peakV = av
    const p = s.voltage * s.current
    sumPower2 += p * p
    if (s.theta * initSign < 0 && Math.abs(s.theta) > maxOpposite) {
      maxOpposite = Math.abs(s.theta)
    }
    if (Math.abs(s.theta) > band) {
      lastOutOfBandIdx = i
    }
  }

  const settled = lastOutOfBandIdx < buf.length - 10 && Math.abs(buf[buf.length - 1].theta) <= band
  const settling = settled ? `${(buf[lastOutOfBandIdx].time - buf[0].time).toFixed(2)} s` : '—'
  const overshoot =
    initTheta > 0.005 ? `${((maxOpposite / initTheta) * 100).toFixed(1)}%` : '0.0%'
  const rmsPower = `${Math.sqrt(sumPower2 / buf.length).toFixed(2)} W`

  return {
    settling,
    overshoot,
    peakV: `${peakV.toFixed(2)} V`,
    rmsPower,
  }
}

export default function TelemetryStrip({ sim, hardware, connected }: {
  sim: ReturnType<typeof useSimulation>
  hardware: boolean
  connected: boolean
}) {
  const hardwareData = hardware || connected
  const p = sim.params?.simulation
  const latest = hardware && !connected ? null : sim.latest
  const [showDetails, setShowDetails] = useState(false)
  const steps = showDetails && computeStepMetrics(sim.getBuffer())
  const label = hardwareData ? connected ? 'Live' : 'Offline'
    : sim.status?.status === 'running' ? 'Running' : sim.status?.status === 'paused' ? 'Paused'
    : latest?.time ? 'Stopped' : 'Ready'
  const metrics = [
    { name: 'Pendulum angle', value: signedAngleDegrees((latest?.theta ?? p?.initial_theta ?? 0) * deg), unit: '°', precision: 2 },
    { name: 'Angular velocity', value: (latest?.theta_dot ?? p?.initial_theta_dot ?? 0) * deg, unit: '°/s', precision: 2 },
    { name: 'Wheel speed', value: (latest?.phi_dot ?? p?.initial_phi_dot ?? 0) * 30 / Math.PI, unit: 'rpm', precision: 0 },
    { name: 'Motor voltage', value: latest?.voltage ?? 0, unit: 'V', precision: 2 },
  ]
  return <aside className="telemetry">
    <div className="panel-title"><Activity size={19}/><h2>Telemetry</h2>
      <span className={'status ' + label}><i/>{label}</span>
    </div>
    <div className="metrics">
      {metrics.map(({ name, value, unit, precision }) => <div key={name}>
        <div className="metric-name">{name}</div>
        <div className="metric-value">{hardwareData && !latest ? '—' : (Math.abs(value) < .5 * 10 ** -precision ? 0 : value).toFixed(precision)}<small>{unit}</small></div>
      </div>)}
    </div>
    <ChartsPanel sim={sim} hardware={hardwareData} connected={connected}/>
    <details className="more-metrics" onToggle={e => setShowDetails(e.currentTarget.open)}>
      <summary><Gauge size={17}/>System metrics<ChevronDown size={16}/></summary>
      <dl>
        {SECONDARY_METRICS.map(m => <div key={m.label}><dt>{m.label}</dt>
          <dd>{latest ? m.format(latest) + ' ' + m.unit : '—'}</dd></div>)}
        {steps && Object.entries({ Settling: steps.settling, Overshoot: steps.overshoot, 'Peak voltage': steps.peakV, 'RMS power': steps.rmsPower })
          .map(([key, value]) => <div key={key}><dt>{key}</dt><dd>{latest ? value : '—'}</dd></div>)}
      </dl>
    </details>
  </aside>
}
