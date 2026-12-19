import { useEffect, useState } from 'react'
import { Activity, Gauge, OctagonAlert, Plug, RefreshCw, ShieldCheck, SlidersHorizontal, Unplug, Wrench, Zap } from 'lucide-react'
import { desktop } from '../api/tauri'
import HardwareLqrPanel from './HardwareLqrPanel'
import DeadbandSettings from './DeadbandSettings'
import HilCalibrationWizard from './HilCalibrationWizard'
import SelectMenu from './SelectMenu'
import type { TelemetrySample, ControlParameters, ControlMode, HilPortInfo, HilStatus, SwingUpMethod } from '../types/simulation'
import { signedAngleDegrees } from '../utils/angles'

const SWING_UP_METHODS: Array<{ value: SwingUpMethod; label: string }> = [
  { value: 'energy', label: 'Energy-based (Åström–Furuta)' },
  { value: 'pfl', label: 'Partial feedback linearization' },
  { value: 'zero_velocity', label: 'Zero-velocity impulse' },
]

const SWING_UP_MODES: ControlMode[] = ['energy_swing_up', 'swing_up', 'swing_up_lqr', 'swing_up_pid']
const HIL_CONTROL_MODES: Array<{ value: ControlMode; label: string }> = [
  { value: 'manual', label: 'Manual voltage' }, { value: 'none', label: 'Free-fall (0 V)' },
  { value: 'pid', label: 'PID balance' }, { value: 'lqr', label: 'LQR balance' },
  { value: 'deadband', label: 'Deadband balance' }, { value: 'lqi', label: 'LQI integral balance' },
  { value: 'mpc', label: 'MPC constrained' }, { value: 'energy_swing_up', label: 'Energy pump' },
  { value: 'swing_up', label: 'Swing-up' }, { value: 'swing_up_lqr', label: 'Swing-up + LQR' },
  { value: 'swing_up_pid', label: 'Swing-up + PID' }, { value: 'sliding_mode', label: 'Sliding mode (SMC)' },
]

interface HilSidebarProps {
  ports: HilPortInfo[]
  hilStatus: HilStatus
  busy: boolean
  latest: TelemetrySample | null
  control: ControlParameters | undefined
  onApplyControl: (control: ControlParameters) => void
  controlMode: ControlMode
  swingUpMethod: SwingUpMethod
  onRefreshPorts: () => Promise<HilPortInfo[]>
  onConnect: (portName: string) => Promise<void>
  onDisconnect: () => Promise<void>
  onSetMotorEnabled: (enabled: boolean) => Promise<void>
  onSetManualVoltage: (voltage: number) => Promise<void>
  onSetDeadzoneVoltage: (voltage: number) => Promise<void>
  onCalibrateOffset: (targetDeg: number) => Promise<void>
  onResetOffset: () => Promise<void>
  onSetInversions: (invertSensor: boolean, invertMotor: boolean) => Promise<void>
  onSetAutoDriftAdjust: (enabled: boolean) => Promise<void>
  onSetAutoZeroDown: (enabled: boolean) => Promise<void>
  onStartAutoCalibrate: () => Promise<void>
  onCancelAutoCalibrate: () => Promise<void>
  onEstop: () => Promise<void>
  onApplyVelocityCalibration: (useDown: boolean, useUp: boolean) => Promise<void>
  onFit360Calibration: () => Promise<void>
  onClearNonlinearCalibration: () => Promise<void>
  onResetVelocityEstimator: () => Promise<void>
  onSetControlMode: (mode: ControlMode) => void
  onSetSwingUpMethod: (method: SwingUpMethod) => void
}

type Tab = 'live' | 'control' | 'calibration'

export default function HilSidebar({
  ports, hilStatus, busy, latest, control, onApplyControl, controlMode, swingUpMethod,
  onRefreshPorts, onConnect, onDisconnect, onSetMotorEnabled, onSetManualVoltage,
  onSetDeadzoneVoltage, onCalibrateOffset, onResetOffset, onSetInversions, onSetAutoDriftAdjust,
  onSetAutoZeroDown, onStartAutoCalibrate, onCancelAutoCalibrate, onEstop, onApplyVelocityCalibration,
  onFit360Calibration, onClearNonlinearCalibration, onResetVelocityEstimator, onSetControlMode,
  onSetSwingUpMethod,
}: HilSidebarProps) {
  const [selectedPort, setSelectedPort] = useState('')
  const [tab, setTab] = useState<Tab>('live')

  useEffect(() => {
    if (hilStatus.connected && hilStatus.port) {
      setSelectedPort(hilStatus.port)
      return
    }
    setSelectedPort(current => {
      if (current && ports.some(p => p.port_name === current)) return current
      if (hilStatus.port && ports.some(p => p.port_name === hilStatus.port)) return hilStatus.port
      const pico = ports.find(p => p.is_pico)
      return (pico ?? ports[0])?.port_name ?? ''
    })
  }, [ports, hilStatus.connected, hilStatus.port])

  const portOptions = ports.length > 0
    ? ports.map(p => ({ value: p.port_name, label: p.is_pico ? `${p.port_name} · Pico` : `${p.port_name} · ${p.description}` }))
    : [{ value: '', label: 'No serial ports found' }]
  const maxV = Math.max(1, hilStatus.max_voltage || 12)
  const quickVoltages = [-6, -3, 0, 3, 6].filter(v => Math.abs(v) <= maxV)
  const corrected = hilStatus.connected ? hilStatus.corrected_deg : null
  const angle = signedAngleDegrees(corrected ?? hilStatus.calibrated_deg)
  const nearDown = Math.abs(angle) > 90
  const fromVertical = nearDown ? angle - Math.sign(angle) * 180 : angle
  const magnetOk = hilStatus.magnet_detected && !hilStatus.magnet_too_weak && !hilStatus.magnet_too_strong
  const magnetText = !hilStatus.connected ? 'Disconnected' : magnetOk ? 'Magnet OK'
    : hilStatus.magnet_too_weak ? 'Magnet weak' : hilStatus.magnet_too_strong ? 'Magnet strong' : 'No magnet'
  const calibrationProps = {
    hilStatus, busy, control, onCalibrateOffset, onResetOffset, onSetInversions,
    onSetAutoDriftAdjust, onSetAutoZeroDown, onStartAutoCalibrate, onCancelAutoCalibrate,
    onApplyVelocityCalibration, onFit360Calibration, onClearNonlinearCalibration, onResetVelocityEstimator,
  }

  return <aside className="hil-sidebar" aria-label="Hardware in the loop">
    <header className="hil-heading">
      <div className="hil-heading-mark"><Activity size={18}/></div>
      <div><h2>Hardware in the loop</h2><p>Pico · AS5600 · live bridge</p></div>
      <span className={'hil-state ' + (hilStatus.connected ? 'online' : '')}><i/>{hilStatus.connected ? `${hilStatus.loop_hz.toFixed(0)} Hz` : 'Offline'}</span>
    </header>
    <div className="hil-scroll">
      {!desktop && <div className="hil-browser-note"><ShieldCheck size={16}/><span>USB hardware is available in the desktop app.</span></div>}
      <fieldset disabled={!desktop} className="hil-fieldset">
        <section className="hil-connection hil-card">
          <div className="hil-card-title"><span>Connection</span><button className="hil-link" onClick={() => onRefreshPorts()} disabled={busy}><RefreshCw size={13}/>Refresh</button></div>
          <div className="hil-port-row">
            <div className={hilStatus.connected || ports.length === 0 ? 'hil-disabled' : ''}><SelectMenu ariaLabel="Serial port" value={selectedPort} options={portOptions} onChange={setSelectedPort}/></div>
            {!hilStatus.connected
              ? <button className="hil-connect" onClick={() => selectedPort && onConnect(selectedPort)} disabled={busy || !selectedPort}><Plug size={14}/>{busy ? 'Connecting…' : 'Connect'}</button>
              : <button className="hil-disconnect" onClick={onDisconnect} disabled={busy}><Unplug size={14}/>Disconnect</button>}
          </div>
          {hilStatus.last_error && <div className="hil-error">{hilStatus.last_error}</div>}
        </section>
      </fieldset>
      <div className="hil-tabs" role="tablist" aria-label="Hardware workspace">
        {([['live', 'Live', Activity], ['control', 'Control', SlidersHorizontal], ['calibration', 'Calibration', Wrench]] as const).map(([id, label, Icon]) =>
          <button key={id} role="tab" aria-selected={tab === id} onClick={() => setTab(id)}><Icon size={15}/>{label}</button>)}
      </div>
      <fieldset disabled={!desktop} className="hil-fieldset">
        {tab === 'live' && <div className="hil-tab-content">
          <section className="hil-angle-card">
            <div className="hil-card-title"><span>AS5600 angle</span><span className={'hil-magnet ' + (magnetOk ? 'good' : '')}>{magnetText}</span></div>
            <div className="hil-angle-row"><strong>{angle.toFixed(2)}<small>°</small></strong><span>{hilStatus.falling ? 'Fall detected' : hilStatus.connected ? `From ${nearDown ? 'down' : 'upright'} ${fromVertical >= 0 ? '+' : ''}${fromVertical.toFixed(2)}°` : 'Waiting for sensor'}</span></div>
            <div className="hil-angle-axis"><i style={{ width: `${Math.min(100, Math.abs(angle) / 180 * 100)}%` }}/><b>−180°</b><b>0°</b><b>+180°</b></div>
            <div className="hil-live-grid"><div><span>Signed angle</span><b>{(angle * Math.PI / 180).toFixed(3)} rad</b></div><div><span>Angular rate</span><b>{hilStatus.theta_dot.toFixed(2)} rad/s</b></div><div><span>Raw encoder</span><b>{hilStatus.raw_angle} · {signedAngleDegrees(hilStatus.raw_deg).toFixed(1)}°</b></div><div><span>AGC / magnitude</span><b>{hilStatus.agc} / {hilStatus.magnitude}</b></div></div>
          </section>
          <section className="hil-card hil-output-card"><div className="hil-card-title"><span>Motor output</span><b>{hilStatus.applied_voltage.toFixed(2)} V</b></div><div className="hil-output-track"><i style={{ width: `${Math.min(100, Math.abs(hilStatus.applied_voltage) / maxV * 100)}%` }}/></div><div className="hil-safety-row"><button className={'hil-arm ' + (hilStatus.motor_enabled ? 'armed' : '')} onClick={() => onSetMotorEnabled(!hilStatus.motor_enabled)} disabled={!hilStatus.connected}><Zap size={14}/>{hilStatus.motor_enabled ? 'Motor armed' : 'Enable motor'}</button><button className="hil-estop" onClick={onEstop} disabled={!hilStatus.connected && !hilStatus.motor_enabled}><OctagonAlert size={14}/>E-stop</button></div></section>
          <section className="hil-card hil-diagnostics"><div className="hil-card-title"><span>Signal health</span><Gauge size={15}/></div><dl><div><dt>Magnet</dt><dd className={magnetOk ? 'good' : ''}>{magnetText}</dd></div><div><dt>Zero bias</dt><dd>{hilStatus.zero_bias_deg.toFixed(2)}°</dd></div><div><dt>Loop rate</dt><dd>{hilStatus.loop_hz.toFixed(0)} Hz</dd></div><div><dt>Calibration</dt><dd>{hilStatus.fit_360_ready ? '360° ready' : 'Reference pending'}</dd></div></dl></section>
        </div>}
        {tab === 'control' && <div className="hil-tab-content">
          <section className="hil-card"><div className="hil-card-title"><span>Controller</span><span className="hil-live-chip">{hilStatus.motor_enabled ? 'Armed' : 'Disarmed'}</span></div><label className="hil-label">Control mode</label><SelectMenu ariaLabel="HIL control mode" value={controlMode} options={HIL_CONTROL_MODES} onChange={v => onSetControlMode(v as ControlMode)}/>
            {control && <HardwareLqrPanel key={JSON.stringify(control.hardware_lqr)} settings={control.hardware_lqr} status={hilStatus} mode={controlMode} latest={latest} apply={hardware_lqr => onApplyControl({ ...control, hardware_lqr })}/>} 
            {controlMode === 'deadband' && control && <DeadbandSettings control={control} onApply={onApplyControl} hardware/>}
            {SWING_UP_MODES.includes(controlMode) && <><label className="hil-label">Swing-up algorithm</label><SelectMenu ariaLabel="HIL swing-up algorithm" value={swingUpMethod} options={SWING_UP_METHODS} onChange={v => onSetSwingUpMethod(v as SwingUpMethod)}/></>}
          </section>
          {controlMode === 'manual' && <section className="hil-card hil-voltage-card"><div className="hil-card-title"><span>Manual voltage</span><b>{hilStatus.manual_voltage.toFixed(1)} / ±{maxV.toFixed(0)} V</b></div><input type="range" min={-maxV} max={maxV} step={0.1} value={hilStatus.manual_voltage} onChange={e => onSetManualVoltage(parseFloat(e.target.value))}/><div className="hil-quick-volts">{quickVoltages.map(v => <button key={v} onClick={() => onSetManualVoltage(v)} aria-pressed={Math.abs(hilStatus.manual_voltage - v) < .05}>{v > 0 ? `+${v}V` : `${v}V`}</button>)}</div></section>}
          <section className="hil-card hil-deadzone"><div className="hil-card-title"><span>Motor deadzone</span><label><input type="number" min={0} max={Math.max(.5, maxV - .5)} step={.1} value={Number(hilStatus.deadzone_voltage.toFixed(2))} onChange={e => { const v = e.currentTarget.valueAsNumber; if (Number.isFinite(v)) onSetDeadzoneVoltage(v) }}/><small>V</small></label></div><input type="range" min={0} max={Math.max(.5, maxV - .5)} step={.1} value={hilStatus.deadzone_voltage} onChange={e => onSetDeadzoneVoltage(parseFloat(e.target.value))}/><p>Commands above zero are remapped to overcome motor stiction.</p></section>
        </div>}
        {tab === 'calibration' && <div className="hil-tab-content"><section className="hil-card"><div className="hil-card-title"><span>Sensor calibration</span><span className="hil-live-chip">{hilStatus.auto_cal_active ? hilStatus.auto_cal_stage || 'Running' : 'Guided'}</span></div><HilCalibrationWizard {...calibrationProps}/></section></div>}
      </fieldset>
    </div>
  </aside>
}
