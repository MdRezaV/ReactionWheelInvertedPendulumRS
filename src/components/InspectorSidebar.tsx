import { memo, useCallback, useEffect, useRef, useState } from 'react'
import { ArrowLeft, ArrowRight, Boxes, ChevronRight, CircuitBoard, Crosshair, Plus, RotateCcw, SlidersHorizontal, Trash2, RefreshCw, Layers, ChevronDown } from 'lucide-react'
import { adjustGeometry, matchesPrint } from '../model/geometry'
import { clampPendulumRadians } from '../utils/angles'
import { LAB_PRESETS, type LabPreset } from '../utils/presets'
import Popover from './Popover'
import DeadbandSettings from './DeadbandSettings'
import SelectMenu from './SelectMenu'
import type {
  ControlMode,
  ControlParameters,
  DisturbanceChannel,
  DisturbanceConfig,
  DisturbanceWaveform,
  ObserverConfig,
  ObserverMode,
  ParamsResponse,
  ParamsUpdateRequest,
  SimulationParameters,
  StatusResponse,
  SwingUpMethod,
} from '../types/simulation'

const CONTROL_MODES: Array<{ value: ControlMode; label: string }> = [
  { value: 'none', label: 'Free-fall' },
  { value: 'pid', label: 'PID balance' },
  { value: 'lqr', label: 'LQR balance' },
  { value: 'deadband', label: 'Deadband balance' },
  { value: 'lqi', label: 'LQI integral balance' },
  { value: 'mpc', label: 'MPC constrained' },
  { value: 'energy_swing_up', label: 'Energy pump (pure)' },
  { value: 'swing_up', label: 'Swing-up (pure)' },
  { value: 'swing_up_lqr', label: 'Swing-up + LQR' },
  { value: 'swing_up_pid', label: 'Swing-up + PID' },
  { value: 'sliding_mode', label: 'Sliding mode (SMC)' },
  { value: 'manual', label: 'Manual voltage' },
]

const GHOST_OPTIONS: Array<{ value: string; label: string }> = [
  { value: 'off', label: 'Off' },
  { value: 'pid', label: 'PID balance' },
  { value: 'lqr', label: 'LQR balance' },
  { value: 'deadband', label: 'Deadband balance' },
  { value: 'lqi', label: 'LQI integral' },
  { value: 'mpc', label: 'MPC constrained' },
  { value: 'sliding_mode', label: 'Sliding mode' },
  { value: 'swing_up_lqr', label: 'Swing-up + LQR' },
]

const OBSERVER_MODES: Array<{ value: ObserverMode; label: string }> = [
  { value: 'none', label: 'Ideal state' },
  { value: 'luenberger', label: 'Luenberger (Kalman-Bucy)' },
  { value: 'ekf', label: 'Extended Kalman Filter' },
]

const ENCODER_OPTIONS: Array<{ value: string; label: string }> = [
  { value: '0', label: 'Ideal (infinite)' },
  { value: '12', label: '12-bit (AS5600 · 0.088°)' },
  { value: '14', label: '14-bit (0.022°)' },
]

const SWING_UP_METHODS: Array<{ value: SwingUpMethod; label: string }> = [
  { value: 'energy', label: 'Energy-based (Åström–Furuta)' },
  { value: 'pfl', label: 'Partial feedback linearization' },
  { value: 'zero_velocity', label: 'Zero-velocity impulse' },
]

const SWING_UP_MODES: ControlMode[] = [
  'energy_swing_up',
  'swing_up',
  'swing_up_lqr',
  'swing_up_pid',
]
const HYBRID_MODES: ControlMode[] = ['swing_up_lqr', 'swing_up_pid']

interface FieldDef<T> {
  key: keyof T
  label: string
  unit?: string
  min: number
  max: number
  step: number
}

const SIM_GROUPS: Array<{ title: string; fields: Array<FieldDef<SimulationParameters>> }> = [
  {
    title: 'Pendulum',
    fields: [
      { key: 'pendulum_mass', label: 'Mass', unit: 'kg', min: 0.001, max: 5, step: 0.001 },
      { key: 'pendulum_length', label: 'Pivot to motor', unit: 'm', min: 0.1, max: 2, step: 0.001 },
      { key: 'damping', label: 'Pivot damping', unit: 'N·m·s', min: 0, max: 0.5, step: 0.005 },
      { key: 'gravity', label: 'Gravity', unit: 'm/s²', min: 1, max: 20, step: 0.1 },
    ],
  },
  {
    title: 'Reaction wheel',
    fields: [
      { key: 'wheel_mass', label: 'Mass', unit: 'kg', min: 0.001, max: 2, step: 0.001 },
      { key: 'wheel_inner_radius', label: 'Inner radius', unit: 'm', min: 0.001, max: 0.2, step: 0.001 },
      { key: 'wheel_outer_radius', label: 'Outer radius', unit: 'm', min: 0.01, max: 0.2, step: 0.001 },
      { key: 'wheel_damping', label: 'Bearing damping', unit: 'N·m·s', min: 0, max: 0.1, step: 0.001 },
    ],
  },
  {
    title: 'DC motor',
    fields: [
      { key: 'max_voltage', label: 'Max voltage', unit: 'V', min: 1, max: 48, step: 1 },
      { key: 'motor_resistance', label: 'Resistance', unit: 'Ω', min: 0.1, max: 20, step: 0.1 },
      { key: 'motor_inductance', label: 'Inductance', unit: 'H', min: 0.0001, max: 0.1, step: 0.0001 },
      { key: 'motor_constant', label: 'Kt / Ke', unit: 'N·m/A', min: 0.001, max: 0.5, step: 0.001 },
      { key: 'motor_rotor_inertia', label: 'Rotor inertia', unit: 'kg·m²', min: 1e-6, max: 0.01, step: 1e-6 },
      { key: 'motor_viscous_friction', label: 'Viscous friction', unit: 'N·m·s', min: 0, max: 0.01, step: 0.0001 },
      { key: 'gear_ratio', label: 'Gear ratio', unit: 'N', min: 1, max: 100, step: 1 },
    ],
  },
]

const CTRL_GROUPS: Array<{ title: string; fields: Array<FieldDef<ControlParameters>> }> = [
  {
    title: 'PID balance',
    fields: [
      { key: 'pid_kp', label: 'Proportional Kp', min: 0, max: 200, step: 0.5 },
      { key: 'pid_ki', label: 'Integral Ki', min: 0, max: 10, step: 0.05 },
      { key: 'pid_kd', label: 'Derivative Kd', min: 0, max: 50, step: 0.2 },
    ],
  },
  {
    title: 'LQR & LQI weights',
    fields: [
      { key: 'lqr_q_theta', label: 'Angle Q_θ', min: 0, max: 100000, step: 50 },
      { key: 'lqr_q_theta_dot', label: 'Velocity Q_θ̇', min: 0, max: 5000, step: 5 },
      { key: 'lqr_q_phi_dot', label: 'Wheel Q_φ̇', min: 0, max: 100, step: 0.1 },
      { key: 'lqr_q_current', label: 'Current Q_i', min: 0, max: 100, step: 0.05 },
      { key: 'lqi_q_integral', label: 'Integral Q_∫θ', min: 0, max: 5000, step: 25 },
      { key: 'lqr_r', label: 'Effort R', min: 0.01, max: 10, step: 0.05 },
    ],
  },
  {
    title: 'MPC horizon',
    fields: [
      { key: 'mpc_horizon', label: 'Steps N', min: 5, max: 40, step: 1 },
      { key: 'mpc_dt', label: 'Sample dt', unit: 's', min: 0.002, max: 0.05, step: 0.002 },
    ],
  },
  {
    title: 'Swing-up',
    fields: [
      { key: 'energy_swing_up_gain', label: 'Energy gain', min: 0.1, max: 10, step: 0.1 },
      { key: 'pfl_kp', label: 'PFL Kp', min: 0.1, max: 50, step: 0.5 },
      { key: 'pfl_kd', label: 'PFL Kd', min: 0.1, max: 30, step: 0.5 },
      { key: 'swing_up_max_wheel_speed', label: 'Max wheel speed', unit: 'rad/s', min: 5, max: 200, step: 1 },
    ],
  },
  {
    title: 'Sliding mode',
    fields: [
      { key: 'smc_c1', label: 'Surface c1', min: 0.1, max: 50, step: 0.5 },
      { key: 'smc_c2', label: 'Surface c2', min: 0.1, max: 30, step: 0.5 },
      { key: 'smc_c3', label: 'Surface c3', min: 0, max: 10, step: 0.1 },
      { key: 'smc_k', label: 'Gain K', min: 0.1, max: 10, step: 0.1 },
      { key: 'smc_eta', label: 'Rate η', min: 0, max: 5, step: 0.1 },
      { key: 'smc_boundary', label: 'Boundary Φ', min: 0.01, max: 0.5, step: 0.01 },
    ],
  },
]

const ANGLE_PRESETS = [0, 5, 15, 45, 175]
const toRad = (deg: number) => (deg * Math.PI) / 180
const toDeg = (rad: number) => (rad * 180) / Math.PI

function SliderField({
  label,
  unit,
  value,
  min,
  max,
  step,
  onChange,
}: {
  label: string
  unit?: string
  value: number
  min: number
  max: number
  step: number
  onChange: (val: number) => void
}) {
  const [draft, setDraft] = useState<string | null>(null)

  return (
    <div className="slider-field">
      <div>
        <span>{label}</span>
        <label>
          <input type="number" step={step} min={min} max={max} aria-label={label + ' value'}
            value={draft ?? Number(value.toPrecision(5))}
            onFocus={e => e.currentTarget.select()}
            onChange={e => {
              setDraft(e.target.value)
              const num = e.target.valueAsNumber
              if (Number.isFinite(num) && num >= min && num <= max) onChange(num)
            }}
            onKeyDown={e => { if (e.key === 'Enter') e.currentTarget.blur() }}
            onBlur={() => setDraft(null)}/>
          {unit && <span>{unit}</span>}
        </label>
      </div>
      <input type="range" min={min} max={max} step={step} aria-label={label}
        value={Math.min(Math.max(value, min), max)}
        style={{ backgroundSize: (100 * (value - min) / (max - min || 1)) + '% 3px, 100% 3px' }}
        onChange={e => onChange(e.target.valueAsNumber)} className="lab-slider"/>
    </div>
  )
}

interface InspectorSidebarProps {
  onApplyPreset: (preset: LabPreset) => void
  onReloadSettings: () => void
  hilConnected: boolean
  status: StatusResponse | null
  params: ParamsResponse | null
  onGeometry: () => void
  onSetMode: (mode: ControlMode) => void
  onSetGhostMode: (mode: ControlMode | null) => void
  onUpdateObserverConfig: (cfg: ObserverConfig) => void
  onSetManualVoltage: (v: number) => void
  manualOverride: number | null
  onUpdateParams: (req: ParamsUpdateRequest) => void
  onApplyDisturbance: (cfg: DisturbanceConfig) => void
  onClearDisturbance: (id?: string | null) => void
}

function InspectorSidebar({
  onApplyPreset, onReloadSettings, hilConnected,
  status,
  params,
  onGeometry,
  onSetMode,
  onSetGhostMode,
  onUpdateObserverConfig,
  onSetManualVoltage,
  manualOverride,
  onUpdateParams,
  onApplyDisturbance,
  onClearDisturbance,
}: InspectorSidebarProps) {
  const [tab, setTab] = useState<'control' | 'physics' | 'gains' | 'disturb'>('control')

  const [distChannel, setDistChannel] = useState<DisturbanceChannel>('torque')
  const [distWaveform, setDistWaveform] = useState<DisturbanceWaveform>('pulse')
  const [distAmp, setDistAmp] = useState(0.5)
  const [distFreq, setDistFreq] = useState(1.0)
  const [distDuty, setDistDuty] = useState(0.2)
  const [distMean, setDistMean] = useState(0.0)
  const [distStd, setDistStd] = useState(0.1)
  const [distSteps, setDistSteps] = useState(200)

  const [localSim, setLocalSim] = useState<Partial<SimulationParameters>>({})
  const [localCtrl, setLocalCtrl] = useState<Partial<ControlParameters>>({})
  const timerRef = useRef<number | null>(null)
  const pendingSimRef = useRef<Partial<SimulationParameters>>({})
  const pendingCtrlRef = useRef<Partial<ControlParameters>>({})

  useEffect(() => {
    setLocalSim({})
    setLocalCtrl({})
  }, [params])

  const commitParam = useCallback(
    (scope: 'simulation' | 'control', key: string, val: number | string) => {
      if (scope === 'simulation' && key === 'initial_theta' && typeof val === 'number') {
        val = clampPendulumRadians(val)
      }
      if (scope === 'simulation') {
        setLocalSim((p) => ({ ...p, [key]: val }))
        pendingSimRef.current = { ...pendingSimRef.current, [key]: val }
      } else {
        setLocalCtrl((p) => ({ ...p, [key]: val }))
        pendingCtrlRef.current = { ...pendingCtrlRef.current, [key]: val }
      }
      if (timerRef.current) window.clearTimeout(timerRef.current)
      timerRef.current = window.setTimeout(() => {
        if (!params) return
        const payload: ParamsUpdateRequest = {}
        if (Object.keys(pendingSimRef.current).length > 0) {
          payload.simulation = adjustGeometry(params.simulation, { ...params.simulation, ...pendingSimRef.current })
        }
        if (Object.keys(pendingCtrlRef.current).length > 0) {
          payload.control = { ...params.control, ...pendingCtrlRef.current }
        }
        pendingSimRef.current = {}
        pendingCtrlRef.current = {}
        onUpdateParams(payload)
      }, 90)
    },
    [onUpdateParams, params],
  )

  const mode = status?.control_mode ?? 'none'
  const sim = params?.simulation
  const ctrl = params?.control
  const maxV = sim?.max_voltage ?? 12
  // Match the motor time constant constraint in SimulationParameters::validate.
  const maxStepMs = sim ? Math.min(10,
    10000 * (localSim.motor_inductance ?? sim.motor_inductance) /
      (localSim.motor_resistance ?? sim.motor_resistance),
  ) : 10

  return (
    <aside className="inspector">
      <div className="panel-title"><SlidersHorizontal size={18}/><h2>Setup</h2>
      <Popover label="Presets" className="button plain preset-select" button={<><Layers size={16}/>Presets<ChevronDown size={14}/></>}>
        {close => <div className="preset-menu">
          {LAB_PRESETS.map(preset => <button key={preset.id} disabled={hilConnected}
            onClick={() => { onApplyPreset(preset); close() }}>
            <strong>{preset.name}</strong><small>{preset.description}</small>
          </button>)}
          <hr/>
          <button className="action" disabled={hilConnected} onClick={() => { onReloadSettings(); close() }}>
            <RefreshCw size={15}/> Reload saved settings
          </button>
        </div>}
      </Popover>
      </div>
      <div className="inspector-tabs">
        {([['control', 'Control'], ['physics', 'Physics'], ['gains', 'Gains'], ['disturb', 'Disturb']] as const)
          .map(([id, label]) => <button key={id} onClick={() => setTab(id)} aria-pressed={tab === id}>{label}</button>)}
      </div>
      <div className={'inspector-body ' + tab} key={tab}>
        {tab === 'control' && (
          <>
            <section className="space-y-2">
              <label className="block text-[12px] font-medium text-muted">
                Controller mode
              </label>
              <SelectMenu
                icon={CircuitBoard} ariaLabel="Controller mode"
                value={mode}
                options={CONTROL_MODES}
                onChange={onSetMode}
              />
            </section>

            {mode === 'manual' && (
              <section className="manual-control">
                <SliderField
                  label="Voltage"
                  unit="V"
                  value={manualOverride ?? ctrl?.manual_voltage ?? 0}
                  min={-maxV}
                  max={maxV}
                  step={0.1}
                  onChange={onSetManualVoltage}
                />
              </section>
            )}

            {SWING_UP_MODES.includes(mode) && ctrl && (
              <details className="controller-extra">
                <summary>Swing-up settings
                  <span>{{ energy: 'Energy', pfl: 'PFL', zero_velocity: 'Impulse' }[localCtrl.swing_up_method ?? ctrl.swing_up_method]}</span>
                  <ChevronDown size={14}/>
                </summary>
                <div className="space-y-2">
                  <label className="block text-[12px] font-medium text-muted">
                    Swing-up algorithm
                  </label>
                  <SelectMenu
                    ariaLabel="Swing-up algorithm"
                    value={(localCtrl.swing_up_method ?? ctrl.swing_up_method) as SwingUpMethod}
                    options={SWING_UP_METHODS}
                    onChange={(v) => commitParam('control', 'swing_up_method', v)}
                  />
                </div>

                {HYBRID_MODES.includes(mode) && (
                  <div className="space-y-2">
                    <SliderField
                      label="Handoff angle"
                      unit="°"
                      value={toDeg(localCtrl.upright_angle_threshold ?? ctrl.upright_angle_threshold)}
                      min={3}
                      max={85}
                      step={1}
                      onChange={(deg) =>
                        commitParam('control', 'upright_angle_threshold', toRad(deg))
                      }
                    />
                    <SliderField
                      label="Handoff velocity"
                      unit="°/s"
                      value={toDeg(
                        localCtrl.upright_velocity_threshold ?? ctrl.upright_velocity_threshold,
                      )}
                      min={5}
                      max={290}
                      step={5}
                      onChange={(degS) =>
                        commitParam('control', 'upright_velocity_threshold', toRad(degS))
                      }
                    />
                  </div>
                )}
              </details>
            )}

            {mode === 'deadband' && ctrl && (
              <details className="controller-extra">
                <summary>Deadband settings<span>{ctrl.db_band_deg}°</span><ChevronDown size={14}/></summary>
                <DeadbandSettings control={ctrl} onApply={(control) => onUpdateParams({ control })} />
              </details>
            )}

            <section className="space-y-2">
              <label className="block text-[12px] font-medium text-muted">
                Ghost comparison
              </label>
              <SelectMenu
                icon={Boxes} ariaLabel="Ghost comparison"
                value={status?.ghost_mode ?? 'off'}
                options={GHOST_OPTIONS}
                onChange={(v) => onSetGhostMode(v === 'off' ? null : (v as ControlMode))}
              />
            </section>

            {status?.observer_config && (
              <section className="space-y-2">
                <label className="block text-[12px] font-medium text-muted">
                  State observer
                </label>
                <SelectMenu
                  icon={Crosshair} ariaLabel="State observer"
                  value={status.observer_config.mode}
                  options={OBSERVER_MODES}
                  onChange={(m) =>
                    onUpdateObserverConfig({ ...status.observer_config, mode: m })
                  }
                />
                {status.observer_config.mode !== 'none' && (
                  <div className="space-y-2 pt-1">
                    <label className="flex items-center justify-between text-[13px] text-secondary cursor-pointer">
                      <span>Close loop on estimate</span>
                      <input
                        type="checkbox"
                        checked={status.observer_config.use_feedback}
                        onChange={(e) =>
                          onUpdateObserverConfig({
                            ...status.observer_config,
                            use_feedback: e.target.checked,
                          })
                        }
                        className="accent-brand w-4 h-4 rounded cursor-pointer"
                      />
                    </label>
                    <div className="space-y-1">
                      <span className="block text-[12px] text-muted">Encoder resolution</span>
                      <SelectMenu
                        ariaLabel="Encoder resolution"
                        value={String(status.observer_config.encoder_bits)}
                        options={ENCODER_OPTIONS}
                        onChange={(v) =>
                          onUpdateObserverConfig({
                            ...status.observer_config,
                            encoder_bits: parseInt(v, 10),
                          })
                        }
                      />
                    </div>
                    <SliderField
                      label="Angle noise σ"
                      unit="rad"
                      value={status.observer_config.theta_noise_std}
                      min={0}
                      max={0.02}
                      step={0.0005}
                      onChange={(v) =>
                        onUpdateObserverConfig({
                          ...status.observer_config,
                          theta_noise_std: v,
                        })
                      }
                    />
                  </div>
                )}
              </section>
            )}

            {sim && (
              <section className="conditions">
                <div className="row-title"><h3>Initial conditions</h3>
                  {status && (status.time > 0 || status.status !== 'stopped') &&
                    <small title="New initial values take effect on reset">On reset</small>}
                  <button className="icon-btn" title="Reset initial conditions" onClick={() => {
                    commitParam('simulation', 'initial_theta', 0)
                    commitParam('simulation', 'initial_theta_dot', 0)
                    commitParam('simulation', 'initial_phi_dot', 0)
                  }}><RotateCcw size={15}/></button>
                </div>
                <SliderField label="Pendulum angle" unit="°" value={toDeg(localSim.initial_theta ?? sim.initial_theta)}
                  min={-180} max={180} step={0.5} onChange={deg => commitParam('simulation', 'initial_theta', toRad(deg))}/>
                <div className="angle-buttons">
                  {ANGLE_PRESETS.map(deg => <button key={deg}
                    aria-pressed={Math.abs(toDeg(localSim.initial_theta ?? sim.initial_theta) - deg) < .001}
                    onClick={() => commitParam('simulation', 'initial_theta', toRad(deg))}>{deg}°</button>)}
                </div>
                <SliderField label="Angular velocity" unit="rad/s" value={localSim.initial_theta_dot ?? sim.initial_theta_dot}
                  min={-10} max={10} step={0.1} onChange={v => commitParam('simulation', 'initial_theta_dot', v)}/>
                <SliderField label="Wheel speed" unit="rad/s" value={localSim.initial_phi_dot ?? sim.initial_phi_dot}
                  min={-50} max={50} step={0.5} onChange={v => commitParam('simulation', 'initial_phi_dot', v)}/>
              </section>
            )}
            <section className="quick-kick">
              <div className="row-title">
                <h3>Disturbance</h3>
                <button className="text-link" onClick={() => setTab('disturb')}>
                  {status?.active_disturbances.length ? status.active_disturbances.length + ' active' : 'Configure'} <ChevronRight size={13}/>
                </button>
              </div>
              <div>
                {([-1, 1] as const).map(d => <button key={d} className="button" onClick={() => onApplyDisturbance({
                  channel: 'torque', waveform: 'constant', amplitude: .6 * d, frequency: 1,
                  duty_cycle: 1, duration_steps: 60, mean: 0, std: 0,
                })} title="Apply a 0.6 N·m impulse for 60 steps">
                  {d < 0 ? <><ArrowLeft size={15}/>Kick left</> : <>Kick right<ArrowRight size={15}/></>}
                </button>)}
              </div>
            </section>
          </>
        )}

        {tab === 'physics' && sim && (
          <div className="space-y-6">
            <button className="geometry-link" onClick={onGeometry}>
              <span>{matchesPrint(sim) ? 'STL dimensions applied' : 'Use printed dimensions'}</span><ChevronRight size={15}/>
            </button>
            <section className="space-y-2">
              <div className="text-[12px] font-medium text-muted">Solver</div>
              <SelectMenu
                ariaLabel="Simulation solver"
                value={localSim.solver ?? sim.solver}
                options={[
                  { value: 'fast', label: 'Fast · Midpoint' },
                  { value: 'rk5', label: 'Precision · RK5' },
                ]}
                onChange={v => commitParam('simulation', 'solver', v)}
              />
              <SliderField label="Time step" unit="ms" min={Math.min(0.5, maxStepMs)} max={maxStepMs} step={0.5}
                value={(localSim.time_step ?? sim.time_step) * 1000}
                onChange={v => commitParam('simulation', 'time_step', v / 1000)}/>
              <p className="text-[12px] text-muted">ROA maps and auto-tuning use RK5.</p>
            </section>
            {SIM_GROUPS.map((group) => (
              <section key={group.title} className="space-y-2">
                <div className="text-[12px] font-medium text-muted">{group.title}</div>
                <div className="space-y-1">
                  {group.fields.map((f) => {
                    const rawVal = (localSim[f.key] ?? sim[f.key]) as number
                    const outerR = (localSim.wheel_outer_radius ?? sim.wheel_outer_radius) as number
                    const innerR = localSim.wheel_inner_radius ?? sim.wheel_inner_radius
                    const effMin = f.key === 'wheel_outer_radius' ? Math.max(f.min, innerR + .001) : f.min
                    const effMax =
                      f.key === 'wheel_inner_radius' ? Math.max(f.min, outerR - f.step) : f.max
                    return (
                      <SliderField
                        key={f.key}
                        label={f.label}
                        unit={f.unit}
                        value={rawVal}
                        min={effMin}
                        max={effMax}
                        step={f.step}
                        onChange={(v) => commitParam('simulation', f.key, v)}
                      />
                    )
                  })}
                </div>
              </section>
            ))}
          </div>
        )}

        {tab === 'gains' && ctrl && (
          <div className="space-y-6">
            {CTRL_GROUPS.map((group) => (
              <section key={group.title} className="space-y-2">
                <div className="text-[12px] font-medium text-muted">{group.title}</div>
                <div className="space-y-1">
                  {group.fields.map((f) => {
                    const rawVal = (localCtrl[f.key] ?? ctrl[f.key]) as number
                    return (
                      <SliderField
                        key={f.key}
                        label={f.label}
                        unit={f.unit}
                        value={rawVal}
                        min={f.min}
                        max={f.max}
                        step={f.step}
                        onChange={(v) => commitParam('control', f.key, v)}
                      />
                    )
                  })}
                </div>
              </section>
            ))}
          </div>
        )}

        {tab === 'disturb' && (
          <div className="space-y-6">
            <section className="space-y-3">
              <div className="text-[12px] font-medium text-muted">Inject disturbance</div>

              <div className="grid grid-cols-2 gap-2">
                <div className="space-y-1">
                  <label className="block text-[12px] text-secondary">Channel</label>
                  <SelectMenu
                    ariaLabel="Disturbance channel"
                    value={distChannel}
                    options={[
                      { value: 'torque', label: 'Torque' },
                      { value: 'voltage', label: 'Voltage' },
                    ]}
                    onChange={setDistChannel}
                  />
                </div>
                <div className="space-y-1">
                  <label className="block text-[12px] text-secondary">Waveform</label>
                  <SelectMenu
                    ariaLabel="Disturbance waveform"
                    value={distWaveform}
                    options={[
                      { value: 'constant', label: 'Constant' },
                      { value: 'sinusoidal', label: 'Sinusoidal' },
                      { value: 'pulse', label: 'Pulse' },
                      { value: 'sawtooth', label: 'Sawtooth' },
                      { value: 'gaussian_noise', label: 'Gaussian' },
                    ]}
                    onChange={setDistWaveform}
                  />
                </div>
              </div>

              {distWaveform !== 'gaussian_noise' && (
                <SliderField
                  label="Amplitude"
                  unit={distChannel === 'torque' ? 'N·m' : 'V'}
                  value={distAmp}
                  min={-10}
                  max={10}
                  step={0.1}
                  onChange={setDistAmp}
                />
              )}

              {(distWaveform === 'sinusoidal' ||
                distWaveform === 'pulse' ||
                distWaveform === 'sawtooth') && (
                <SliderField
                  label="Frequency"
                  unit="Hz"
                  value={distFreq}
                  min={0.1}
                  max={10}
                  step={0.1}
                  onChange={setDistFreq}
                />
              )}

              {distWaveform === 'pulse' && (
                <SliderField
                  label="Duty cycle"
                  value={distDuty}
                  min={0.05}
                  max={1}
                  step={0.05}
                  onChange={setDistDuty}
                />
              )}

              {distWaveform === 'gaussian_noise' && (
                <>
                  <SliderField
                    label="Mean"
                    value={distMean}
                    min={-5}
                    max={5}
                    step={0.1}
                    onChange={setDistMean}
                  />
                  <SliderField
                    label="Std dev"
                    value={distStd}
                    min={0}
                    max={5}
                    step={0.05}
                    onChange={setDistStd}
                  />
                </>
              )}

              <div className="flex items-center justify-between gap-2 pt-1">
                <span className="text-[13px] text-secondary">Duration (steps)</span>
                <input
                  type="number"
                  min={0}
                  value={distSteps}
                  onChange={(e) => setDistSteps(Math.max(0, parseInt(e.target.value) || 0))}
                  className="w-20 h-7 px-2 text-right font-mono text-[12px] tabular-nums rounded-[6px] bg-white border border-line text-ink focus:border-brand focus:outline-none"
                />
              </div>

              <button
                onClick={() =>
                  onApplyDisturbance({
                    channel: distChannel,
                    waveform: distWaveform,
                    amplitude: distAmp,
                    frequency: distFreq,
                    duty_cycle: distDuty,
                    mean: distMean,
                    std: distStd,
                    duration_steps: distSteps,
                  })
                }
                className="w-full h-9 rounded-[8px] bg-soft hover:bg-[#e8efef] border border-line shadow-[inset_0_1px_0_rgba(255,255,255,0.06)] text-ink text-[13px] font-medium flex items-center justify-center gap-2 transition-colors duration-150 cursor-pointer"
              >
                <Plus size={16} strokeWidth={1.5} className="text-secondary" />
                <span>Apply disturbance</span>
              </button>
            </section>

            <section className="space-y-2">
              <div className="flex items-center justify-between">
                <span className="text-[12px] font-medium text-muted">Active</span>
                {(status?.active_disturbances?.length ?? 0) > 0 && (
                  <button
                    onClick={() => onClearDisturbance(null)}
                    className="text-[12px] text-negative hover:underline cursor-pointer"
                  >
                    Clear all
                  </button>
                )}
              </div>

              {(!status?.active_disturbances || status.active_disturbances.length === 0) && (
                <div className="text-[13px] text-muted py-6 text-center rounded-[10px] border border-dashed border-line">
                  None active
                </div>
              )}

              <div className="divide-y divide-line rounded-[10px] border border-line bg-white overflow-hidden">
                {status?.active_disturbances?.map((d) => (
                  <div
                    key={d.id}
                    className="flex items-center justify-between px-3 py-2.5 text-[13px]"
                  >
                    <div className="min-w-0">
                      <div className="text-ink font-medium capitalize truncate">
                        {d.channel} · {d.waveform.replace('_', ' ')}
                      </div>
                      <div className="text-[12px] text-muted font-mono tabular-nums">
                        amp {d.amplitude}
                        {d.duration_steps > 0 ? ` · ${d.duration_steps} steps` : ' · continuous'}
                      </div>
                    </div>
                    <button
                      onClick={() => onClearDisturbance(d.id ?? null)}
                      className="p-1.5 text-muted hover:text-negative transition-colors duration-150 cursor-pointer"
                      title="Remove"
                    >
                      <Trash2 size={16} strokeWidth={1.5} />
                    </button>
                  </div>
                ))}
              </div>
            </section>
          </div>
        )}
      </div>
    </aside>
  )
}

export default memo(InspectorSidebar)
