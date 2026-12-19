import { DEFAULT_HARDWARE_LQR } from '../utils/hardwareLqr'
import { useState } from 'react'
import type { ControlMode, HardwareLqr, HilStatus, TelemetrySample } from '../types/simulation'
import { signedAngleDegrees } from '../utils/angles'
import SelectMenu from './SelectMenu'

const fields = [
  ['top_deg', 'Top zone', '°', 1, 10],
  ['filter_ms', 'Velocity filter', 'ms', 1, 30],
  ['lag_compensation', 'Filter lag compensation', '0–1', 0, 1],
  ['friction_deg', 'Fall friction', '° equivalent', 0, 8],
  ['window_ms', 'Gravity window', 'ms', 60, 250],
  ['gain', 'Correction gain', '1/s', 1, 40],
  ['limit', 'Correction limit', '°/s', 1, 90],
  ['band_deg', 'Bias deadband', '°', 0, 1],
  ['motor', 'Motor scale', '×', 0.4, 2],
  ['gravity', 'Gravity scale', '×', 0.5, 1.5],
  ['wheel', 'Wheel feedback', '×', 0, 1],
] as const

type Props = {
  settings: HardwareLqr
  status: HilStatus
  mode: ControlMode
  latest: TelemetrySample | null
  apply: (next: HardwareLqr) => void
}

const button = 'rounded px-3 py-1.5 bg-brand text-white font-medium disabled:opacity-40 cursor-pointer'
const panel = 'space-y-2.5 border-t border-line pt-3 text-xs text-secondary hil-lqr-panel'
const summary = 'cursor-pointer text-ink font-medium'
const deg = (v: number) => signedAngleDegrees(v * 180 / Math.PI).toFixed(2) + '°'

export default function HardwareLqrPanel({ settings, status, mode, latest, apply }: Props) {
  const [draft, setDraft] = useState(settings)
  const lqr = mode === 'lqr' || mode === 'swing_up_lqr'
  const fit = status.identification
  const live = status.connected && status.motor_enabled && latest?.mode === mode
  const dirty = lqr && Object.keys(settings).some((key) =>
    draft[key as keyof HardwareLqr] !== settings[key as keyof HardwareLqr])
  const fitted = settings.motor === fit.motor && settings.gravity === fit.gravity

  return (
    <>
      {lqr && (
        <section className={panel}>
          <div className="flex justify-between">
            <strong className="text-ink">Upright estimate</strong>
            <span>{settings.mode === 'fast' ? 'Fast gravity' : settings.mode === 'classic' ? 'Classic' : 'Tracking off'}</span>
          </div>
          {live && latest.theta_hat != null && latest.theta_dot_hat != null ? (
            <dl className="grid grid-cols-2 gap-y-1 tabular-nums [&_dd]:text-right [&_dd]:text-ink">
              <dt>Control angle</dt><dd>{deg(latest.theta_hat)}</dd>
              <dt>Zero correction</dt><dd>{deg(latest.theta - latest.theta_hat)}</dd>
              <dt>Control rate</dt><dd>{latest.theta_dot_hat.toFixed(3)} rad/s</dd>
              <dt>Motor reaction</dt><dd>{status.reaction_torque?.toFixed(4) ?? '—'} N·m</dd>
              {settings.mode === 'fast' && <>
                <dt>Residual torque</dt><dd>{status.residual_torque == null ? 'Waiting' : status.residual_torque.toFixed(4) + ' N·m'}</dd>
                <dt>Zero crossings</dt><dd>{status.crossings}</dd>
              </>}
            </dl>
          ) : <p>The sensor panel shows the disarmed gravity estimate. Arm only when ready for feedback control.</p>}
          <details>
            <summary className={summary}>LQR filters and zero tracking</summary>
            <form className="space-y-2.5 mt-3" onSubmit={(event) => {
              event.preventDefault()
              apply(draft)
            }}>
              <SelectMenu
                ariaLabel="Zero tracking"
                value={draft.mode}
                options={[
                  { value: 'fast', label: 'Fast gravity estimate' },
                  { value: 'classic', label: 'Classic · near rest' },
                  { value: 'off', label: 'Zero tracking off' },
                ]}
                onChange={(value) => setDraft({ ...draft, mode: value as HardwareLqr['mode'] })}
              />
              {([['filter', 'Filter encoder velocity'], ['jumps', 'Reject encoder steps']] as const).map(([key, label]) => (
                <label key={key} className="flex justify-between">{label}
                  <input type="checkbox" className="accent-brand" checked={draft[key]}
                    onChange={(e) => setDraft({ ...draft, [key]: e.target.checked })} />
                </label>
              ))}
              <p className="leading-relaxed">
                {draft.mode === 'fast' ? 'Fall friction is the tilt that offsets sliding friction. Shorter windows respond sooner but amplify noise. Gain and rate limits apply while powered.'
                  : draft.mode === 'classic' ? 'Learns the offset during gentle motion after a 160 ms settling period.'
                  : 'Step rejection can still correct sudden jumps. Disable both switches for raw encoder feedback.'}
              </p>
              {fields.map(([key, label, unit, min, max]) => {
                if (key === 'lag_compensation' && (draft.mode !== 'fast' || !draft.filter)) return null
                if (key === 'filter_ms' && !draft.filter) return null
                if (draft.mode !== 'fast' && ['friction_deg', 'window_ms', 'gain', 'limit', 'band_deg'].includes(key)) return null
                return (
                  <label key={key} className="flex items-center justify-between gap-1">
                    <span>{label} ({unit})</span>
                    <input type="number" required min={min} max={max} step="any"
                      value={Number.isNaN(draft[key]) ? '' : draft[key]}
                      onChange={(e) => setDraft({ ...draft, [key]: e.target.valueAsNumber })}
                      className="w-24 h-7 px-1 text-right font-mono rounded bg-white border border-line text-ink" />
                  </label>
                )
              })}
              <div className="flex justify-between">
                <button type="button" className="cursor-pointer" onClick={() =>
                  setDraft({ ...DEFAULT_HARDWARE_LQR, identify: settings.identify })}>Defaults</button>
                <button type="button" className="cursor-pointer" onClick={() => setDraft(settings)}>Discard</button>
                <button className={button} disabled={!dirty || Object.values(draft).some(Number.isNaN)}>Apply settings</button>
              </div>
            </form>
          </details>
        </section>
      )}
      <details className={panel}>
        <summary className={summary}>Automatic system identification</summary>
        <label className="flex justify-between">Learn from normal motion
          <input type="checkbox" disabled={dirty} checked={settings.identify} className="accent-brand"
            onChange={(e) => apply({ ...settings, identify: e.target.checked })} />
        </label>
        <p className="leading-relaxed">Uses measured motion and applied voltage. No test pulses. Turning collection off clears the recording.</p>
        {settings.identify && status.connected && (
          <>
            <div className="flex justify-between tabular-nums">
              <span>{fit.windows} motion windows</span>
              <span>{fit.ready ? 'Fit ready' : 'Collecting'}</span>
            </div>
            {fit.ready ? (
              <div className="space-y-2">
                <p>Motor ×{fit.motor.toFixed(3)} · Gravity ×{fit.gravity.toFixed(3)}</p>
                <p>Validation fit {(fit.score * 100).toFixed(1)}%</p>
                <button className={button} disabled={status.motor_enabled || fitted || dirty}
                  onClick={() => apply({ ...settings, gravity: fit.gravity, motor: fit.motor })}>
                  {fitted ? 'Model applied' : 'Apply to LQR observer'}
                </button>
                {status.motor_enabled && <p>Disarm to apply the fitted scales.</p>}
                {dirty && <p>Apply or discard pending filter changes first.</p>}
              </div>
            ) : <p>Needs at least 24 windows with varied motor input and pendulum motion. Stillness or a poor fit blocks application.</p>}
          </>
        )}
        <p>Active LQR model · Motor ×{settings.motor.toFixed(3)} · Gravity ×{settings.gravity.toFixed(3)}</p>
      </details>
    </>
  )
}
