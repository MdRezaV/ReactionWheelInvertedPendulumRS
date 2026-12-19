import { CheckCircle2, Circle, Compass, Play, RotateCcw, Square } from 'lucide-react'
import type { ControlParameters, HilStatus } from '../types/simulation'

interface HilCalibrationWizardProps {
  hilStatus: HilStatus
  busy: boolean
  control: ControlParameters | undefined
  onCalibrateOffset: (targetDeg: number) => Promise<void>
  onResetOffset: () => Promise<void>
  onSetInversions: (invertSensor: boolean, invertMotor: boolean) => Promise<void>
  onSetAutoDriftAdjust: (enabled: boolean) => Promise<void>
  onSetAutoZeroDown: (enabled: boolean) => Promise<void>
  onStartAutoCalibrate: () => Promise<void>
  onCancelAutoCalibrate: () => Promise<void>
  onApplyVelocityCalibration: (useDown: boolean, useUp: boolean) => Promise<void>
  onFit360Calibration: () => Promise<void>
  onClearNonlinearCalibration: () => Promise<void>
  onResetVelocityEstimator: () => Promise<void>
}

export default function HilCalibrationWizard({
  hilStatus,
  busy,
  control,
  onCalibrateOffset,
  onResetOffset,
  onSetInversions,
  onSetAutoDriftAdjust,
  onSetAutoZeroDown,
  onStartAutoCalibrate,
  onCancelAutoCalibrate,
  onApplyVelocityCalibration,
  onFit360Calibration,
  onClearNonlinearCalibration,
  onResetVelocityEstimator,
}: HilCalibrationWizardProps) {
  const canCalibrate = hilStatus.connected && !hilStatus.motor_enabled && !hilStatus.auto_cal_active
  const restBlocked =
    control?.hardware_lqr.mode === 'fast' ||
    hilStatus.motor_enabled ||
    hilStatus.raw_up_deg != null ||
    hilStatus.raw_down_deg != null ||
    hilStatus.nonlinear_cal_active

  const downDone = hilStatus.raw_down_deg != null || hilStatus.vel_est_down_deg != null
  const upReady = hilStatus.vel_est_up_deg != null
  const mapDone = hilStatus.nonlinear_cal_active && hilStatus.nonlinear_rms_deg_s2 != null

  const magnetAdvice = !hilStatus.connected
    ? null
    : !hilStatus.magnet_detected
      ? {
          cls: 'text-negative bg-negative/10 border-negative/30',
          msg: 'No magnet detected (MD=0). Verify AS5600 wiring and center a diametric magnet ~1–2 mm over the IC.',
        }
      : hilStatus.magnet_too_strong
        ? {
            cls: 'text-negative bg-negative/10 border-negative/30',
            msg: `Magnet too close (MH=1, AGC=${hilStatus.agc}). Add a ~0.5–1 mm non-magnetic spacer.`,
          }
        : hilStatus.magnet_too_weak
          ? {
              cls: 'text-brand bg-brand/10 border-brand/30',
              msg: `Magnet weak at this angle (ML=1, AGC=${hilStatus.agc}). Move magnet ~0.5–1 mm closer if readings jump.`,
            }
          : hilStatus.agc > 170 || hilStatus.agc < 30
            ? {
                cls: 'text-brand bg-brand/10 border-brand/30',
                msg: `AGC=${hilStatus.agc} near limit (MAG=${hilStatus.magnitude}). Aim for AGC 40–160 for lowest noise.`,
              }
            : {
                cls: 'text-positive bg-positive/10 border-positive/25',
                msg: `Magnet spacing good (AGC=${hilStatus.agc}, MAG=${hilStatus.magnitude}).`,
              }

  const dropGuidance = !hilStatus.connected
    ? 'Connect the Pico to calibrate.'
    : hilStatus.motor_enabled
      ? 'Disarm the motor first.'
      : hilStatus.vel_est_down_deg == null
        ? 'Run Step 1 (or swing the arm freely at the bottom) so 180° down is known first.'
        : hilStatus.vel_est_up_neg_samples === 0 && hilStatus.vel_est_up_pos_samples === 0
          ? 'Lift ~5–15° past upright on one side and release gently without pushing. Wait 1 s, then repeat on the opposite side.'
          : hilStatus.vel_est_up_neg_samples === 0
            ? 'Right side captured. Now lift ~5–15° to the LEFT past upright and release gently.'
            : hilStatus.vel_est_up_pos_samples === 0
              ? 'Left side captured. Now lift ~5–15° to the RIGHT past upright and release gently.'
              : upReady
                ? 'Both sides captured! Click "Use Both (0° + 180°)" to lock exact upright & down anchors.'
                : 'Keep drops smooth (release ~10° past top without pushing) so both sides agree.'

  return (
    <div className="space-y-2.5">
      {/* Magnet alignment advisor */}
      {magnetAdvice && (
        <div className={`p-2 rounded-[6px] border text-[11px] leading-snug ${magnetAdvice.cls}`}>
          {magnetAdvice.msg}
        </div>
      )}

      {/* Automatic 180° toggle */}
      <div className="p-2.5 rounded-[8px] bg-soft border border-line space-y-1">
        <label className="flex items-center justify-between gap-2 text-[11px] text-ink cursor-pointer">
          <span className="font-medium">Auto-zero 180° on hang &amp; free swing</span>
          <input
            type="checkbox"
            checked={hilStatus.auto_zero_down}
            onChange={(e) => onSetAutoZeroDown(e.target.checked)}
            className="accent-positive"
          />
        </label>
        <p className="text-[10px] text-muted leading-snug">
          Automatically sets 180° when hanging on connect (after magnet change/reset) and refines it from free swings.
        </p>
      </div>

      {/* Guided 3-step Calibration Panel */}
      <div className="p-2.5 rounded-[8px] bg-soft border border-line space-y-3">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-medium text-ink flex items-center gap-1.5">
            <Compass size={13} className="text-brand" />
            <span>Guided Calibration</span>
          </span>
          <div className="flex items-center gap-2">
            <button
              onClick={() => onResetVelocityEstimator()}
              disabled={!hilStatus.connected || hilStatus.auto_cal_active}
              className="text-[10px] text-muted hover:text-ink cursor-pointer disabled:opacity-40"
              title="Clear recorded swing & drop samples"
            >
              Clear swing
            </button>
            <button
              onClick={() => onResetOffset()}
              disabled={!hilStatus.connected || hilStatus.auto_cal_active}
              className="text-[10px] text-muted hover:text-ink flex items-center gap-0.5 cursor-pointer disabled:opacity-40"
              title="Reset calibration offset & map"
            >
              <RotateCcw size={10} />
              <span>Reset</span>
            </button>
          </div>
        </div>

        {/* Step 1: Automatic Down + Motor + Deadzone */}
        <div className="space-y-1.5 pt-2 border-t border-line">
          <div className="flex items-center justify-between text-[11px]">
            <span className="font-medium text-ink flex items-center gap-1.5">
              {downDone ? (
                <CheckCircle2 size={12} className="text-positive" />
              ) : (
                <Circle size={12} className="text-muted" />
              )}
              <span>1. Auto 180° + Deadzone + Motor</span>
            </span>
            <span className="font-mono text-[10px] text-secondary">
              {hilStatus.vel_est_down_deg != null
                ? `${hilStatus.vel_est_down_deg.toFixed(2)}° (${hilStatus.vel_est_down_samples} cyc)`
                : hilStatus.raw_down_deg != null
                  ? `${hilStatus.raw_down_deg.toFixed(2)}°`
                  : '—'}
            </span>
          </div>
          <p className="text-[10px] text-secondary leading-snug">
            Let the arm hang down freely and run Auto-Calibrate to measure motor breakaway deadzone, verify motor direction, and lock velocity 180°.
          </p>

          {hilStatus.auto_cal_stage && (
            <div className="px-2 py-1 rounded bg-brand/10 border border-brand/30 text-[10px] text-brand font-mono leading-snug">
              {hilStatus.auto_cal_stage}
            </div>
          )}

          <div className="flex gap-1.5">
            {!hilStatus.auto_cal_active ? (
              <button
                onClick={() => onStartAutoCalibrate()}
                disabled={!canCalibrate}
                className="flex-1 h-7 px-2 rounded-[6px] bg-brand/15 text-brand border border-brand/35 hover:bg-brand/25 text-[11px] font-medium flex items-center justify-center gap-1 cursor-pointer disabled:opacity-40"
              >
                <Play size={11} />
                <span>Run Auto-Calibrate</span>
              </button>
            ) : (
              <button
                onClick={() => onCancelAutoCalibrate()}
                className="flex-1 h-7 px-2 rounded-[6px] bg-negative/20 text-negative border border-negative/40 hover:bg-negative/30 text-[11px] font-medium flex items-center justify-center gap-1 cursor-pointer"
              >
                <Square size={11} />
                <span>Stop Auto-Cal</span>
              </button>
            )}
            <button
              onClick={() => onCalibrateOffset(180)}
              disabled={!canCalibrate}
              className="h-7 px-2 rounded-[6px] bg-soft hover:bg-soft text-ink text-[10px] cursor-pointer disabled:opacity-40"
              title="Set current resting raw angle as 180° down"
            >
              Set 180°
            </button>
          </div>
        </div>

        {/* Step 2: 0° Upright Velocity Drop Guide */}
        <div className="space-y-1.5 pt-2 border-t border-line">
          <div className="flex items-center justify-between text-[11px]">
            <span className="font-medium text-ink flex items-center gap-1.5">
              {hilStatus.raw_up_deg != null || upReady ? (
                <CheckCircle2 size={12} className="text-positive" />
              ) : (
                <Circle size={12} className="text-muted" />
              )}
              <span>2. Upright 0° Drops</span>
            </span>
            <span className="font-mono text-[10px] tabular-nums text-secondary">
              <span className={hilStatus.vel_est_up_neg_samples > 0 ? 'text-positive' : ''}>
                L:{hilStatus.vel_est_up_neg_samples}
              </span>
              {' · '}
              <span className={hilStatus.vel_est_up_pos_samples > 0 ? 'text-positive' : ''}>
                R:{hilStatus.vel_est_up_pos_samples}
              </span>
              {hilStatus.vel_est_up_deg != null && ` · ${hilStatus.vel_est_up_deg.toFixed(1)}°`}
            </span>
          </div>
          <p className="text-[10px] text-secondary leading-snug">{dropGuidance}</p>
          <div className="flex gap-1.5">
            <button
              onClick={() => onApplyVelocityCalibration(true, true)}
              disabled={
                !canCalibrate ||
                hilStatus.vel_est_down_deg == null ||
                hilStatus.vel_est_up_deg == null
              }
              className="flex-1 h-7 px-2 rounded-[6px] bg-positive/15 text-positive border border-positive/30 hover:bg-positive/25 text-[11px] font-medium cursor-pointer disabled:opacity-40"
              title="Apply both velocity-estimated 0° and 180° (compensates magnet eccentricity)"
            >
              Use Both (0°+180°)
            </button>
            <button
              onClick={() => onApplyVelocityCalibration(false, true)}
              disabled={!canCalibrate || hilStatus.vel_est_up_deg == null}
              className="h-7 px-2 rounded-[6px] bg-soft hover:bg-soft text-ink text-[10px] cursor-pointer disabled:opacity-40"
            >
              Use 0°
            </button>
            <button
              onClick={() => onCalibrateOffset(0)}
              disabled={!canCalibrate}
              className="h-7 px-2 rounded-[6px] bg-soft hover:bg-soft text-muted hover:text-ink text-[10px] cursor-pointer disabled:opacity-40"
              title="Hold upright at 0° and set manually"
            >
              Set 0°
            </button>
          </div>
        </div>

        {/* Step 3: 360° Nonlinear Magnet Map */}
        <div className="space-y-1.5 pt-2 border-t border-line">
          <div className="flex items-center justify-between text-[11px]">
            <span className="font-medium text-ink flex items-center gap-1.5">
              {mapDone ? (
                <CheckCircle2 size={12} className="text-positive" />
              ) : (
                <Circle size={12} className="text-muted" />
              )}
              <span>3. 360° Magnet Map</span>
            </span>
            <span className="font-mono text-[10px] text-secondary tabular-nums">
              {hilStatus.fit_360_coverage_pct.toFixed(0)}%
            </span>
          </div>
          {/* 12-sector coverage strip */}
          <div className="grid grid-cols-12 gap-1" title="12 sectors (30° each) around 360°">
            {Array.from({ length: 12 }, (_, idx) => {
              const hit = (hilStatus.fit_360_bin_mask & (1 << idx)) !== 0
              return (
                <div
                  key={idx}
                  className={`h-1.5 rounded-sm ${hit ? 'bg-positive' : 'bg-soft'}`}
                />
              )
            })}
          </div>
          <p className="text-[10px] text-secondary leading-snug">
            Motor disarmed: spin the pendulum 1–2 full turns by hand so every sector lights green, then fit the harmonic distortion map.
          </p>
          <div className="flex gap-1.5">
            <button
              onClick={() => onFit360Calibration()}
              disabled={!canCalibrate || !hilStatus.fit_360_ready || busy}
              className="flex-1 h-7 px-2 rounded-[6px] bg-brand/15 text-brand border border-brand/35 hover:bg-brand/25 text-[11px] font-medium cursor-pointer disabled:opacity-40"
            >
              Fit 360° Map
            </button>
            {hilStatus.nonlinear_cal_active && (
              <button
                onClick={() => onClearNonlinearCalibration()}
                disabled={busy || hilStatus.auto_cal_active}
                className="h-7 px-2 rounded-[6px] bg-soft hover:bg-soft text-muted hover:text-ink text-[10px] cursor-pointer"
              >
                Clear map
              </button>
            )}
          </div>
          {hilStatus.nonlinear_cal_active && (
            <p className="text-[10px] text-positive leading-snug font-mono">
              {hilStatus.nonlinear_rms_deg_s2 == null ? '2-pt map' : '360° map'} (±
              {hilStatus.nonlinear_peak_deg.toFixed(2)}°
              {hilStatus.raw_up_deg != null && hilStatus.raw_down_deg != null
                ? ` · 0°@${hilStatus.raw_up_deg.toFixed(1)}°, 180°@${hilStatus.raw_down_deg.toFixed(1)}°`
                : ''}
              )
            </p>
          )}
        </div>
      </div>

      {/* Offset summary + direction / rest options */}
      <div className="text-[11px] font-mono text-muted flex justify-between">
        <span>Active offset / deadzone:</span>
        <span>
          {((hilStatus.offset_rad * 180) / Math.PI).toFixed(2)}° ·{' '}
          {hilStatus.deadzone_voltage.toFixed(2)} V
        </span>
      </div>

      <div className="space-y-1.5 pt-1 text-[12px] text-[#303e40]">
        <label className="flex items-center gap-2 cursor-pointer">
          <input
            type="checkbox"
            checked={hilStatus.invert_sensor}
            onChange={(e) => onSetInversions(e.target.checked, hilStatus.invert_motor)}
            className="accent-brand"
          />
          <span>Invert sensor direction</span>
        </label>
        <label className="flex items-center gap-2 cursor-pointer">
          <input
            type="checkbox"
            checked={hilStatus.invert_motor}
            onChange={(e) => onSetInversions(hilStatus.invert_sensor, e.target.checked)}
            className="accent-brand"
          />
          <span>Invert motor direction</span>
        </label>
        <label
          className="flex items-center gap-2 cursor-pointer"
          title="Only available while disarmed, without gravity tracking or calibrated reference points."
        >
          <input
            type="checkbox"
            disabled={restBlocked && !hilStatus.auto_drift_adjust}
            checked={hilStatus.auto_drift_adjust}
            onChange={(e) => onSetAutoDriftAdjust(e.target.checked)}
            className="accent-brand"
          />
          <span>Auto-adjust drift at rest{restBlocked ? ' (inactive)' : ''}</span>
        </label>
      </div>
    </div>
  )
}
