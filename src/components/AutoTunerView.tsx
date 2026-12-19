import { useCallback, useEffect, useRef, useState } from 'react'
import { Check, Play, Square } from 'lucide-react'
import { api } from '../api/tauri'
import type {
  ControlParameters,
  LqrSuggestionResponse,
  ParamsUpdateRequest,
  TuningProgressEvent,
  TuningStepResponseEvent,
  TuningTarget,
} from '../types/simulation'

const TARGETS: Array<{ value: TuningTarget; label: string }> = [
  { value: 'pid', label: 'PID balance' },
  { value: 'lqr', label: 'LQR balance' },
  { value: 'swing_up_pid', label: 'Swing-up + PID' },
  { value: 'swing_up_lqr', label: 'Swing-up + LQR' },
]

const GAIN_LABELS: Record<string, string> = {
  pid_kp: 'Proportional Kp',
  pid_ki: 'Integral Ki',
  pid_kd: 'Derivative Kd',
  lqr_q_theta: 'Angle Q_θ',
  lqr_q_theta_dot: 'Velocity Q_θ̇',
  lqr_q_phi_dot: 'Wheel Q_φ̇',
  lqr_q_current: 'Current Q_i',
  lqr_r: 'Effort R',
  energy_swing_up_gain: 'Energy gain',
  pfl_kp: 'PFL Kp',
  pfl_kd: 'PFL Kd',
  swing_up_max_wheel_speed: 'Max wheel speed',
  upright_angle_threshold: 'Switch angle (rad)',
  upright_velocity_threshold: 'Switch velocity (rad/s)',
}

interface AutoTunerViewProps {
  tuningProgress: TuningProgressEvent | null
  tuningResponse: TuningStepResponseEvent | null
  controlParams: ControlParameters | null
  onStartTuner: (target: TuningTarget) => void
  onStopTuner: () => void
  onUpdateParams: (req: ParamsUpdateRequest) => void
}

export default function AutoTunerView({
  tuningProgress,
  tuningResponse,
  controlParams,
  onStartTuner,
  onStopTuner,
  onUpdateParams,
}: AutoTunerViewProps) {
  const [target, setTarget] = useState<TuningTarget>('pid')
  const [suggestion, setSuggestion] = useState<LqrSuggestionResponse | null>(null)
  const [computing, setComputing] = useState(false)
  const canvasRef = useRef<HTMLCanvasElement | null>(null)

  const isRunning = tuningProgress?.status === 'running'
  const status = tuningProgress?.status ?? 'idle'
  const iteration = tuningProgress?.iteration ?? 0

  const fetchBryson = useCallback(async () => {
    setComputing(true)
    try {
      setSuggestion(await api.getLqrSuggestion())
    } catch {
      setSuggestion(null)
    } finally {
      setComputing(false)
    }
  }, [])

  const applyBryson = useCallback(() => {
    if (!suggestion?.weights || !controlParams) return
    onUpdateParams({
      control: {
        ...controlParams,
        lqr_q_theta: suggestion.weights.lqr_q_theta ?? controlParams.lqr_q_theta,
        lqr_q_theta_dot: suggestion.weights.lqr_q_theta_dot ?? controlParams.lqr_q_theta_dot,
        lqr_q_phi_dot: suggestion.weights.lqr_q_phi_dot ?? controlParams.lqr_q_phi_dot,
        lqr_q_current: suggestion.weights.lqr_q_current ?? controlParams.lqr_q_current,
        lqr_r: suggestion.weights.lqr_r ?? controlParams.lqr_r,
      },
    })
  }, [controlParams, onUpdateParams, suggestion])

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')
    if (!ctx) return

    const dpr = window.devicePixelRatio || 1
    const w = canvas.clientWidth
    const h = canvas.clientHeight
    if (w === 0 || h === 0) return
    canvas.width = Math.round(w * dpr)
    canvas.height = Math.round(h * dpr)
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

    const padL = 52
    const padR = 20
    const padT = 16
    const padB = 28
    const plotW = w - padL - padR
    const plotH = h - padT - padB

    ctx.fillStyle = '#ffffff'
    ctx.fillRect(0, 0, w, h)

    ctx.strokeStyle = 'rgba(53, 74, 109, 0.06)'
    ctx.lineWidth = 1
    for (let i = 0; i <= 4; i++) {
      const y = Math.round(padT + (plotH / 4) * i) + 0.5
      ctx.beginPath()
      ctx.moveTo(padL, y)
      ctx.lineTo(padL + plotW, y)
      ctx.stroke()
    }
    for (let i = 0; i <= 6; i++) {
      const x = Math.round(padL + (plotW / 6) * i) + 0.5
      ctx.beginPath()
      ctx.moveTo(x, padT)
      ctx.lineTo(x, padT + plotH)
      ctx.stroke()
    }

    const timeData = tuningResponse?.time
    const thetaData = tuningResponse?.theta

    if (!timeData || !thetaData || timeData.length < 2) {
      ctx.fillStyle = '#59696b'
      ctx.font = '400 13px "Inter Variable", sans-serif'
      ctx.textAlign = 'center'
      ctx.textBaseline = 'middle'
      ctx.fillText(
        'Start tuning to record the best candidate step response',
        padL + plotW / 2,
        padT + plotH / 2,
      )
      return
    }

    const rad2deg = 180 / Math.PI
    const thetaDeg = thetaData.map((v) => v * rad2deg)
    const tMax = Math.max(...timeData, 1)
    const thMin = Math.min(...thetaDeg, -5)
    const thMax = Math.max(...thetaDeg, 5)
    const thRange = thMax - thMin || 1

    const toX = (t: number) => padL + (t / tMax) * plotW
    const toY = (th: number) => padT + (1 - (th - thMin) / thRange) * plotH

    // ±2° settling band
    const yPlus2 = toY(2)
    const yMinus2 = toY(-2)
    ctx.fillStyle = 'rgba(76, 195, 138, 0.06)'
    ctx.fillRect(padL, yPlus2, plotW, yMinus2 - yPlus2)

    // Zero line
    const yZero = toY(0)
    ctx.strokeStyle = 'rgba(53, 74, 109, 0.22)'
    ctx.setLineDash([4, 4])
    ctx.beginPath()
    ctx.moveTo(padL, yZero)
    ctx.lineTo(padL + plotW, yZero)
    ctx.stroke()
    ctx.setLineDash([])

    // Response curve
    ctx.strokeStyle = '#00746a'
    ctx.lineWidth = 2
    ctx.lineJoin = 'round'
    ctx.beginPath()
    for (let i = 0; i < timeData.length; i++) {
      const x = toX(timeData[i])
      const y = toY(thetaDeg[i])
      if (i === 0) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
    }
    ctx.stroke()

    ctx.fillStyle = '#59696b'
    ctx.font = '400 11px "IBM Plex Mono", monospace'
    ctx.textAlign = 'right'
    ctx.textBaseline = 'middle'
    ctx.fillText(`${thMax.toFixed(1)}°`, padL - 8, padT + 4)
    ctx.fillText('0.0°', padL - 8, yZero)
    ctx.fillText(`${thMin.toFixed(1)}°`, padL - 8, padT + plotH - 4)

    ctx.textBaseline = 'top'
    ctx.textAlign = 'left'
    ctx.fillText('0.0s', padL, padT + plotH + 8)
    ctx.textAlign = 'right'
    ctx.fillText(`${tMax.toFixed(1)}s`, padL + plotW, padT + plotH + 8)
  }, [tuningResponse])

  const gainKeys = Array.from(
    new Set([
      ...Object.keys(tuningProgress?.best_gains ?? {}),
      ...Object.keys(tuningProgress?.current_gains ?? {}),
    ]),
  )

  const statusLabel =
    status === 'running' ? 'Running' : status === 'complete' ? 'Complete' : 'Idle'

  const finalDeg =
    tuningResponse?.theta && tuningResponse.theta.length > 0
      ? ((tuningResponse.theta[tuningResponse.theta.length - 1] * 180) / Math.PI).toFixed(2)
      : null

  return (
    <div className="workspace flex-1 overflow-y-auto p-6">
      <div className="max-w-[1440px] mx-auto space-y-6">
        {/* Header Row */}
        <div className="flex flex-wrap items-center justify-between gap-4">
          <div className="flex items-center gap-4 flex-wrap">
            <h1 className="text-[20px] font-medium text-ink">Auto-tuner</h1>

            <div className="flex items-center p-1 rounded-[10px] bg-white border border-line">
              {TARGETS.map((t) => (
                <button
                  key={t.value}
                  disabled={isRunning}
                  onClick={() => setTarget(t.value)}
                  className={`px-3 py-1 rounded-[7px] text-[13px] font-medium transition-colors duration-150 cursor-pointer disabled:opacity-40 ${
                    target === t.value
                      ? 'bg-soft text-ink shadow-[inset_0_1px_0_rgba(255,255,255,0.1)]'
                      : 'text-muted hover:text-ink'
                  }`}
                >
                  {t.label}
                </button>
              ))}
            </div>
          </div>

          <div className="flex items-center gap-3">
            <span className="text-[13px] font-mono tabular-nums text-secondary">
              {statusLabel} · Iter {iteration}
            </span>

            <button
              onClick={() => onStartTuner(target)}
              disabled={isRunning}
              className="h-9 px-4 rounded-[8px] bg-brand text-white hover:bg-teal-900 active:scale-[0.98] disabled:opacity-35 disabled:cursor-not-allowed text-[13px] font-medium flex items-center gap-2 transition-[background-color,opacity,transform] duration-150 ease-[cubic-bezier(0.22,1,0.36,1)] cursor-pointer"
            >
              <Play size={16} strokeWidth={1.5} />
              <span>Start tuning</span>
            </button>

            <button
              onClick={onStopTuner}
              disabled={!isRunning}
              className="h-9 px-3 rounded-[8px] bg-soft border border-line shadow-[inset_0_1px_0_rgba(255,255,255,0.06)] text-ink hover:bg-[#e8efef] active:scale-[0.98] disabled:opacity-35 disabled:cursor-not-allowed text-[13px] font-medium flex items-center gap-2 transition-[background-color,opacity,transform] duration-150 ease-[cubic-bezier(0.22,1,0.36,1)] cursor-pointer"
            >
              <Square size={16} strokeWidth={1.5} />
              <span>Stop</span>
            </button>
          </div>
        </div>

        {/* Asymmetric 12-Col Workspace */}
        <div className="grid lg:grid-cols-12 gap-6 items-start">
          {/* Left 5 Columns: Bryson Designer + Comparison Table */}
          <div className="lg:col-span-5 space-y-6">
            {(target === 'lqr' || target === 'swing_up_lqr') && (
              <div className="rounded-[12px] border border-line bg-white p-5 space-y-4">
                <div className="flex items-center justify-between gap-2">
                  <div>
                    <div className="text-[14px] font-medium text-ink">
                      Bryson&apos;s rule LQR designer
                    </div>
                    <div className="text-[12px] text-muted mt-0.5">
                      Normalized weights from plant holding &amp; speed limits
                    </div>
                  </div>
                  <div className="flex items-center gap-2">
                    <button
                      onClick={fetchBryson}
                      disabled={computing}
                      className="h-8 px-3 rounded-[8px] bg-soft hover:bg-[#e8efef] border border-line text-[13px] font-medium text-ink transition-colors duration-150 cursor-pointer"
                    >
                      {computing ? 'Solving…' : 'Compute'}
                    </button>
                    <button
                      onClick={applyBryson}
                      disabled={!suggestion?.weights || isRunning}
                      className="h-8 px-3 rounded-[8px] bg-brand text-white hover:bg-teal-900 disabled:opacity-35 disabled:cursor-not-allowed text-[13px] font-medium flex items-center gap-1.5 transition-colors duration-150 cursor-pointer"
                    >
                      <Check size={16} strokeWidth={1.5} />
                      <span>Apply</span>
                    </button>
                  </div>
                </div>

                {suggestion?.weights && (
                  <div className="grid grid-cols-5 gap-2 pt-2 border-t border-line">
                    {['lqr_q_theta', 'lqr_q_theta_dot', 'lqr_q_phi_dot', 'lqr_q_current', 'lqr_r'].map(
                      (k) => (
                        <div key={k} className="space-y-0.5">
                          <div className="text-[11px] text-muted truncate">
                            {GAIN_LABELS[k] ?? k}
                          </div>
                          <div className="text-[13px] font-mono tabular-nums text-ink">
                            {suggestion.weights[k]?.toFixed(2)}
                          </div>
                        </div>
                      ),
                    )}
                  </div>
                )}

                {suggestion?.gain && suggestion?.poles && (
                  <div className="pt-2 border-t border-line space-y-1 text-[12px] font-mono tabular-nums text-secondary">
                    <div>K = [{suggestion.gain.map((g) => g.toFixed(2)).join(', ')}]</div>
                    <div className="text-muted">
                      Poles:{' '}
                      {suggestion.poles.real
                        .map((re, i) => {
                          const im = suggestion.poles!.imag[i]
                          return Math.abs(im) > 1e-6
                            ? `${re.toFixed(2)}${im >= 0 ? '+' : ''}${im.toFixed(2)}j`
                            : re.toFixed(2)
                        })
                        .join(', ')}
                    </div>
                  </div>
                )}

                {suggestion?.error && (
                  <div className="text-[12px] text-negative">
                    CARE solver error: {suggestion.error}
                  </div>
                )}
              </div>
            )}

            {/* Candidate Comparison Table */}
            <div className="rounded-[12px] border border-line bg-white overflow-hidden">
              <div className="px-4 h-11 border-b border-line flex items-center justify-between">
                <span className="text-[13px] font-medium text-ink">
                  Candidate comparison
                </span>
                <span className="text-[12px] text-muted">ITAE + effort</span>
              </div>

              <table className="w-full text-left border-collapse">
                <thead>
                  <tr className="border-b border-line text-[12px] text-muted">
                    <th className="py-2.5 px-4 font-medium">Parameter</th>
                    <th className="py-2.5 px-4 font-medium text-right">Best</th>
                    <th className="py-2.5 px-4 font-medium text-right">Current</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-line text-[13px]">
                  <tr className="bg-soft">
                    <td className="py-2.5 px-4 text-ink font-medium">Cost</td>
                    <td className="py-2.5 px-4 text-right font-mono tabular-nums text-brand">
                      {tuningProgress?.best_cost !== undefined
                        ? tuningProgress.best_cost.toFixed(4)
                        : '—'}
                    </td>
                    <td className="py-2.5 px-4 text-right font-mono tabular-nums text-secondary">
                      {tuningProgress?.current_cost !== undefined
                        ? tuningProgress.current_cost.toFixed(4)
                        : '—'}
                    </td>
                  </tr>

                  {gainKeys.length === 0 ? (
                    <tr>
                      <td colSpan={3} className="py-8 text-center text-[13px] text-muted">
                        No tuning run active
                      </td>
                    </tr>
                  ) : (
                    gainKeys.map((k) => (
                      <tr key={k} className="hover:bg-soft transition-colors duration-150">
                        <td className="py-2 px-4 text-secondary">{GAIN_LABELS[k] ?? k}</td>
                        <td className="py-2 px-4 text-right font-mono tabular-nums text-ink">
                          {tuningProgress?.best_gains[k] !== undefined
                            ? tuningProgress.best_gains[k].toFixed(4)
                            : '—'}
                        </td>
                        <td className="py-2 px-4 text-right font-mono tabular-nums text-muted">
                          {tuningProgress?.current_gains[k] !== undefined
                            ? tuningProgress.current_gains[k].toFixed(4)
                            : '—'}
                        </td>
                      </tr>
                    ))
                  )}
                </tbody>
              </table>
            </div>
          </div>

          {/* Right 7 Columns: Primary Step Response Chart */}
          <div className="lg:col-span-7 rounded-[16px] border border-line bg-white overflow-hidden">
            <div className="h-11 px-4 border-b border-line flex items-center justify-between">
              <span className="text-[13px] font-medium text-ink">
                Best step response · θ(t)
              </span>
              <div className="flex items-center gap-3 text-[12px] text-muted font-mono tabular-nums">
                <span>±2° settling band</span>
                {finalDeg !== null && <span>Final {finalDeg}°</span>}
              </div>
            </div>
            <div className="h-[360px]">
              <canvas ref={canvasRef} className="w-full h-full block" />
            </div>
          </div>
        </div>
      </div>
    </div>
  )
}
