import { useCallback, useEffect, useRef, useState } from 'react'
import { Play, RefreshCw } from 'lucide-react'
import { api } from '../api/tauri'
import SelectMenu from './SelectMenu'
import type {
  ControlMode,
  LinearAnalysisResponse,
  RoaCell,
  RoaResponse,
} from '../types/simulation'

const ROA_MODES: Array<{ value: ControlMode; label: string }> = [
  { value: 'lqr', label: 'LQR balance' },
  { value: 'deadband', label: 'Deadband balance' },
  { value: 'lqi', label: 'LQI integral' },
  { value: 'mpc', label: 'MPC constrained' },
  { value: 'pid', label: 'PID balance' },
  { value: 'sliding_mode', label: 'Sliding mode' },
  { value: 'swing_up_lqr', label: 'Swing-up + LQR' },
]

const GRID_SIZES: Array<{ value: string; label: string }> = [
  { value: '17x15', label: '17 × 15 (255 runs)' },
  { value: '25x21', label: '25 × 21 (525 runs)' },
]

export default function AnalysisView() {
  const [analysis, setAnalysis] = useState<LinearAnalysisResponse | null>(null)
  const [loadingLin, setLoadingLin] = useState(false)

  const [roaMode, setRoaMode] = useState<ControlMode>('lqr')
  const [gridKey, setGridKey] = useState('17x15')
  const [roa, setRoa] = useState<RoaResponse | null>(null)
  const [sweeping, setSweeping] = useState(false)
  useEffect(() => { setRoa(null) }, [roaMode, gridKey])
  const [hoverCell, setHoverCell] = useState<RoaCell | null>(null)

  const poleCanvasRef = useRef<HTMLCanvasElement | null>(null)
  const bodeCanvasRef = useRef<HTMLCanvasElement | null>(null)
  const roaCanvasRef = useRef<HTMLCanvasElement | null>(null)

  const refreshLinear = useCallback(async () => {
    setLoadingLin(true)
    try {
      setAnalysis(await api.getLinearAnalysis())
    } catch {
      setAnalysis(null)
    } finally {
      setLoadingLin(false)
    }
  }, [])

  useEffect(() => {
    refreshLinear()
  }, [refreshLinear])

  const runRoa = useCallback(async () => {
    setSweeping(true)
    const [nt, ntd] = gridKey.split('x').map((n) => parseInt(n, 10))
    const isSwing = roaMode === 'swing_up_lqr'
    try {
      const res = await api.computeRoaMap({
        mode: roaMode,
        theta_max_deg: isSwing ? 175 : 45,
        theta_dot_max: 6.0,
        n_theta: nt,
        n_theta_dot: ntd,
      })
      setRoa(res)
    } finally {
      setSweeping(false)
    }
  }, [gridKey, roaMode])

  // Draw s-plane pole map
  useEffect(() => {
    const canvas = poleCanvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')
    if (!ctx) return

    const dpr = window.devicePixelRatio || 1
    const w = canvas.clientWidth
    const h = canvas.clientHeight
    if (w <= 0 || h <= 0) return
    canvas.width = Math.round(w * dpr)
    canvas.height = Math.round(h * dpr)
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

    const pad = { l: 42, r: 16, t: 16, b: 26 }
    const pw = w - pad.l - pad.r
    const ph = h - pad.t - pad.b

    ctx.fillStyle = '#ffffff'
    ctx.fillRect(0, 0, w, h)

    const allRe = [
      ...(analysis?.open_loop_poles.real ?? [-5, 5]),
      ...(analysis?.closed_loop_poles.real ?? [-20]),
      0,
    ]
    const allIm = [
      ...(analysis?.open_loop_poles.imag ?? [0]),
      ...(analysis?.closed_loop_poles.imag ?? [0]),
      5,
      -5,
    ]
    const minRe = Math.min(...allRe, -25) * 1.15
    const maxRe = Math.max(...allRe, 10) * 1.25
    const maxIm = Math.max(...allIm.map(Math.abs), 10) * 1.2

    const toX = (re: number) => pad.l + ((re - minRe) / (maxRe - minRe)) * pw
    const toY = (im: number) => pad.t + (1 - (im + maxIm) / (2 * maxIm)) * ph

    // LHP stable shading
    const x0 = toX(0)
    ctx.fillStyle = 'rgba(76, 195, 138, 0.04)'
    ctx.fillRect(pad.l, pad.t, Math.max(0, x0 - pad.l), ph)

    // Axes
    ctx.strokeStyle = 'rgba(53, 74, 109, 0.16)'
    ctx.lineWidth = 1
    ctx.beginPath()
    ctx.moveTo(x0, pad.t)
    ctx.lineTo(x0, pad.t + ph)
    ctx.moveTo(pad.l, toY(0))
    ctx.lineTo(pad.l + pw, toY(0))
    ctx.stroke()

    // Open-loop poles (x)
    if (analysis) {
      ctx.strokeStyle = '#59696b'
      ctx.lineWidth = 1.5
      analysis.open_loop_poles.real.forEach((re, i) => {
        const im = analysis.open_loop_poles.imag[i]
        const px = toX(re)
        const py = toY(im)
        ctx.beginPath()
        ctx.moveTo(px - 4, py - 4)
        ctx.lineTo(px + 4, py + 4)
        ctx.moveTo(px + 4, py - 4)
        ctx.lineTo(px - 4, py + 4)
        ctx.stroke()
      })

      // Closed-loop poles (dot)
      analysis.closed_loop_poles.real.forEach((re, i) => {
        const im = analysis.closed_loop_poles.imag[i]
        const px = toX(re)
        const py = toY(im)
        ctx.fillStyle = re < 0 ? '#00746a' : '#ce3344'
        ctx.beginPath()
        ctx.arc(px, py, 4.5, 0, Math.PI * 2)
        ctx.fill()
      })
    }

    ctx.fillStyle = '#59696b'
    ctx.font = '400 10px "IBM Plex Mono", monospace'
    ctx.textAlign = 'right'
    ctx.fillText(`+${maxIm.toFixed(0)}j`, pad.l - 6, pad.t + 8)
    ctx.fillText(`-${maxIm.toFixed(0)}j`, pad.l - 6, pad.t + ph)
    ctx.textAlign = 'center'
    ctx.fillText('Re(s) = 0', Math.min(x0, w - 35), pad.t + ph + 14)
    ctx.textAlign = 'left'
    ctx.fillText(minRe.toFixed(0), pad.l, pad.t + ph + 14)
  }, [analysis])

  // Draw Bode plot
  useEffect(() => {
    const canvas = bodeCanvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')
    if (!ctx) return

    const dpr = window.devicePixelRatio || 1
    const w = canvas.clientWidth
    const h = canvas.clientHeight
    if (w <= 0 || h <= 0) return
    canvas.width = Math.round(w * dpr)
    canvas.height = Math.round(h * dpr)
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

    ctx.fillStyle = '#ffffff'
    ctx.fillRect(0, 0, w, h)

    const pts = analysis?.bode ?? []
    if (pts.length < 2) {
      ctx.fillStyle = '#59696b'
      ctx.font = '400 12px "Inter Variable", sans-serif'
      ctx.textAlign = 'center'
      ctx.fillText('Compute linear analysis in Tauri to view Bode response', w / 2, h / 2)
      return
    }

    const padL = 48
    const padR = 16
    const midY = h / 2
    const topH = midY - 20
    const botTop = midY + 10
    const botH = h - botTop - 22
    const plotW = w - padL - padR

    const lMin = Math.log10(pts[0].freq_rad)
    const lMax = Math.log10(pts[pts.length - 1].freq_rad)
    const toX = (f: number) => padL + ((Math.log10(f) - lMin) / (lMax - lMin)) * plotW

    // Mag subplot
    const mags = pts.map((p) => p.mag_db)
    const mMin = Math.min(...mags, -40)
    const mMax = Math.max(...mags, 20)
    const toYMag = (db: number) => 12 + (1 - (db - mMin) / (mMax - mMin || 1)) * topH

    ctx.strokeStyle = 'rgba(53, 74, 109, 0.16)'
    ctx.setLineDash([3, 3])
    ctx.beginPath()
    ctx.moveTo(padL, toYMag(0))
    ctx.lineTo(padL + plotW, toYMag(0))
    ctx.stroke()
    ctx.setLineDash([])

    ctx.strokeStyle = '#00746a'
    ctx.lineWidth = 1.65
    ctx.beginPath()
    pts.forEach((p, i) => {
      const x = toX(p.freq_rad)
      const y = toYMag(p.mag_db)
      if (i === 0) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
    })
    ctx.stroke()

    // Phase subplot
    const toYPh = (deg: number) => botTop + (1 - (deg + 180) / 360) * botH
    ctx.strokeStyle = 'rgba(53, 74, 109, 0.08)'
    ctx.beginPath()
    ctx.moveTo(padL, botTop - 4)
    ctx.lineTo(padL + plotW, botTop - 4)
    ctx.stroke()

    ctx.strokeStyle = '#1f2c2d'
    ctx.lineWidth = 1.5
    ctx.beginPath()
    pts.forEach((p, i) => {
      const x = toX(p.freq_rad)
      const y = toYPh(p.phase_deg)
      if (i === 0) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
    })
    ctx.stroke()

    ctx.fillStyle = '#59696b'
    ctx.font = '400 10px "IBM Plex Mono", monospace'
    ctx.textAlign = 'right'
    ctx.fillText(`${mMax.toFixed(0)} dB`, padL - 6, 18)
    ctx.fillText(`${mMin.toFixed(0)} dB`, padL - 6, 12 + topH)
    ctx.fillText('+180°', padL - 6, botTop + 6)
    ctx.fillText('-180°', padL - 6, botTop + botH)
    ctx.textAlign = 'left'
    ctx.fillText('0.1 rad/s', padL, h - 6)
    ctx.textAlign = 'right'
    ctx.fillText('1000 rad/s', padL + plotW, h - 6)
  }, [analysis])

  // Draw ROA heatmap
  useEffect(() => {
    const canvas = roaCanvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')
    if (!ctx) return

    const dpr = window.devicePixelRatio || 1
    const w = canvas.clientWidth
    const h = canvas.clientHeight
    if (w <= 0 || h <= 0) return
    canvas.width = Math.round(w * dpr)
    canvas.height = Math.round(h * dpr)
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

    ctx.fillStyle = '#ffffff'
    ctx.fillRect(0, 0, w, h)

    if (!roa || roa.cells.length === 0) {
      ctx.fillStyle = '#59696b'
      ctx.font = '400 13px "Inter Variable", sans-serif'
      ctx.textAlign = 'center'
      ctx.fillText('Run a sweep to map the stable region', w / 2, h / 2)
      return
    }

    const pad = { l: 54, r: 20, t: 16, b: 32 }
    const pw = w - pad.l - pad.r
    const ph = h - pad.t - pad.b
    const cw = pw / roa.n_theta
    const ch = ph / roa.n_theta_dot

    for (let iy = 0; iy < roa.n_theta_dot; iy++) {
      for (let ix = 0; ix < roa.n_theta; ix++) {
        const cell = roa.cells[iy * roa.n_theta + ix]
        const x = pad.l + ix * cw
        const y = pad.t + (roa.n_theta_dot - 1 - iy) * ch
        if (!cell.stable) {
          ctx.fillStyle = '#eff3f3'
        } else {
          const t = cell.settling_time ?? 2.5
          const norm = Math.min(Math.max(t / 3.0, 0), 1)
          // Teal for fast recovery, lighter for longer settling times.
          const r = Math.round(2 + norm * 145)
          const g = Math.round(100 + norm * 96)
          const b = Math.round(92 + norm * 96)
          ctx.fillStyle = `rgb(${r}, ${g}, ${b})`
        }
        ctx.fillRect(x, y, Math.ceil(cw), Math.ceil(ch))
      }
    }

    ctx.fillStyle = '#59696b'
    ctx.font = '400 10px "IBM Plex Mono", monospace'
    ctx.textAlign = 'left'
    ctx.fillText(`${roa.cells[0].theta_deg.toFixed(0)}°`, pad.l, pad.t + ph + 16)
    ctx.textAlign = 'right'
    ctx.fillText(`${roa.cells[roa.n_theta - 1].theta_deg.toFixed(0)}°`, pad.l + pw, pad.t + ph + 16)
    ctx.textAlign = 'center'
    ctx.fillText('Initial θ₀ (deg)', pad.l + pw / 2, pad.t + ph + 16)
    ctx.textAlign = 'right'
    for (const iy of [0, Math.floor(roa.n_theta_dot / 2), roa.n_theta_dot - 1]) {
      const rate = roa.cells[iy * roa.n_theta].theta_dot
      ctx.fillText(rate.toFixed(1), pad.l - 6, pad.t + ph - (iy + .5) * ch + 3)
    }
    ctx.save()
    ctx.translate(14, pad.t + ph / 2)
    ctx.rotate(-Math.PI / 2)
    ctx.textAlign = 'center'
    ctx.fillText('Initial rate (rad/s)', 0, 0)
    ctx.restore()
  }, [roa])

  const handleRoaHover = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (!roa) return
    const rect = e.currentTarget.getBoundingClientRect()
    const pw = rect.width - 54 - 20
    const ph = rect.height - 16 - 32
    const ix = Math.floor(((e.clientX - rect.left - 54) / pw) * roa.n_theta)
    const iy = roa.n_theta_dot - 1 - Math.floor(((e.clientY - rect.top - 16) / ph) * roa.n_theta_dot)
    if (ix >= 0 && ix < roa.n_theta && iy >= 0 && iy < roa.n_theta_dot) {
      setHoverCell(roa.cells[iy * roa.n_theta + ix])
    } else {
      setHoverCell(null)
    }
  }

  return (
    <div className="workspace flex-1 overflow-y-auto p-6">
      <div className="max-w-[1440px] mx-auto space-y-6">
        <div className="flex items-center justify-between">
          <h1 className="text-[20px] font-medium text-ink">Linear &amp; robustness analysis</h1>
          <button
            onClick={refreshLinear}
            disabled={loadingLin}
            className="h-8 px-3 rounded-[8px] bg-soft hover:bg-[#e8efef] border border-line text-[13px] font-medium text-ink flex items-center gap-2 cursor-pointer"
          >
            <RefreshCw size={14} strokeWidth={1.5} />
            <span>{loadingLin ? 'Computing…' : 'Refresh linear model'}</span>
          </button>
        </div>

        {/* Top Row: s-Plane + Bode */}
        <div className="grid lg:grid-cols-12 gap-6">
          <div className="lg:col-span-5 rounded-[16px] border border-line bg-white overflow-hidden">
            <div className="h-11 px-4 border-b border-line flex items-center justify-between">
              <span className="text-[13px] font-medium text-ink">s-Plane pole map</span>
              <span className="text-[12px] text-muted">× open-loop · ● LQR</span>
            </div>
            <div className="h-[240px]">
              <canvas ref={poleCanvasRef} className="w-full h-full block" />
            </div>
          </div>

          <div className="lg:col-span-7 rounded-[16px] border border-line bg-white overflow-hidden">
            <div className="h-11 px-4 border-b border-line flex items-center justify-between">
              <span className="text-[13px] font-medium text-ink">Loop transfer Bode · L(jω)</span>
              <div className="flex items-center gap-4 text-[12px] font-mono tabular-nums text-secondary">
                <span>
                  GM {analysis?.gain_margin_db != null ? `${analysis.gain_margin_db.toFixed(1)} dB` : '—'}
                </span>
                <span>
                  PM {analysis?.phase_margin_deg != null ? `${analysis.phase_margin_deg.toFixed(1)}°` : '—'}
                </span>
              </div>
            </div>
            <div className="h-[240px]">
              <canvas ref={bodeCanvasRef} className="w-full h-full block" />
            </div>
          </div>
        </div>

        {/* Bottom Row: Parallel Region of Attraction Sweep */}
        <div className="rounded-[16px] border border-line bg-white overflow-hidden">
          <div className="px-4 py-3 border-b border-line flex flex-wrap items-center justify-between gap-3">
            <div className="flex items-center gap-3">
              <span className="text-[13px] font-medium text-ink">
                Region of attraction (ROA)
              </span>
              {roa && (
                <span className="text-[12px] font-mono tabular-nums text-positive">
                  {(roa.success_rate * 100).toFixed(1)}% stable
                </span>
              )}
              {hoverCell && (
                <span className="text-[12px] font-mono tabular-nums text-secondary">
                  θ₀={hoverCell.theta_deg.toFixed(1)}° · θ̇₀={hoverCell.theta_dot.toFixed(1)} rad/s →{' '}
                  {hoverCell.stable
                    ? `settled ${hoverCell.settling_time?.toFixed(2) ?? ''}s`
                    : 'unstable'}
                </span>
              )}
            </div>

            <div className="flex items-center gap-2">
              <div className="w-40">
                <SelectMenu ariaLabel="Sweep controller" value={roaMode} options={ROA_MODES} onChange={setRoaMode} />
              </div>
              <div className="w-40">
                <SelectMenu ariaLabel="Sweep resolution" value={gridKey} options={GRID_SIZES} onChange={setGridKey} />
              </div>
              <button
                onClick={runRoa}
                disabled={sweeping}
                className="h-9 px-3.5 rounded-[8px] bg-brand text-white hover:bg-teal-900 disabled:opacity-40 text-[13px] font-medium flex items-center gap-1.5 cursor-pointer"
              >
                <Play size={15} strokeWidth={1.5} />
                <span>{sweeping ? 'Sweeping…' : 'Run sweep'}</span>
              </button>
            </div>
          </div>

          <div className="h-[260px]">
            <canvas
              ref={roaCanvasRef}
              className="w-full h-full block cursor-crosshair"
              onPointerMove={handleRoaHover}
              onPointerLeave={() => setHoverCell(null)}
            />
          </div>
        </div>
      </div>
    </div>
  )
}
