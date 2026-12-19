import { useState } from 'react'
import type { ControlParameters } from '../types/simulation'

const fields = [
  ['db_top_deg', 'Top zone', '°', 1, 10, 0.5, 5.0],
  ['db_band_deg', 'Angle deadband', '°', 0, 0.8, 0.01, 0.1],
  ['db_angle_gain', 'Angle gain', 'V/rad', 0, 500, 1, 180.0],
  ['db_rate_gain', 'Rate gain', 'V·s/rad', 0, 100, 0.5, 28.0],
  ['db_wheel_gain', 'Wheel gain', 'V·s/rad', 0, 1.5, 0.01, 0.5],
  ['db_filter_ms', 'Rate filter', 'ms', 1, 30, 1, 7.0],
  ['db_learn_deg_s', 'Zero tracking', '°/s', 0, 15, 0.5, 5.0],
] as const

type Key = (typeof fields)[number][0]
type Props = {
  control: ControlParameters
  hardware?: boolean
  onApply: (control: ControlParameters) => void
}

export default function DeadbandSettings({ control, hardware, onApply }: Props) {
  const [draft, setDraft] = useState<Partial<Record<Key, string>>>({})
  const visible = fields.filter(([key]) => hardware ||
    !['db_top_deg', 'db_filter_ms', 'db_learn_deg_s'].includes(key))
  const changed = visible.some(([key]) => draft[key] != null && Number(draft[key]) !== control[key])

  return (
    <form className="space-y-2 border-t border-line pt-3" onSubmit={(event) => {
      event.preventDefault()
      const next = { ...control }
      for (const [key] of visible) {
        if (draft[key] != null) next[key] = Number(draft[key])
      }
      onApply(next)
      setDraft({})
    }}>
      <p className="text-xs text-secondary leading-relaxed">
        {hardware && 'The top zone sets where the encoder zero can adapt. '}
        Inside the angle deadband, only rate and wheel feedback act.
      </p>
      {visible.map(([key, label, unit, min, max, step]) => (
        <label key={key} className="flex items-center justify-between gap-1 text-xs text-secondary">
          <span>{label} <small>({unit})</small></span>
          <input type="number" min={min} max={max} step={step} required
            value={draft[key] ?? control[key]}
            onChange={(event) => setDraft({ ...draft, [key]: event.target.value })}
            className="w-20 h-7 px-1 text-right font-mono rounded bg-white border border-line text-ink" />
        </label>
      ))}
      <div className="flex justify-between text-xs">
        <button type="button" className="text-secondary hover:text-brand cursor-pointer"
          onClick={() => setDraft(Object.fromEntries(visible.map(([key,,,,,, value]) => [key, String(value)])))}>
          Defaults
        </button>
        <button type="submit" disabled={!changed}
          className="rounded px-3 py-1.5 bg-brand text-white font-medium disabled:opacity-40 cursor-pointer">
          Apply
        </button>
      </div>
    </form>
  )
}
