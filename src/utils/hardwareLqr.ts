import type { HardwareLqr } from '../types/simulation'

export const DEFAULT_HARDWARE_LQR: HardwareLqr = {
  mode: 'fast',
  filter: true,
  jumps: true,
  identify: true,
  top_deg: 5.0,
  filter_ms: 7.0,
  lag_compensation: 0.5,
  friction_deg: 0,
  window_ms: 85.0,
  gain: 14.0,
  limit: 25.0,
  band_deg: 0.15,
  motor: 1.0,
  gravity: 1.0,
  wheel: 0.45,
}
