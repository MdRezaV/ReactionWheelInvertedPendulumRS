// Run with node scripts/benchmark-simulation.mjs after building the web core.
// Includes WASM stepping, sampling and decoding. Excludes rendering and worker scheduling.
import { readFileSync } from 'node:fs'
import { initSync, Engine } from '../src/api/generated/rwip_web.js'
import { decodeTelemetry } from '../src/api/telemetry.ts'
import { printedGeometry } from '../src/model/geometry.ts'

initSync({ module: readFileSync(new URL('../src/api/generated/rwip_web_bg.wasm', import.meta.url)) })

function measure(mode, solver) {
  const engine = new Engine()
  const command = (name, args = {}) => JSON.parse(engine.command(name, JSON.stringify(args)))
  const simulation = printedGeometry({
    ...command('get_params').simulation, solver, time_step: 0.001, initial_theta: Math.PI / 12,
  })
  command('update_params', { request: { simulation } })
  command('set_control_mode', { mode })
  const costs = []
  const ticks = mode === 'mpc' ? 500 : 2500
  for (let trial = 0; trial < 9; trial++) {
    command('reset_simulation')
    command('start_simulation')
    let last
    const start = performance.now()
    for (let i = 0; i < ticks; i++) {
      last = decodeTelemetry(engine.advance_live(0.016), mode).at(-1)
    }
    const ms = performance.now() - start
    if (!Number.isFinite(last.theta) || Math.abs(last.time - ticks * 0.016) > 1e-8) {
      throw new Error('Invalid simulation state or clock drift')
    }
    if (trial >= 2) costs.push(ms / last.time)
  }
  engine.free()
  return Number(costs.sort((a, b) => a - b)[3].toFixed(3))
}

console.log('Median milliseconds per simulated second with 1 ms steps and 16 ms batches')
console.table(['none', 'lqr', 'swing_up_lqr', 'mpc'].map(controller => ({
  controller, fast: measure(controller, 'fast'), rk5: measure(controller, 'rk5'),
})))
