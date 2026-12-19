import { test } from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { printedGeometry } from '../src/model/geometry.ts'
import { initSync, Engine } from '../src/api/generated/rwip_web.js'
import { decodeTelemetry } from '../src/api/telemetry.ts'

initSync({ module: readFileSync(new URL('../src/api/generated/rwip_web_bg.wasm', import.meta.url)) })

function lab(t) {
  const engine = new Engine()
  t.after(() => engine.free())
  const command = (name, args = {}) => JSON.parse(engine.command(name, JSON.stringify(args)))
  const set = simulation => command('update_params', { request: { simulation } }).simulation
  return { engine, command, set, defaults: command('get_params').simulation }
}

test('existing settings select Fast and keep the configured time step', t => {
  const { defaults, set } = lab(t)
  assert.equal(defaults.solver, 'fast')
  const legacy = { ...defaults, time_step: 0.0015 }
  delete legacy.solver
  assert.deepEqual(set(legacy), { ...legacy, solver: 'fast' })
})

test('Fast follows RK5 with printed geometry, including the stiff motor at 2 ms', t => {
  const { engine, command, defaults, set } = lab(t)
  for (const dt of [0.001, 0.002]) {
    for (const mode of ['none', 'manual', 'lqr', 'swing_up_lqr']) {
      const run = solver => {
        set(printedGeometry({
          ...defaults, solver, time_step: dt, initial_theta: mode === 'lqr' ? 0.05 : Math.PI / 12,
          motor_resistance: mode === 'manual' ? 2 : 1.2,
        }))
        command('set_control_mode', { mode })
        command('reset_simulation')
        command('set_manual_voltage', { voltage: 3.75 })
        return JSON.parse(engine.advance(3 / dt, 0.01 / dt))
      }
      const fast = run('fast')
      const reference = run('rk5')
      assert.equal(fast.length, 300)
      for (const [i, sample] of fast.entries()) {
        assert.ok(Math.abs(sample.time - (i + 1) * 0.01) < 1e-10)
        assert.ok([sample.theta, sample.current, sample.energy, sample.phi_dot].every(Number.isFinite))
        assert.ok(Math.abs(sample.theta) <= Math.PI)
        assert.ok(Math.abs(sample.voltage) <= defaults.max_voltage)
        const delta = sample.theta - reference[i].theta
        const error = Math.abs(Math.atan2(Math.sin(delta), Math.cos(delta))) * 180 / Math.PI
        assert.ok(error < 0.01, mode + ' at ' + sample.time + ' s differed by ' + error + ' degrees')
      }
    }
  }
})

test('live batches preserve every field, observer and ghost, including the last partial stride', t => {
  const { engine, command } = lab(t)
  command('set_control_mode', { mode: 'lqr' })
  for (const extras of [false, true]) {
    if (extras) {
      command('set_ghost_mode', { mode: 'none' })
      command('update_observer_config', { config: {
        mode: 'ekf', theta_noise_std: 0, phi_noise_std: 0, encoder_bits: 12, use_feedback: false,
      } })
    }
    command('reset_simulation')
    const { control_mode } = command('start_simulation')
    const live = decodeTelemetry(engine.advance_live(0.019), control_mode)
    assert.equal(live.length, 5)
    // The EKF includes random current noise, so compare the same state.
    assert.deepEqual(live.at(-1), command('sample'))
    assert.deepEqual(live.map(s => Math.round(s.time * 1000)), [4, 8, 12, 16, 19])
    if (!extras) {
      command('reset_simulation')
      assert.deepEqual(live, JSON.parse(engine.advance(19, 4)))
    }
    assert.equal(live[0].ghost_theta !== null, extras)
    assert.equal(live[0].theta_hat !== null, extras)
  }
})

test('elapsed time carries across uneven ticks at every playback speed', t => {
  const { engine, command, defaults } = lab(t)
  for (const multiplier of [0.25, 0.5, 1, 2, 5]) {
    command('reset_simulation')
    command('set_speed', { multiplier })
    command('start_simulation')
    let elapsed = 0
    for (let i = 0; i < 100; ++i) {
      const delta = [0.00015, 0.01491, 0.01713, 0.0168, 0.02152][i % 5]
      engine.advance_live(delta)
      elapsed += delta
      const time = command('sample').time
      const lag = elapsed * multiplier - time
      assert.ok(lag >= -1e-10 && lag <= defaults.time_step + 1e-10, multiplier + 'x lag ' + lag)
    }
  }
})

test('pause and grab suspend playback and long stalls have bounded catch-up', t => {
  const { engine, command } = lab(t)
  command('start_simulation')
  assert.equal(engine.advance_live(0.0009).length, 0)
  command('pause_simulation')
  assert.equal(engine.advance_live(1).length, 0)
  command('resume_simulation')
  assert.equal(engine.advance_live(0.0002).length, 0)
  command('grab_begin')
  assert.equal(engine.advance_live(0.050).length, 0)
  command('grab_end', { thetaDot: 0 })
  engine.advance_live(40)
  assert.ok(Math.abs(command('sample').time - 0.1) < 1e-10)
  engine.advance_live(0.016)
  assert.ok(Math.abs(command('sample').time - 0.116) < 1e-10)
})
