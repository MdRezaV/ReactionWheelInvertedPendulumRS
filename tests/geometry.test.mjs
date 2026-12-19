import { test } from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { arm, rotor, matchesPrint, printedGeometry, adjustGeometry } from '../src/model/geometry.ts'
import { initSync, Engine } from '../src/api/generated/rwip_web.js'

initSync({ module: readFileSync(new URL('../src/api/generated/rwip_web_bg.wasm', import.meta.url)) })
const runtime = new Engine()
const command = (name, args = {}) => JSON.parse(runtime.command(name, JSON.stringify(args)))
const defaults = command('get_params').simulation
const close = (x, y) => assert.ok(Math.abs(x - y) < 1e-10, x + ' differs from ' + y)

test('pivot-to-motor spacing comes from the two bore centers in the original solid', () => {
  const p = printedGeometry(defaults)
  const span = Math.hypot(...arm.motor_yz_mm.map((x, i) => x - arm.pivot_yz_mm[i]))
  close(p.pendulum_length, span / 1000)
  close(arm.height_mm, arm.pivot_to_top_mm + arm.pivot_to_bottom_mm)
  close(p.wheel_outer_radius, rotor.outer_radius_mm / 1000)
  close(p.wheel_inner_radius, rotor.rim_inner_radius_mm / 1000)
  assert.ok(arm.height_mm > span && matchesPrint(p))
})

test('inertia about the pivot uses the parallel-axis offset and preserves the configured masses', () => {
  const p = printedGeometry({ ...defaults, pendulum_mass: 0.145, wheel_mass: 0.073 })
  const across = arm.centroid_inertia_per_mass_mm2[0][0]
  close(p.pendulum_inertia, .145 * (across + arm.com_from_pivot_mm ** 2) * 1e-6)
  close(p.wheel_inertia, .073 * rotor.centroid_inertia_per_mass_mm2[0][0] * 1e-6)
  close(p.pendulum_mass, .145)
  close(p.wheel_mass, .073)
  const edited = adjustGeometry(p, { ...p, wheel_mass: .146, pendulum_mass: .29 })
  close(edited.pendulum_inertia, 2 * p.pendulum_inertia)
  close(edited.wheel_inertia, 2 * p.wheel_inertia)
  assert.ok(matchesPrint(edited))
})

test('custom dimensions detach only the edited solid and independent overrides survive mass edits', () => {
  const p = printedGeometry(defaults)
  const long = adjustGeometry(p, { ...p, pendulum_length: .28 })
  assert.equal(long.pendulum_com_length, null)
  assert.equal(long.pendulum_inertia, null)
  assert.equal(long.wheel_inertia, p.wheel_inertia)
  const wide = adjustGeometry(p, { ...p, wheel_outer_radius: .09 })
  assert.equal(wide.wheel_inertia, null)
  assert.equal(wide.pendulum_inertia, p.pendulum_inertia)
  const custom = { ...p, wheel_inertia: .0018 }
  assert.equal(adjustGeometry(custom, { ...custom, wheel_mass: .15 }).wheel_inertia, .0018)
})

test('Rust WebAssembly solver accepts the report and simulates a different trajectory', () => {
  const run = simulation => {
    command('update_params', { request: { simulation } })
    command('reset_simulation')
    return JSON.parse(runtime.advance(500, 50))
  }
  const baseline = run(defaults)
  const actual = run(printedGeometry(defaults))
  close(actual.at(-1).time, .5)
  assert.ok(actual.every(s => [s.theta, s.phi, s.energy].every(Number.isFinite)))
  assert.ok(Math.abs(actual.at(-1).theta - baseline.at(-1).theta) > .01)
  assert.ok(matchesPrint(command('get_params').simulation))
})
