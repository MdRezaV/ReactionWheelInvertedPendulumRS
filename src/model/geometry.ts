import report from '../../measurements/printed-parts.json' with { type: 'json' }
import type { SimulationParameters } from '../types/simulation'

export const { arm, rotor, mount } = report.parts
export const ARM_LENGTH = arm.pivot_spacing_mm
export const partIds = ['rotor', 'arm', 'mount'] as const
export type Part = typeof partIds[number]
const display = (mm: number) => Number(mm.toFixed(2))
const size = (part: typeof arm | typeof mount) =>
  [part.height_mm, part.width_mm, part.depth_mm].map(display).join(' × ') + ' mm'
export const parts = {
  rotor: {
    name: 'Reaction wheel', file: rotor.file, dimension: 'R ' + display(rotor.outer_radius_mm) + ' mm',
    size: 'Ø ' + display(2 * rotor.outer_radius_mm) + ' × ' + display(rotor.depth_mm) + ' mm',
  },
  arm: { name: 'Pendulum arm', file: arm.file, size: size(arm), dimension: display(arm.height_mm) + ' mm' },
  mount: { name: 'Sensor mount', file: mount.file, size: size(mount), dimension: 'Ø ' + display(mount.shaft_diameter_mm) + ' mm' },
}

// I / mass for the original closed solids. The stationary encoder bracket
// contributes neither gravitational torque nor rotating inertia.
const si = report.simulation_si
export function printedGeometry(p: SimulationParameters): SimulationParameters {
  return {
    ...p,
    pendulum_length: si.pendulum_length_m,
    pendulum_com_length: si.pendulum_com_length_m,
    pendulum_inertia: p.pendulum_mass * si.pendulum_inertia_per_mass_m2,
    wheel_outer_radius: si.wheel_outer_radius_m,
    wheel_inner_radius: si.wheel_inner_radius_m,
    wheel_inertia: p.wheel_mass * si.wheel_inertia_per_mass_m2,
  }
}

export function matchesPrint(p: SimulationParameters) {
  const ideal = printedGeometry(p)
  return (['pendulum_length', 'pendulum_com_length', 'pendulum_inertia', 'wheel_outer_radius',
    'wheel_inner_radius', 'wheel_inertia'] as const).every(k =>
    p[k] != null && Math.abs(p[k] - ideal[k]!) < 1e-10)
}

export function adjustGeometry(previous: SimulationParameters, next: SimulationParameters) {
  // Retain user-supplied overrides. Detach each STL inertia if its dimensions
  // have been edited, so the solver's rod or annular fallback can take over.
  const before = printedGeometry(previous)
  const after = printedGeometry(next)
  const near = (x: number | null, y: number | null) => x !== null && y !== null && Math.abs(x - y) < 1e-10
  if (near(previous.pendulum_inertia, before.pendulum_inertia)) {
    next.pendulum_inertia = near(next.pendulum_length, after.pendulum_length) ? after.pendulum_inertia : null
  }
  if (near(previous.pendulum_com_length, before.pendulum_com_length) && !near(next.pendulum_length, after.pendulum_length)) {
    next.pendulum_com_length = null
  }
  if (near(previous.wheel_inertia, before.wheel_inertia)) {
    next.wheel_inertia = near(next.wheel_inner_radius, after.wheel_inner_radius) &&
      near(next.wheel_outer_radius, after.wheel_outer_radius) ? after.wheel_inertia : null
  }
  return next
}
