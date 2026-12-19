import type { ControlMode, TelemetrySample } from '../types/simulation'

// Keep in sync with Engine::advance_live. Only optional fields use NaN for null.
const width = 22
const optional = (n: number) => Number.isNaN(n) ? null : n

export function decodeTelemetry(data: Float64Array, mode: ControlMode): TelemetrySample[] {
  const samples: TelemetrySample[] = []
  for (let i = 0; i < data.length; i += width) {
    samples.push({
      time: data[i], theta: data[i + 1], theta_dot: data[i + 2], theta_ddot: data[i + 3],
      phi: data[i + 4], phi_dot: data[i + 5], phi_ddot: data[i + 6],
      voltage: data[i + 7], current: data[i + 8], back_emf: data[i + 9],
      motor_torque: data[i + 10], wheel_torque: data[i + 11], energy: data[i + 12],
      kinetic_energy: data[i + 13], potential_energy: data[i + 14], angular_momentum: data[i + 15],
      mode,
      theta_hat: optional(data[i + 16]), theta_dot_hat: optional(data[i + 17]),
      phi_dot_hat: optional(data[i + 18]), ghost_theta: optional(data[i + 19]),
      ghost_theta_dot: optional(data[i + 20]), ghost_voltage: optional(data[i + 21]),
    })
  }
  return samples
}
