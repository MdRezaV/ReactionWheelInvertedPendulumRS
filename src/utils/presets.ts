import type {
  ControlMode,
  ControlParameters,
  ParamsResponse,
  SimulationParameters,
  TelemetrySample,
} from '../types/simulation'

export interface LabPreset {
  id: string
  name: string
  description: string
  mode: ControlMode
  simulation: Partial<SimulationParameters>
  control: Partial<ControlParameters>
}

export const LAB_PRESETS: LabPreset[] = [
  {
    id: 'default',
    name: 'Default benchtop (330 RPM)',
    description: '1 kg arm, 0.25 kg wheel, 12V 330 RPM motor (Kt=0.347), LQR balance',
    mode: 'lqr',
    simulation: {
      pendulum_mass: 1.0,
      pendulum_length: 0.3,
      wheel_mass: 0.25,
      max_voltage: 12.0,
      motor_resistance: 1.2,
      motor_constant: 0.347,
      initial_theta: 0.05,
      initial_theta_dot: 0.0,
      initial_phi_dot: 0.0,
    },
    control: {},
  },
  {
    id: 'heavy_wheel',
    name: 'Heavy wheel',
    description: 'High inertia 0.6 kg wheel, 15° recovery',
    mode: 'lqr',
    simulation: {
      pendulum_mass: 1.0,
      pendulum_length: 0.3,
      wheel_mass: 0.6,
      wheel_outer_radius: 0.09,
      initial_theta: 0.26,
      initial_theta_dot: 0.0,
    },
    control: {},
  },
  {
    id: 'weak_motor',
    name: 'Weak motor (MPC)',
    description: '6 V actuator limit demonstrating constrained MPC',
    mode: 'mpc',
    simulation: {
      max_voltage: 6.0,
      motor_resistance: 2.0,
      initial_theta: 0.1,
      initial_theta_dot: 0.0,
    },
    control: {
      mpc_horizon: 24,
      mpc_dt: 0.01,
    },
  },
  {
    id: 'swing_up',
    name: 'Swing-up demo (175°)',
    description: 'Bottom hang swing-up with automatic LQR capture',
    mode: 'swing_up_lqr',
    simulation: {
      initial_theta: 3.05,
      initial_theta_dot: 0.0,
      initial_phi_dot: 0.0,
    },
    control: {
      swing_up_method: 'energy',
      energy_swing_up_gain: 1.5,
      upright_angle_threshold: 0.3,
      upright_velocity_threshold: 1.5,
    },
  },
  {
    id: 'lqi_bias',
    name: 'Integral balance (LQI)',
    description: '5-state LQI rejecting constant torque bias',
    mode: 'lqi',
    simulation: {
      initial_theta: 0.12,
      initial_theta_dot: 0.0,
    },
    control: {
      lqi_q_integral: 500.0,
    },
  },
]

export function exportTelemetryCsv(samples: TelemetrySample[]): void {
  if (samples.length === 0) return
  const headers = [
    'time',
    'theta_rad',
    'theta_dot_rad_s',
    'phi_rad',
    'phi_dot_rad_s',
    'voltage_v',
    'current_a',
    'motor_torque_nm',
    'energy_j',
    'kinetic_energy_j',
    'potential_energy_j',
    'angular_momentum',
    'mode',
  ]
  const rows = samples.map((s) =>
    [
      s.time.toFixed(6),
      s.theta.toFixed(6),
      s.theta_dot.toFixed(6),
      s.phi.toFixed(6),
      s.phi_dot.toFixed(6),
      s.voltage.toFixed(4),
      s.current.toFixed(5),
      s.motor_torque.toFixed(6),
      s.energy.toFixed(6),
      s.kinetic_energy.toFixed(6),
      s.potential_energy.toFixed(6),
      s.angular_momentum.toFixed(6),
      s.mode,
    ].join(','),
  )
  const blob = new Blob([[headers.join(','), ...rows].join('\n')], {
    type: 'text/csv;charset=utf-8',
  })
  triggerDownload(blob, `rwip-telemetry-${Date.now()}.csv`)
}

export function downloadJsonSnapshot(params: ParamsResponse, mode: ControlMode): void {
  const payload = {
    version: 1,
    timestamp: new Date().toISOString(),
    control_mode: mode,
    simulation: params.simulation,
    control: params.control,
  }
  const blob = new Blob([JSON.stringify(payload, null, 2)], {
    type: 'application/json',
  })
  triggerDownload(blob, `rwip-config-${Date.now()}.json`)
}

export function triggerDownload(blob: Blob, filename: string): void {
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = filename
  document.body.appendChild(a)
  a.click()
  document.body.removeChild(a)
  setTimeout(() => URL.revokeObjectURL(url), 5000)
}
