export type SimulationStatus = 'stopped' | 'running' | 'paused'

export type ControlMode =
  | 'none'
  | 'pid'
  | 'lqr'
  | 'deadband'
  | 'lqi'
  | 'mpc'
  | 'energy_swing_up'
  | 'sliding_mode'
  | 'manual'
  | 'swing_up'
  | 'swing_up_lqr'
  | 'swing_up_pid'

export type ObserverMode = 'none' | 'luenberger' | 'ekf'

export interface ObserverConfig {
  mode: ObserverMode
  use_feedback: boolean
  theta_noise_std: number
  phi_noise_std: number
  encoder_bits: number
}

export type AutoTunerStatus = 'idle' | 'running' | 'complete'

export type SwingUpMethod = 'energy' | 'pfl' | 'zero_velocity'

export type TuningTarget = 'pid' | 'lqr' | 'swing_up_pid' | 'swing_up_lqr'

export type DisturbanceChannel = 'voltage' | 'torque'

export type DisturbanceWaveform =
  | 'constant'
  | 'sinusoidal'
  | 'pulse'
  | 'sawtooth'
  | 'gaussian_noise'

export interface SimulationParameters {
  pendulum_mass: number
  pendulum_length: number
  pendulum_com_length: number | null
  pendulum_inertia: number | null
  wheel_mass: number
  wheel_inner_radius: number
  wheel_outer_radius: number
  wheel_inertia: number | null
  damping: number
  wheel_damping: number
  gravity: number
  solver: 'fast' | 'rk5'
  time_step: number
  max_voltage: number
  motor_resistance: number
  motor_inductance: number
  motor_constant: number
  motor_rotor_inertia: number
  motor_viscous_friction: number
  gear_ratio: number
  initial_theta: number
  initial_theta_dot: number
  initial_phi: number
  initial_phi_dot: number
  initial_current: number
}

export interface HardwareLqr {
  mode: 'off' | 'classic' | 'fast'
  filter: boolean
  jumps: boolean
  identify: boolean
  top_deg: number
  filter_ms: number
  lag_compensation: number
  friction_deg: number
  window_ms: number
  gain: number
  limit: number
  band_deg: number
  motor: number
  gravity: number
  wheel: number
}

export interface ControlParameters {
  hardware_lqr: HardwareLqr
  db_top_deg: number
  db_band_deg: number
  db_angle_gain: number
  db_rate_gain: number
  db_wheel_gain: number
  db_filter_ms: number
  db_learn_deg_s: number
  pid_kp: number
  pid_ki: number
  pid_kd: number
  lqr_q_theta: number
  lqr_q_theta_dot: number
  lqr_q_phi_dot: number
  lqr_q_current: number
  lqr_r: number
  energy_swing_up_gain: number
  smc_c1: number
  smc_c2: number
  smc_c3: number
  smc_k: number
  smc_eta: number
  smc_boundary: number
  upright_angle_threshold: number
  upright_velocity_threshold: number
  manual_voltage: number
  swing_up_method: SwingUpMethod
  pfl_kp: number
  pfl_kd: number
  swing_up_max_wheel_speed: number
  zero_velocity_swing_gain: number
  zero_velocity_impulse_duration: number
  lqi_q_integral: number
  mpc_horizon: number
  mpc_dt: number
}

export interface DisturbanceConfig {
  id?: string
  channel: DisturbanceChannel
  waveform: DisturbanceWaveform
  amplitude: number
  frequency: number
  duty_cycle: number
  mean: number
  std: number
  duration_steps: number
}

export interface TelemetrySample {
  time: number
  theta: number
  theta_dot: number
  theta_ddot: number
  phi: number
  phi_dot: number
  phi_ddot: number
  voltage: number
  current: number
  back_emf: number
  motor_torque: number
  wheel_torque: number
  energy: number
  kinetic_energy: number
  potential_energy: number
  angular_momentum: number
  mode: ControlMode
  theta_hat?: number | null
  theta_dot_hat?: number | null
  phi_dot_hat?: number | null
  ghost_theta?: number | null
  ghost_theta_dot?: number | null
  ghost_voltage?: number | null
}

export interface StatusResponse {
  status: SimulationStatus
  time: number
  control_mode: ControlMode
  warnings: string[]
  speed_multiplier: number
  active_disturbances: DisturbanceConfig[]
  ghost_mode: ControlMode | null
  observer_config: ObserverConfig
}

export interface BodePoint {
  freq_rad: number
  mag_db: number
  phase_deg: number
  plant_mag_db: number
  plant_phase_deg: number
}

export interface LinearAnalysisResponse {
  open_loop_poles: PolesInfo
  closed_loop_poles: PolesInfo
  gain: number[]
  gain_margin_db: number | null
  phase_margin_deg: number | null
  bode: BodePoint[]
  error: string | null
}

export interface RoaRequest {
  mode: ControlMode
  theta_max_deg: number
  theta_dot_max: number
  n_theta: number
  n_theta_dot: number
}

export interface RoaCell {
  theta_deg: number
  theta_dot: number
  stable: boolean
  settling_time: number | null
  max_theta_deg: number
}

export interface RoaResponse {
  n_theta: number
  n_theta_dot: number
  success_rate: number
  cells: RoaCell[]
}

export interface ParamsResponse {
  simulation: SimulationParameters
  control: ControlParameters
}

export interface ParamsUpdateRequest {
  simulation?: SimulationParameters
  control?: ControlParameters
}

export interface PolesInfo {
  real: number[]
  imag: number[]
}

export interface LqrSuggestionResponse {
  weights: Record<string, number>
  gain: number[] | null
  poles: PolesInfo | null
  error: string | null
}

export interface TuningProgressEvent {
  iteration: number
  status: AutoTunerStatus
  target: TuningTarget
  best_gains: Record<string, number>
  best_cost: number
  current_gains: Record<string, number>
  current_cost: number
}

export interface TuningStepResponseEvent {
  time: number[]
  theta: number[]
}

export interface HilPortInfo {
  port_name: string
  description: string
  is_pico: boolean
}

export interface HilStatus {
  connected: boolean
  port: string | null
  motor_enabled: boolean
  manual_voltage: number
  deadzone_voltage: number
  max_voltage: number
  offset_rad: number
  invert_sensor: boolean
  invert_motor: boolean
  auto_drift_adjust: boolean
  auto_zero_down: boolean
  raw_angle: number
  raw_deg: number
  calibrated_deg: number
  corrected_deg: number | null
  zero_bias_deg: number
  falling: boolean
  theta_rad: number
  theta_dot: number
  magnet_detected: boolean
  magnet_too_weak: boolean
  magnet_too_strong: boolean
  agc: number
  magnitude: number
  applied_voltage: number
  loop_hz: number
  identification: { windows: number; motor: number; gravity: number; score: number; ready: boolean }
  reaction_torque: number | null
  residual_torque: number | null
  crossings: number
  harmonics: number[]
  raw_up_deg: number | null
  raw_down_deg: number | null
  vel_est_down_deg: number | null
  vel_est_down_samples: number
  vel_est_up_deg: number | null
  vel_est_up_samples: number
  vel_est_up_neg_samples: number
  vel_est_up_pos_samples: number
  nonlinear_cal_active: boolean
  nonlinear_peak_deg: number
  nonlinear_rms_deg_s2: number | null
  fit_360_ready: boolean
  fit_360_coverage_pct: number
  fit_360_bin_mask: number
  auto_cal_active: boolean
  auto_cal_stage: string
  last_error: string | null
}
