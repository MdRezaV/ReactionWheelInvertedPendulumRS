use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use uuid::Uuid;

// ---------------------------------------------------------------------------
// Enums
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SimulationStatus {
    Stopped,
    Running,
    Paused,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControlMode {
    None,
    Pid,
    Lqr,
    Deadband,
    Lqi,
    Mpc,
    EnergySwingUp,
    SlidingMode,
    Manual,
    SwingUp,
    SwingUpLqr,
    SwingUpPid,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObserverMode {
    None,
    Luenberger,
    Ekf,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObserverConfig {
    pub mode: ObserverMode,
    pub use_feedback: bool,
    pub theta_noise_std: f64,
    pub phi_noise_std: f64,
    pub encoder_bits: u32,
}

impl Default for ObserverConfig {
    fn default() -> Self {
        Self {
            mode: ObserverMode::None,
            use_feedback: false,
            theta_noise_std: 0.002,
            phi_noise_std: 0.01,
            encoder_bits: 12,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AutoTunerStatus {
    Idle,
    Running,
    Complete,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SwingUpMethod {
    Energy,
    Pfl,
    ZeroVelocity,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TuningTarget {
    Pid,
    Lqr,
    SwingUpPid,
    SwingUpLqr,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DisturbanceChannel {
    Voltage,
    Torque,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DisturbanceWaveform {
    Constant,
    Sinusoidal,
    Pulse,
    Sawtooth,
    GaussianNoise,
}

// ---------------------------------------------------------------------------
// Simulation Parameters
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Solver {
    Fast,
    Rk5,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SimulationParameters {
    pub pendulum_mass: f64,
    pub pendulum_length: f64,
    pub pendulum_com_length: Option<f64>,
    pub pendulum_inertia: Option<f64>,
    pub wheel_mass: f64,
    pub wheel_inner_radius: f64,
    pub wheel_outer_radius: f64,
    pub wheel_inertia: Option<f64>,
    pub damping: f64,
    pub wheel_damping: f64,
    pub gravity: f64,
    pub solver: Solver,
    pub time_step: f64,
    pub max_voltage: f64,
    pub motor_resistance: f64,
    pub motor_inductance: f64,
    pub motor_constant: f64,
    pub motor_rotor_inertia: f64,
    pub motor_viscous_friction: f64,
    pub gear_ratio: f64,
    pub initial_theta: f64,
    pub initial_theta_dot: f64,
    pub initial_phi: f64,
    pub initial_phi_dot: f64,
    pub initial_current: f64,
}

impl Default for SimulationParameters {
    fn default() -> Self {
        Self {
            pendulum_mass: 1.0,
            pendulum_length: 0.3,
            pendulum_com_length: None,
            pendulum_inertia: None,
            wheel_mass: 0.25,
            wheel_inner_radius: 0.02,
            wheel_outer_radius: 0.07,
            wheel_inertia: None,
            damping: 0.001,
            wheel_damping: 0.0005,
            gravity: 9.81,
            solver: Solver::Fast,
            time_step: 0.001,
            max_voltage: 12.0,
            motor_resistance: 1.2,
            motor_inductance: 0.0005,
            motor_constant: 0.347,
            motor_rotor_inertia: 5e-5,
            motor_viscous_friction: 0.001,
            gear_ratio: 1.0,
            initial_theta: 0.05,
            initial_theta_dot: 0.0,
            initial_phi: 0.0,
            initial_phi_dot: 0.0,
            initial_current: 0.0,
        }
    }
}

impl SimulationParameters {
    pub fn validate(&self) -> Result<(), String> {
        let gt_zero = [
            ("pendulum_mass", self.pendulum_mass),
            ("pendulum_length", self.pendulum_length),
            ("wheel_mass", self.wheel_mass),
            ("wheel_inner_radius", self.wheel_inner_radius),
            ("wheel_outer_radius", self.wheel_outer_radius),
            ("gravity", self.gravity),
            ("time_step", self.time_step),
            ("max_voltage", self.max_voltage),
            ("motor_resistance", self.motor_resistance),
            ("motor_inductance", self.motor_inductance),
            ("motor_constant", self.motor_constant),
            ("motor_rotor_inertia", self.motor_rotor_inertia),
            ("gear_ratio", self.gear_ratio),
        ];
        for (name, v) in gt_zero {
            if !v.is_finite() || v <= 0.0 {
                return Err(format!("{name} must be finite and > 0, got {v}"));
            }
        }
        if let Some(com) = self.pendulum_com_length {
            if !com.is_finite() || com <= 0.0 {
                return Err(format!("pendulum_com_length must be > 0, got {com}"));
            }
            if com > self.pendulum_length {
                return Err("pendulum_com_length cannot exceed pendulum_length".to_string());
            }
        }
        if let Some(ip) = self.pendulum_inertia {
            if !ip.is_finite() || ip <= 0.0 {
                return Err(format!("pendulum_inertia must be > 0, got {ip}"));
            }
        }
        if let Some(iw) = self.wheel_inertia {
            if !iw.is_finite() || iw <= 0.0 {
                return Err(format!("wheel_inertia must be > 0, got {iw}"));
            }
        }
        if !self.initial_theta.is_finite()
            || self.initial_theta < -std::f64::consts::PI
            || self.initial_theta > std::f64::consts::PI
        {
            return Err("initial_theta must be between -180 and +180 degrees".to_string());
        }
        let ge_zero = [
            ("damping", self.damping),
            ("wheel_damping", self.wheel_damping),
            ("motor_viscous_friction", self.motor_viscous_friction),
        ];
        for (name, v) in ge_zero {
            if !v.is_finite() || v < 0.0 {
                return Err(format!("{name} must be finite and >= 0, got {v}"));
            }
        }
        if self.wheel_inner_radius >= self.wheel_outer_radius {
            return Err(
                "wheel_inner_radius must be strictly less than wheel_outer_radius".to_string(),
            );
        }

        // Electrical stiffness guard: L / R >= time_step / 10
        let tau_e = self.motor_inductance / self.motor_resistance;
        let min_tau = self.time_step / 10.0;
        if tau_e < min_tau {
            return Err(format!(
                "motor_inductance/motor_resistance ({tau_e:.6e} s) must be >= time_step/10 ({min_tau:.6e} s) to avoid numerical stiffness"
            ));
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Control Parameters
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ZeroMode {
    Off,
    Classic,
    Fast,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HardwareLqr {
    pub mode: ZeroMode,
    pub filter: bool,
    pub jumps: bool,
    pub identify: bool,
    pub top_deg: f64,
    pub filter_ms: f64,
    pub lag_compensation: f64,
    pub friction_deg: f64,
    pub window_ms: f64,
    pub gain: f64,
    pub limit: f64,
    pub band_deg: f64,
    pub motor: f64,
    pub gravity: f64,
    pub wheel: f64,
}

impl Default for HardwareLqr {
    fn default() -> Self {
        Self {
            mode: ZeroMode::Fast,
            filter: true,
            jumps: true,
            identify: true,
            top_deg: 8.0,
            filter_ms: 7.0,
            lag_compensation: 0.5,
            friction_deg: 0.,
            window_ms: 85.0,
            gain: 10.0,
            limit: 25.0,
            band_deg: 0.15,
            motor: 1.0,
            gravity: 1.0,
            wheel: 0.45,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ControlParameters {
    pub hardware_lqr: HardwareLqr,
    pub db_top_deg: f64,
    pub db_band_deg: f64,
    pub db_angle_gain: f64,
    pub db_rate_gain: f64,
    pub db_wheel_gain: f64,
    pub db_filter_ms: f64,
    pub db_learn_deg_s: f64,
    pub pid_kp: f64,
    pub pid_ki: f64,
    pub pid_kd: f64,
    pub lqr_q_theta: f64,
    pub lqr_q_theta_dot: f64,
    pub lqr_q_phi_dot: f64,
    pub lqr_q_current: f64,
    pub lqr_r: f64,
    pub energy_swing_up_gain: f64,
    pub smc_c1: f64,
    pub smc_c2: f64,
    pub smc_c3: f64,
    pub smc_k: f64,
    pub smc_eta: f64,
    pub smc_boundary: f64,
    pub upright_angle_threshold: f64,
    pub upright_velocity_threshold: f64,
    pub manual_voltage: f64,
    pub swing_up_method: SwingUpMethod,
    pub pfl_kp: f64,
    pub pfl_kd: f64,
    pub swing_up_max_wheel_speed: f64,
    pub zero_velocity_swing_gain: f64,
    pub zero_velocity_impulse_duration: f64,
    pub lqi_q_integral: f64,
    pub mpc_horizon: usize,
    pub mpc_dt: f64,
}

impl Default for ControlParameters {
    fn default() -> Self {
        Self {
            hardware_lqr: HardwareLqr::default(),
            db_top_deg: 5.0,
            db_band_deg: 0.1,
            db_angle_gain: 180.0,
            db_rate_gain: 28.0,
            db_wheel_gain: 0.5,
            db_filter_ms: 7.0,
            db_learn_deg_s: 5.0,
            pid_kp: 15.0,
            pid_ki: 0.2,
            pid_kd: 2.5,
            lqr_q_theta: 6400.0,
            lqr_q_theta_dot: 152.22562,
            lqr_q_phi_dot: 0.341056,
            lqr_q_current: 1.44,
            lqr_r: 1.0,
            energy_swing_up_gain: 1.2,
            smc_c1: 10.0,
            smc_c2: 5.0,
            smc_c3: 1.0,
            smc_k: 2.0,
            smc_eta: 0.5,
            smc_boundary: 0.05,
            upright_angle_threshold: 0.35,
            upright_velocity_threshold: 2.0,
            manual_voltage: 0.0,
            swing_up_method: SwingUpMethod::Energy,
            pfl_kp: 5.0,
            pfl_kd: 2.0,
            swing_up_max_wheel_speed: 34.56,
            zero_velocity_swing_gain: 8.0,
            zero_velocity_impulse_duration: 0.05,
            lqi_q_integral: 500.0,
            mpc_horizon: 20,
            mpc_dt: 0.01,
        }
    }
}

impl ControlParameters {
    pub fn validate(&self) -> Result<(), String> {
        for (name, value, min, max) in [
            ("top_deg", self.hardware_lqr.top_deg, 1.0, 10.0),
            ("filter_ms", self.hardware_lqr.filter_ms, 1.0, 30.0),
            (
                "lag_compensation",
                self.hardware_lqr.lag_compensation,
                0.0,
                1.0,
            ),
            ("friction_deg", self.hardware_lqr.friction_deg, 0., 8.),
            ("window_ms", self.hardware_lqr.window_ms, 60.0, 250.0),
            ("gain", self.hardware_lqr.gain, 1.0, 40.0),
            ("limit", self.hardware_lqr.limit, 1.0, 90.0),
            ("band_deg", self.hardware_lqr.band_deg, 0.0, 1.0),
            ("motor", self.hardware_lqr.motor, 0.4, 2.0),
            ("gravity", self.hardware_lqr.gravity, 0.5, 1.5),
            ("wheel", self.hardware_lqr.wheel, 0.0, 1.0),
            ("db_top_deg", self.db_top_deg, 1.0, 10.0),
            ("db_band_deg", self.db_band_deg, 0.0, 0.8),
            ("db_angle_gain", self.db_angle_gain, 0.0, 500.0),
            ("db_rate_gain", self.db_rate_gain, 0.0, 100.0),
            ("db_wheel_gain", self.db_wheel_gain, 0.0, 1.5),
            ("db_filter_ms", self.db_filter_ms, 1.0, 30.0),
            ("db_learn_deg_s", self.db_learn_deg_s, 0.0, 15.0),
        ] {
            if !(min..=max).contains(&value) {
                return Err(format!("{name} must be between {min} and {max}"));
            }
        }
        let ge_zero = [
            ("pid_kp", self.pid_kp),
            ("pid_ki", self.pid_ki),
            ("pid_kd", self.pid_kd),
            ("lqr_q_theta", self.lqr_q_theta),
            ("lqr_q_theta_dot", self.lqr_q_theta_dot),
            ("lqr_q_phi_dot", self.lqr_q_phi_dot),
            ("lqr_q_current", self.lqr_q_current),
            ("smc_c3", self.smc_c3),
            ("smc_eta", self.smc_eta),
        ];
        for (name, v) in ge_zero {
            if !v.is_finite() || v < 0.0 {
                return Err(format!("{name} must be finite and >= 0, got {v}"));
            }
        }
        let gt_zero = [
            ("lqr_r", self.lqr_r),
            ("energy_swing_up_gain", self.energy_swing_up_gain),
            ("smc_c1", self.smc_c1),
            ("smc_c2", self.smc_c2),
            ("smc_k", self.smc_k),
            ("smc_boundary", self.smc_boundary),
            ("upright_angle_threshold", self.upright_angle_threshold),
            (
                "upright_velocity_threshold",
                self.upright_velocity_threshold,
            ),
            ("pfl_kp", self.pfl_kp),
            ("pfl_kd", self.pfl_kd),
            ("swing_up_max_wheel_speed", self.swing_up_max_wheel_speed),
            ("zero_velocity_swing_gain", self.zero_velocity_swing_gain),
            (
                "zero_velocity_impulse_duration",
                self.zero_velocity_impulse_duration,
            ),
        ];
        for (name, v) in gt_zero {
            if !v.is_finite() || v <= 0.0 {
                return Err(format!("{name} must be finite and > 0, got {v}"));
            }
        }
        if !self.manual_voltage.is_finite() {
            return Err("manual_voltage must be finite".to_string());
        }
        if !self.lqi_q_integral.is_finite() || self.lqi_q_integral < 0.0 {
            return Err("lqi_q_integral must be finite and >= 0".to_string());
        }
        if self.mpc_horizon < 2 || self.mpc_horizon > 60 {
            return Err("mpc_horizon must be between 2 and 60".to_string());
        }
        if !self.mpc_dt.is_finite() || self.mpc_dt <= 0.0 {
            return Err("mpc_dt must be finite and > 0".to_string());
        }
        Ok(())
    }

    pub fn apply_gains_map(&mut self, gains: &HashMap<String, f64>) {
        for (k, &v) in gains {
            match k.as_str() {
                "pid_kp" => self.pid_kp = v,
                "pid_ki" => self.pid_ki = v,
                "pid_kd" => self.pid_kd = v,
                "lqr_q_theta" => self.lqr_q_theta = v,
                "lqr_q_theta_dot" => self.lqr_q_theta_dot = v,
                "lqr_q_phi_dot" => self.lqr_q_phi_dot = v,
                "lqr_q_current" => self.lqr_q_current = v,
                "lqr_r" => self.lqr_r = v,
                "energy_swing_up_gain" => self.energy_swing_up_gain = v,
                "pfl_kp" => self.pfl_kp = v,
                "pfl_kd" => self.pfl_kd = v,
                "swing_up_max_wheel_speed" => self.swing_up_max_wheel_speed = v,
                "upright_angle_threshold" => self.upright_angle_threshold = v,
                "upright_velocity_threshold" => self.upright_velocity_threshold = v,
                _ => {}
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Disturbance & Telemetry & IPC DTOs
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DisturbanceConfig {
    #[serde(default = "default_uuid")]
    pub id: String,
    pub channel: DisturbanceChannel,
    pub waveform: DisturbanceWaveform,
    #[serde(default = "default_one")]
    pub amplitude: f64,
    #[serde(default = "default_one")]
    pub frequency: f64,
    #[serde(default = "default_half")]
    pub duty_cycle: f64,
    #[serde(default)]
    pub mean: f64,
    #[serde(default = "default_tenth")]
    pub std: f64,
    #[serde(default)]
    pub duration_steps: usize,
}

fn default_uuid() -> String {
    Uuid::new_v4().to_string()
}
fn default_one() -> f64 {
    1.0
}
fn default_half() -> f64 {
    0.5
}
fn default_tenth() -> f64 {
    0.1
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TelemetrySample {
    pub time: f64,
    pub theta: f64,
    pub theta_dot: f64,
    pub theta_ddot: f64,
    pub phi: f64,
    pub phi_dot: f64,
    pub phi_ddot: f64,
    pub voltage: f64,
    pub current: f64,
    pub back_emf: f64,
    pub motor_torque: f64,
    pub wheel_torque: f64,
    pub energy: f64,
    pub kinetic_energy: f64,
    pub potential_energy: f64,
    pub angular_momentum: f64,
    pub mode: ControlMode,
    pub theta_hat: Option<f64>,
    pub theta_dot_hat: Option<f64>,
    pub phi_dot_hat: Option<f64>,
    pub ghost_theta: Option<f64>,
    pub ghost_theta_dot: Option<f64>,
    pub ghost_voltage: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StatusResponse {
    pub status: SimulationStatus,
    pub time: f64,
    pub control_mode: ControlMode,
    pub warnings: Vec<String>,
    pub speed_multiplier: f64,
    pub active_disturbances: Vec<DisturbanceConfig>,
    pub ghost_mode: Option<ControlMode>,
    pub observer_config: ObserverConfig,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BodePoint {
    pub freq_rad: f64,
    pub mag_db: f64,
    pub phase_deg: f64,
    pub plant_mag_db: f64,
    pub plant_phase_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LinearAnalysisResponse {
    pub open_loop_poles: PolesInfo,
    pub closed_loop_poles: PolesInfo,
    pub gain: Vec<f64>,
    pub gain_margin_db: Option<f64>,
    pub phase_margin_deg: Option<f64>,
    pub bode: Vec<BodePoint>,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoaRequest {
    pub mode: ControlMode,
    pub theta_max_deg: f64,
    pub theta_dot_max: f64,
    pub n_theta: usize,
    pub n_theta_dot: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoaCell {
    pub theta_deg: f64,
    pub theta_dot: f64,
    pub stable: bool,
    pub settling_time: Option<f64>,
    pub max_theta_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoaResponse {
    pub n_theta: usize,
    pub n_theta_dot: usize,
    pub success_rate: f64,
    pub cells: Vec<RoaCell>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamsResponse {
    pub simulation: SimulationParameters,
    pub control: ControlParameters,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamsUpdateRequest {
    pub simulation: Option<SimulationParameters>,
    pub control: Option<ControlParameters>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PolesInfo {
    pub real: Vec<f64>,
    pub imag: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LqrSuggestionResponse {
    pub weights: HashMap<String, f64>,
    pub gain: Option<Vec<f64>>,
    pub poles: Option<PolesInfo>,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TuningProgressEvent {
    pub iteration: usize,
    pub status: AutoTunerStatus,
    pub target: TuningTarget,
    pub best_gains: HashMap<String, f64>,
    pub best_cost: f64,
    pub current_gains: HashMap<String, f64>,
    pub current_cost: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TuningStepResponseEvent {
    pub time: Vec<f64>,
    pub theta: Vec<f64>,
}
