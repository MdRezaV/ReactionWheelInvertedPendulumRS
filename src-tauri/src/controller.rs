use std::f64::consts::PI;

use nalgebra::{Matrix4, Vector4};

use crate::lqr::{build_lqr_matrices, solve_lqi_gain, solve_lqr_gain};
use crate::models::{ControlMode, ControlParameters, SimulationParameters, SwingUpMethod};
use crate::mpc::MpcController;
use crate::plant::{effective_plant, EffectivePlant};

#[inline]
fn clamp_voltage(voltage: f64, max_voltage: f64) -> f64 {
    voltage.clamp(-max_voltage, max_voltage)
}

#[derive(Debug, Clone, Default)]
pub struct PIDController {
    integral: f64,
}

impl PIDController {
    pub fn reset(&mut self) {
        self.integral = 0.0;
    }

    pub fn compute_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let kp = ctrl_params.pid_kp;
        let ki = ctrl_params.pid_ki;
        let kd = ctrl_params.pid_kd;
        let dt = sim_params.time_step;
        let max_v = sim_params.max_voltage;

        let output_no_i = kp * theta + kd * theta_dot;
        let i_term = ki * self.integral;
        let output = output_no_i + i_term;

        if output.abs() < max_v {
            self.integral += theta * dt;
        } else if (output > 0.0 && theta < 0.0) || (output < 0.0 && theta > 0.0) {
            self.integral += theta * dt;
        }

        let final_out = output_no_i + ki * self.integral;
        clamp_voltage(final_out, max_v)
    }
}

#[derive(Debug, Clone, Default)]
pub struct LQRController {
    gain: Option<Vector4<f64>>,
    warning: Option<String>,
    pid_fallback: PIDController,
    last_sim_params: Option<SimulationParameters>,
    last_ctrl_params: Option<ControlParameters>,
}

impl LQRController {
    pub fn reset(&mut self) {
        self.pid_fallback.reset();
        self.warning = None;
    }

    pub fn warning(&self) -> Option<&str> {
        self.warning.as_deref()
    }

    fn compute_gain(
        &mut self,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) {
        match build_lqr_matrices(sim_params) {
            Ok((a, b)) => {
                let q = Matrix4::from_diagonal(&Vector4::new(
                    ctrl_params.lqr_q_theta,
                    ctrl_params.lqr_q_theta_dot,
                    ctrl_params.lqr_q_phi_dot,
                    ctrl_params.lqr_q_current,
                ));
                match solve_lqr_gain(&a, &b, &q, ctrl_params.lqr_r) {
                    Ok(k) => {
                        self.gain = Some(k);
                        self.warning = None;
                    }
                    Err(e) => {
                        self.gain = None;
                        self.warning = Some(format!("LQR gain computation failed: {e}"));
                    }
                }
            }
            Err(e) => {
                self.gain = None;
                self.warning = Some(format!("LQR linearization failed: {e}"));
            }
        }
    }

    fn ensure_gain(
        &mut self,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) {
        let params_changed = self.last_sim_params.as_ref() != Some(sim_params)
            || self.last_ctrl_params.as_ref() != Some(ctrl_params);
        if self.gain.is_none() && self.warning.is_some() && !params_changed {
            return;
        }
        if self.gain.is_none() || params_changed {
            self.compute_gain(sim_params, ctrl_params);
            self.last_sim_params = Some(sim_params.clone());
            self.last_ctrl_params = Some(ctrl_params.clone());
        }
    }

    pub fn compute_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        current: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        self.ensure_gain(sim_params, ctrl_params);
        match self.gain {
            Some(k) => {
                let state = Vector4::new(theta, theta_dot, phi_dot, current);
                let v = -k.dot(&state);
                clamp_voltage(v, sim_params.max_voltage)
            }
            None => self
                .pid_fallback
                .compute_voltage(theta, theta_dot, sim_params, ctrl_params),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct LqiController {
    gain: Option<[f64; 5]>,
    integral_theta: f64,
    warning: Option<String>,
    pid_fallback: PIDController,
    last_sim_params: Option<SimulationParameters>,
    last_ctrl_params: Option<ControlParameters>,
}

impl LqiController {
    pub fn reset(&mut self) {
        self.integral_theta = 0.0;
        self.pid_fallback.reset();
        self.warning = None;
    }

    pub fn warning(&self) -> Option<&str> {
        self.warning.as_deref()
    }

    fn ensure_gain(&mut self, sim_params: &SimulationParameters, ctrl_params: &ControlParameters) {
        let changed = self.last_sim_params.as_ref() != Some(sim_params)
            || self.last_ctrl_params.as_ref() != Some(ctrl_params);
        if self.gain.is_none() && self.warning.is_some() && !changed {
            return;
        }
        if self.gain.is_none() || changed {
            let q_diag = [
                ctrl_params.lqr_q_theta,
                ctrl_params.lqr_q_theta_dot,
                ctrl_params.lqr_q_phi_dot,
                ctrl_params.lqr_q_current,
                ctrl_params.lqi_q_integral,
            ];
            match solve_lqi_gain(sim_params, q_diag, ctrl_params.lqr_r) {
                Ok(k) => {
                    self.gain = Some(k);
                    self.warning = None;
                }
                Err(e) => {
                    self.gain = None;
                    self.warning = Some(format!("LQI gain computation failed: {e}"));
                }
            }
            self.last_sim_params = Some(sim_params.clone());
            self.last_ctrl_params = Some(ctrl_params.clone());
        }
    }

    pub fn compute_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        current: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        self.ensure_gain(sim_params, ctrl_params);
        let Some(k) = self.gain else {
            return self
                .pid_fallback
                .compute_voltage(theta, theta_dot, sim_params, ctrl_params);
        };

        let dt = sim_params.time_step;
        let max_v = sim_params.max_voltage;

        let v_no_i = -(k[0] * theta + k[1] * theta_dot + k[2] * phi_dot + k[3] * current);
        let v_tentative = v_no_i - k[4] * self.integral_theta;

        // Anti-windup clamping
        if v_tentative.abs() < max_v
            || (v_tentative > 0.0 && k[4] * theta > 0.0)
            || (v_tentative < 0.0 && k[4] * theta < 0.0)
        {
            self.integral_theta += theta * dt;
        }

        let v = v_no_i - k[4] * self.integral_theta;
        clamp_voltage(v, max_v)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BalanceMode {
    None,
    Lqr,
    Pid,
}

#[derive(Debug, Clone)]
pub struct SwingUpBalanceController {
    balance_mode: BalanceMode,
    lqr: Option<LQRController>,
    pid: Option<PIDController>,
    prev_theta_dot: f64,
    impulse_steps_remaining: usize,
    impulse_voltage: f64,
    pfl_startup_sign: f64,
    pfl_stall_ticks: usize,
    hil_stall_s: f64,
    cached_sim_params: Option<SimulationParameters>,
    cached_eff: Option<EffectivePlant>,
}

impl SwingUpBalanceController {
    const PHI_DOT_EXCITATION_THRESHOLD: f64 = 0.5;
    const EXCITATION_FRACTION: f64 = 0.3;
    // Start immediately on arming, then debounce subsequent bottom stalls.
    const HIL_STALL_DELAY_S: f64 = 0.055;

    pub fn new(balance_mode: BalanceMode) -> Self {
        Self {
            balance_mode,
            lqr: if balance_mode == BalanceMode::Lqr {
                Some(LQRController::default())
            } else {
                None
            },
            pid: if balance_mode == BalanceMode::Pid {
                Some(PIDController::default())
            } else {
                None
            },
            prev_theta_dot: 0.0,
            impulse_steps_remaining: 0,
            impulse_voltage: 0.0,
            pfl_startup_sign: 1.0,
            pfl_stall_ticks: 0,
            hil_stall_s: Self::HIL_STALL_DELAY_S,
            cached_sim_params: None,
            cached_eff: None,
        }
    }

    pub fn reset(&mut self) {
        if let Some(lqr) = &mut self.lqr {
            lqr.reset();
        }
        if let Some(pid) = &mut self.pid {
            pid.reset();
        }
        self.prev_theta_dot = 0.0;
        self.impulse_steps_remaining = 0;
        self.impulse_voltage = 0.0;
        self.pfl_startup_sign = 1.0;
        self.pfl_stall_ticks = 0;
        self.hil_stall_s = Self::HIL_STALL_DELAY_S;
        self.cached_sim_params = None;
        self.cached_eff = None;
    }

    pub fn lqr_warning(&self) -> Option<&str> {
        self.lqr.as_ref().and_then(|l| l.warning())
    }

    fn ensure_derived(&mut self, sim_params: &SimulationParameters) -> EffectivePlant {
        if self.cached_sim_params.as_ref() != Some(sim_params) || self.cached_eff.is_none() {
            let eff = effective_plant(sim_params);
            self.cached_sim_params = Some(sim_params.clone());
            self.cached_eff = Some(eff);
            eff
        } else {
            self.cached_eff.unwrap()
        }
    }

    fn is_near_upright(
        theta: f64,
        theta_dot: f64,
        ctrl_params: &ControlParameters,
    ) -> bool {
        theta.abs() < ctrl_params.upright_angle_threshold
            && theta_dot.abs() < ctrl_params.upright_velocity_threshold
    }

    fn compute_pendulum_energy(
        &mut self,
        theta: f64,
        theta_dot: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let q = self.ensure_derived(sim_params);
        let j_pend = (q.m11 - q.m12).max(q.i_p);
        let ke = 0.5 * j_pend * theta_dot * theta_dot;
        let g_eff = q.gravity_coeff * ctrl_params.hardware_lqr.gravity.clamp(0.5, 1.5);
        let pe = g_eff * (theta.cos() - 1.0);
        ke + pe
    }

    fn pfl_acceleration(sin_theta: f64, rate: f64, deficit: f64, ctrl: &ControlParameters) -> f64 {
        ctrl.pfl_kd * rate * (0.25 + 0.75 * deficit) - ctrl.pfl_kp * sin_theta * (1.0 - deficit)
    }

    // Override only the physical swing and approach. The normal controller
    // still handles capture, excess energy and close-range speed protection.
    fn hil_pfl_voltage(
        &mut self,
        theta: f64,
        rate: f64,
        wheel: f64,
        dt: f64,
        sim: &SimulationParameters,
        ctrl: &ControlParameters,
    ) -> Option<f64> {
        if self.balance_mode != BalanceMode::None && Self::is_near_upright(theta, rate, ctrl) {
            return None;
        }
        if wheel.abs() >= ctrl.swing_up_max_wheel_speed {
            return Some(0.0);
        }
        let q = self.ensure_derived(sim);
        let j = q.m11 - q.m12;
        let g = q.gravity_coeff * ctrl.hardware_lqr.gravity;
        let max_v = sim.max_voltage;
        let angle = theta.abs();

        // The duty-based wheel estimate rises before the arm moves. Flipping
        // on its magnitude every sample cancels the startup pulse. Use elapsed
        // time and allow for the measured delay before retrying at a reversal.
        if angle > PI - 0.18 && rate.abs() < 0.35 {
            self.hil_stall_s += dt;
            if self.hil_stall_s >= 0.160 {
                self.pfl_startup_sign = -self.pfl_startup_sign;
                self.hil_stall_s = 0.0;
            }
        } else {
            self.hil_stall_s = 0.0;
        }

        let voltage = if self.hil_stall_s > Self::HIL_STALL_DELAY_S {
            max_v * self.pfl_startup_sign
        } else if angle > 0.35 && angle < 1.15 && theta * rate < 0.0 {
            // A fixed speed cutoff brakes too early on the real climb. Track
            // the coasting speed to upright, braking only above the target.
            let coast = (2.0 * g * (1.0 - theta.cos()) / j).sqrt();
            let error = 0.96 * coast + 0.10 - rate.abs();
            theta.signum() * max_v * (error / 2.0).clamp(-1.0, 1.0)
        } else {
            let energy = self.compute_pendulum_energy(theta, rate, sim, ctrl);
            if angle <= 1.0 || energy >= 0.0 {
                return None;
            }
            let deficit = (-energy / (2.0 * g)).min(1.0);
            let sin_theta = theta.sin();
            let desired = Self::pfl_acceleration(sin_theta, rate, deficit, ctrl);
            // The nominal voltage drops below breakaway after the first kick.
            // On the Pico, add full drive at 20% of peak gravity torque and
            // fade this boost as the remaining energy deficit falls below 40%.
            let inverse = sin_theta - j / g * desired;
            let boost = max_v / 0.20 * (deficit / 0.40).min(1.0);
            let scale = q.r * g / (q.kt * q.n) + boost;
            let bemf = clamp_voltage(q.ke * q.n * wheel, max_v);
            clamp_voltage(bemf + scale * inverse, max_v)
        };
        Some(Self::taper_voltage(voltage, angle, wheel.abs(), ctrl))
    }

    fn compute_pfl_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let q = self.ensure_derived(sim_params);
        let max_v = sim_params.max_voltage;
        let g_eff = q.gravity_coeff * ctrl_params.hardware_lqr.gravity.clamp(0.5, 1.5);

        let e_pendulum = self.compute_pendulum_energy(theta, theta_dot, sim_params, ctrl_params);
        let sin_theta = theta.sin();
        if sin_theta.abs() < 0.18 && theta.abs() > PI - 0.18 && theta_dot.abs() < 0.35 {
            self.pfl_stall_ticks += 1;
            if self.pfl_stall_ticks >= 160
                || phi_dot.abs() > 0.4 * ctrl_params.swing_up_max_wheel_speed
            {
                self.pfl_startup_sign = -self.pfl_startup_sign;
                self.pfl_stall_ticks = 2;
            }
            if self.pfl_stall_ticks >= 2 {
                return clamp_voltage(max_v * self.pfl_startup_sign, max_v);
            }
        } else {
            self.pfl_stall_ticks = 0;
        }

        let e_norm = (-e_pendulum / (2.0 * g_eff.abs().max(1e-6))).clamp(0.0, 1.0);
        let theta_ddot_des = Self::pfl_acceleration(sin_theta, theta_dot, e_norm, ctrl_params);
        if q.m12.abs() < 1e-12 {
            return 0.0;
        }
        let phi_ddot_req = (g_eff * sin_theta - q.m11 * theta_ddot_des) / q.m12;
        let tau_m = (q.m12 * theta_ddot_des + q.m22 * phi_ddot_req) / q.n;
        let mut voltage = q.r * (tau_m / q.kt) + q.ke * q.n * phi_dot;
        let v_bemf = (q.ke * q.n * phi_dot).clamp(-max_v, max_v);

        if theta.abs() < 1.65 && theta * theta_dot < 0.0 {
            let climb_fade = ((1.65 - theta.abs()) / 0.35).clamp(0.0, 1.0);
            let j_pend = (q.m11 - q.m12).max(q.i_p);
            let v_ballistic =
                (2.0 * g_eff.abs() * (1.0 - theta.cos()).max(0.0) / j_pend).sqrt();
            let v_coast = 0.85 * v_ballistic + 0.20;
            let excess = (theta_dot.abs() - v_coast).max(0.0);
            if excess > 0.0 {
                // Blend smoothly across zero-torque v_bemf before applying proportional braking.
                let pump_keep = (1.0 - excess / 0.22).clamp(0.0, 1.0);
                let brake_frac = ((excess - 0.15) / 0.80).clamp(0.0, 1.0);
                let brake_target = v_bemf + (max_v * theta_dot.signum() - v_bemf) * brake_frac;
                let damped = brake_target + (voltage - v_bemf) * pump_keep;
                voltage += (damped - voltage) * climb_fade;
            }
        }
        if e_pendulum > 0.0 && (theta * theta_dot < 0.0 || theta.abs() > 1.0) {
            let below_frac = ((theta.abs() - 1.35) / 1.2).clamp(0.0, 1.0);
            let min_excess = 0.12 * g_eff.abs() * below_frac;
            let excess_e = (e_pendulum - min_excess).max(0.0);
            if excess_e > 0.0 {
                let e_scale = (excess_e / (0.28 * g_eff.abs().max(1e-6))).clamp(0.0, 1.0);
                let brake_target = max_v * theta_dot.signum();
                voltage += (brake_target - voltage) * e_scale;
            }
        }

        let headroom_w = (0.24 * ctrl_params.swing_up_max_wheel_speed).max(5.0);
        if theta.abs() < 0.42 && phi_dot.abs() > headroom_w - 3.0 && voltage * phi_dot > 0.0 {
            let angle_fade = ((0.42 - theta.abs()) / 0.12).clamp(0.0, 1.0);
            let keep = ((headroom_w - phi_dot.abs()) / 3.0).clamp(0.0, 1.0);
            let scale = 1.0 - angle_fade * (1.0 - keep);
            voltage = v_bemf + (voltage - v_bemf) * scale;
        }
        clamp_voltage(voltage, max_v)
    }

    fn compute_energy_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let q = self.ensure_derived(sim_params);
        let max_v = sim_params.max_voltage;
        let max_wheel_speed = ctrl_params.swing_up_max_wheel_speed;

        let e_pendulum = self.compute_pendulum_energy(theta, theta_dot, sim_params, ctrl_params);
        let e_error = -e_pendulum;
        let gain = ctrl_params.energy_swing_up_gain;

        if e_error < 0.0 {
            let excess_scale = (1.0 + e_error.abs() / q.gravity_coeff.abs().max(1e-6)).min(4.0);
            let brake_gain = gain * 0.8 * excess_scale;
            let tau_wheel_des = brake_gain * theta_dot;
            let i_a_des = tau_wheel_des / (q.n * q.kt);
            let voltage = q.r * i_a_des + q.ke * q.n * phi_dot;
            return clamp_voltage(voltage, max_v);
        }

        let mut v_energy = -gain * e_error * phi_dot;

        if phi_dot.abs() < Self::PHI_DOT_EXCITATION_THRESHOLD {
            let excitation_amp = Self::EXCITATION_FRACTION * max_v;
            let sin_th = theta.sin();
            let excitation_dir = if sin_th.abs() > 1e-6 {
                1.0_f64.copysign(sin_th)
            } else {
                1.0
            };
            v_energy += excitation_amp * excitation_dir;
        }

        let abs_phi_dot = phi_dot.abs();
        let taper_start = 0.6 * max_wheel_speed;
        if abs_phi_dot > taper_start {
            let scale = ((max_wheel_speed - abs_phi_dot) / (max_wheel_speed - taper_start)).max(0.0);
            v_energy *= scale;
        }

        clamp_voltage(v_energy, max_v)
    }

    fn compute_zero_velocity_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let max_v = sim_params.max_voltage;
        let max_wheel_speed = ctrl_params.swing_up_max_wheel_speed;

        let prev = self.prev_theta_dot;
        self.prev_theta_dot = theta_dot;
        let crossed = (prev > 0.0 && theta_dot <= 0.0) || (prev < 0.0 && theta_dot >= 0.0);

        if crossed && theta.abs() > 0.05 {
            let e_pendulum = self.compute_pendulum_energy(theta, theta_dot, sim_params, ctrl_params);
            let e_error = -e_pendulum;
            if e_error > 0.0 {
                let impulse_dir = 1.0_f64.copysign(theta);
                let duration = ctrl_params.zero_velocity_impulse_duration;
                self.impulse_steps_remaining = ((duration / sim_params.time_step) as usize).max(1);
                self.impulse_voltage = impulse_dir * max_v;
            } else {
                self.impulse_steps_remaining = 0;
                self.impulse_voltage = 0.0;
            }
        }

        if self.impulse_steps_remaining > 0 {
            self.impulse_steps_remaining -= 1;
            if phi_dot.abs() > 0.9 * max_wheel_speed {
                self.impulse_steps_remaining = 0;
                return 0.0;
            }
            return clamp_voltage(self.impulse_voltage, max_v);
        }

        0.0
    }

    pub fn compute_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        current: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let max_wheel_speed = ctrl_params.swing_up_max_wheel_speed;
        let abs_phi_dot = phi_dot.abs();

        if abs_phi_dot > 1.5 * max_wheel_speed {
            return 0.0;
        }

        if self.balance_mode != BalanceMode::None && Self::is_near_upright(theta, theta_dot, ctrl_params) {
            if let Some(lqr) = &mut self.lqr {
                return lqr.compute_voltage(theta, theta_dot, phi_dot, current, sim_params, ctrl_params);
            }
            if let Some(pid) = &mut self.pid {
                return pid.compute_voltage(theta, theta_dot, sim_params, ctrl_params);
            }
        }

        let upright_thresh = ctrl_params.upright_angle_threshold;
        let velocity_limit = ctrl_params.upright_velocity_threshold;
        let e_pendulum = self.compute_pendulum_energy(theta, theta_dot, sim_params, ctrl_params);

        if ctrl_params.swing_up_method != SwingUpMethod::Pfl
            && e_pendulum > 0.0
            && theta_dot.abs() > velocity_limit
        {
            let brake_scale =
                ((theta_dot.abs() - velocity_limit) / velocity_limit.max(0.5) + 0.3).min(1.0);
            let brake_voltage = (brake_scale * sim_params.max_voltage).copysign(theta_dot);
            return clamp_voltage(brake_voltage, sim_params.max_voltage);
        }

        if theta.abs() < 3.0 * upright_thresh && theta_dot.abs() > 2.0 * velocity_limit {
            let brake_scale =
                ((theta_dot.abs() - 2.0 * velocity_limit) / velocity_limit.max(0.5) + 0.5).min(1.0);
            let brake_voltage = (brake_scale * sim_params.max_voltage).copysign(theta_dot);
            return clamp_voltage(brake_voltage, sim_params.max_voltage);
        }

        if abs_phi_dot >= max_wheel_speed {
            return 0.0;
        }

        let voltage = match ctrl_params.swing_up_method {
            SwingUpMethod::Pfl => {
                self.compute_pfl_voltage(theta, theta_dot, phi_dot, sim_params, ctrl_params)
            }
            SwingUpMethod::ZeroVelocity => self.compute_zero_velocity_voltage(
                theta,
                theta_dot,
                phi_dot,
                sim_params,
                ctrl_params,
            ),
            SwingUpMethod::Energy => {
                self.compute_energy_voltage(theta, theta_dot, phi_dot, sim_params, ctrl_params)
            }
        };

        Self::taper_voltage(voltage, theta.abs(), abs_phi_dot, ctrl_params)
    }

    fn taper_voltage(
        mut voltage: f64,
        angle: f64,
        abs_phi_dot: f64,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let upright_thresh = ctrl_params.upright_angle_threshold;
        let max_wheel_speed = ctrl_params.swing_up_max_wheel_speed;
        if angle < upright_thresh {
            voltage *= angle / upright_thresh.max(1e-9);
        }

        let taper_threshold = 0.8 * max_wheel_speed;
        if abs_phi_dot > taper_threshold {
            let scale = (max_wheel_speed - abs_phi_dot) / (max_wheel_speed - taper_threshold);
            voltage *= scale;
        }

        voltage
    }
}

#[derive(Debug, Clone, Default)]
pub struct SlidingModeController;

impl SlidingModeController {
    pub fn compute_voltage(
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) -> f64 {
        let s = ctrl_params.smc_c1 * theta
            + ctrl_params.smc_c2 * theta_dot
            + ctrl_params.smc_c3 * phi_dot;
        let s_norm = s / ctrl_params.smc_boundary;
        let sat_val = if s_norm.abs() <= 1.0 {
            s_norm
        } else if s_norm > 0.0 {
            1.0
        } else {
            -1.0
        };
        let v = -ctrl_params.smc_k * sat_val - ctrl_params.smc_eta * s;
        clamp_voltage(v, sim_params.max_voltage)
    }
}

/// Continuous dead zone on angle. Velocity damping and wheel unloading
/// stay active across zero, including when the pendulum crosses vertical.
pub struct DeadbandController;

impl DeadbandController {
    pub fn voltage(angle: f64, rate: f64, wheel: f64, p: &ControlParameters, max_v: f64) -> f64 {
        let tilt = (angle.abs() - p.db_band_deg.to_radians()).max(0.0).copysign(angle);
        clamp_voltage(p.db_angle_gain * tilt + p.db_rate_gain * rate + p.db_wheel_gain * wheel, max_v)
    }
}

pub struct ControllerManager {
    sim_params: SimulationParameters,
    ctrl_params: ControlParameters,
    mode: ControlMode,
    manual_voltage: Option<f64>,
    pid: PIDController,
    lqr: LQRController,
    lqi: LqiController,
    mpc: MpcController,
    swing_up: SwingUpBalanceController,
    swing_up_lqr: SwingUpBalanceController,
    swing_up_pid: SwingUpBalanceController,
}

impl ControllerManager {
    pub fn new(sim_params: SimulationParameters, ctrl_params: ControlParameters) -> Self {
        Self {
            sim_params,
            ctrl_params,
            mode: ControlMode::None,
            manual_voltage: None,
            pid: PIDController::default(),
            lqr: LQRController::default(),
            lqi: LqiController::default(),
            mpc: MpcController::default(),
            swing_up: SwingUpBalanceController::new(BalanceMode::None),
            swing_up_lqr: SwingUpBalanceController::new(BalanceMode::Lqr),
            swing_up_pid: SwingUpBalanceController::new(BalanceMode::Pid),
        }
    }

    pub fn mode(&self) -> ControlMode {
        self.mode
    }

    pub fn control_params(&self) -> &ControlParameters {
        &self.ctrl_params
    }

    pub fn lqr_warning(&self) -> Option<&str> {
        self.lqr
            .warning()
            .or_else(|| self.lqi.warning())
            .or_else(|| self.mpc.warning())
            .or_else(|| self.swing_up_lqr.lqr_warning())
    }

    pub fn set_mode(&mut self, mode: ControlMode) {
        if mode != self.mode {
            self.mode = mode;
            self.reset_active();
        }
    }

    pub fn set_manual_voltage(&mut self, voltage: f64) {
        self.manual_voltage = Some(voltage);
    }

    pub fn update_control_params(&mut self, ctrl_params: ControlParameters) {
        self.ctrl_params = ctrl_params;
    }

    pub fn update_sim_params(&mut self, sim_params: SimulationParameters) {
        self.sim_params = sim_params;
    }

    pub fn reset(&mut self) {
        self.pid.reset();
        self.lqr.reset();
        self.lqi.reset();
        self.mpc.reset();
        self.swing_up.reset();
        self.swing_up_lqr.reset();
        self.swing_up_pid.reset();
        self.manual_voltage = None;
    }

    pub fn reset_active(&mut self) {
        match self.mode {
            ControlMode::Manual => self.manual_voltage = None,
            ControlMode::Pid => self.pid.reset(),
            ControlMode::Lqr => self.lqr.reset(),
            ControlMode::Lqi => self.lqi.reset(),
            ControlMode::Mpc => self.mpc.reset(),
            ControlMode::EnergySwingUp | ControlMode::SwingUp => self.swing_up.reset(),
            ControlMode::SwingUpLqr => self.swing_up_lqr.reset(),
            ControlMode::SwingUpPid => self.swing_up_pid.reset(),
            ControlMode::None | ControlMode::SlidingMode | ControlMode::Deadband => {}
        }
    }

    pub(crate) fn is_swing_up(&self) -> bool {
        matches!(
            self.mode,
            ControlMode::EnergySwingUp
                | ControlMode::SwingUp
                | ControlMode::SwingUpLqr
                | ControlMode::SwingUpPid
        )
    }

    pub(crate) fn uses_pfl(&self) -> bool {
        self.is_swing_up() && self.ctrl_params.swing_up_method == SwingUpMethod::Pfl
    }

    /// Hardware has an estimated wheel rate and no current measurement.
    /// PFL needs the full estimate for back EMF throughout the swing. Keep
    /// balance feedback scaling separate from the inverse motor model.
    pub fn compute_hil_voltage(
        &mut self,
        theta: f64,
        rate: f64,
        wheel: f64,
        in_upright: bool,
        dt: f64,
    ) -> f64 {
        let pfl = self.uses_pfl();
        if pfl {
            let swing = match self.mode {
                ControlMode::SwingUpLqr => &mut self.swing_up_lqr,
                ControlMode::SwingUpPid => &mut self.swing_up_pid,
                _ => &mut self.swing_up,
            };
            if let Some(v) =
                swing.hil_pfl_voltage(theta, rate, wheel, dt, &self.sim_params, &self.ctrl_params)
            {
                return v;
            }
        }
        let feedback = if self.mode == ControlMode::Deadband {
            wheel
        } else if in_upright {
            let gain = if matches!(self.mode, ControlMode::Lqr | ControlMode::SwingUpLqr) {
                self.ctrl_params.hardware_lqr.wheel
            } else {
                0.45
            };
            gain * wheel
        } else if pfl || (self.mode == ControlMode::SwingUpLqr && theta.abs() < 0.85) {
            wheel
        } else {
            0.0
        };
        self.compute_voltage(theta, rate, feedback, 0.0)
    }

    pub fn compute_voltage(
        &mut self,
        theta: f64,
        theta_dot: f64,
        phi_dot: f64,
        current: f64,
    ) -> f64 {
        if phi_dot.abs() > self.ctrl_params.swing_up_max_wheel_speed {
            return 0.0;
        }

        match self.mode {
            ControlMode::None => 0.0,
            ControlMode::Manual => {
                let v = self.manual_voltage.unwrap_or(self.ctrl_params.manual_voltage);
                clamp_voltage(v, self.sim_params.max_voltage)
            }
            ControlMode::Pid => {
                self.pid
                    .compute_voltage(theta, theta_dot, &self.sim_params, &self.ctrl_params)
            }
            ControlMode::Deadband => DeadbandController::voltage(
                theta, theta_dot, phi_dot, &self.ctrl_params, self.sim_params.max_voltage,
            ),
            ControlMode::Lqr => self.lqr.compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                current,
                &self.sim_params,
                &self.ctrl_params,
            ),
            ControlMode::Lqi => self.lqi.compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                current,
                &self.sim_params,
                &self.ctrl_params,
            ),
            ControlMode::Mpc => self.mpc.compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                current,
                &self.sim_params,
                &self.ctrl_params,
            ),
            ControlMode::EnergySwingUp | ControlMode::SwingUp => self.swing_up.compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                current,
                &self.sim_params,
                &self.ctrl_params,
            ),
            ControlMode::SwingUpLqr => self.swing_up_lqr.compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                current,
                &self.sim_params,
                &self.ctrl_params,
            ),
            ControlMode::SwingUpPid => self.swing_up_pid.compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                current,
                &self.sim_params,
                &self.ctrl_params,
            ),
            ControlMode::SlidingMode => SlidingModeController::compute_voltage(
                theta,
                theta_dot,
                phi_dot,
                &self.sim_params,
                &self.ctrl_params,
            ),
        }
    }
}

#[cfg(test)]
mod deadband_tests {
    use super::*;
    use crate::simulation::Simulation;

    #[test]
    fn deadband_preserves_rate_and_wheel_feedback() {
        let p = SimulationParameters::default();
        let mut c = ControlParameters::default();
        c.db_band_deg = 0.25;
        c.db_angle_gain = 100.;
        c.db_rate_gain = 10.;
        c.db_wheel_gain = 0.4;
        let mut ctrl = ControllerManager::new(p, c);
        ctrl.set_mode(ControlMode::Deadband);
        for sign in [-1., 1.] {
            let small = sign * 0.2_f64.to_radians();
            assert_eq!(ctrl.compute_voltage(small, 0., 0., 0.), 0.);
            assert_eq!(ctrl.compute_voltage(small, sign * 0.1, 5., 0.), sign + 2.);
            let v = ctrl.compute_voltage(sign * 0.75_f64.to_radians(), 0., 0., 0.);
            assert!((v - sign * 100. * 0.5_f64.to_radians()).abs() < 1e-10);
            assert_eq!(ctrl.compute_voltage(sign, 0., 0., 0.), sign * 12.);
        }
    }

    #[test]
    fn balance_with_ideal_velocity() {
        let p = SimulationParameters::default();
        let mut sim = Simulation::new(p.clone()).unwrap();
        let mut ctrl = ControllerManager::new(p, Default::default());
        ctrl.set_mode(ControlMode::Deadband);
        for i in 0..10000 {
            let s = *sim.state();
            let v = ctrl.compute_voltage(s[0], s[1], s[3], s[4]);
            sim.step(v, 0.);
            if i > 1500 {
                assert!(s[0].abs() < 0.5_f64.to_radians(), "{i}: {s:?}");
            }
        }
    }
}
