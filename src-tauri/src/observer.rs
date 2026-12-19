use std::f64::consts::PI;

use nalgebra::{DMatrix, DVector, Matrix2, Matrix4, SMatrix, Vector2, Vector4};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use crate::lqr::{build_lqr_matrices, solve_continuous_are_dyn};
use crate::models::{ObserverConfig, ObserverMode, SimulationParameters};
use crate::plant::effective_plant;
use crate::simulation::wrap_angle;

/// Simulates realistic quantized + noisy sensor measurements and runs either
/// a steady-state Luenberger (Kalman-Bucy) observer or a 4-state Extended
/// Kalman Filter (EKF) estimating [theta, theta_dot, phi_dot, i_a] from
/// measured [theta_meas, i_a_meas] (no direct velocity sensor!).
pub struct StateObserver {
    x_hat: Vector4<f64>,
    p_cov: Matrix4<f64>,
    l_gain: Option<SMatrix<f64, 4, 2>>,
    last_sim: Option<SimulationParameters>,
    last_cfg: Option<ObserverConfig>,
    rng: StdRng,
}

impl StateObserver {
    pub fn new() -> Self {
        Self {
            x_hat: Vector4::zeros(),
            p_cov: Matrix4::identity() * 0.05,
            l_gain: None,
            last_sim: None,
            last_cfg: None,
            rng: StdRng::from_entropy(),
        }
    }

    pub fn reset(&mut self, theta0: f64, theta_dot0: f64, phi_dot0: f64, i0: f64) {
        self.x_hat = Vector4::new(theta0, theta_dot0, phi_dot0, i0);
        self.p_cov = Matrix4::identity() * 0.05;
    }

    pub fn estimated_state(&self) -> [f64; 4] {
        [self.x_hat[0], self.x_hat[1], self.x_hat[2], self.x_hat[3]]
    }

    fn gauss(&mut self, std: f64) -> f64 {
        if std <= 0.0 {
            return 0.0;
        }
        let u1: f64 = self.rng.gen::<f64>().max(1e-12);
        let u2: f64 = self.rng.gen::<f64>();
        std * (-2.0_f64 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }

    fn quantize(val: f64, bits: u32) -> f64 {
        if bits == 0 || bits >= 24 {
            return val;
        }
        let step = (2.0 * PI) / ((1u64 << bits) as f64);
        (val / step).round() * step
    }

    fn ensure_luenberger_gain(&mut self, sim: &SimulationParameters, cfg: &ObserverConfig) {
        let changed = self.last_sim.as_ref() != Some(sim) || self.last_cfg.as_ref() != Some(cfg);
        if !changed && self.l_gain.is_some() {
            return;
        }
        self.last_sim = Some(sim.clone());
        self.last_cfg = Some(cfg.clone());

        if let Ok((a4, _)) = build_lqr_matrices(sim) {
            // Dual CARE for (A^T, C^T) where C measures [theta, i_a]
            let a_t = DMatrix::from_column_slice(4, 4, a4.transpose().as_slice());
            let mut c_t = DMatrix::<f64>::zeros(4, 2);
            c_t[(0, 0)] = 1.0; // theta
            c_t[(3, 1)] = 1.0; // current

            let q_proc = DMatrix::from_diagonal(&DVector::from_column_slice(&[
                0.01, 2.0, 5.0, 1.0,
            ]));
            let r_meas = DMatrix::from_diagonal(&DVector::from_column_slice(&[
                cfg.theta_noise_std.max(1e-4).powi(2),
                0.01_f64.powi(2),
            ]));

            if let Ok(p_obs) = solve_continuous_are_dyn(&a_t, &c_t, &q_proc, &r_meas) {
                let r_inv = r_meas.try_inverse().unwrap();
                let l_dyn = &p_obs * &c_t * r_inv;
                let mut l = SMatrix::<f64, 4, 2>::zeros();
                for r in 0..4 {
                    for c in 0..2 {
                        l[(r, c)] = l_dyn[(r, c)];
                    }
                }
                self.l_gain = Some(l);
                return;
            }
        }
        // Safe fallback gain if CARE fails
        self.l_gain = Some(SMatrix::<f64, 4, 2>::new(
            25.0, 0.0,
            150.0, 0.0,
            -20.0, 0.0,
            0.0, 30.0,
        ));
    }

    fn dynamics_4(x: &Vector4<f64>, voltage: f64, sim: &SimulationParameters) -> Vector4<f64> {
        let q = effective_plant(sim);
        let theta = x[0];
        let theta_dot = x[1];
        let phi_dot = x[2];
        let i_a = x[3];
        let v = voltage.clamp(-sim.max_voltage, sim.max_voltage);

        let tau_w = q.n * q.kt * i_a;
        let f1 = q.gravity_coeff * theta.sin() - tau_w - q.b * theta_dot;
        let f2 = tau_w - q.b_w_eff * phi_dot;
        let det = q.m11 * q.m22 - q.m12 * q.m12;

        Vector4::new(
            theta_dot,
            (q.m22 * f1 - q.m12 * f2) / det,
            (q.m11 * f2 - q.m12 * f1) / det,
            (v - q.r * i_a - q.ke * q.n * phi_dot) / q.l,
        )
    }

    /// Advance observer by dt using true state to synthesize noisy/quantized sensor readings.
    pub fn step(
        &mut self,
        true_state: &[f64; 5],
        voltage: f64,
        sim: &SimulationParameters,
        cfg: &ObserverConfig,
    ) {
        if cfg.mode == ObserverMode::None {
            return;
        }
        let dt = sim.time_step;

        // Synthesize noisy, quantized sensor measurement y = [theta_meas, i_a_meas]
        let theta_meas = wrap_angle(
            Self::quantize(true_state[0], cfg.encoder_bits) + self.gauss(cfg.theta_noise_std),
        );
        let i_meas = true_state[4] + self.gauss(0.005);
        let y = Vector2::new(theta_meas, i_meas);

        match cfg.mode {
            ObserverMode::Luenberger => {
                self.ensure_luenberger_gain(sim, cfg);
                let l = self.l_gain.unwrap();
                let sub_steps = 4;
                let sub_dt = dt / (sub_steps as f64);
                for _ in 0..sub_steps {
                    let y_hat = Vector2::new(self.x_hat[0], self.x_hat[3]);
                    let innov = Vector2::new(wrap_angle(y[0] - y_hat[0]), y[1] - y_hat[1]);
                    let dx = Self::dynamics_4(&self.x_hat, voltage, sim) + l * innov;
                    self.x_hat += dx * sub_dt;
                    self.x_hat[0] = wrap_angle(self.x_hat[0]);
                }
            }
            ObserverMode::Ekf => {
                // Sub-stepped RK2 prediction for stiff electrical dynamics (R/L)
                let sub_steps = 4;
                let sub_dt = dt / (sub_steps as f64);
                let mut x_pred = self.x_hat;
                let mut f_total = Matrix4::identity();
                let q = effective_plant(sim);
                let det = q.m11 * q.m22 - q.m12 * q.m12;

                for _ in 0..sub_steps {
                    let k1 = Self::dynamics_4(&x_pred, voltage, sim);
                    let mid = x_pred + k1 * (0.5 * sub_dt);
                    let k2 = Self::dynamics_4(&mid, voltage, sim);
                    x_pred += k2 * sub_dt;
                    x_pred[0] = wrap_angle(x_pred[0]);

                    let cos_th = x_pred[0].cos();
                    let a_lin = Matrix4::new(
                        0.0,
                        1.0,
                        0.0,
                        0.0,
                        q.m22 * q.gravity_coeff * cos_th / det,
                        -q.m22 * q.b / det,
                        q.m12 * q.b_w_eff / det,
                        -(q.m22 + q.m12) * q.n * q.kt / det,
                        -q.m12 * q.gravity_coeff * cos_th / det,
                        q.m12 * q.b / det,
                        -q.m11 * q.b_w_eff / det,
                        (q.m11 + q.m12) * q.n * q.kt / det,
                        0.0,
                        0.0,
                        -q.ke * q.n / q.l,
                        -q.r / q.l,
                    );
                    f_total = (Matrix4::identity() + a_lin * sub_dt) * f_total;
                }

                let q_cov = Matrix4::from_diagonal(&Vector4::new(1e-7, 1e-3, 5e-3, 1e-4)) * dt;
                let p_pred = f_total * self.p_cov * f_total.transpose() + q_cov;

                // Measurement matrix H (2x4) observing [theta, i_a]
                let h_mat = SMatrix::<f64, 2, 4>::new(
                    1.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 1.0,
                );
                let r_cov = Matrix2::new(
                    cfg.theta_noise_std.max(1e-4).powi(2) + 1e-7,
                    0.0,
                    0.0,
                    0.005_f64.powi(2) + 1e-6,
                );

                let s_mat = h_mat * p_pred * h_mat.transpose() + r_cov;
                if let Some(s_inv) = s_mat.try_inverse() {
                    let k_gain = p_pred * h_mat.transpose() * s_inv;
                    let innov = Vector2::new(wrap_angle(y[0] - x_pred[0]), y[1] - x_pred[3]);
                    self.x_hat = x_pred + k_gain * innov;
                    self.x_hat[0] = wrap_angle(self.x_hat[0]);

                    // Joseph form covariance update
                    let i_kh = Matrix4::identity() - k_gain * h_mat;
                    self.p_cov = i_kh * p_pred * i_kh.transpose() + k_gain * r_cov * k_gain.transpose();
                } else {
                    self.x_hat = x_pred;
                    self.x_hat[0] = wrap_angle(self.x_hat[0]);
                    self.p_cov = p_pred;
                }
            }
            ObserverMode::None => {}
        }
    }
}
