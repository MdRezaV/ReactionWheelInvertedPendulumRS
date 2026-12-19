use nalgebra::{DMatrix, DVector, Matrix4, Vector4};

use crate::lqr::{build_lqr_matrices, solve_continuous_are};
use crate::models::{ControlParameters, SimulationParameters};

/// Finite-horizon constrained Model Predictive Controller (MPC) for the
/// linearized reaction wheel inverted pendulum.
///
/// Discretizes (A, B) at `mpc_dt`, precomputes the condensed QP matrices
///   min_u  0.5 u^T H u + (F x)^T u   s.t.  |u_k| <= max_voltage
/// with terminal cost P from CARE, and solves via warm-started FISTA.
#[derive(Debug, Clone)]
pub struct MpcController {
    h_mat: Option<DMatrix<f64>>,
    f_mat: Option<DMatrix<f64>>,
    lipschitz: f64,
    horizon: usize,
    prev_u: Vec<f64>,
    y: Vec<f64>,
    grad: Vec<f64>,
    grad_const: DVector<f64>,
    warning: Option<String>,
    last_sim: Option<SimulationParameters>,
    last_ctrl: Option<ControlParameters>,
}

impl Default for MpcController {
    fn default() -> Self {
        Self {
            h_mat: None,
            f_mat: None,
            lipschitz: 1.0,
            horizon: 0,
            prev_u: Vec::new(),
            y: Vec::new(),
            grad: Vec::new(),
            grad_const: DVector::zeros(0),
            warning: None,
            last_sim: None,
            last_ctrl: None,
        }
    }
}

impl MpcController {
    pub fn reset(&mut self) {
        self.prev_u.fill(0.0);
        self.warning = None;
    }

    pub fn warning(&self) -> Option<&str> {
        self.warning.as_deref()
    }

    fn discretize(a: &Matrix4<f64>, b: &Vector4<f64>, dt: f64) -> (Matrix4<f64>, Vector4<f64>) {
        // Scaling-and-squaring matrix exponential for stiff electro-mechanical A
        let norm_a_dt = a.norm() * dt;
        let mut k_pow: u32 = 0;
        while norm_a_dt / ((1u64 << k_pow) as f64) > 0.25 && k_pow < 16 {
            k_pow += 1;
        }
        let sub_dt = dt / ((1u64 << k_pow) as f64);

        let eye = Matrix4::<f64>::identity();
        let mut ad = eye;
        let mut bd_mat = eye * sub_dt;
        let mut a_pow = eye;
        let mut fact = 1.0;

        for k in 1..=6 {
            a_pow = a_pow * a * sub_dt;
            fact *= k as f64;
            ad += a_pow / fact;
            bd_mat += (a_pow * sub_dt) / (fact * (k + 1) as f64);
        }
        let mut bd = bd_mat * b;

        for _ in 0..k_pow {
            bd = (eye + ad) * bd;
            ad = ad * ad;
        }
        (ad, bd)
    }

    fn rebuild(
        &mut self,
        sim_params: &SimulationParameters,
        ctrl_params: &ControlParameters,
    ) {
        let horizon = ctrl_params.mpc_horizon.clamp(5, 40);
        let dt = ctrl_params.mpc_dt.clamp(0.002, 0.05);
        if self.horizon != horizon {
            self.horizon = horizon;
            self.prev_u.resize(horizon, 0.0);
            self.y.resize(horizon, 0.0);
            self.grad.resize(horizon, 0.0);
            self.grad_const = DVector::zeros(horizon);
        }

        let (a, b) = match build_lqr_matrices(sim_params) {
            Ok(m) => m,
            Err(e) => {
                self.h_mat = None;
                self.warning = Some(format!("MPC linearization failed: {e}"));
                return;
            }
        };

        let q = Matrix4::from_diagonal(&Vector4::new(
            ctrl_params.lqr_q_theta,
            ctrl_params.lqr_q_theta_dot,
            ctrl_params.lqr_q_phi_dot,
            ctrl_params.lqr_q_current,
        ));
        let r_val = ctrl_params.lqr_r.max(1e-6);

        let p_term = match solve_continuous_are(&a, &b, &q, r_val) {
            Ok(p) => p,
            Err(_) => q * 10.0,
        };

        let (ad, bd) = Self::discretize(&a, &b, dt);

        // Prediction matrices: X = S_x * x0 + S_u * U
        // X has N blocks of 4 rows: x_1, ..., x_N
        let mut sx = DMatrix::<f64>::zeros(4 * horizon, 4);
        let mut su = DMatrix::<f64>::zeros(4 * horizon, horizon);

        let mut a_pow = ad;
        for i in 0..horizon {
            sx.view_mut((4 * i, 0), (4, 4)).copy_from(&a_pow);
            a_pow = ad * a_pow;
        }

        // Fill S_u column-by-column: row block i, col j = A_d^{i-j} B_d for j <= i
        for j in 0..horizon {
            let mut cur = bd;
            for i in j..horizon {
                for r in 0..4 {
                    su[(4 * i + r, j)] = cur[r];
                }
                cur = ad * cur;
            }
        }

        // Block-diagonal Q_bar = diag(Q*dt, ..., Q*dt, P)
        let mut q_bar = DMatrix::<f64>::zeros(4 * horizon, 4 * horizon);
        let q_step = q * dt;
        for i in 0..(horizon - 1) {
            q_bar.view_mut((4 * i, 4 * i), (4, 4)).copy_from(&q_step);
        }
        q_bar
            .view_mut((4 * (horizon - 1), 4 * (horizon - 1)), (4, 4))
            .copy_from(&p_term);

        let r_bar = DMatrix::<f64>::identity(horizon, horizon) * (r_val * dt);

        // H = S_u^T Q_bar S_u + R_bar (symmetrized)
        let h_raw = su.transpose() * &q_bar * &su + r_bar;
        let h_mat = 0.5 * (&h_raw + h_raw.transpose());
        let f_mat = su.transpose() * &q_bar * &sx;

        // Estimate largest eigenvalue (Lipschitz constant) via Gershgorin / Frobenius bound
        let mut max_row_sum = 0.0_f64;
        for i in 0..horizon {
            let mut row_sum = 0.0;
            for j in 0..horizon {
                row_sum += h_mat[(i, j)].abs();
            }
            if row_sum > max_row_sum {
                max_row_sum = row_sum;
            }
        }

        if !max_row_sum.is_finite() || max_row_sum <= 0.0 {
            self.h_mat = None;
            self.warning = Some("MPC QP matrix has invalid norm".to_string());
            return;
        }

        self.h_mat = Some(h_mat);
        self.f_mat = Some(f_mat);
        self.lipschitz = max_row_sum;
        self.warning = None;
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
        let changed = self.last_sim.as_ref() != Some(sim_params)
            || self.last_ctrl.as_ref() != Some(ctrl_params);
        if self.h_mat.is_none() || changed {
            self.rebuild(sim_params, ctrl_params);
            self.last_sim = Some(sim_params.clone());
            self.last_ctrl = Some(ctrl_params.clone());
        }

        let (Some(h_mat), Some(f_mat)) = (&self.h_mat, &self.f_mat) else {
            return 0.0;
        };

        let n = self.horizon;
        let max_v = sim_params.max_voltage;
        let x0 = Vector4::new(theta, theta_dot, phi_dot, current);
        self.grad_const.gemv(1.0, f_mat, &x0, 0.0);

        // Shift the warm start in place, repeating the last control input.
        let u = &mut self.prev_u;
        u.copy_within(1..n, 0);
        for (ui, yi) in u.iter_mut().zip(self.y.iter_mut()) {
            *ui = ui.clamp(-max_v, max_v);
            *yi = *ui;
        }

        let inv_l = 1.0 / self.lipschitz;
        let mut t_fista = 1.0_f64;
        let y = self.y.as_mut_slice();
        let grad = self.grad.as_mut_slice();
        let offset = self.grad_const.as_slice();

        // Keep the full iteration count. All scratch space is reused across
        // iterations and controller ticks, including during live simulation.
        for _ in 0..25 {
            // H is column-major. Accumulate H*y with contiguous loads even
            // for the small dynamic horizons used in the desktop dev build.
            grad.fill(0.0);
            for (col, &weight) in h_mat.as_slice().chunks_exact(n).zip(y.iter()) {
                for (g, &h) in grad.iter_mut().zip(col) {
                    *g += h * weight;
                }
            }
            let t_next = 0.5 * (1.0 + (1.0 + 4.0 * t_fista * t_fista).sqrt());
            let beta = (t_fista - 1.0) / t_next;
            for i in 0..n {
                let next = (y[i] - inv_l * (grad[i] + offset[i])).clamp(-max_v, max_v);
                y[i] = next + beta * (next - u[i]);
                u[i] = next;
            }
            t_fista = t_next;
        }

        u[0].clamp(-max_v, max_v)
    }
}
