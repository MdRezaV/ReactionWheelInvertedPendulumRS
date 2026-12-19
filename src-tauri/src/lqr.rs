use std::collections::HashMap;

use nalgebra::{DMatrix, Matrix4, SMatrix, Vector4};

use crate::models::SimulationParameters;
use crate::plant::effective_plant;

/// Generalized n x n Continuous-Time Algebraic Riccati Equation solver:
///   A^T P + P A - P B R^{-1} B^T P + Q = 0
/// Uses 2n x 2n Hamiltonian Matrix Sign Function iteration with Frobenius scaling
/// and SVD least-squares extraction.
pub fn solve_continuous_are_dyn(
    a: &DMatrix<f64>,
    b: &DMatrix<f64>,
    q: &DMatrix<f64>,
    r: &DMatrix<f64>,
) -> Result<DMatrix<f64>, String> {
    let n = a.nrows();
    if a.ncols() != n || q.nrows() != n || q.ncols() != n || b.nrows() != n {
        return Err("CARE dimension mismatch".to_string());
    }
    let r_inv = r
        .clone()
        .try_inverse()
        .ok_or_else(|| "CARE R matrix is singular".to_string())?;
    let g = b * &r_inv * b.transpose();

    let mut h = DMatrix::<f64>::zeros(2 * n, 2 * n);
    h.view_mut((0, 0), (n, n)).copy_from(a);
    h.view_mut((0, n), (n, n)).copy_from(&(-&g));
    h.view_mut((n, 0), (n, n)).copy_from(&(-q));
    h.view_mut((n, n), (n, n)).copy_from(&(-a.transpose()));

    let mut z = h;
    let mut converged = false;
    for _ in 0..120 {
        let z_inv = z
            .clone()
            .try_inverse()
            .ok_or_else(|| "Hamiltonian became singular during CARE solve".to_string())?;
        let norm_z = z.norm();
        let norm_z_inv = z_inv.norm();
        if norm_z == 0.0 || !norm_z.is_finite() || !norm_z_inv.is_finite() {
            return Err("Non-finite norm during CARE sign iteration".to_string());
        }
        let gamma = (norm_z_inv / norm_z).sqrt();
        let z_next = 0.5 * (gamma * &z + (1.0 / gamma) * &z_inv);
        let rel_diff = (&z_next - &z).norm() / z_next.norm().max(1e-12);
        z = z_next;
        if rel_diff < 1e-12 {
            converged = true;
            break;
        }
    }
    if !converged {
        return Err("CARE matrix sign iteration did not converge".to_string());
    }

    let eye = DMatrix::<f64>::identity(n, n);
    let s11 = z.view((0, 0), (n, n));
    let s12 = z.view((0, n), (n, n));
    let s21 = z.view((n, 0), (n, n));
    let s22 = z.view((n, n), (n, n));

    let mut lhs = DMatrix::<f64>::zeros(2 * n, n);
    let mut rhs = DMatrix::<f64>::zeros(2 * n, n);
    lhs.view_mut((0, 0), (n, n)).copy_from(&s12);
    lhs.view_mut((n, 0), (n, n)).copy_from(&(&s22 + &eye));
    rhs.view_mut((0, 0), (n, n)).copy_from(&(-(&s11 + &eye)));
    rhs.view_mut((n, 0), (n, n)).copy_from(&(-&s21));

    let svd = lhs.svd(true, true);
    let p_raw = svd
        .solve(&rhs, 1e-12)
        .map_err(|e| format!("SVD solve failed for CARE: {e}"))?;
    let p = 0.5 * (&p_raw + p_raw.transpose());

    if !p.iter().all(|v| v.is_finite()) {
        return Err("Non-finite entries in CARE solution P".to_string());
    }

    let residual = a.transpose() * &p + &p * a - &p * &g * &p + q;
    let rel_res = residual.norm() / (q.norm() + 1.0);
    if !rel_res.is_finite() || rel_res > 1e-3 {
        return Err(format!("CARE residual too large: {rel_res:.3e}"));
    }

    Ok(p)
}

/// Build 5-state augmented LQI matrices for [theta, theta_dot, phi_dot, i_a, int_theta].
/// int_theta_dot = theta.
pub fn build_lqi_matrices(
    sim_params: &SimulationParameters,
) -> Result<(DMatrix<f64>, DMatrix<f64>), String> {
    let (a4, b4) = build_lqr_matrices(sim_params)?;
    let mut a5 = DMatrix::<f64>::zeros(5, 5);
    a5.view_mut((0, 0), (4, 4)).copy_from(&a4);
    a5[(4, 0)] = 1.0;

    let mut b5 = DMatrix::<f64>::zeros(5, 1);
    b5.view_mut((0, 0), (4, 1)).copy_from(&b4);
    Ok((a5, b5))
}

pub fn solve_lqi_gain(
    sim_params: &SimulationParameters,
    q_diag: [f64; 5],
    r_val: f64,
) -> Result<[f64; 5], String> {
    let (a5, b5) = build_lqi_matrices(sim_params)?;
    let mut q5 = DMatrix::<f64>::zeros(5, 5);
    for (i, &w) in q_diag.iter().enumerate() {
        q5[(i, i)] = w.max(1e-9);
    }
    let r1 = DMatrix::from_element(1, 1, r_val.max(1e-9));
    let p5 = solve_continuous_are_dyn(&a5, &b5, &q5, &r1)?;
    let k_mat = (&b5.transpose() * &p5) / r_val;
    let mut k = [0.0; 5];
    for i in 0..5 {
        k[i] = k_mat[(0, i)];
        if !k[i].is_finite() {
            return Err("Non-finite LQI gain".to_string());
        }
    }
    Ok(k)
}

pub const DEFAULT_THETA_MAX: f64 = 0.15;
const THETA_MAX_FLOOR: f64 = 0.02;
const PHI_DOT_SPEED_FRACTION: f64 = 0.15;

/// Linearize the coupled electro-mechanical dynamics around upright (theta = 0).
/// State: [theta, theta_dot, phi_dot, i_a] with voltage input V.
pub fn build_lqr_matrices(
    sim_params: &SimulationParameters,
) -> Result<(Matrix4<f64>, Vector4<f64>), String> {
    let q = effective_plant(sim_params);
    let det = q.m11 * q.m22 - q.m12 * q.m12;
    if det <= 0.0 || !det.is_finite() {
        return Err(format!("Non-positive inertia determinant: {det:.6e}"));
    }

    let a = Matrix4::new(
        0.0,
        1.0,
        0.0,
        0.0,
        q.m22 * q.gravity_coeff / det,
        -q.m22 * q.b / det,
        q.m12 * q.b_w_eff / det,
        -(q.m22 + q.m12) * q.n * q.kt / det,
        -q.m12 * q.gravity_coeff / det,
        q.m12 * q.b / det,
        -q.m11 * q.b_w_eff / det,
        (q.m11 + q.m12) * q.n * q.kt / det,
        0.0,
        0.0,
        -q.ke * q.n / q.l,
        -q.r / q.l,
    );

    let b = Vector4::new(0.0, 0.0, 0.0, 1.0 / q.l);
    Ok((a, b))
}

/// Solve the Continuous-Time Algebraic Riccati Equation:
///   A^T P + P A - P B R^{-1} B^T P + Q = 0
/// using the Matrix Sign Function on the 8x8 Hamiltonian matrix with
/// Frobenius-norm scaling and SVD least-squares extraction of P.
pub fn solve_continuous_are(
    a: &Matrix4<f64>,
    b: &Vector4<f64>,
    q: &Matrix4<f64>,
    r_val: f64,
) -> Result<Matrix4<f64>, String> {
    if !r_val.is_finite() || r_val <= 0.0 {
        return Err(format!("LQR R must be positive, got {r_val}"));
    }

    let g = (b * b.transpose()) / r_val;
    let neg_g = -g;
    let neg_q = -(*q);
    let neg_at = -a.transpose();

    let mut h = SMatrix::<f64, 8, 8>::zeros();
    h.fixed_view_mut::<4, 4>(0, 0).copy_from(a);
    h.fixed_view_mut::<4, 4>(0, 4).copy_from(&neg_g);
    h.fixed_view_mut::<4, 4>(4, 0).copy_from(&neg_q);
    h.fixed_view_mut::<4, 4>(4, 4).copy_from(&neg_at);

    let mut z = h;
    let mut converged = false;
    for _ in 0..100 {
        let z_inv = z
            .try_inverse()
            .ok_or_else(|| "Hamiltonian matrix became singular during CARE solve".to_string())?;
        let norm_z = z.norm();
        let norm_z_inv = z_inv.norm();
        if norm_z == 0.0 || !norm_z.is_finite() || !norm_z_inv.is_finite() {
            return Err("Non-finite norm during CARE sign iteration".to_string());
        }
        let gamma = (norm_z_inv / norm_z).sqrt();
        let z_next = 0.5 * (gamma * z + (1.0 / gamma) * z_inv);
        let rel_diff = (z_next - z).norm() / z_next.norm().max(1e-12);
        z = z_next;
        if rel_diff < 1e-12 {
            converged = true;
            break;
        }
    }

    if !converged {
        return Err("CARE matrix sign iteration did not converge".to_string());
    }

    let eye4 = Matrix4::<f64>::identity();
    let s11 = z.fixed_view::<4, 4>(0, 0);
    let s12 = z.fixed_view::<4, 4>(0, 4);
    let s21 = z.fixed_view::<4, 4>(4, 0);
    let s22 = z.fixed_view::<4, 4>(4, 4);

    // Solve [S12; S22 + I] * P = -[S11 + I; S21]
    let mut lhs = DMatrix::<f64>::zeros(8, 4);
    let mut rhs = DMatrix::<f64>::zeros(8, 4);

    for i in 0..4 {
        for j in 0..4 {
            lhs[(i, j)] = s12[(i, j)];
            lhs[(i + 4, j)] = s22[(i, j)] + eye4[(i, j)];
            rhs[(i, j)] = -(s11[(i, j)] + eye4[(i, j)]);
            rhs[(i + 4, j)] = -s21[(i, j)];
        }
    }

    let svd = lhs.svd(true, true);
    let p_dyn = svd
        .solve(&rhs, 1e-12)
        .map_err(|e| format!("SVD solve failed for CARE: {e}"))?;

    let mut p = Matrix4::<f64>::zeros();
    for i in 0..4 {
        for j in 0..4 {
            p[(i, j)] = p_dyn[(i, j)];
        }
    }
    p = 0.5 * (p + p.transpose());

    if !p.iter().all(|v| v.is_finite()) {
        return Err("Non-finite entries in CARE solution P".to_string());
    }

    let residual = a.transpose() * p + p * a - p * g * p + q;
    let rel_res = residual.norm() / (q.norm() + 1.0);
    if !rel_res.is_finite() || rel_res > 1e-4 {
        return Err(format!("CARE residual too large: {rel_res:.3e}"));
    }

    Ok(p)
}

/// Compute LQR gain K = R^{-1} B^T P and verify closed-loop stability.
pub fn solve_lqr_gain(
    a: &Matrix4<f64>,
    b: &Vector4<f64>,
    q: &Matrix4<f64>,
    r_val: f64,
) -> Result<Vector4<f64>, String> {
    let p = solve_continuous_are(a, b, q, r_val)?;
    let k = (p * b) / r_val; // (B^T P)^T = P B since P is symmetric
    if !k.iter().all(|v| v.is_finite()) {
        return Err(format!("Non-finite LQR gains: {k:?}"));
    }

    // Check closed-loop Hurwitz stability
    let a_cl = a - b * k.transpose();
    let eigs = a_cl.complex_eigenvalues();
    if eigs.iter().any(|c| !c.re.is_finite() || c.re >= 0.0) {
        return Err("Closed-loop LQR system is not Hurwitz stable".to_string());
    }

    Ok(k)
}

/// Return (theta_max, theta_dot_max, phi_dot_max, i_max) from plant physics.
pub fn bryson_tolerances(sim_params: &SimulationParameters) -> (f64, f64, f64, f64) {
    let q = effective_plant(sim_params);
    let i_max = sim_params.max_voltage / sim_params.motor_resistance;
    let holding_ratio =
        sim_params.gear_ratio * sim_params.motor_constant * i_max / q.gravity_coeff;

    let theta_max = if holding_ratio >= DEFAULT_THETA_MAX.sin() {
        DEFAULT_THETA_MAX
    } else if holding_ratio < THETA_MAX_FLOOR.sin() {
        THETA_MAX_FLOOR
    } else {
        holding_ratio.asin()
    };

    let fall_rate =
        (q.gravity_coeff / (q.i_p + sim_params.wheel_mass * sim_params.pendulum_length.powi(2)))
            .sqrt();
    let theta_dot_max = theta_max * fall_rate;
    let phi_dot_max = PHI_DOT_SPEED_FRACTION * sim_params.max_voltage
        / (sim_params.motor_constant * sim_params.gear_ratio);

    (theta_max, theta_dot_max, phi_dot_max, i_max)
}

/// Return Bryson-rule Q/R weights normalized to R=1.
pub fn suggest_bryson_weights(sim_params: &SimulationParameters) -> HashMap<String, f64> {
    let (theta_max, theta_dot_max, phi_dot_max, i_max) = bryson_tolerances(sim_params);
    let r_raw = 1.0 / sim_params.max_voltage.powi(2);

    let mut w = HashMap::new();
    w.insert("lqr_q_theta".to_string(), (1.0 / theta_max.powi(2)) / r_raw);
    w.insert(
        "lqr_q_theta_dot".to_string(),
        (1.0 / theta_dot_max.powi(2)) / r_raw,
    );
    w.insert(
        "lqr_q_phi_dot".to_string(),
        (1.0 / phi_dot_max.powi(2)) / r_raw,
    );
    w.insert("lqr_q_current".to_string(), (1.0 / i_max.powi(2)) / r_raw);
    w.insert("lqr_r".to_string(), 1.0);
    w
}

/// Solve CARE for Bryson weights; return (K, poles_real, poles_imag).
pub fn bryson_gain_and_poles(
    sim_params: &SimulationParameters,
    weights: Option<&HashMap<String, f64>>,
) -> Result<(Vec<f64>, Vec<f64>, Vec<f64>), String> {
    let default_w;
    let w = match weights {
        Some(m) => m,
        None => {
            default_w = suggest_bryson_weights(sim_params);
            &default_w
        }
    };

    let (a, b) = build_lqr_matrices(sim_params)?;
    let q = Matrix4::from_diagonal(&Vector4::new(
        w.get("lqr_q_theta").copied().unwrap_or(6400.0),
        w.get("lqr_q_theta_dot").copied().unwrap_or(152.22562),
        w.get("lqr_q_phi_dot").copied().unwrap_or(0.341056),
        w.get("lqr_q_current").copied().unwrap_or(1.44),
    ));
    let r_val = w.get("lqr_r").copied().unwrap_or(1.0);

    let k = solve_lqr_gain(&a, &b, &q, r_val)?;
    let a_cl = a - b * k.transpose();
    let eigs = a_cl.complex_eigenvalues();

    let k_vec = vec![k[0], k[1], k[2], k[3]];
    let poles_real = eigs.iter().map(|c| c.re).collect();
    let poles_imag = eigs.iter().map(|c| c.im).collect();
    Ok((k_vec, poles_real, poles_imag))
}
