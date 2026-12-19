use std::f64::consts::PI;

use nalgebra::{Complex, Matrix4, Vector4};
#[cfg(not(target_arch = "wasm32"))]
use rayon::prelude::*;

use crate::controller::ControllerManager;
use crate::lqr::{build_lqr_matrices, solve_lqr_gain};
use crate::models::{
    BodePoint, ControlMode, ControlParameters, LinearAnalysisResponse, PolesInfo, RoaCell,
    RoaRequest, RoaResponse, SimulationParameters,
};
use crate::simulation::Simulation;

/// Compute open-loop poles, closed-loop LQR poles, Gain/Phase margins, and Bode plot.
pub fn compute_linear_analysis(
    sim_params: &SimulationParameters,
    ctrl_params: &ControlParameters,
) -> Result<LinearAnalysisResponse, String> {
    let (a, b) = build_lqr_matrices(sim_params)?;
    let q = Matrix4::from_diagonal(&Vector4::new(
        ctrl_params.lqr_q_theta,
        ctrl_params.lqr_q_theta_dot,
        ctrl_params.lqr_q_phi_dot,
        ctrl_params.lqr_q_current,
    ));
    let k = solve_lqr_gain(&a, &b, &q, ctrl_params.lqr_r)?;

    let ol_eigs = a.complex_eigenvalues();
    let a_cl = a - b * k.transpose();
    let cl_eigs = a_cl.complex_eigenvalues();

    let open_loop_poles = PolesInfo {
        real: ol_eigs.iter().map(|c| c.re).collect(),
        imag: ol_eigs.iter().map(|c| c.im).collect(),
    };
    let closed_loop_poles = PolesInfo {
        real: cl_eigs.iter().map(|c| c.re).collect(),
        imag: cl_eigs.iter().map(|c| c.im).collect(),
    };

    // Complex matrices for (j*w*I - A)^-1 * B
    let a_c = a.map(|v| Complex::new(v, 0.0));
    let b_c = b.map(|v| Complex::new(v, 0.0));
    let k_c = k.map(|v| Complex::new(v, 0.0));
    let eye_c = Matrix4::<Complex<f64>>::identity();

    let n_pts = 72;
    let w_min = 0.1_f64.ln();
    let w_max = 1000.0_f64.ln();
    let mut bode = Vec::with_capacity(n_pts);

    for i in 0..n_pts {
        let w = (w_min + (w_max - w_min) * (i as f64) / ((n_pts - 1) as f64)).exp();
        let jw = Complex::new(0.0, w);
        let resolvent = (eye_c * jw - a_c)
            .try_inverse()
            .ok_or_else(|| "Singular resolvent in Bode computation".to_string())?;
        let resp = resolvent * b_c;

        // Loop transfer L(jw) = K^T * (jwI - A)^-1 * B
        let l_jw = k_c.dot(&resp);
        let mag_db = 20.0 * l_jw.norm().max(1e-12).log10();
        let phase_deg = l_jw.arg() * 180.0 / PI;

        // Plant theta/V transfer G(jw) = resp[0]
        let g_jw = resp[0];
        let plant_mag_db = 20.0 * g_jw.norm().max(1e-12).log10();
        let plant_phase_deg = g_jw.arg() * 180.0 / PI;

        bode.push(BodePoint {
            freq_rad: w,
            mag_db,
            phase_deg,
            plant_mag_db,
            plant_phase_deg,
        });
    }

    // Extract Gain Margin (at phase = -180/180 deg) and Phase Margin (at |L| = 0 dB)
    let mut phase_margin_deg: Option<f64> = None;
    let mut gain_margin_db: Option<f64> = None;

    for i in 1..bode.len() {
        let p0 = &bode[i - 1];
        let p1 = &bode[i];
        // Gain crossover (0 dB)
        if (p0.mag_db >= 0.0 && p1.mag_db < 0.0) || (p0.mag_db <= 0.0 && p1.mag_db > 0.0) {
            let frac = (0.0 - p0.mag_db) / (p1.mag_db - p0.mag_db);
            let ph = p0.phase_deg + frac * (p1.phase_deg - p0.phase_deg);
            let pm = 180.0 + ph;
            let pm_wrapped = ((pm + 180.0).rem_euclid(360.0)) - 180.0;
            phase_margin_deg = Some(pm_wrapped);
        }
        // Phase crossover (±180 deg)
        let d0 = (p0.phase_deg + 180.0).abs();
        let d1 = (p1.phase_deg + 180.0).abs();
        if (p0.phase_deg - p1.phase_deg).abs() > 180.0 || (d0 < 15.0 && d1 < 15.0 && p0.phase_deg * p1.phase_deg < 0.0) {
            let gm = -0.5 * (p0.mag_db + p1.mag_db);
            gain_margin_db = Some(gm);
        }
    }

    Ok(LinearAnalysisResponse {
        open_loop_poles,
        closed_loop_poles,
        gain: vec![k[0], k[1], k[2], k[3]],
        gain_margin_db,
        phase_margin_deg,
        bode,
        error: None,
    })
}

/// Evaluate Region of Attraction (ROA) over a (theta_0, theta_dot_0) grid in parallel using Rayon.
pub fn compute_roa_map(
    base_sim: &SimulationParameters,
    ctrl_params: &ControlParameters,
    req: &RoaRequest,
) -> Result<RoaResponse, String> {
    let n_theta = req.n_theta.clamp(5, 45);
    let n_theta_dot = req.n_theta_dot.clamp(5, 45);
    let theta_max = req.theta_max_deg.clamp(5.0, 180.0) * PI / 180.0;
    let td_max = req.theta_dot_max.clamp(0.5, 20.0);

    let is_swing_up = matches!(
        req.mode,
        ControlMode::SwingUp | ControlMode::SwingUpLqr | ControlMode::SwingUpPid | ControlMode::EnergySwingUp
    );
    let sim_dur = if is_swing_up { 6.0 } else { 3.0 };
    let dt = base_sim.time_step;
    let total_steps = (sim_dur / dt) as usize;
    let settle_hold_steps = (0.25 / dt) as usize;

    let mut grid_coords = Vec::with_capacity(n_theta * n_theta_dot);
    for iy in 0..n_theta_dot {
        let td = -td_max + 2.0 * td_max * (iy as f64) / ((n_theta_dot - 1) as f64);
        for ix in 0..n_theta {
            let th = -theta_max + 2.0 * theta_max * (ix as f64) / ((n_theta - 1) as f64);
            grid_coords.push((th, td));
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    let grid = grid_coords.into_par_iter();
    #[cfg(target_arch = "wasm32")]
    let grid = grid_coords.into_iter();
    let cells: Vec<RoaCell> = grid
        .map(|(init_theta, init_td)| {
            let mut sp = base_sim.clone();
            sp.solver = crate::models::Solver::Rk5;
            sp.initial_theta = init_theta;
            sp.initial_theta_dot = init_td;
            sp.initial_phi = 0.0;
            sp.initial_phi_dot = 0.0;
            sp.initial_current = 0.0;

            let mut sim = Simulation::new(sp.clone()).unwrap();
            let mut ctrl = ControllerManager::new(sp, ctrl_params.clone());
            ctrl.set_mode(req.mode);

            let mut max_theta = init_theta.abs();
            let mut hold_count = 0usize;
            let mut settled_at: Option<f64> = None;
            let mut fell = false;

            for _ in 0..total_steps {
                let s = *sim.state();
                let th_abs = s[0].abs();
                if th_abs > max_theta {
                    max_theta = th_abs;
                }
                if !is_swing_up && th_abs > PI * 0.5 {
                    fell = true;
                    break;
                }
                if th_abs < 0.035 && s[1].abs() < 0.25 {
                    hold_count += 1;
                    if settled_at.is_none() && hold_count >= settle_hold_steps {
                        settled_at = Some((sim.time() - 0.25).max(0.0));
                    }
                } else {
                    hold_count = 0;
                }

                let v = ctrl.compute_voltage(s[0], s[1], s[3], s[4]);
                sim.step(v, 0.0);
                if !sim.state_is_finite() {
                    fell = true;
                    break;
                }
            }

            let final_th = sim.state()[0].abs();
            let stable = !fell && final_th < 0.1;

            RoaCell {
                theta_deg: init_theta * 180.0 / PI,
                theta_dot: init_td,
                stable,
                settling_time: if stable { settled_at } else { None },
                max_theta_deg: max_theta * 180.0 / PI,
            }
        })
        .collect();

    let n_stable = cells.iter().filter(|c| c.stable).count();
    let success_rate = (n_stable as f64) / (cells.len().max(1) as f64);

    Ok(RoaResponse {
        n_theta,
        n_theta_dot,
        success_rate,
        cells,
    })
}
