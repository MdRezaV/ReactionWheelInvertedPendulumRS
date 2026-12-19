use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use crate::controller::{BalanceMode, LQRController, PIDController, SwingUpBalanceController};
use crate::lqr::suggest_bryson_weights;
use crate::models::{
    AutoTunerStatus, ControlParameters, SimulationParameters, SwingUpMethod, TuningProgressEvent,
    TuningStepResponseEvent, TuningTarget,
};
use crate::simulation::Simulation;

const TUNING_DURATION_S: f64 = 3.0;
const MAX_ITERATIONS: usize = 10;
const STEP_FACTORS: &[f64] = &[0.25, 0.5, 0.75, 1.25, 1.5, 2.0, 3.0, 5.0];
const STEP_FACTORS_LQR: &[f64] = &[0.1, 0.25, 0.5, 0.75, 1.25, 1.5, 2.0, 3.0, 5.0, 10.0];
const DECIMATION_FACTOR: usize = 10;
const FALL_ANGLE: f64 = PI / 2.0;
const FALL_PENALTY: f64 = 1e4;
const MIN_GAIN: f64 = 0.0;
const MAX_GAIN: f64 = 1000.0;
const MAX_GAIN_LQR: f64 = 200000.0;
const EFFORT_WEIGHT: f64 = 1e-3;
pub const DEFAULT_INITIAL_ANGLE: f64 = 5.0 * PI / 180.0;

const SWING_UP_TUNING_DURATION_S: f64 = 8.0;
const SWING_UP_INITIAL_ANGLE: f64 = PI - 0.05;
const SWING_UP_SUCCESS_ANGLE: f64 = 0.1;
const SWING_UP_SUCCESS_VELOCITY: f64 = 0.5;
const SWING_UP_SUCCESS_HOLD_S: f64 = 0.3;
const SWING_UP_TIME_WEIGHT: f64 = 5.0;
const SWING_UP_SHAPING_WEIGHT: f64 = 50.0;
const SWING_UP_WHEEL_SPEED_PENALTY: f64 = 2.0;

const TEST_WHEEL_SPEED: f64 = 5.0;
const TEST_ANGLE_SCALE: f64 = 2.0;
const OSCILLATION_PENALTY: f64 = 5.0;
const UNSETTLED_ANGLE: f64 = 0.05;
const UNSETTLED_PENALTY: f64 = 50.0;
const WHEEL_SPEED_THRESHOLD: f64 = 10.0;
const WHEEL_SPEED_PENALTY: f64 = 50.0;

fn param_names(target: TuningTarget, swing_up_method: SwingUpMethod) -> Vec<&'static str> {
    match target {
        TuningTarget::Lqr => vec![
            "lqr_q_theta",
            "lqr_q_theta_dot",
            "lqr_q_phi_dot",
            "lqr_q_current",
        ],
        TuningTarget::SwingUpPid | TuningTarget::SwingUpLqr => {
            let mut names = vec![
                "swing_up_max_wheel_speed",
                "upright_angle_threshold",
                "upright_velocity_threshold",
            ];
            match swing_up_method {
                SwingUpMethod::Pfl => {
                    names.push("pfl_kp");
                    names.push("pfl_kd");
                }
                _ => {
                    names.push("energy_swing_up_gain");
                }
            }
            if target == TuningTarget::SwingUpLqr {
                names.extend_from_slice(&[
                    "lqr_q_theta",
                    "lqr_q_theta_dot",
                    "lqr_q_phi_dot",
                    "lqr_q_current",
                ]);
            } else {
                names.extend_from_slice(&["pid_kp", "pid_ki", "pid_kd"]);
            }
            names
        }
        TuningTarget::Pid => vec!["pid_kp", "pid_ki", "pid_kd"],
    }
}

fn step_factors(target: TuningTarget) -> &'static [f64] {
    match target {
        TuningTarget::Lqr => STEP_FACTORS_LQR,
        _ => STEP_FACTORS,
    }
}

fn gain_bounds(target: TuningTarget, name: &str) -> (f64, f64) {
    if matches!(target, TuningTarget::SwingUpPid | TuningTarget::SwingUpLqr) {
        match name {
            "swing_up_max_wheel_speed" => return (5.0, 200.0),
            "upright_angle_threshold" => return (0.05, 0.5),
            "upright_velocity_threshold" => return (0.2, 3.0),
            "energy_swing_up_gain" => return (0.1, 20.0),
            "pfl_kp" => return (0.5, 100.0),
            "pfl_kd" => return (0.1, 50.0),
            "pid_kp" | "pid_ki" | "pid_kd" => return (MIN_GAIN, MAX_GAIN),
            "lqr_q_theta" | "lqr_q_theta_dot" | "lqr_q_phi_dot" | "lqr_q_current" | "lqr_r" => {
                return (MIN_GAIN, MAX_GAIN_LQR)
            }
            _ => {}
        }
    }
    match target {
        TuningTarget::Lqr | TuningTarget::SwingUpLqr => (MIN_GAIN, MAX_GAIN_LQR),
        _ => (MIN_GAIN, MAX_GAIN),
    }
}

fn initial_gains(
    target: TuningTarget,
    sim_params: &SimulationParameters,
    ctrl_params: &ControlParameters,
) -> HashMap<String, f64> {
    let mut g = HashMap::new();
    match target {
        TuningTarget::Lqr => {
            g = suggest_bryson_weights(sim_params);
        }
        TuningTarget::SwingUpPid | TuningTarget::SwingUpLqr => {
            g.insert(
                "swing_up_max_wheel_speed".into(),
                ctrl_params.swing_up_max_wheel_speed,
            );
            g.insert(
                "upright_angle_threshold".into(),
                ctrl_params.upright_angle_threshold,
            );
            g.insert(
                "upright_velocity_threshold".into(),
                ctrl_params.upright_velocity_threshold,
            );
            match ctrl_params.swing_up_method {
                SwingUpMethod::Pfl => {
                    g.insert("pfl_kp".into(), ctrl_params.pfl_kp);
                    g.insert("pfl_kd".into(), ctrl_params.pfl_kd);
                }
                _ => {
                    g.insert(
                        "energy_swing_up_gain".into(),
                        ctrl_params.energy_swing_up_gain,
                    );
                }
            }
            if target == TuningTarget::SwingUpLqr {
                g.extend(suggest_bryson_weights(sim_params));
            } else {
                g.insert("pid_kp".into(), ctrl_params.pid_kp);
                g.insert("pid_ki".into(), ctrl_params.pid_ki);
                g.insert("pid_kd".into(), ctrl_params.pid_kd);
            }
        }
        TuningTarget::Pid => {
            g.insert("pid_kp".into(), ctrl_params.pid_kp);
            g.insert("pid_ki".into(), ctrl_params.pid_ki);
            g.insert("pid_kd".into(), ctrl_params.pid_kd);
        }
    }
    g
}

fn evaluate_single(
    target: TuningTarget,
    base_sim: &SimulationParameters,
    base_ctrl: &ControlParameters,
    gains: &HashMap<String, f64>,
    init_theta: f64,
    init_theta_dot: f64,
    init_phi: f64,
    init_phi_dot: f64,
) -> (f64, Vec<f64>, Vec<f64>) {
    let mut sim_params = base_sim.clone();
    sim_params.initial_theta = init_theta;
    sim_params.initial_theta_dot = init_theta_dot;
    sim_params.initial_phi = init_phi;
    sim_params.initial_phi_dot = init_phi_dot;
    sim_params.initial_current = 0.0;

    let mut ctrl_params = base_ctrl.clone();
    ctrl_params.apply_gains_map(gains);

    let mut sim = match Simulation::new(sim_params.clone()) {
        Ok(s) => s,
        Err(_) => return (FALL_PENALTY, Vec::new(), Vec::new()),
    };

    let mut lqr_ctrl = LQRController::default();
    let mut pid_ctrl = PIDController::default();

    if target == TuningTarget::Lqr {
        lqr_ctrl.compute_voltage(0.0, 0.0, 0.0, 0.0, &sim_params, &ctrl_params);
        if lqr_ctrl.warning().is_some() {
            return (FALL_PENALTY, Vec::new(), Vec::new());
        }
    }

    let dt = sim_params.time_step;
    let total_steps = (TUNING_DURATION_S / dt) as usize;
    let mut cost = 0.0;
    let mut times = Vec::with_capacity(total_steps / DECIMATION_FACTOR + 1);
    let mut thetas = Vec::with_capacity(total_steps / DECIMATION_FACTOR + 1);
    let mut zero_crossings = 0usize;
    let mut prev_theta = init_theta;

    for step_idx in 0..total_steps {
        let s = *sim.state();
        let theta = s[0];
        let theta_dot = s[1];
        let phi_dot = s[3];
        let current = s[4];
        let t = sim.time();

        if theta.abs() > FALL_ANGLE {
            let remaining = TUNING_DURATION_S - t;
            let penalty = FALL_PENALTY * (1.0 + remaining / TUNING_DURATION_S);
            return (cost + penalty, times, thetas);
        }

        let voltage = match target {
            TuningTarget::Lqr => {
                lqr_ctrl.compute_voltage(theta, theta_dot, phi_dot, current, &sim_params, &ctrl_params)
            }
            _ => pid_ctrl.compute_voltage(theta, theta_dot, &sim_params, &ctrl_params),
        };
        sim.step(voltage, 0.0);

        if !sim.state_is_finite() {
            let remaining = TUNING_DURATION_S - t;
            let penalty = FALL_PENALTY * (1.0 + remaining / TUNING_DURATION_S);
            return (cost + penalty, times, thetas);
        }

        cost += t * theta.abs() * dt;
        cost += EFFORT_WEIGHT * voltage * voltage * dt;

        if prev_theta * theta < 0.0 {
            zero_crossings += 1;
        }
        prev_theta = theta;

        if step_idx % DECIMATION_FACTOR == 0 {
            times.push(t);
            thetas.push(theta);
        }
    }

    let excess_crossings = zero_crossings.saturating_sub(1);
    cost += OSCILLATION_PENALTY * (excess_crossings as f64);

    let final_s = *sim.state();
    if final_s[0].abs() > UNSETTLED_ANGLE {
        cost += UNSETTLED_PENALTY;
    }
    if final_s[3].abs() > WHEEL_SPEED_THRESHOLD {
        cost += WHEEL_SPEED_PENALTY;
    }

    (cost, times, thetas)
}

fn evaluate_swing_up(
    target: TuningTarget,
    base_sim: &SimulationParameters,
    base_ctrl: &ControlParameters,
    gains: &HashMap<String, f64>,
    initial_angle: f64,
) -> (f64, Vec<f64>, Vec<f64>) {
    let mut sim_params = base_sim.clone();
    sim_params.initial_theta = initial_angle;
    sim_params.initial_theta_dot = 0.0;
    sim_params.initial_phi = 0.0;
    sim_params.initial_phi_dot = 0.0;
    sim_params.initial_current = 0.0;

    let mut ctrl_params = base_ctrl.clone();
    ctrl_params.apply_gains_map(gains);

    let mut sim = match Simulation::new(sim_params.clone()) {
        Ok(s) => s,
        Err(_) => return (FALL_PENALTY, Vec::new(), Vec::new()),
    };

    let balance_mode = match target {
        TuningTarget::SwingUpLqr => BalanceMode::Lqr,
        _ => BalanceMode::Pid,
    };
    let mut controller = SwingUpBalanceController::new(balance_mode);

    if target == TuningTarget::SwingUpLqr {
        controller.compute_voltage(0.0, 0.0, 0.0, 0.0, &sim_params, &ctrl_params);
        if controller.lqr_warning().is_some() {
            return (FALL_PENALTY, Vec::new(), Vec::new());
        }
    }

    let dt = sim_params.time_step;
    let total_steps = (SWING_UP_TUNING_DURATION_S / dt) as usize;
    let max_wheel_speed = ctrl_params.swing_up_max_wheel_speed;

    let mut cost = 0.0;
    let mut times = Vec::with_capacity(total_steps / DECIMATION_FACTOR + 1);
    let mut thetas = Vec::with_capacity(total_steps / DECIMATION_FACTOR + 1);
    let mut success_time: Option<f64> = None;
    let mut hold_start: Option<f64> = None;
    let mut wheel_violation_cost = 0.0;
    let mut upright_closeness = 0.0;

    for step_idx in 0..total_steps {
        let s = *sim.state();
        let theta = s[0];
        let theta_dot = s[1];
        let phi_dot = s[3];
        let current = s[4];
        let t = sim.time();

        let voltage =
            controller.compute_voltage(theta, theta_dot, phi_dot, current, &sim_params, &ctrl_params);
        sim.step(voltage, 0.0);

        if !sim.state_is_finite() {
            return (FALL_PENALTY, times, thetas);
        }

        cost += EFFORT_WEIGHT * voltage * voltage * dt;

        let excess_speed = phi_dot.abs() - max_wheel_speed;
        if excess_speed > 0.0 {
            wheel_violation_cost += SWING_UP_WHEEL_SPEED_PENALTY * excess_speed * dt;
        }

        if let Some(st) = success_time {
            cost += (t - st) * theta.abs() * dt;
        } else {
            upright_closeness += (1.0 - theta.cos()) * dt;
            if theta.abs() < SWING_UP_SUCCESS_ANGLE && theta_dot.abs() < SWING_UP_SUCCESS_VELOCITY
            {
                match hold_start {
                    None => hold_start = Some(t),
                    Some(hs) if t - hs >= SWING_UP_SUCCESS_HOLD_S => {
                        success_time = Some(hs);
                    }
                    _ => {}
                }
            } else {
                hold_start = None;
            }
        }

        if step_idx % DECIMATION_FACTOR == 0 {
            times.push(t);
            thetas.push(theta);
        }
    }

    cost += wheel_violation_cost;
    match success_time {
        None => {
            cost += FALL_PENALTY + SWING_UP_SHAPING_WEIGHT * upright_closeness;
            (cost, times, thetas)
        }
        Some(st) => {
            cost += SWING_UP_TIME_WEIGHT * st;
            if sim.state()[3].abs() > WHEEL_SPEED_THRESHOLD {
                cost += WHEEL_SPEED_PENALTY;
            }
            (cost, times, thetas)
        }
    }
}

fn evaluate_candidate(
    target: TuningTarget,
    sim_params: &SimulationParameters,
    ctrl_params: &ControlParameters,
    gains: &HashMap<String, f64>,
    initial_angle: f64,
) -> (f64, Vec<f64>, Vec<f64>) {
    if matches!(target, TuningTarget::SwingUpPid | TuningTarget::SwingUpLqr) {
        return evaluate_swing_up(target, sim_params, ctrl_params, gains, initial_angle);
    }

    let larger_angle = (initial_angle * TEST_ANGLE_SCALE).min(FALL_ANGLE * 0.8);
    let scenarios = [
        (initial_angle, 0.0, 0.0, 0.0),
        (larger_angle, 0.0, 0.0, 0.0),
        (initial_angle, 0.0, 0.0, TEST_WHEEL_SPEED),
    ];

    let mut total_cost = 0.0;
    let mut primary_times = Vec::new();
    let mut primary_thetas = Vec::new();

    for (idx, &(th, thd, ph, phd)) in scenarios.iter().enumerate() {
        let (c, t, ths) = evaluate_single(target, sim_params, ctrl_params, gains, th, thd, ph, phd);
        total_cost += c;
        if idx == 0 {
            primary_times = t;
            primary_thetas = ths;
        }
    }
    (total_cost, primary_times, primary_thetas)
}

pub fn run_coordinate_descent<FProg, FResp>(
    target: TuningTarget,
    mut sim_params: SimulationParameters,
    ctrl_params: ControlParameters,
    requested_angle: f64,
    cancel_flag: Arc<AtomicBool>,
    mut on_progress: FProg,
    mut on_step_response: FResp,
) -> Option<(TuningTarget, HashMap<String, f64>, f64)>
where
    FProg: FnMut(TuningProgressEvent),
    FResp: FnMut(TuningStepResponseEvent),
{
    sim_params.solver = crate::models::Solver::Rk5;
    let initial_angle = if matches!(target, TuningTarget::SwingUpPid | TuningTarget::SwingUpLqr)
        && requested_angle.abs() <= PI / 2.0
    {
        SWING_UP_INITIAL_ANGLE
    } else {
        requested_angle
    };

    let names = param_names(target, ctrl_params.swing_up_method);
    let factors = step_factors(target);

    let mut best_gains = initial_gains(target, &sim_params, &ctrl_params);
    let (mut best_cost, mut best_times, mut best_thetas) =
        evaluate_candidate(target, &sim_params, &ctrl_params, &best_gains, initial_angle);

    on_progress(TuningProgressEvent {
        iteration: 0,
        status: AutoTunerStatus::Running,
        target,
        best_gains: best_gains.clone(),
        best_cost,
        current_gains: best_gains.clone(),
        current_cost: best_cost,
    });
    if !best_times.is_empty() {
        on_step_response(TuningStepResponseEvent {
            time: best_times.clone(),
            theta: best_thetas.clone(),
        });
    }

    let mut final_iter = 0usize;
    for iteration in 1..=MAX_ITERATIONS {
        if cancel_flag.load(Ordering::Relaxed) {
            on_progress(TuningProgressEvent {
                iteration,
                status: AutoTunerStatus::Idle,
                target,
                best_gains: best_gains.clone(),
                best_cost,
                current_gains: best_gains.clone(),
                current_cost: best_cost,
            });
            return None;
        }
        final_iter = iteration;
        let mut improved = false;

        for &name in &names {
            let (low, high) = gain_bounds(target, name);
            for &factor in factors {
                if cancel_flag.load(Ordering::Relaxed) {
                    on_progress(TuningProgressEvent {
                        iteration,
                        status: AutoTunerStatus::Idle,
                        target,
                        best_gains: best_gains.clone(),
                        best_cost,
                        current_gains: best_gains.clone(),
                        current_cost: best_cost,
                    });
                    return None;
                }

                let current_val = best_gains.get(name).copied().unwrap_or(0.0);
                let new_val = (current_val * factor).max(low);
                if new_val > high || (new_val - current_val).abs() < 1e-15 {
                    continue;
                }

                let mut trial = best_gains.clone();
                trial.insert(name.to_string(), new_val);
                let (cost, times, thetas) =
                    evaluate_candidate(target, &sim_params, &ctrl_params, &trial, initial_angle);

                on_progress(TuningProgressEvent {
                    iteration,
                    status: AutoTunerStatus::Running,
                    target,
                    best_gains: best_gains.clone(),
                    best_cost,
                    current_gains: trial.clone(),
                    current_cost: cost,
                });

                if cost < best_cost {
                    best_cost = cost;
                    best_gains = trial;
                    best_times = times;
                    best_thetas = thetas;
                    improved = true;
                    if !best_times.is_empty() {
                        on_step_response(TuningStepResponseEvent {
                            time: best_times.clone(),
                            theta: best_thetas.clone(),
                        });
                    }
                }
            }
        }

        if !improved {
            break;
        }
    }

    on_progress(TuningProgressEvent {
        iteration: final_iter,
        status: AutoTunerStatus::Complete,
        target,
        best_gains: best_gains.clone(),
        best_cost,
        current_gains: best_gains.clone(),
        current_cost: best_cost,
    });
    if !best_times.is_empty() {
        on_step_response(TuningStepResponseEvent {
            time: best_times,
            theta: best_thetas,
        });
    }

    Some((target, best_gains, best_cost))
}
