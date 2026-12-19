mod analysis;
mod auto_tuner;
pub mod controller;
pub mod hil;
mod identification;
mod lqr;
mod manager;
mod runtime;
pub mod models;
mod mpc;
mod observer;
pub mod plant;
pub mod sensor_cal;
mod settings;
pub mod simulation;
pub mod upright;

use std::sync::atomic::Ordering;

use tauri::{AppHandle, Manager, State};

use crate::analysis::{compute_linear_analysis, compute_roa_map};
use crate::hil::{HilManager, HilPortInfo, HilStatus};
use crate::manager::{
    clamp_drag_velocity, emit_params, emit_status, emit_telemetry_sample, spawn_physics_loop,
    start_auto_tuner_task, AppState,
};
use crate::models::{
    ControlMode, DisturbanceConfig, LinearAnalysisResponse, LqrSuggestionResponse, ObserverConfig,
    ParamsResponse, ParamsUpdateRequest, PolesInfo, RoaRequest, RoaResponse, SimulationStatus,
    StatusResponse, TelemetrySample, TuningTarget,
};
use crate::settings::{load_settings, save_settings};

fn persist_state(app: &AppHandle, state: &AppState) {
    let snapshot = {
        let rt = state.runtime.lock().unwrap();
        let hil = state.hil.status();
        crate::hil::build_persisted_settings(&rt, &hil)
    };
    save_settings(app, &snapshot);
}

#[tauri::command]
fn get_status(state: State<AppState>) -> StatusResponse {
    state.runtime.lock().unwrap().status_response()
}

#[tauri::command]
fn get_params(state: State<AppState>) -> ParamsResponse {
    state.runtime.lock().unwrap().params_response()
}

#[tauri::command]
fn update_params(
    app: AppHandle,
    state: State<AppState>,
    request: ParamsUpdateRequest,
) -> Result<ParamsResponse, String> {
    let mut rt = state.runtime.lock().unwrap();
    let resp = rt.apply_update(request)?;
    emit_params(&app, &rt);
    emit_status(&app, &rt);
    drop(rt);
    persist_state(&app, &state);
    Ok(resp)
}

#[tauri::command]
fn start_simulation(app: AppHandle, state: State<AppState>) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    rt.status = SimulationStatus::Running;
    rt.reset_clock();
    emit_status(&app, &rt);
    rt.status_response()
}

#[tauri::command]
fn stop_simulation(app: AppHandle, state: State<AppState>) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    rt.status = SimulationStatus::Stopped;
    emit_status(&app, &rt);
    rt.status_response()
}

#[tauri::command]
fn pause_simulation(app: AppHandle, state: State<AppState>) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    if rt.status == SimulationStatus::Running {
        rt.status = SimulationStatus::Paused;
        emit_status(&app, &rt);
    }
    rt.status_response()
}

#[tauri::command]
fn resume_simulation(app: AppHandle, state: State<AppState>) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    if rt.status == SimulationStatus::Paused {
        rt.status = SimulationStatus::Running;
        rt.reset_clock();
        emit_status(&app, &rt);
    }
    rt.status_response()
}

#[tauri::command]
fn reset_simulation(app: AppHandle, state: State<AppState>) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    rt.status = SimulationStatus::Stopped;
    rt.end_grab();
    rt.reset_clock();
    rt.sim.reset();
    rt.ctrl.reset();
    rt.reset_extras();
    rt.warnings.clear();
    emit_telemetry_sample(&app, &rt);
    emit_status(&app, &rt);
    rt.status_response()
}

#[tauri::command]
fn step_simulation(app: AppHandle, state: State<AppState>, steps: usize) -> TelemetrySample {
    let mut rt = state.runtime.lock().unwrap();
    let count = steps.max(1);
    for _ in 0..count {
        rt.physics_step();
    }
    emit_telemetry_sample(&app, &rt);
    emit_status(&app, &rt);
    rt.telemetry_with_extras()
}

#[tauri::command]
fn set_control_mode(app: AppHandle, state: State<AppState>, mode: ControlMode) -> StatusResponse {
    let resp = {
        let mut rt = state.runtime.lock().unwrap();
        rt.set_control_mode(mode);
        emit_status(&app, &rt);
        rt.status_response()
    };
    persist_state(&app, &state);
    resp
}

#[tauri::command]
fn set_manual_voltage(state: State<AppState>, voltage: f64) -> Result<(), String> {
    if !voltage.is_finite() {
        return Err("voltage must be finite".to_string());
    }
    state.runtime.lock().unwrap().ctrl.set_manual_voltage(voltage);
    Ok(())
}

#[tauri::command]
fn set_speed(app: AppHandle, state: State<AppState>, multiplier: f64) -> StatusResponse {
    let resp = {
        let mut rt = state.runtime.lock().unwrap();
        rt.speed_multiplier = multiplier.clamp(0.001, 10.0);
        emit_status(&app, &rt);
        rt.status_response()
    };
    persist_state(&app, &state);
    resp
}

#[tauri::command]
fn apply_disturbance(
    app: AppHandle,
    state: State<AppState>,
    config: DisturbanceConfig,
) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    rt.disturbances_insert(config);
    emit_status(&app, &rt);
    rt.status_response()
}

#[tauri::command]
fn clear_disturbance(
    app: AppHandle,
    state: State<AppState>,
    id: Option<String>,
) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    rt.disturbances_clear(id.as_deref());
    emit_status(&app, &rt);
    rt.status_response()
}

#[tauri::command]
fn grab_begin(app: AppHandle, state: State<AppState>) {
    let mut rt = state.runtime.lock().unwrap();
    rt.begin_grab();
    emit_status(&app, &rt);
}

#[tauri::command]
fn grab_update(
    app: AppHandle,
    state: State<AppState>,
    theta: f64,
    theta_dot: f64,
) -> Result<(), String> {
    let mut rt = state.runtime.lock().unwrap();
    let clamped = clamp_drag_velocity(theta_dot);
    rt.sim.set_interaction_state(Some(theta), Some(clamped))?;
    emit_telemetry_sample(&app, &rt);
    Ok(())
}

#[tauri::command]
fn grab_end(app: AppHandle, state: State<AppState>, theta_dot: f64) -> Result<(), String> {
    let mut rt = state.runtime.lock().unwrap();
    let clamped = clamp_drag_velocity(theta_dot);
    rt.sim.set_interaction_state(None, Some(clamped))?;
    rt.end_grab();
    emit_telemetry_sample(&app, &rt);
    emit_status(&app, &rt);
    Ok(())
}

#[tauri::command]
fn get_lqr_suggestion(state: State<AppState>) -> LqrSuggestionResponse {
    let rt = state.runtime.lock().unwrap();
    rt.lqr_suggestion()
}

#[tauri::command]
fn start_auto_tuner(
    app: AppHandle,
    state: State<AppState>,
    target: TuningTarget,
    initial_angle: Option<f64>,
) {
    start_auto_tuner_task(app, &state, target, initial_angle);
}

#[tauri::command]
fn stop_auto_tuner(state: State<AppState>) {
    if let Some(flag) = state.tuner_cancel.lock().unwrap().take() {
        flag.store(true, Ordering::Relaxed);
    }
}

#[tauri::command]
fn set_ghost_mode(
    app: AppHandle,
    state: State<AppState>,
    mode: Option<ControlMode>,
) -> StatusResponse {
    let mut rt = state.runtime.lock().unwrap();
    rt.set_ghost_mode(mode);
    emit_telemetry_sample(&app, &rt);
    emit_status(&app, &rt);
    rt.status_response()
}

#[tauri::command]
fn get_observer_config(state: State<AppState>) -> ObserverConfig {
    state.runtime.lock().unwrap().observer_config.clone()
}

#[tauri::command]
fn update_observer_config(
    app: AppHandle,
    state: State<AppState>,
    config: ObserverConfig,
) -> StatusResponse {
    let resp = {
        let mut rt = state.runtime.lock().unwrap();
        rt.observer_config = config;
        let s = *rt.sim.state();
        rt.observer.reset(s[0], s[1], s[3], s[4]);
        emit_status(&app, &rt);
        rt.status_response()
    };
    persist_state(&app, &state);
    resp
}

#[tauri::command]
fn get_linear_analysis(state: State<AppState>) -> LinearAnalysisResponse {
    let rt = state.runtime.lock().unwrap();
    let sp = rt.sim.params();
    let cp = rt.ctrl.control_params();
    match compute_linear_analysis(sp, cp) {
        Ok(res) => res,
        Err(e) => LinearAnalysisResponse {
            open_loop_poles: PolesInfo {
                real: vec![],
                imag: vec![],
            },
            closed_loop_poles: PolesInfo {
                real: vec![],
                imag: vec![],
            },
            gain: vec![],
            gain_margin_db: None,
            phase_margin_deg: None,
            bode: vec![],
            error: Some(e),
        },
    }
}

#[tauri::command]
async fn compute_roa_map_cmd(
    state: State<'_, AppState>,
    request: RoaRequest,
) -> Result<RoaResponse, String> {
    let (sp, cp) = {
        let rt = state.runtime.lock().unwrap();
        (rt.sim.params().clone(), rt.ctrl.control_params().clone())
    };
    tauri::async_runtime::spawn_blocking(move || compute_roa_map(&sp, &cp, &request))
        .await
        .map_err(|e| format!("ROA task failed: {e}"))?
}

#[tauri::command]
fn hil_list_ports() -> Vec<HilPortInfo> {
    HilManager::list_ports()
}

#[tauri::command]
fn hil_get_status(state: State<AppState>) -> HilStatus {
    state.hil.status()
}

#[tauri::command]
fn hil_connect(
    app: AppHandle,
    state: State<AppState>,
    port_name: String,
) -> Result<HilStatus, String> {
    let res = state.hil.connect(app.clone(), state.runtime.clone(), port_name)?;
    persist_state(&app, &state);
    Ok(res)
}

#[tauri::command]
fn hil_disconnect(app: AppHandle, state: State<AppState>) -> HilStatus {
    state.hil.disconnect(Some(&app))
}

#[tauri::command]
fn hil_set_motor_enabled(
    app: AppHandle,
    state: State<AppState>,
    enabled: bool,
) -> HilStatus {
    state.hil.set_motor_enabled(&app, enabled)
}

#[tauri::command]
fn hil_set_manual_voltage(
    app: AppHandle,
    state: State<AppState>,
    voltage: f64,
) -> Result<HilStatus, String> {
    state.runtime.lock().unwrap().ctrl.set_manual_voltage(voltage);
    state.hil.set_manual_voltage(&app, voltage)
}

#[tauri::command]
fn hil_set_deadzone_voltage(
    app: AppHandle,
    state: State<AppState>,
    voltage: f64,
) -> Result<HilStatus, String> {
    let res = state.hil.set_deadzone_voltage(&app, voltage)?;
    persist_state(&app, &state);
    Ok(res)
}

#[tauri::command]
fn hil_calibrate_offset(
    app: AppHandle,
    state: State<AppState>,
    target_deg: f64,
) -> HilStatus {
    let st = state.hil.calibrate_offset(&app, target_deg);
    persist_state(&app, &state);
    st
}

#[tauri::command]
fn hil_reset_offset(app: AppHandle, state: State<AppState>) -> HilStatus {
    let st = state.hil.reset_offset(&app);
    persist_state(&app, &state);
    st
}

#[tauri::command]
fn hil_set_inversions(
    app: AppHandle,
    state: State<AppState>,
    invert_sensor: bool,
    invert_motor: bool,
) -> HilStatus {
    let st = state.hil.set_inversions(&app, invert_sensor, invert_motor);
    persist_state(&app, &state);
    st
}

#[tauri::command]
fn hil_set_auto_drift_adjust(
    app: AppHandle,
    state: State<AppState>,
    enabled: bool,
) -> HilStatus {
    let st = state.hil.set_auto_drift_adjust(&app, enabled);
    persist_state(&app, &state);
    st
}

#[tauri::command]
fn hil_estop(app: AppHandle, state: State<AppState>) -> HilStatus {
    state.hil.estop(&app, &state.runtime)
}

#[tauri::command]
fn hil_apply_velocity_calibration(
    app: AppHandle,
    state: State<AppState>,
    use_down: bool,
    use_up: bool,
) -> Result<HilStatus, String> {
    let st = state
        .hil
        .apply_velocity_calibration(&app, use_down, use_up)?;
    persist_state(&app, &state);
    Ok(st)
}

#[tauri::command]
fn hil_fit_360_calibration(app: AppHandle, state: State<AppState>) -> Result<HilStatus, String> {
    let st = state.hil.fit_360_calibration(&app)?;
    persist_state(&app, &state);
    Ok(st)
}

#[tauri::command]
fn hil_clear_nonlinear_calibration(app: AppHandle, state: State<AppState>) -> HilStatus {
    let st = state.hil.clear_nonlinear_calibration(&app);
    persist_state(&app, &state);
    st
}

#[tauri::command]
fn hil_set_auto_zero_down(app: AppHandle, state: State<AppState>, enabled: bool) -> HilStatus {
    let st = state.hil.set_auto_zero_down(&app, enabled);
    persist_state(&app, &state);
    st
}

#[tauri::command]
fn hil_start_auto_calibrate(
    app: AppHandle,
    state: State<AppState>,
) -> Result<HilStatus, String> {
    state.hil.start_auto_calibrate(&app)
}

#[tauri::command]
fn hil_cancel_auto_calibrate(app: AppHandle, state: State<AppState>) -> HilStatus {
    state.hil.cancel_auto_calibrate(&app)
}

#[tauri::command]
fn hil_reset_velocity_estimator(app: AppHandle, state: State<AppState>) -> HilStatus {
    state.hil.reset_velocity_estimator(&app)
}

#[tauri::command]
fn reload_settings(app: AppHandle, state: State<AppState>) -> Result<ParamsResponse, String> {
    let saved = load_settings(&app).ok_or_else(|| "No saved settings file found".to_string())?;
    saved.simulation.validate()?;
    saved.control.validate()?;

    let (resp, max_v) = {
        let mut rt = state.runtime.lock().unwrap();
        rt.sim.update_params(saved.simulation.clone())?;
        rt.ctrl.update_sim_params(saved.simulation.clone());
        if let Some(gs) = &mut rt.ghost_sim {
            let _ = gs.update_params(saved.simulation.clone());
        }
        if let Some(gc) = &mut rt.ghost_ctrl {
            gc.update_sim_params(saved.simulation.clone());
        }
        rt.ctrl.update_control_params(saved.control.clone());
        if let Some(gc) = &mut rt.ghost_ctrl {
            gc.update_control_params(saved.control.clone());
        }
        rt.observer_config = saved.observer_config;
        rt.speed_multiplier = saved.speed_multiplier.clamp(0.001, 10.0);
        rt.set_control_mode(saved.control_mode);
        if rt.status == SimulationStatus::Stopped {
            rt.sim.reset();
            rt.reset_extras();
        }
        emit_params(&app, &rt);
        emit_status(&app, &rt);
        emit_telemetry_sample(&app, &rt);
        (rt.params_response(), rt.sim.params().max_voltage)
    };

    state.hil.apply_persisted_config(
        &app,
        saved.hil_port,
        saved.hil_deadzone_voltage,
        saved.hil_offset_rad,
        saved.hil_invert_sensor,
        saved.hil_invert_motor,
        saved.hil_auto_drift_adjust,
        saved.hil_auto_zero_down,
        max_v,
        saved.hil_harmonics,
        saved.hil_raw_up_deg,
        saved.hil_raw_down_deg,
        saved.hil_nonlinear_rms_deg_s2,
    );

    Ok(resp)
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    let app_state = AppState::new();
    let runtime_for_loop = app_state.runtime.clone();

    tauri::Builder::default()
        .manage(app_state)
        .setup(move |app| {
            if let Some(saved) = load_settings(app.handle()) {
                let st = app.state::<AppState>();
                let max_v = {
                    let mut rt = st.runtime.lock().unwrap();
                    if saved.simulation.validate().is_ok() {
                        let _ = rt.sim.update_params(saved.simulation.clone());
                        rt.ctrl.update_sim_params(saved.simulation.clone());
                        rt.sim.reset();
                    }
                    if saved.control.validate().is_ok() {
                        rt.ctrl.update_control_params(saved.control.clone());
                    }
                    rt.observer_config = saved.observer_config;
                    rt.speed_multiplier = saved.speed_multiplier.clamp(0.001, 10.0);
                    rt.set_control_mode(saved.control_mode);
                    rt.sim.params().max_voltage
                };
                st.hil.load_persisted(
                    saved.hil_port,
                    saved.hil_deadzone_voltage,
                    saved.hil_offset_rad,
                    saved.hil_invert_sensor,
                    saved.hil_invert_motor,
                    saved.hil_auto_drift_adjust,
                    saved.hil_auto_zero_down,
                    max_v,
                    saved.hil_harmonics,
                    saved.hil_raw_up_deg,
                    saved.hil_raw_down_deg,
                    saved.hil_nonlinear_rms_deg_s2,
                );
            } else {
                let mut rt = runtime_for_loop.lock().unwrap();
                rt.apply_update(ParamsUpdateRequest {
                    simulation: Some(settings::printed_simulation()),
                    control: None,
                }).map_err(std::io::Error::other)?;
                rt.sim.reset();
                rt.reset_extras();
            }
            spawn_physics_loop(app.handle().clone(), runtime_for_loop);
            Ok(())
        })
        .invoke_handler(tauri::generate_handler![
            get_status,
            get_params,
            update_params,
            start_simulation,
            stop_simulation,
            pause_simulation,
            resume_simulation,
            reset_simulation,
            step_simulation,
            set_control_mode,
            set_manual_voltage,
            set_speed,
            apply_disturbance,
            clear_disturbance,
            grab_begin,
            grab_update,
            grab_end,
            get_lqr_suggestion,
            start_auto_tuner,
            stop_auto_tuner,
            set_ghost_mode,
            get_observer_config,
            update_observer_config,
            get_linear_analysis,
            compute_roa_map_cmd,
            hil_list_ports,
            hil_get_status,
            hil_connect,
            hil_disconnect,
            hil_set_motor_enabled,
            hil_set_manual_voltage,
            hil_set_deadzone_voltage,
            hil_calibrate_offset,
            hil_reset_offset,
            hil_set_inversions,
            hil_set_auto_drift_adjust,
            hil_estop,
            hil_apply_velocity_calibration,
            hil_fit_360_calibration,
            hil_clear_nonlinear_calibration,
            hil_reset_velocity_estimator,
            hil_set_auto_zero_down,
            hil_start_auto_calibrate,
            hil_cancel_auto_calibrate,
            reload_settings,
        ])
        .run(tauri::generate_context!())
        .expect("error while running tauri application");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::auto_tuner::run_coordinate_descent;
    use crate::controller::{BalanceMode, LQRController, PIDController, SwingUpBalanceController};
    use crate::lqr::{bryson_gain_and_poles, suggest_bryson_weights, build_lqr_matrices, solve_continuous_are, solve_lqr_gain};
    use crate::models::{ControlParameters, SimulationParameters};
    use crate::plant::effective_plant;
    use crate::simulation::{wrap_angle, Simulation};
    use nalgebra::{Matrix4, Vector4};
    use std::f64::consts::PI;
    use std::sync::atomic::AtomicBool;
    use std::sync::Arc;

    #[test]
    fn test_plant_and_validation() {
        let p = SimulationParameters::default();
        assert!(p.validate().is_ok());
        let q = effective_plant(&p);
        assert!((q.l_com - 0.15).abs() < 1e-12);
        assert!(q.m11 > q.m12);
        assert!((q.m12 - q.m22).abs() < 1e-12);

        let mut bad = p.clone();
        bad.motor_inductance = 1e-6;
        bad.motor_resistance = 10.0;
        assert!(bad.validate().is_err());

        let mut wrapped = p.clone();
        wrapped.initial_theta = PI;
        assert!(wrapped.validate().is_ok());
        wrapped.initial_theta = -PI;
        assert!(wrapped.validate().is_ok());
        wrapped.initial_theta = PI + 1e-9;
        assert!(wrapped.validate().is_err());
    }

    #[test]
    fn test_care_solver_and_bryson() {
        let sim_p = SimulationParameters::default();
        let ctrl_p = ControlParameters::default();
        let (a, b) = build_lqr_matrices(&sim_p).expect("linearization should succeed");
        let q = Matrix4::from_diagonal(&Vector4::new(
            ctrl_p.lqr_q_theta,
            ctrl_p.lqr_q_theta_dot,
            ctrl_p.lqr_q_phi_dot,
            ctrl_p.lqr_q_current,
        ));
        let p_mat = solve_continuous_are(&a, &b, &q, ctrl_p.lqr_r).expect("CARE should solve");
        let g = (b * b.transpose()) / ctrl_p.lqr_r;
        let res = a.transpose() * p_mat + p_mat * a - p_mat * g * p_mat + q;
        let rel_res = res.norm() / (q.norm() + 1.0);
        assert!(rel_res < 1e-7, "CARE residual too high: {rel_res}");

        let k = solve_lqr_gain(&a, &b, &q, ctrl_p.lqr_r).expect("LQR gain should be Hurwitz");
        assert!(k.iter().all(|v| v.is_finite()));

        let weights = suggest_bryson_weights(&sim_p);
        let (bg, poles_re, _poles_im) =
            bryson_gain_and_poles(&sim_p, Some(&weights)).expect("Bryson should succeed");
        assert_eq!(bg.len(), 4);
        assert!(poles_re.iter().all(|&r| r < 0.0));
    }

    #[test]
    fn test_rk5_energy_conservation_and_wrap() {
        assert!((wrap_angle(PI + 0.1) - (-PI + 0.1)).abs() < 1e-12);
        assert!((wrap_angle(-PI - 0.1) - (PI - 0.1)).abs() < 1e-12);

        let mut p = SimulationParameters::default();
        p.solver = crate::models::Solver::Rk5;
        p.damping = 0.0;
        p.wheel_damping = 0.0;
        p.motor_viscous_friction = 0.0;
        p.motor_constant = 1e-9; // decouple electrical Joule heating to test pure mechanical conservation
        p.initial_theta = 0.3;
        let mut sim = Simulation::new(p).unwrap();
        let (ke0, pe0) = sim.compute_energy_components();
        let e0 = ke0 + pe0;

        for _ in 0..500 {
            sim.step(0.0, 0.0);
        }
        let (ke1, pe1) = sim.compute_energy_components();
        let e1 = ke1 + pe1;
        assert!(
            (e1 - e0).abs() < 1e-6,
            "RK5 energy drift too large: e0={e0}, e1={e1}"
        );
    }

    #[test]
    fn test_lqr_and_pid_stabilization() {
        let sim_p = SimulationParameters::default();
        let ctrl_p = ControlParameters::default();

        // LQR stabilization
        let mut sim = Simulation::new(sim_p.clone()).unwrap();
        let mut lqr = LQRController::default();
        for _ in 0..2000 {
            let s = *sim.state();
            let v = lqr.compute_voltage(s[0], s[1], s[3], s[4], &sim_p, &ctrl_p);
            sim.step(v, 0.0);
        }
        assert!(lqr.warning().is_none());
        assert!(
            sim.state()[0].abs() < 0.005,
            "LQR failed to stabilize: theta={}",
            sim.state()[0]
        );

        // PID stabilization (verify it keeps pendulum upright without falling)
        let mut sim_pid = Simulation::new(sim_p.clone()).unwrap();
        let mut pid = PIDController::default();
        for _ in 0..3000 {
            let s = *sim_pid.state();
            let v = pid.compute_voltage(s[0], s[1], &sim_p, &ctrl_p);
            sim_pid.step(v, 0.0);
        }
        assert!(
            sim_pid.state()[0].abs() < 0.2,
            "PID failed to keep pendulum upright: theta={}",
            sim_pid.state()[0]
        );
    }

    #[test]
    fn test_swing_up_controller_and_auto_tuner() {
        let sim_p = SimulationParameters::default();
        let ctrl_p = ControlParameters::default();
        let mut su = SwingUpBalanceController::new(BalanceMode::Lqr);
        let v = su.compute_voltage(PI - 0.1, 0.0, 0.0, 0.0, &sim_p, &ctrl_p);
        assert!(v.is_finite() && v.abs() <= sim_p.max_voltage);

        // Verify PFL swing-up reaches upright zone from hanging down
        let mut pfl_sim_p = sim_p.clone();
        pfl_sim_p.initial_theta = PI - 0.01;
        let mut pfl_ctrl_p = ctrl_p.clone();
        pfl_ctrl_p.swing_up_method = crate::models::SwingUpMethod::Pfl;
        pfl_ctrl_p.pfl_kp = 5.0;
        pfl_ctrl_p.pfl_kd = 10.0;
        let mut sim_pfl = Simulation::new(pfl_sim_p.clone()).unwrap();
        let mut su_pfl = SwingUpBalanceController::new(BalanceMode::None);
        let mut min_abs_theta = PI;
        for _ in 0..10000 {
            let s = *sim_pfl.state();
            min_abs_theta = min_abs_theta.min(s[0].abs());
            let v_pfl = su_pfl.compute_voltage(s[0], s[1], s[3], s[4], &pfl_sim_p, &pfl_ctrl_p);
            sim_pfl.step(v_pfl, 0.0);
        }
        assert!(
            min_abs_theta < 0.35,
            "PFL swing-up failed to reach upright zone: min_abs_theta={min_abs_theta:.3}"
        );

        let cancel = Arc::new(AtomicBool::new(false));
        let res = run_coordinate_descent(
            TuningTarget::Pid,
            sim_p,
            ctrl_p,
            0.04,
            cancel,
            |_| {},
            |_| {},
        );
        assert!(res.is_some());
        let (_tgt, _gains, cost) = res.unwrap();
        assert!(cost.is_finite() && cost < 100.0, "auto_tuner cost={cost}");
    }

    #[test]
    fn test_lqi_mpc_observer_analysis_and_roa() {
        use crate::analysis::{compute_linear_analysis, compute_roa_map};
        use crate::controller::LqiController;
        use crate::models::{ObserverConfig, ObserverMode, RoaRequest};
        use crate::mpc::MpcController;
        use crate::observer::StateObserver;

        let sim_p = SimulationParameters::default();
        let ctrl_p = ControlParameters::default();

        // 1. LQI rejects constant torque disturbance
        let mut sim_lqi = Simulation::new(sim_p.clone()).unwrap();
        let mut lqi = LqiController::default();
        for _ in 0..4000 {
            let s = *sim_lqi.state();
            let v = lqi.compute_voltage(s[0], s[1], s[3], s[4], &sim_p, &ctrl_p);
            sim_lqi.step(v, 0.08);
        }
        assert!(
            sim_lqi.state()[0].abs() < 0.03,
            "LQI failed to reject bias: theta={}",
            sim_lqi.state()[0]
        );

        // 2. MPC stabilizes within voltage bounds
        let mut sim_mpc = Simulation::new(sim_p.clone()).unwrap();
        let mut mpc = MpcController::default();
        for _ in 0..2000 {
            let s = *sim_mpc.state();
            let v = mpc.compute_voltage(s[0], s[1], s[3], s[4], &sim_p, &ctrl_p);
            assert!(v.abs() <= sim_p.max_voltage + 1e-9);
            sim_mpc.step(v, 0.0);
        }
        assert!(
            sim_mpc.state()[0].abs() < 0.01,
            "MPC failed to stabilize: theta={}",
            sim_mpc.state()[0]
        );

        // 3. EKF Observer tracks true state under sensor noise
        let mut sim_obs = Simulation::new(sim_p.clone()).unwrap();
        let mut obs = StateObserver::new();
        let obs_cfg = ObserverConfig {
            mode: ObserverMode::Ekf,
            use_feedback: false,
            theta_noise_std: 0.002,
            phi_noise_std: 0.01,
            encoder_bits: 12,
        };
        obs.reset(0.05, 0.0, 0.0, 0.0);
        let mut lqr = LQRController::default();
        for _ in 0..1000 {
            let s = *sim_obs.state();
            let v = lqr.compute_voltage(s[0], s[1], s[3], s[4], &sim_p, &ctrl_p);
            sim_obs.step(v, 0.0);
            obs.step(sim_obs.state(), v, &sim_p, &obs_cfg);
        }
        let est = obs.estimated_state();
        assert!((est[0] - sim_obs.state()[0]).abs() < 0.02);

        // 4. Linear analysis
        let lin = compute_linear_analysis(&sim_p, &ctrl_p).expect("linear analysis should work");
        assert_eq!(lin.bode.len(), 72);
        assert!(lin.closed_loop_poles.real.iter().all(|&r| r < 0.0));

        // 5. Parallel ROA sweep
        let roa = compute_roa_map(
            &sim_p,
            &ctrl_p,
            &RoaRequest {
                mode: ControlMode::Lqr,
                theta_max_deg: 20.0,
                theta_dot_max: 2.0,
                n_theta: 5,
                n_theta_dot: 5,
            },
        )
        .expect("ROA sweep should work");
        assert_eq!(roa.cells.len(), 25);
        assert!(roa.success_rate > 0.2);
    }
}
