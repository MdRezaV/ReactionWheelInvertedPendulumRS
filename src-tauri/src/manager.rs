use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tauri::{AppHandle, Emitter};

use crate::auto_tuner::{run_coordinate_descent, DEFAULT_INITIAL_ANGLE};
use crate::hil::HilManager;
use crate::models::{SimulationStatus, TuningTarget};
pub use crate::runtime::SimRuntime;

const MAX_DRAG_VELOCITY: f64 = 20.0;

pub struct AppState {
    pub runtime: Arc<Mutex<SimRuntime>>,
    pub tuner_cancel: Arc<Mutex<Option<Arc<AtomicBool>>>>,
    pub hil: HilManager,
}

impl AppState {
    pub fn new() -> Self {
        Self {
            runtime: Arc::new(Mutex::new(SimRuntime::new())),
            tuner_cancel: Arc::new(Mutex::new(None)),
            hil: HilManager::new(),
        }
    }
}

pub fn emit_status(app: &AppHandle, rt: &SimRuntime) {
    let _ = app.emit("status-update", rt.status_response());
}

pub fn emit_params(app: &AppHandle, rt: &SimRuntime) {
    let _ = app.emit("params-update", rt.params_response());
}

pub fn emit_telemetry_sample(app: &AppHandle, rt: &SimRuntime) {
    let sample = rt.telemetry_with_extras();
    let _ = app.emit("telemetry-batch", vec![sample]);
}

pub fn spawn_physics_loop(app: AppHandle, runtime: Arc<Mutex<SimRuntime>>) {
    tauri::async_runtime::spawn(async move {
        // Wake once per presentation batch. Each elapsed interval includes the
        // previous batch's compute time and any scheduler delay.
        let mut timer = tokio::time::interval(Duration::from_millis(16));
        timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            timer.tick().await;
            let mut rt = runtime.lock().unwrap();
            if rt.status != SimulationStatus::Running || rt.drag_active {
                continue;
            }
            let now = Instant::now();
            let elapsed = now.duration_since(rt.last_tick).as_secs_f64();
            rt.last_tick = now;
            let active = rt.disturbance_count();
            let batch = rt.advance_live(elapsed);
            if !batch.is_empty() {
                let _ = app.emit("telemetry-batch", batch);
            }
            if active != rt.disturbance_count() {
                emit_status(&app, &rt);
            }
        }
    });
}

pub fn clamp_drag_velocity(v: f64) -> f64 {
    v.clamp(-MAX_DRAG_VELOCITY, MAX_DRAG_VELOCITY)
}

pub fn start_auto_tuner_task(
    app: AppHandle,
    state: &AppState,
    target: TuningTarget,
    initial_angle: Option<f64>,
) {
    // Cancel any existing run
    if let Some(prev) = state.tuner_cancel.lock().unwrap().take() {
        prev.store(true, Ordering::Relaxed);
    }

    let cancel = Arc::new(AtomicBool::new(false));
    *state.tuner_cancel.lock().unwrap() = Some(cancel.clone());

    let (sim_params, ctrl_params) = {
        let rt = state.runtime.lock().unwrap();
        (rt.sim.params().clone(), rt.ctrl.control_params().clone())
    };
    let runtime = state.runtime.clone();
    let angle = initial_angle.unwrap_or(DEFAULT_INITIAL_ANGLE);

    tauri::async_runtime::spawn_blocking(move || {
        let app_prog = app.clone();
        let app_resp = app.clone();
        let res = run_coordinate_descent(
            target,
            sim_params,
            ctrl_params,
            angle,
            cancel,
            move |ev| {
                let _ = app_prog.emit("tuning-progress", ev);
            },
            move |ev| {
                let _ = app_resp.emit("tuning-step-response", ev);
            },
        );

        if let Some((_tgt, best_gains, _best_cost)) = res {
            let mut rt = runtime.lock().unwrap();
            let mut updated = rt.ctrl.control_params().clone();
            updated.apply_gains_map(&best_gains);
            rt.ctrl.update_control_params(updated);
            emit_params(&app, &rt);
        }
    });
}
