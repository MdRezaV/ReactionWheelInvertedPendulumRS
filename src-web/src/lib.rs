#[path = "../../src-tauri/src/analysis.rs"]
mod analysis;
#[path = "../../src-tauri/src/auto_tuner.rs"]
mod auto_tuner;
#[path = "../../src-tauri/src/controller.rs"]
mod controller;
#[path = "../../src-tauri/src/lqr.rs"]
mod lqr;
#[path = "../../src-tauri/src/models.rs"]
mod models;
#[path = "../../src-tauri/src/mpc.rs"]
mod mpc;
#[path = "../../src-tauri/src/observer.rs"]
mod observer;
#[path = "../../src-tauri/src/plant.rs"]
mod plant;
#[path = "../../src-tauri/src/runtime.rs"]
mod runtime;
#[path = "../../src-tauri/src/simulation.rs"]
mod simulation;

// Browser adapter. Physics, feedback, estimators and analysis use the desktop source.
use models::{SimulationStatus, TuningTarget};
use runtime::SimRuntime;
use serde::{de::DeserializeOwned, Serialize};
use serde_json::Value;
use std::sync::{atomic::AtomicBool, Arc};
use wasm_bindgen::prelude::*;

fn parse<T: DeserializeOwned>(v: &Value) -> Result<T, String> {
    serde_json::from_value(v.clone()).map_err(|e| e.to_string())
}

fn json(v: impl Serialize) -> Result<String, String> {
    serde_json::to_string(&v).map_err(|e| e.to_string())
}

#[wasm_bindgen]
pub struct Engine(SimRuntime);

#[wasm_bindgen]
impl Engine {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self(SimRuntime::new())
    }

    pub fn advance(&mut self, count: usize, stride: usize) -> Result<String, String> {
        json(self.0.advance(count, stride))
    }

    /// The live worker transfers one numeric buffer per tick. The mode is
    /// constant for the entire batch. See decodeTelemetry in src/api/telemetry.ts.
    pub fn advance_live(&mut self, elapsed: f64) -> Vec<f64> {
        let batch = self.0.advance_live(elapsed);
        let mut data = Vec::with_capacity(batch.len() * 22);
        for s in batch {
            data.extend_from_slice(&[
                s.time, s.theta, s.theta_dot, s.theta_ddot, s.phi, s.phi_dot, s.phi_ddot,
                s.voltage, s.current, s.back_emf, s.motor_torque, s.wheel_torque, s.energy,
                s.kinetic_energy, s.potential_energy, s.angular_momentum,
                s.theta_hat.unwrap_or(f64::NAN), s.theta_dot_hat.unwrap_or(f64::NAN),
                s.phi_dot_hat.unwrap_or(f64::NAN), s.ghost_theta.unwrap_or(f64::NAN),
                s.ghost_theta_dot.unwrap_or(f64::NAN), s.ghost_voltage.unwrap_or(f64::NAN),
            ]);
        }
        data
    }

    pub fn disturbance_count(&self) -> usize {
        self.0.disturbance_count()
    }

    pub fn command(&mut self, name: &str, data: &str) -> Result<String, String> {
        let args: Value = serde_json::from_str(data).map_err(|e| e.to_string())?;
        let rt = &mut self.0;
        match name {
            "get_params" => return json(rt.params_response()),
            "get_status" => (),
            "sample" => return json(rt.telemetry_with_extras()),
            "update_params" => return json(rt.apply_update(parse(&args["request"])?)?),
            "start_simulation" | "resume_simulation" => {
                rt.reset_clock();
                rt.status = SimulationStatus::Running;
            }
            "stop_simulation" => rt.status = SimulationStatus::Stopped,
            "pause_simulation" => {
                if rt.status == SimulationStatus::Running {
                    rt.status = SimulationStatus::Paused;
                }
            }
            "reset_simulation" => {
                rt.status = SimulationStatus::Stopped;
                rt.end_grab();
                rt.sim.reset();
                rt.ctrl.reset();
                rt.reset_extras();
                rt.warnings.clear();
            }
            "set_control_mode" => rt.set_control_mode(parse(&args["mode"])?),
            "set_ghost_mode" => rt.set_ghost_mode(parse(&args["mode"])?),
            "set_speed" => {
                rt.speed_multiplier = parse::<f64>(&args["multiplier"])?.clamp(0.001, 10.0)
            }
            "set_manual_voltage" => rt.ctrl.set_manual_voltage(parse(&args["voltage"])?),
            "apply_disturbance" => rt.disturbances_insert(parse(&args["config"])?),
            "clear_disturbance" => rt.disturbances_clear(args["id"].as_str()),
            "grab_begin" => rt.begin_grab(),
            "grab_update" | "grab_end" => {
                let vel = parse::<f64>(&args["thetaDot"])?.clamp(-20.0, 20.0);
                rt.sim
                    .set_interaction_state(parse(&args["theta"])?, Some(vel))?;
                if name == "grab_end" {
                    rt.end_grab();
                }
            }
            "update_observer_config" => {
                rt.observer_config = parse(&args["config"])?;
                let s = *rt.sim.state();
                rt.observer.reset(s[0], s[1], s[3], s[4]);
            }
            "get_linear_analysis" => {
                return json(analysis::compute_linear_analysis(
                    rt.sim.params(),
                    rt.ctrl.control_params(),
                )?)
            }
            "get_lqr_suggestion" => return json(rt.lqr_suggestion()),
            "compute_roa_map_cmd" => {
                return json(analysis::compute_roa_map(
                    rt.sim.params(),
                    rt.ctrl.control_params(),
                    &parse(&args["request"])?,
                )?)
            }
            _ => return Err(format!("Unknown command {name}")),
        }
        json(rt.status_response())
    }

    pub fn tune(&mut self, data: &str, callback: &js_sys::Function) -> Result<String, String> {
        let args: Value = serde_json::from_str(data).map_err(|e| e.to_string())?;
        let target: TuningTarget = parse(&args["target"])?;
        let angle = args["initialAngle"]
            .as_f64()
            .unwrap_or(auto_tuner::DEFAULT_INITIAL_ANGLE);
        let send = |name: &str, payload: String| {
            let _ = callback.call2(&JsValue::NULL, &name.into(), &payload.into());
        };
        let mut params = self.0.params_response();
        if let Some((_, gains, _)) = auto_tuner::run_coordinate_descent(
            target,
            params.simulation,
            params.control.clone(),
            angle,
            Arc::new(AtomicBool::new(false)),
            |e| send("tuning-progress", json(e).unwrap()),
            |e| send("tuning-step-response", json(e).unwrap()),
        ) {
            params.control.apply_gains_map(&gains);
        }
        json(params.control)
    }
}
