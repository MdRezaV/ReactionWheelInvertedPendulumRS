use std::collections::HashMap;
use std::f64::consts::PI;
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use crate::controller::ControllerManager;
use crate::lqr::{bryson_gain_and_poles, suggest_bryson_weights};
use crate::models::{
    ControlMode, ControlParameters, DisturbanceChannel, DisturbanceConfig, DisturbanceWaveform,
    ObserverConfig, ObserverMode, ParamsResponse, SimulationParameters, SimulationStatus,
    StatusResponse, TelemetrySample,
};
use crate::models::{LqrSuggestionResponse, ParamsUpdateRequest, PolesInfo};
use crate::observer::StateObserver;
use crate::simulation::Simulation;

struct DisturbanceEntry {
    config: DisturbanceConfig,
    step_count: usize,
}

pub struct SimRuntime {
    pub sim: Simulation,
    pub ctrl: ControllerManager,
    pub status: SimulationStatus,
    pub warnings: Vec<String>,
    pub speed_multiplier: f64,
    disturbances: HashMap<String, DisturbanceEntry>,
    pub drag_active: bool,
    pre_drag_mode: ControlMode,
    #[cfg(not(target_arch = "wasm32"))]
    pub last_tick: Instant,
    step_remainder: f64,
    rng: StdRng,
    pub observer_config: ObserverConfig,
    pub observer: StateObserver,
    pub ghost_mode: Option<ControlMode>,
    pub ghost_sim: Option<Simulation>,
    pub ghost_ctrl: Option<ControllerManager>,
    ghost_last_voltage: f64,
}

impl SimRuntime {
    pub fn new() -> Self {
        let sim_params = SimulationParameters::default();
        let ctrl_params = ControlParameters::default();
        let sim = Simulation::new(sim_params.clone()).expect("default sim params must be valid");
        let ctrl = ControllerManager::new(sim_params, ctrl_params);
        Self {
            sim,
            ctrl,
            status: SimulationStatus::Stopped,
            warnings: Vec::new(),
            speed_multiplier: 1.0,
            disturbances: HashMap::new(),
            drag_active: false,
            pre_drag_mode: ControlMode::None,
            #[cfg(not(target_arch = "wasm32"))]
            last_tick: Instant::now(),
            step_remainder: 0.0,
            rng: StdRng::from_entropy(),
            observer_config: ObserverConfig::default(),
            observer: StateObserver::new(),
            ghost_mode: None,
            ghost_sim: None,
            ghost_ctrl: None,
            ghost_last_voltage: 0.0,
        }
    }

    pub fn apply_update(&mut self, request: ParamsUpdateRequest) -> Result<ParamsResponse, String> {
        if let Some(sim_p) = request.simulation {
            sim_p.validate()?;
            self.sim.update_params(sim_p.clone())?;
            self.ctrl.update_sim_params(sim_p.clone());
            if let Some(gs) = &mut self.ghost_sim {
                let _ = gs.update_params(sim_p.clone());
            }
            if let Some(gc) = &mut self.ghost_ctrl {
                gc.update_sim_params(sim_p);
            }
        }
        if let Some(ctrl_p) = request.control {
            ctrl_p.validate()?;
            self.ctrl.update_control_params(ctrl_p.clone());
            if let Some(gc) = &mut self.ghost_ctrl {
                gc.update_control_params(ctrl_p);
            }
        }
        Ok(self.params_response())
    }

    pub fn lqr_suggestion(&self) -> LqrSuggestionResponse {
        let sim_params = self.sim.params().clone();
        let weights = suggest_bryson_weights(&sim_params);
        match bryson_gain_and_poles(&sim_params, Some(&weights)) {
            Ok((gain, real, imag)) => LqrSuggestionResponse {
                weights,
                gain: Some(gain),
                poles: Some(PolesInfo { real, imag }),
                error: None,
            },
            Err(e) => LqrSuggestionResponse {
                weights,
                gain: None,
                poles: None,
                error: Some(e),
            },
        }
    }

    pub fn status_response(&self) -> StatusResponse {
        StatusResponse {
            status: self.status,
            time: self.sim.time(),
            control_mode: self.ctrl.mode(),
            warnings: self.warnings.clone(),
            speed_multiplier: self.speed_multiplier,
            active_disturbances: self
                .disturbances
                .values()
                .map(|e| e.config.clone())
                .collect(),
            ghost_mode: self.ghost_mode,
            observer_config: self.observer_config.clone(),
        }
    }

    pub fn telemetry_with_extras(&self) -> TelemetrySample {
        let mut sample = self.sim.get_telemetry(self.ctrl.mode());
        if self.observer_config.mode != ObserverMode::None {
            let est = self.observer.estimated_state();
            sample.theta_hat = Some(est[0]);
            sample.theta_dot_hat = Some(est[1]);
            sample.phi_dot_hat = Some(est[2]);
        }
        if let Some(gs) = &self.ghost_sim {
            let st = gs.state();
            sample.ghost_theta = Some(st[0]);
            sample.ghost_theta_dot = Some(st[1]);
            sample.ghost_voltage = Some(self.ghost_last_voltage);
        }
        sample
    }

    pub fn set_ghost_mode(&mut self, mode: Option<ControlMode>) {
        self.ghost_mode = mode;
        match mode {
            Some(m) => {
                let sp = self.sim.params().clone();
                let cp = self.ctrl.control_params().clone();
                let mut gsim = Simulation::new(sp.clone()).unwrap();
                gsim.reset();
                let mut gctrl = ControllerManager::new(sp, cp);
                gctrl.set_mode(m);
                self.ghost_sim = Some(gsim);
                self.ghost_ctrl = Some(gctrl);
                self.ghost_last_voltage = 0.0;
            }
            None => {
                self.ghost_sim = None;
                self.ghost_ctrl = None;
                self.ghost_last_voltage = 0.0;
            }
        }
    }

    pub fn reset_extras(&mut self) {
        let s = *self.sim.state();
        self.observer.reset(s[0], s[1], s[3], s[4]);
        if let (Some(gs), Some(gc)) = (&mut self.ghost_sim, &mut self.ghost_ctrl) {
            gs.reset();
            gc.reset();
            self.ghost_last_voltage = 0.0;
        }
    }

    pub fn params_response(&self) -> ParamsResponse {
        ParamsResponse {
            simulation: self.sim.params().clone(),
            control: self.ctrl.control_params().clone(),
        }
    }

    pub fn collect_warnings(&mut self) {
        let warning = self.ctrl.lqr_warning();
        if self.warnings.len() <= 1 && self.warnings.first().map(String::as_str) == warning {
            return;
        }
        self.warnings.clear();
        if let Some(w) = warning {
            self.warnings.push(w.to_string());
        }
    }

    pub fn disturbance_count(&self) -> usize {
        self.disturbances.len()
    }

    pub fn disturbances_insert(&mut self, config: DisturbanceConfig) {
        let id = config.id.clone();
        self.disturbances.insert(
            id,
            DisturbanceEntry {
                config,
                step_count: 0,
            },
        );
    }

    pub fn disturbances_clear(&mut self, id: Option<&str>) {
        match id {
            Some(k) => {
                self.disturbances.remove(k);
            }
            None => {
                self.disturbances.clear();
            }
        }
    }

    pub fn begin_grab(&mut self) {
        if self.drag_active {
            return;
        }
        self.drag_active = true;
        self.pre_drag_mode = self.ctrl.mode();
        if self.pre_drag_mode != ControlMode::None {
            self.ctrl.set_mode(ControlMode::None);
        }
    }

    pub fn end_grab(&mut self) {
        if !self.drag_active {
            return;
        }
        self.drag_active = false;
        self.reset_clock();
        self.ctrl.reset();
        if self.pre_drag_mode != ControlMode::None {
            self.ctrl.set_mode(self.pre_drag_mode);
        }
        self.collect_warnings();
    }

    pub fn set_control_mode(&mut self, mode: ControlMode) {
        if self.drag_active {
            self.pre_drag_mode = mode;
            return;
        }
        self.ctrl.set_mode(mode);
        self.collect_warnings();
    }

    pub fn reset_clock(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.last_tick = Instant::now();
        }
        self.step_remainder = 0.0;
    }

    /// Convert real elapsed time to complete controller steps. Keep the fractional
    /// part in seconds across ticks, including at speeds below 1x. Bound catch-up
    /// after a suspended window so control commands can still be processed.
    pub fn advance_live(&mut self, elapsed: f64) -> Vec<TelemetrySample> {
        if self.status != SimulationStatus::Running || self.drag_active {
            return Vec::new();
        }
        let dt = self.sim.time_step();
        let budget = self.step_remainder + elapsed.clamp(0.0, 0.1) * self.speed_multiplier;
        let steps = (budget / dt).floor();
        self.step_remainder = budget - steps * dt;
        // Sample at approximately 250 Hz, including the last state in each batch.
        let stride = (0.004 / dt).round() as usize;
        self.advance((steps as usize).min(1000), stride)
    }

    pub fn advance(&mut self, mut count: usize, stride: usize) -> Vec<TelemetrySample> {
        let stride = stride.max(1);
        let mut batch = Vec::with_capacity(count.div_ceil(stride));
        while count > 0 {
            let chunk = count.min(stride);
            for _ in 0..chunk {
                self.physics_step();
            }
            batch.push(self.telemetry_with_extras());
            count -= chunk;
        }
        batch
    }

    pub fn physics_step(&mut self) {
        if self.drag_active {
            return;
        }
        let s = *self.sim.state();
        let (c_th, c_thd, c_phd, c_i) = if self.observer_config.mode != ObserverMode::None
            && self.observer_config.use_feedback
        {
            let est = self.observer.estimated_state();
            (est[0], est[1], est[2], est[3])
        } else {
            (s[0], s[1], s[3], s[4])
        };
        let mut voltage = self.ctrl.compute_voltage(c_th, c_thd, c_phd, c_i);
        self.collect_warnings();

        let mut total_dist_voltage = 0.0;
        let mut total_dist_torque = 0.0;
        let t = self.sim.time();

        self.disturbances.retain(|_, entry| {
            let cfg = &entry.config;
            let val = match cfg.waveform {
                DisturbanceWaveform::Constant => cfg.amplitude,
                DisturbanceWaveform::Sinusoidal => {
                    cfg.amplitude * (2.0 * PI * cfg.frequency * t).sin()
                }
                DisturbanceWaveform::Pulse => {
                    let phase = (t * cfg.frequency).rem_euclid(1.0);
                    if phase < cfg.duty_cycle {
                        cfg.amplitude
                    } else {
                        0.0
                    }
                }
                DisturbanceWaveform::Sawtooth => {
                    cfg.amplitude * (2.0 * ((t * cfg.frequency).rem_euclid(1.0)) - 1.0)
                }
                DisturbanceWaveform::GaussianNoise => {
                    // Box-Muller transform for normal(mean, std)
                    let u1: f64 = self.rng.gen::<f64>().max(1e-12);
                    let u2: f64 = self.rng.gen::<f64>();
                    let z0 = (-2.0_f64 * u1.ln()).sqrt() * (2.0 * PI * u2).cos();
                    cfg.mean + cfg.std * z0
                }
            };

            match cfg.channel {
                DisturbanceChannel::Voltage => total_dist_voltage += val,
                DisturbanceChannel::Torque => total_dist_torque += val,
            }

            if cfg.duration_steps == 0 {
                return true;
            }
            entry.step_count += 1;
            entry.step_count < cfg.duration_steps
        });

        voltage += total_dist_voltage;
        self.sim.step(voltage, total_dist_torque);

        // Advance observer
        if self.observer_config.mode != ObserverMode::None {
            self.observer.step(
                self.sim.state(),
                voltage,
                self.sim.params(),
                &self.observer_config,
            );
        }

        // Advance ghost simulation with identical disturbances
        if let (Some(gs), Some(gc)) = (&mut self.ghost_sim, &mut self.ghost_ctrl) {
            let g_s = *gs.state();
            let gv = gc.compute_voltage(g_s[0], g_s[1], g_s[3], g_s[4]);
            let gv_total = gv + total_dist_voltage;
            gs.step(gv_total, total_dist_torque);
            self.ghost_last_voltage = gv_total;
            if !gs.state_is_finite() {
                gs.reset();
                gc.reset_active();
            }
        }

        if !self.sim.state_is_finite() {
            self.sim.reset();
            self.ctrl.reset_active();
            self.warnings
                .push("Numerical instability detected; simulation was auto-reset.".to_string());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slow_playback_carries_fractional_steps_and_expires_impulses_on_time() {
        let mut rt = SimRuntime::new();
        rt.status = SimulationStatus::Running;
        rt.speed_multiplier = 0.25;
        rt.set_ghost_mode(Some(ControlMode::None));
        rt.disturbances_insert(
            serde_json::from_str(
                r#"{"channel":"torque","waveform":"constant","amplitude":0.6,"duration_steps":5}"#,
            )
            .unwrap(),
        );
        assert!(rt.advance_live(0.003).is_empty());
        let first = rt.advance_live(0.0165);
        assert_eq!(first.len(), 1);
        assert!((first[0].time - 0.004).abs() < 1e-12);
        assert_eq!(rt.disturbance_count(), 1);
        let second = rt.advance_live(0.013);
        assert_eq!(rt.disturbance_count(), 0);

        let mut reference = Simulation::new(SimulationParameters::default()).unwrap();
        for i in 0..8 {
            reference.step(0.0, if i < 5 { 0.6 } else { 0.0 });
        }
        assert_eq!(rt.sim.state(), reference.state());
        assert_eq!(
            second.last().unwrap().ghost_theta,
            Some(reference.state()[0])
        );
    }
}
