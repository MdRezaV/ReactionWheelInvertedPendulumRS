use std::fs;
use std::path::PathBuf;

use serde::{Deserialize, Serialize};
use tauri::{AppHandle, Manager};

use crate::models::{ControlMode, ControlParameters, ObserverConfig, SimulationParameters};

fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct PersistedSettings {
    pub simulation: SimulationParameters,
    pub control: ControlParameters,
    pub observer_config: ObserverConfig,
    pub control_mode: ControlMode,
    pub speed_multiplier: f64,
    pub hil_port: Option<String>,
    pub hil_deadzone_voltage: f64,
    pub hil_offset_rad: f64,
    pub hil_invert_sensor: bool,
    pub hil_invert_motor: bool,
    pub hil_auto_drift_adjust: bool,
    #[serde(default = "default_true")]
    pub hil_auto_zero_down: bool,
    #[serde(default)]
    pub hil_harmonics: [f64; 8],
    #[serde(default)]
    pub hil_raw_up_deg: Option<f64>,
    #[serde(default)]
    pub hil_raw_down_deg: Option<f64>,
    #[serde(default)]
    pub hil_nonlinear_rms_deg_s2: Option<f64>,
}

impl Default for PersistedSettings {
    fn default() -> Self {
        Self {
            simulation: SimulationParameters::default(),
            control: ControlParameters::default(),
            observer_config: ObserverConfig::default(),
            control_mode: ControlMode::None,
            speed_multiplier: 1.0,
            hil_port: None,
            hil_deadzone_voltage: 4.5,
            hil_offset_rad: 0.0,
            hil_invert_sensor: false,
            hil_invert_motor: false,
            hil_auto_drift_adjust: false,
            hil_auto_zero_down: true,
            hil_harmonics: [0.0; 8],
            hil_raw_up_deg: None,
            hil_raw_down_deg: None,
            hil_nonlinear_rms_deg_s2: None,
        }
    }
}

// Use the measured geometry only on first launch. Restoring a saved model
// must preserve its own calibration, including its COM and inertia overrides.
pub fn printed_simulation() -> SimulationParameters {
    #[derive(Deserialize)]
    struct Report {
        simulation_si: Geometry,
    }

    #[derive(Deserialize)]
    struct Geometry {
        pendulum_length_m: f64,
        pendulum_com_length_m: f64,
        pendulum_inertia_per_mass_m2: f64,
        wheel_outer_radius_m: f64,
        wheel_inner_radius_m: f64,
        wheel_inertia_per_mass_m2: f64,
    }

    let report: Report = serde_json::from_str(include_str!("../../measurements/printed-parts.json"))
        .expect("bundled print measurements must contain SI coefficients");
    let g = report.simulation_si;
    let defaults = SimulationParameters::default();
    SimulationParameters {
        pendulum_length: g.pendulum_length_m,
        pendulum_com_length: Some(g.pendulum_com_length_m),
        pendulum_inertia: Some(defaults.pendulum_mass * g.pendulum_inertia_per_mass_m2),
        wheel_outer_radius: g.wheel_outer_radius_m,
        wheel_inner_radius: g.wheel_inner_radius_m,
        wheel_inertia: Some(defaults.wheel_mass * g.wheel_inertia_per_mass_m2),
        initial_theta: 15.0_f64.to_radians(),
        ..defaults
    }
}

pub fn settings_path(app: &AppHandle) -> Option<PathBuf> {
    app.path()
        .app_config_dir()
        .ok()
        .map(|dir| dir.join("settings.json"))
}

pub fn load_settings(app: &AppHandle) -> Option<PersistedSettings> {
    let path = settings_path(app)?;
    let raw = fs::read_to_string(path).ok()?;
    serde_json::from_str::<PersistedSettings>(&raw).ok()
}

pub fn save_settings(app: &AppHandle, settings: &PersistedSettings) {
    let Some(path) = settings_path(app) else {
        return;
    };
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let Ok(json) = serde_json::to_string_pretty(settings) else {
        return;
    };
    let tmp = path.with_extension("json.tmp");
    if fs::write(&tmp, json).is_ok() {
        let _ = fs::rename(&tmp, &path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn printed_model_uses_the_bore_spacing_and_shaft_inertias() {
        let p = printed_simulation();
        p.validate().unwrap();
        assert!((p.pendulum_length - 0.130_185_92).abs() < 1e-8);
        assert_eq!((p.wheel_outer_radius, p.wheel_inner_radius), (0.070, 0.065));
        let q = crate::plant::effective_plant(&p);
        assert!((q.l_com - 0.033_075_96).abs() < 1e-8);
        assert!((q.i_p / p.pendulum_mass - 0.006_575_066).abs() < 1e-9);
        assert!((q.i_w / p.wheel_mass - 0.003_264_991).abs() < 1e-9);
        crate::simulation::Simulation::new(p).unwrap();
    }

    #[test]
    fn deadband_settings_and_legacy_defaults() {
        let mut s: PersistedSettings =
            serde_json::from_str(r#"{"control_mode":"deadband","control":{"db_top_deg":4.5}}"#)
                .unwrap();
        assert_eq!(s.control_mode, ControlMode::Deadband);
        assert_eq!(s.control.db_top_deg, 4.5);
        assert_eq!(s.control.db_band_deg, 0.1);
        s.control.validate().unwrap();
        s.control.db_filter_ms = 0.0;
        assert!(s.control.validate().is_err());
    }

    #[test]
    fn hardware_lqr_legacy_settings_and_bounds() {
        let mut p: ControlParameters =
            serde_json::from_str(r#"{"hardware_lqr":{"filter":false,"motor":1.1}}"#).unwrap();
        assert_eq!(p.hardware_lqr.window_ms, 85.);
        let decoded: ControlParameters =
            serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(p, decoded);
        p.hardware_lqr.lag_compensation = 1.1;
        assert!(p.validate().is_err());
        p.hardware_lqr.lag_compensation = 0.;
        p.hardware_lqr.window_ms = 0.;
        assert!(p.validate().is_err());
    }

    #[test]
    fn test_persisted_settings_round_trip() {
        let mut s = PersistedSettings::default();
        s.control.pid_kp = 18.5;
        s.hil_deadzone_voltage = 4.5;
        s.hil_offset_rad = 1.23;
        s.hil_invert_sensor = true;
        s.hil_auto_drift_adjust = false;
        s.hil_port = Some("/dev/ttyACM0".to_string());
        s.control_mode = ControlMode::Lqr;
        s.speed_multiplier = 2.0;

        let json = serde_json::to_string_pretty(&s).unwrap();
        let decoded: PersistedSettings = serde_json::from_str(&json).unwrap();
        assert_eq!(decoded.control.pid_kp, 18.5);
        assert_eq!(decoded.hil_deadzone_voltage, 4.5);
        assert_eq!(decoded.hil_offset_rad, 1.23);
        assert!(decoded.hil_invert_sensor);
        assert!(!decoded.hil_auto_drift_adjust);
        assert_eq!(decoded.hil_port.as_deref(), Some("/dev/ttyACM0"));
        assert_eq!(decoded.control_mode, ControlMode::Lqr);
        assert_eq!(decoded.speed_multiplier, 2.0);
    }
}
