use std::f64::consts::PI;
use std::io::{BufRead, BufReader, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use tauri::{AppHandle, Emitter};

use crate::identification::{Fit, Identification};
use crate::manager::{emit_status, SimRuntime};
use crate::models::{ControlMode, SimulationStatus, TelemetrySample, ZeroMode};
use crate::sensor_cal::{
    KinematicTracker, SensorCalibration, VelocityEquilibriumEstimator, AS5600_COUNTS,
};
use crate::simulation::wrap_angle;

const PICO_VID: u16 = 0x2E8A;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HilPortInfo {
    pub port_name: String,
    pub description: String,
    pub is_pico: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HilStatus {
    pub connected: bool,
    pub port: Option<String>,
    pub motor_enabled: bool,
    pub manual_voltage: f64,
    pub deadzone_voltage: f64,
    pub max_voltage: f64,
    pub offset_rad: f64,
    pub invert_sensor: bool,
    pub invert_motor: bool,
    pub auto_drift_adjust: bool,
    pub auto_zero_down: bool,
    pub raw_angle: u16,
    pub raw_deg: f64,
    pub calibrated_deg: f64,
    pub corrected_deg: Option<f64>,
    pub zero_bias_deg: f64,
    pub falling: bool,
    pub theta_rad: f64,
    pub theta_dot: f64,
    pub magnet_detected: bool,
    pub magnet_too_weak: bool,
    pub magnet_too_strong: bool,
    pub agc: u8,
    pub magnitude: u16,
    pub applied_voltage: f64,
    pub loop_hz: f64,
    pub identification: Fit,
    pub residual_torque: Option<f64>,
    pub reaction_torque: Option<f64>,
    pub crossings: u32,
    pub harmonics: [f64; 8],
    pub raw_up_deg: Option<f64>,
    pub raw_down_deg: Option<f64>,
    pub vel_est_down_deg: Option<f64>,
    pub vel_est_down_samples: u32,
    pub vel_est_up_deg: Option<f64>,
    pub vel_est_up_samples: u32,
    pub vel_est_up_neg_samples: u32,
    pub vel_est_up_pos_samples: u32,
    pub nonlinear_cal_active: bool,
    pub nonlinear_peak_deg: f64,
    pub nonlinear_rms_deg_s2: Option<f64>,
    pub fit_360_ready: bool,
    pub fit_360_coverage_pct: f64,
    pub fit_360_bin_mask: u16,
    pub auto_cal_active: bool,
    pub auto_cal_stage: String,
    pub last_error: Option<String>,
}

impl Default for HilStatus {
    fn default() -> Self {
        Self {
            connected: false,
            port: None,
            motor_enabled: false,
            manual_voltage: 0.0,
            deadzone_voltage: 4.5,
            max_voltage: 12.0,
            offset_rad: 0.0,
            invert_sensor: false,
            invert_motor: false,
            auto_drift_adjust: false,
            auto_zero_down: true,
            raw_angle: 0,
            raw_deg: 0.0,
            calibrated_deg: 0.0,
            corrected_deg: None,
            zero_bias_deg: 0.,
            falling: false,
            theta_rad: 0.0,
            theta_dot: 0.0,
            magnet_detected: false,
            magnet_too_weak: false,
            magnet_too_strong: false,
            agc: 0,
            magnitude: 0,
            applied_voltage: 0.0,
            loop_hz: 0.0,
            identification: Fit::default(),
            residual_torque: None,
            reaction_torque: None,
            crossings: 0,
            harmonics: [0.0; 8],
            raw_up_deg: None,
            raw_down_deg: None,
            vel_est_down_deg: None,
            vel_est_down_samples: 0,
            vel_est_up_deg: None,
            vel_est_up_samples: 0,
            vel_est_up_neg_samples: 0,
            vel_est_up_pos_samples: 0,
            nonlinear_cal_active: false,
            nonlinear_peak_deg: 0.0,
            nonlinear_rms_deg_s2: None,
            fit_360_ready: false,
            fit_360_coverage_pct: 0.0,
            fit_360_bin_mask: 0,
            auto_cal_active: false,
            auto_cal_stage: String::new(),
            last_error: None,
        }
    }
}

fn calibration_from_status(st: &HilStatus) -> SensorCalibration {
    SensorCalibration {
        offset_rad: st.offset_rad,
        invert_sensor: st.invert_sensor,
        harmonics: st.harmonics,
        raw_up_deg: st.raw_up_deg,
        raw_down_deg: st.raw_down_deg,
        nonlinear_rms_deg_s2: st.nonlinear_rms_deg_s2,
    }
}

fn apply_calibration_to_status(st: &mut HilStatus, cal: &SensorCalibration) {
    st.offset_rad = cal.offset_rad;
    st.invert_sensor = cal.invert_sensor;
    st.harmonics = cal.harmonics;
    st.raw_up_deg = cal.raw_up_deg;
    st.raw_down_deg = cal.raw_down_deg;
    st.nonlinear_rms_deg_s2 = cal.nonlinear_rms_deg_s2;
    st.nonlinear_cal_active = cal.has_harmonics();
    st.nonlinear_peak_deg = cal.peak_correction_deg();
    let (theta, _) = cal.map_raw(st.raw_angle);
    st.theta_rad = theta;
    st.calibrated_deg = theta.to_degrees();
    st.corrected_deg = None;
    st.falling = false;
}

/// Convert raw 12-bit AS5600 count (0..4095) into wrapped [-pi, pi) radians
/// after optional sign inversion and offset subtraction.
#[cfg(test)]
pub fn raw_to_calibrated_rad(raw_angle: u16, offset_rad: f64, invert_sensor: bool) -> f64 {
    let raw_rad = (raw_angle as f64) * (2.0 * PI) / AS5600_COUNTS;
    let signed = if invert_sensor { -raw_rad } else { raw_rad };
    wrap_angle(signed - offset_rad)
}

/// Compute `offset_rad` so that `raw_angle` maps to `target_deg` (e.g. 180.0 when hanging down).
#[cfg(test)]
pub fn compute_offset_for_target(raw_angle: u16, target_deg: f64, invert_sensor: bool) -> f64 {
    let raw_rad = (raw_angle as f64) * (2.0 * PI) / AS5600_COUNTS;
    let signed = if invert_sensor { -raw_rad } else { raw_rad };
    wrap_angle(signed - target_deg.to_radians())
}

/// Remap non-zero commanded voltage with a smooth ramp up to `deadzone_v` over `SOFT_BAND`
/// and linear scaling in `[deadzone_v, max_v]` above `SOFT_BAND` to avoid ±deadzone bang-bang chatter.
pub fn compensate_deadzone(cmd_v: f64, deadzone_v: f64, max_v: f64) -> f64 {
    const SOFT_BAND: f64 = 0.8;
    if cmd_v.abs() < 0.05 {
        return 0.0;
    }
    if deadzone_v <= 0.0 {
        return cmd_v.clamp(-max_v, max_v);
    }
    let dz = deadzone_v.clamp(0.0, (max_v - 0.1).max(0.0));
    let abs_v = cmd_v.abs();
    if abs_v < SOFT_BAND {
        return cmd_v.signum() * dz * (abs_v / SOFT_BAND);
    }
    let span = (max_v - SOFT_BAND).max(0.1);
    let frac = ((abs_v - SOFT_BAND) / span).clamp(0.0, 1.0);
    cmd_v.signum() * (dz + frac * (max_v - dz))
}

#[derive(Debug, Clone)]
struct HilSharedState {
    status: HilStatus,
    auto_cal_cmd: AutoCalCommand,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AutoCalCommand {
    Idle,
    StartRequested,
    CancelRequested,
}

pub(crate) fn build_persisted_settings(
    rt: &SimRuntime,
    hil: &HilStatus,
) -> crate::settings::PersistedSettings {
    crate::settings::PersistedSettings {
        simulation: rt.sim.params().clone(),
        control: rt.ctrl.control_params().clone(),
        observer_config: rt.observer_config.clone(),
        control_mode: rt.ctrl.mode(),
        speed_multiplier: rt.speed_multiplier,
        hil_port: hil.port.clone(),
        hil_deadzone_voltage: hil.deadzone_voltage,
        hil_offset_rad: hil.offset_rad,
        hil_invert_sensor: hil.invert_sensor,
        hil_invert_motor: hil.invert_motor,
        hil_auto_drift_adjust: hil.auto_drift_adjust,
        hil_auto_zero_down: hil.auto_zero_down,
        hil_harmonics: hil.harmonics,
        hil_raw_up_deg: hil.raw_up_deg,
        hil_raw_down_deg: hil.raw_down_deg,
        hil_nonlinear_rms_deg_s2: hil.nonlinear_rms_deg_s2,
    }
}

fn persist_hil_settings(
    app: &AppHandle,
    runtime: &Arc<Mutex<SimRuntime>>,
    shared: &Arc<Mutex<HilSharedState>>,
) {
    let snapshot = {
        let rt = runtime.lock().unwrap();
        let hil = shared.lock().unwrap().status.clone();
        build_persisted_settings(&rt, &hil)
    };
    crate::settings::save_settings(app, &snapshot);
}

pub struct HilManager {
    shared: Arc<Mutex<HilSharedState>>,
    estimator: Arc<Mutex<VelocityEquilibriumEstimator>>,
    stop_flag: Mutex<Option<Arc<AtomicBool>>>,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl HilManager {
    pub fn new() -> Self {
        Self {
            shared: Arc::new(Mutex::new(HilSharedState {
                status: HilStatus::default(),
                auto_cal_cmd: AutoCalCommand::Idle,
            })),
            estimator: Arc::new(Mutex::new(VelocityEquilibriumEstimator::default())),
            stop_flag: Mutex::new(None),
            worker: Mutex::new(None),
        }
    }

    pub fn list_ports() -> Vec<HilPortInfo> {
        let mut out = Vec::new();
        if let Ok(ports) = serialport::available_ports() {
            for p in ports {
                let (is_pico, desc) = match &p.port_type {
                    serialport::SerialPortType::UsbPort(info) => {
                        let pico = info.vid == PICO_VID;
                        let product = info.product.as_deref().unwrap_or(if pico {
                            "Raspberry Pi Pico"
                        } else {
                            "USB Serial"
                        });
                        (
                            pico,
                            format!("{product} ({:04x}:{:04x})", info.vid, info.pid),
                        )
                    }
                    serialport::SerialPortType::PciPort => (false, "PCI Serial".to_string()),
                    serialport::SerialPortType::BluetoothPort => (false, "Bluetooth".to_string()),
                    serialport::SerialPortType::Unknown => (false, "Serial Port".to_string()),
                };
                out.push(HilPortInfo {
                    port_name: p.port_name,
                    description: desc,
                    is_pico,
                });
            }
        }
        out.sort_by(|a, b| {
            b.is_pico
                .cmp(&a.is_pico)
                .then_with(|| a.port_name.cmp(&b.port_name))
        });
        out
    }

    pub fn status(&self) -> HilStatus {
        self.shared.lock().unwrap().status.clone()
    }

    pub fn load_persisted(
        &self,
        port: Option<String>,
        deadzone_voltage: f64,
        offset_rad: f64,
        invert_sensor: bool,
        invert_motor: bool,
        auto_drift_adjust: bool,
        auto_zero_down: bool,
        max_voltage: f64,
        harmonics: [f64; 8],
        raw_up_deg: Option<f64>,
        raw_down_deg: Option<f64>,
        nonlinear_rms_deg_s2: Option<f64>,
    ) {
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.connected = false;
            guard.status.motor_enabled = false;
            guard.status.manual_voltage = 0.0;
            guard.status.port = port;
            guard.status.max_voltage = max_voltage.max(1.0);
            guard.status.deadzone_voltage =
                deadzone_voltage.clamp(0.0, (guard.status.max_voltage - 0.1).max(0.0));
            guard.status.invert_motor = invert_motor;
            guard.status.auto_drift_adjust = auto_drift_adjust;
            guard.status.auto_zero_down = auto_zero_down;
            let cal = SensorCalibration {
                offset_rad,
                invert_sensor,
                harmonics,
                raw_up_deg,
                raw_down_deg,
                nonlinear_rms_deg_s2,
            };
            apply_calibration_to_status(&mut guard.status, &cal);
        }
        self.estimator.lock().unwrap().reset(invert_sensor);
    }

    pub fn apply_persisted_config(
        &self,
        app: &AppHandle,
        port: Option<String>,
        deadzone_voltage: f64,
        offset_rad: f64,
        invert_sensor: bool,
        invert_motor: bool,
        auto_drift_adjust: bool,
        auto_zero_down: bool,
        max_voltage: f64,
        harmonics: [f64; 8],
        raw_up_deg: Option<f64>,
        raw_down_deg: Option<f64>,
        nonlinear_rms_deg_s2: Option<f64>,
    ) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            if !guard.status.connected {
                guard.status.port = port;
            }
            guard.status.max_voltage = max_voltage.max(1.0);
            guard.status.deadzone_voltage =
                deadzone_voltage.clamp(0.0, (guard.status.max_voltage - 0.1).max(0.0));
            guard.status.invert_motor = invert_motor;
            guard.status.auto_drift_adjust = auto_drift_adjust;
            guard.status.auto_zero_down = auto_zero_down;
            let cal = SensorCalibration {
                offset_rad,
                invert_sensor,
                harmonics,
                raw_up_deg,
                raw_down_deg,
                nonlinear_rms_deg_s2,
            };
            apply_calibration_to_status(&mut guard.status, &cal);
        }
        self.estimator.lock().unwrap().reset(invert_sensor);
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    fn emit_hil_status(&self, app: &AppHandle) {
        let st = self.status();
        let _ = app.emit("hil-status", st);
    }

    pub fn disconnect(&self, app: Option<&AppHandle>) -> HilStatus {
        if let Some(flag) = self.stop_flag.lock().unwrap().take() {
            flag.store(true, Ordering::Relaxed);
        }
        if let Some(handle) = self.worker.lock().unwrap().take() {
            let _ = handle.join();
        }
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.connected = false;
            guard.status.motor_enabled = false;
            guard.status.applied_voltage = 0.0;
            guard.status.loop_hz = 0.0;
            guard.status.auto_cal_active = false;
            guard.auto_cal_cmd = AutoCalCommand::Idle;
        }
        let st = self.status();
        if let Some(a) = app {
            let _ = a.emit("hil-status", st.clone());
        }
        st
    }

    pub fn connect(
        &self,
        app: AppHandle,
        runtime: Arc<Mutex<SimRuntime>>,
        port_name: String,
    ) -> Result<HilStatus, String> {
        self.disconnect(None);

        // Stop software simulation while HIL is active
        let max_v = {
            let mut rt = runtime.lock().unwrap();
            rt.status = SimulationStatus::Stopped;
            emit_status(&app, &rt);
            rt.sim.params().max_voltage
        };

        let mut port = serialport::new(&port_name, 115_200)
            .timeout(Duration::from_millis(120))
            .open()
            .map_err(|e| format!("Failed to open {port_name}: {e}"))?;
        let _ = port.write_data_terminal_ready(true);
        std::thread::sleep(Duration::from_millis(100));
        let _ = port.clear(serialport::ClearBuffer::All);

        // Handshake with ping -> PONG
        port.write_all(b"ping\n")
            .and_then(|_| port.flush())
            .map_err(|e| format!("Failed to write ping to {port_name}: {e}"))?;

        let mut reader = BufReader::new(
            port.try_clone()
                .map_err(|e| format!("Failed to clone serial port: {e}"))?,
        );
        let mut pong_ok = false;
        let mut line_buf = String::new();
        for _ in 0..4 {
            line_buf.clear();
            match reader.read_line(&mut line_buf) {
                Ok(n) if n > 0 => {
                    if line_buf.trim() == "PONG" {
                        pong_ok = true;
                        break;
                    }
                }
                _ => break,
            }
        }
        if !pong_ok {
            return Err(format!(
                "Device on {port_name} did not respond with PONG. Make sure hw_test HIL firmware is flashed."
            ));
        }

        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.identification = Fit::default();
            guard.status.crossings = 0;
            guard.status.residual_torque = None;
            guard.status.reaction_torque = None;
            guard.status.connected = true;
            guard.status.port = Some(port_name.clone());
            guard.status.motor_enabled = false;
            guard.status.max_voltage = max_v;
            guard.status.applied_voltage = 0.0;
            guard.status.auto_cal_active = false;
            guard.status.auto_cal_stage.clear();
            guard.auto_cal_cmd = AutoCalCommand::Idle;
            guard.status.last_error = None;
        }
        self.emit_hil_status(&app);

        let stop_flag = Arc::new(AtomicBool::new(false));
        *self.stop_flag.lock().unwrap() = Some(stop_flag.clone());

        let invert_sensor = self.shared.lock().unwrap().status.invert_sensor;
        self.estimator.lock().unwrap().reset(invert_sensor);

        let shared = self.shared.clone();
        let estimator = self.estimator.clone();
        let handle = std::thread::spawn(move || {
            run_hil_loop(app, runtime, shared, estimator, stop_flag, port, reader);
        });
        *self.worker.lock().unwrap() = Some(handle);

        Ok(self.status())
    }

    pub fn set_motor_enabled(&self, app: &AppHandle, enabled: bool) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.motor_enabled = enabled && guard.status.connected;
            if guard.status.motor_enabled && guard.status.auto_cal_active {
                guard.auto_cal_cmd = AutoCalCommand::CancelRequested;
                guard.status.auto_cal_active = false;
                guard.status.auto_cal_stage.clear();
            }
            if !guard.status.motor_enabled {
                guard.status.applied_voltage = 0.0;
            }
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn set_manual_voltage(&self, app: &AppHandle, voltage: f64) -> Result<HilStatus, String> {
        if !voltage.is_finite() {
            return Err("voltage must be finite".to_string());
        }
        {
            let mut guard = self.shared.lock().unwrap();
            let max_v = guard.status.max_voltage.max(1.0);
            guard.status.manual_voltage = voltage.clamp(-max_v, max_v);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        Ok(st)
    }

    pub fn set_deadzone_voltage(&self, app: &AppHandle, voltage: f64) -> Result<HilStatus, String> {
        if !voltage.is_finite() {
            return Err("deadzone voltage must be finite".to_string());
        }
        {
            let mut guard = self.shared.lock().unwrap();
            let max_dz = (guard.status.max_voltage - 0.1).max(0.0);
            guard.status.deadzone_voltage = voltage.clamp(0.0, max_dz);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        Ok(st)
    }

    pub fn calibrate_offset(&self, app: &AppHandle, target_deg: f64) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            let raw_deg = (guard.status.raw_angle as f64) * 360.0 / AS5600_COUNTS;
            let mut cal = calibration_from_status(&guard.status);
            cal.set_single_point(raw_deg, target_deg, false);
            apply_calibration_to_status(&mut guard.status, &cal);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn reset_offset(&self, app: &AppHandle) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            let cal = SensorCalibration {
                invert_sensor: guard.status.invert_sensor,
                ..Default::default()
            };
            apply_calibration_to_status(&mut guard.status, &cal);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn set_inversions(
        &self,
        app: &AppHandle,
        invert_sensor: bool,
        invert_motor: bool,
    ) -> HilStatus {
        let sensor_changed = {
            let mut guard = self.shared.lock().unwrap();
            let changed = guard.status.invert_sensor != invert_sensor;
            guard.status.invert_motor = invert_motor;
            let mut cal = calibration_from_status(&guard.status);
            cal.invert_sensor = invert_sensor;
            if changed {
                cal.harmonics = [0.0; 8];
                cal.raw_up_deg = None;
                cal.raw_down_deg = None;
                cal.nonlinear_rms_deg_s2 = None;
            }
            apply_calibration_to_status(&mut guard.status, &cal);
            changed
        };
        if sensor_changed {
            self.estimator.lock().unwrap().reset(invert_sensor);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn apply_velocity_calibration(
        &self,
        app: &AppHandle,
        use_down: bool,
        use_up: bool,
    ) -> Result<HilStatus, String> {
        let ((down_opt, _), (up_opt, _)) = {
            let est = self.estimator.lock().unwrap();
            (est.down_estimate(), est.up_estimate())
        };
        {
            let mut guard = self.shared.lock().unwrap();
            if !guard.status.connected || guard.status.motor_enabled {
                return Err("Connect the Pico and disarm the motor before calibrating.".into());
            }
            let mut cal = calibration_from_status(&guard.status);
            match (use_up, use_down, up_opt, down_opt) {
                (true, true, Some(up), Some(down)) => cal.set_from_two_points(up, down),
                (false, true, _, Some(down)) => cal.set_single_point(down, 180.0, false),
                (true, false, Some(up), _) => cal.set_single_point(up, 0.0, false),
                _ => {
                    return Err(
                        "Let the arm swing freely, then release near upright on both sides.".into(),
                    )
                }
            }
            apply_calibration_to_status(&mut guard.status, &cal);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        Ok(st)
    }

    pub fn fit_360_calibration(&self, app: &AppHandle) -> Result<HilStatus, String> {
        let cur_offset = self.shared.lock().unwrap().status.offset_rad;
        let fit = self
            .estimator
            .lock()
            .unwrap()
            .fit_360_calibration(cur_offset)?;
        {
            let mut guard = self.shared.lock().unwrap();
            apply_calibration_to_status(&mut guard.status, &fit.calibration);
            guard.status.last_error = None;
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        Ok(st)
    }

    pub fn clear_nonlinear_calibration(&self, app: &AppHandle) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            let mut cal = calibration_from_status(&guard.status);
            cal.harmonics = [0.0; 8];
            cal.raw_up_deg = None;
            cal.raw_down_deg = None;
            cal.nonlinear_rms_deg_s2 = None;
            apply_calibration_to_status(&mut guard.status, &cal);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn reset_velocity_estimator(&self, app: &AppHandle) -> HilStatus {
        let inv = self.shared.lock().unwrap().status.invert_sensor;
        self.estimator.lock().unwrap().reset(inv);
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.vel_est_down_deg = None;
            guard.status.vel_est_down_samples = 0;
            guard.status.vel_est_up_deg = None;
            guard.status.vel_est_up_samples = 0;
            guard.status.vel_est_up_neg_samples = 0;
            guard.status.vel_est_up_pos_samples = 0;
            guard.status.fit_360_ready = false;
            guard.status.fit_360_coverage_pct = 0.0;
            guard.status.fit_360_bin_mask = 0;
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn set_auto_drift_adjust(&self, app: &AppHandle, enabled: bool) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.auto_drift_adjust = enabled;
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn set_auto_zero_down(&self, app: &AppHandle, enabled: bool) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.auto_zero_down = enabled;
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn start_auto_calibrate(&self, app: &AppHandle) -> Result<HilStatus, String> {
        {
            let mut guard = self.shared.lock().unwrap();
            if !guard.status.connected {
                return Err("Connect the Pico before starting auto-calibration.".into());
            }
            if guard.status.motor_enabled {
                return Err("Disarm the motor before starting auto-calibration.".into());
            }
            guard.status.last_error = None;
            guard.status.auto_cal_active = true;
            guard.status.auto_cal_stage = "Starting: keeping pendulum hanging down...".into();
            guard.auto_cal_cmd = AutoCalCommand::StartRequested;
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        Ok(st)
    }

    pub fn cancel_auto_calibrate(&self, app: &AppHandle) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            guard.auto_cal_cmd = AutoCalCommand::CancelRequested;
            guard.status.auto_cal_active = false;
            guard.status.auto_cal_stage = "Calibration cancelled".into();
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }

    pub fn estop(&self, app: &AppHandle, runtime: &Arc<Mutex<SimRuntime>>) -> HilStatus {
        {
            let mut guard = self.shared.lock().unwrap();
            guard.status.motor_enabled = false;
            guard.status.manual_voltage = 0.0;
            guard.status.applied_voltage = 0.0;
            if guard.status.auto_cal_active {
                guard.auto_cal_cmd = AutoCalCommand::CancelRequested;
                guard.status.auto_cal_active = false;
                guard.status.auto_cal_stage = "Aborted (E-Stop)".into();
            }
        }
        {
            let mut rt = runtime.lock().unwrap();
            rt.ctrl.set_manual_voltage(0.0);
        }
        let st = self.status();
        let _ = app.emit("hil-status", st.clone());
        st
    }
}

fn parse_hil_line(line: &str) -> Option<(u16, u8, i32, u8, u16)> {
    let mut parts = line.split_whitespace();
    if parts.next()? != "HIL" {
        return None;
    }
    let raw_angle: u16 = parts.next()?.parse().ok()?;
    if raw_angle >= 4096 {
        return None;
    }
    let status: u8 = u8::from_str_radix(parts.next()?, 16).ok()?;
    let applied_permille: i32 = parts.next()?.parse().ok()?;
    let agc: u8 = parts.next()?.parse().ok()?;
    let mag: u16 = parts.next()?.parse().ok()?;
    Some((raw_angle, status, applied_permille, agc, mag))
}

pub fn effective_motor_voltage(applied_v: f64, deadzone_v: f64, _phi_dot: f64) -> f64 {
    let v_drop = (deadzone_v * 0.68).max(2.86);
    if applied_v.abs() <= v_drop {
        0.0
    } else {
        (applied_v.abs() - v_drop).copysign(applied_v)
    }
}

#[derive(Debug, Clone)]
enum AutoCalPhase {
    CheckMagnet {
        elapsed: f64,
    },
    DeadzoneSettle {
        probe_v: f64,
        elapsed: f64,
        quiet_t: f64,
        last_stuck_v: Option<f64>,
    },
    DeadzonePulse {
        probe_v: f64,
        elapsed: f64,
        theta_start: f64,
        peak_vel: f64,
        last_stuck_v: Option<f64>,
    },
    DeadzoneObserve {
        probe_v: f64,
        elapsed: f64,
        theta_start: f64,
        peak_vel: f64,
        last_stuck_v: Option<f64>,
    },
    PolaritySettle {
        deadzone_v: f64,
        elapsed: f64,
        quiet_t: f64,
    },
    PolarityPulse {
        deadzone_v: f64,
        pulse_v: f64,
        elapsed: f64,
        theta_start: f64,
    },
    PolarityObserve {
        deadzone_v: f64,
        elapsed: f64,
        theta_start: f64,
    },
    SwingKick1 {
        deadzone_v: f64,
        elapsed: f64,
        pump_v: f64,
    },
    CoastDown {
        deadzone_v: f64,
        elapsed: f64,
    },
}

#[derive(Debug, Clone)]
pub struct AutoCalOutcome {
    pub down_deg: f64,
    pub deadzone_v: f64,
    pub invert_motor: bool,
    pub agc: u8,
    pub ml: bool,
    pub mh: bool,
}

pub struct AutoCalStep {
    pub voltage: Option<f64>,
    pub stage: Option<String>,
    pub reset_estimator: bool,
    pub finished: Option<Result<AutoCalOutcome, String>>,
}

pub struct AutoCalRunner {
    phase: AutoCalPhase,
    total_elapsed: f64,
    pub invert_motor: bool,
}

impl AutoCalRunner {
    pub fn new(invert_motor: bool) -> Self {
        Self {
            phase: AutoCalPhase::CheckMagnet { elapsed: 0.0 },
            total_elapsed: 0.0,
            invert_motor,
        }
    }

    pub fn desired_voltage(&self, max_v: f64) -> f64 {
        match self.phase {
            AutoCalPhase::DeadzonePulse { probe_v, .. } => probe_v.clamp(0.0, max_v),
            AutoCalPhase::PolarityPulse { pulse_v, .. } => pulse_v.clamp(0.0, max_v),
            AutoCalPhase::SwingKick1 { pump_v, .. } => pump_v.clamp(-max_v, max_v),
            _ => 0.0,
        }
    }

    pub fn step(
        &mut self,
        md: bool,
        ml: bool,
        mh: bool,
        agc: u8,
        unwrapped_theta: f64,
        theta_dot: f64,
        dt: f64,
        max_v: f64,
        vel_down: (Option<f64>, u32),
    ) -> AutoCalStep {
        self.total_elapsed += dt;
        if self.total_elapsed > 20.0 {
            return AutoCalStep {
                voltage: Some(0.0),
                stage: None,
                reset_estimator: false,
                finished: Some(Err("Auto-calibration timed out.".into())),
            };
        }

        let mut out = AutoCalStep {
            voltage: None,
            stage: None,
            reset_estimator: false,
            finished: None,
        };

        let next = match self.phase.clone() {
            AutoCalPhase::CheckMagnet { mut elapsed } => {
                elapsed += dt;
                out.voltage = Some(0.0);
                if elapsed >= 0.35 {
                    if !md {
                        out.finished = Some(Err(
                            "No AS5600 magnet detected (MD=0). Check magnet placement & I2C wiring."
                                .into(),
                        ));
                        AutoCalPhase::CheckMagnet { elapsed }
                    } else {
                        out.stage = Some("1/3 Probing motor breakaway deadzone...".into());
                        AutoCalPhase::DeadzoneSettle {
                            probe_v: 2.6,
                            elapsed: 0.0,
                            quiet_t: 0.0,
                            last_stuck_v: None,
                        }
                    }
                } else {
                    AutoCalPhase::CheckMagnet { elapsed }
                }
            }
            AutoCalPhase::DeadzoneSettle {
                probe_v,
                mut elapsed,
                mut quiet_t,
                last_stuck_v,
            } => {
                elapsed += dt;
                if theta_dot.abs() < 0.08 {
                    quiet_t += dt;
                } else {
                    quiet_t = 0.0;
                }
                if quiet_t >= 0.16 || elapsed >= 1.4 {
                    out.stage = Some(format!("1/3 Testing deadzone @ {probe_v:.2} V..."));
                    out.voltage = Some(probe_v);
                    AutoCalPhase::DeadzonePulse {
                        probe_v,
                        elapsed: 0.0,
                        theta_start: unwrapped_theta,
                        peak_vel: 0.0,
                        last_stuck_v,
                    }
                } else {
                    out.voltage = Some(0.0);
                    AutoCalPhase::DeadzoneSettle {
                        probe_v,
                        elapsed,
                        quiet_t,
                        last_stuck_v,
                    }
                }
            }
            AutoCalPhase::DeadzonePulse {
                probe_v,
                mut elapsed,
                theta_start,
                mut peak_vel,
                last_stuck_v,
            } => {
                elapsed += dt;
                peak_vel = peak_vel.max(theta_dot.abs());
                if elapsed >= 0.20 {
                    out.voltage = Some(0.0);
                    AutoCalPhase::DeadzoneObserve {
                        probe_v,
                        elapsed: 0.0,
                        theta_start,
                        peak_vel,
                        last_stuck_v,
                    }
                } else {
                    out.voltage = Some(probe_v);
                    AutoCalPhase::DeadzonePulse {
                        probe_v,
                        elapsed,
                        theta_start,
                        peak_vel,
                        last_stuck_v,
                    }
                }
            }
            AutoCalPhase::DeadzoneObserve {
                probe_v,
                mut elapsed,
                theta_start,
                mut peak_vel,
                last_stuck_v,
            } => {
                elapsed += dt;
                peak_vel = peak_vel.max(theta_dot.abs());
                out.voltage = Some(0.0);
                let moved_deg = (unwrapped_theta - theta_start).abs().to_degrees();
                if moved_deg >= 0.9 && peak_vel >= 0.25 {
                    let static_v = match last_stuck_v {
                        Some(s) => 0.5 * (s + probe_v),
                        None => (probe_v - 0.15).max(0.0),
                    };
                    // Kinetic/sliding deadzone is ~15% lower than static breakaway pulse voltage.
                    let deadzone_v = (static_v * 0.85).clamp(0.0, (max_v - 0.5).max(0.5));
                    out.stage = Some(format!(
                        "2/3 Deadzone ≈ {deadzone_v:.2} V — checking motor sign..."
                    ));
                    AutoCalPhase::PolaritySettle {
                        deadzone_v,
                        elapsed: 0.0,
                        quiet_t: 0.0,
                    }
                } else if elapsed >= 0.12 {
                    let next_v = probe_v + 0.4;
                    if next_v > (max_v - 0.4).min(10.5) {
                        out.finished = Some(Err(format!(
                            "Motor did not move pendulum up to {probe_v:.1} V. Check motor power/wiring."
                        )));
                        AutoCalPhase::DeadzoneObserve {
                            probe_v,
                            elapsed,
                            theta_start,
                            peak_vel,
                            last_stuck_v,
                        }
                    } else {
                        AutoCalPhase::DeadzoneSettle {
                            probe_v: next_v,
                            elapsed: 0.0,
                            quiet_t: 0.0,
                            last_stuck_v: Some(probe_v),
                        }
                    }
                } else {
                    AutoCalPhase::DeadzoneObserve {
                        probe_v,
                        elapsed,
                        theta_start,
                        peak_vel,
                        last_stuck_v,
                    }
                }
            }
            AutoCalPhase::PolaritySettle {
                deadzone_v,
                mut elapsed,
                mut quiet_t,
            } => {
                elapsed += dt;
                if theta_dot.abs() < 0.08 {
                    quiet_t += dt;
                } else {
                    quiet_t = 0.0;
                }
                if quiet_t >= 0.16 || elapsed >= 1.2 {
                    let pulse_v = (deadzone_v + 2.2).min(max_v);
                    out.voltage = Some(pulse_v);
                    AutoCalPhase::PolarityPulse {
                        deadzone_v,
                        pulse_v,
                        elapsed: 0.0,
                        theta_start: unwrapped_theta,
                    }
                } else {
                    out.voltage = Some(0.0);
                    AutoCalPhase::PolaritySettle {
                        deadzone_v,
                        elapsed,
                        quiet_t,
                    }
                }
            }
            AutoCalPhase::PolarityPulse {
                deadzone_v,
                pulse_v,
                mut elapsed,
                theta_start,
            } => {
                elapsed += dt;
                if elapsed >= 0.14 {
                    out.voltage = Some(0.0);
                    AutoCalPhase::PolarityObserve {
                        deadzone_v,
                        elapsed: 0.0,
                        theta_start,
                    }
                } else {
                    out.voltage = Some(pulse_v);
                    AutoCalPhase::PolarityPulse {
                        deadzone_v,
                        pulse_v,
                        elapsed,
                        theta_start,
                    }
                }
            }
            AutoCalPhase::PolarityObserve {
                deadzone_v,
                mut elapsed,
                theta_start,
            } => {
                elapsed += dt;
                if elapsed >= 0.12 {
                    let delta = unwrapped_theta - theta_start;
                    // +V_logical must yield negative angular acceleration (delta < 0).
                    if delta.abs().to_degrees() >= 1.5 && delta > 0.0 {
                        self.invert_motor = !self.invert_motor;
                    }
                    let pump_v = if theta_dot.abs() > 0.18 {
                        -max_v * theta_dot.signum()
                    } else {
                        max_v
                    };
                    out.stage = Some("3/3 Pumping & swinging freely to measure velocity 180°...".into());
                    out.voltage = Some(pump_v);
                    AutoCalPhase::SwingKick1 {
                        deadzone_v,
                        elapsed: 0.0,
                        pump_v,
                    }
                } else {
                    out.voltage = Some(0.0);
                    AutoCalPhase::PolarityObserve {
                        deadzone_v,
                        elapsed,
                        theta_start,
                    }
                }
            }
            AutoCalPhase::SwingKick1 {
                deadzone_v,
                mut elapsed,
                ..
            } => {
                elapsed += dt;
                if elapsed >= 0.62 {
                    out.reset_estimator = true;
                    out.voltage = Some(0.0);
                    AutoCalPhase::CoastDown {
                        deadzone_v,
                        elapsed: 0.0,
                    }
                } else {
                    let pump_v = if theta_dot.abs() > 0.18 {
                        -max_v * theta_dot.signum()
                    } else {
                        max_v
                    };
                    out.voltage = Some(pump_v);
                    AutoCalPhase::SwingKick1 {
                        deadzone_v,
                        elapsed,
                        pump_v,
                    }
                }
            }
            AutoCalPhase::CoastDown {
                deadzone_v,
                mut elapsed,
            } => {
                elapsed += dt;
                out.voltage = Some(0.0);
                let (down_opt, cycles) = vel_down;
                if let Some(down_deg) = down_opt {
                    if (elapsed >= 3.2 && cycles >= 4) || (elapsed >= 4.4 && cycles >= 3) {
                        out.finished = Some(Ok(AutoCalOutcome {
                            down_deg,
                            deadzone_v,
                            invert_motor: self.invert_motor,
                            agc,
                            ml,
                            mh,
                        }));
                    }
                }
                if out.finished.is_none() && elapsed >= 5.2 {
                    if let Some(down_deg) = down_opt {
                        out.finished = Some(Ok(AutoCalOutcome {
                            down_deg,
                            deadzone_v,
                            invert_motor: self.invert_motor,
                            agc,
                            ml,
                            mh,
                        }));
                    } else {
                        out.finished = Some(Err(
                            "Swing amplitude too small to lock velocity 180°. Swing manually once from ~45°."
                                .into(),
                        ));
                    }
                }
                AutoCalPhase::CoastDown {
                    deadzone_v,
                    elapsed,
                }
            }
        };
        self.phase = next;
        out
    }
}

// A resting pendulum can stick several degrees off vertical. Never use
// rest as a second zero reference with gravity tracking or explicit anchors.
fn allow_rest_zero(cal: &SensorCalibration, mode: ZeroMode, armed: bool) -> bool {
    !armed
        && mode != ZeroMode::Fast
        && !cal.has_harmonics()
        && cal.raw_up_deg.is_none()
        && cal.raw_down_deg.is_none()
}

fn run_hil_loop(
    app: AppHandle,
    runtime: Arc<Mutex<SimRuntime>>,
    shared: Arc<Mutex<HilSharedState>>,
    estimator: Arc<Mutex<VelocityEquilibriumEstimator>>,
    stop_flag: Arc<AtomicBool>,
    mut port: Box<dyn serialport::SerialPort>,
    mut reader: BufReader<Box<dyn serialport::SerialPort>>,
) {
    let start_time = Instant::now();
    let mut last_sample_time = Instant::now();
    let mut last_telemetry_emit = Instant::now();
    let mut last_status_emit = Instant::now();
    let mut prev_theta: Option<f64> = None;
    let mut theta_dot_filt = 0.0;
    let mut theta_ddot_filt: f64;
    let mut kinematic_tracker = KinematicTracker::default();
    let mut upright = crate::upright::Upright::default();
    let mut estimate: Option<(f64, f64)> = None;
    let mut observer_mode = None;
    let mut calibration: Option<SensorCalibration> = None;
    let mut previous_reaction = 0.0;
    let mut identification = Identification::default();
    let mut fit_reference = None;
    let mut last_delta: Option<(f64, f64)> = None;
    let mut windup_rad: f64 = 0.0;
    let mut prev_motor_enabled = false;
    let mut pfl_active = false;
    let mut sensor_valid = false;
    let mut theta_eq: f64 = 0.0;
    let mut prev_comp_v: f64 = 0.0;
    let mut rest_time = 0.;
    let mut last_fall: Option<Instant> = None;
    let mut last_dt: f64 = 0.005;
    let mut phi_est = 0.0;
    let mut phi_dot_est = 0.0;
    let mut connect_still_time = 0.0_f64;
    let mut connect_auto_zeroed = false;
    let mut prev_auto_zero_down = true;
    let mut last_auto_vel_down: Option<f64> = None;
    let mut unwrapped_cal_theta = 0.0_f64;
    let mut auto_cal_runner: Option<AutoCalRunner> = None;
    let mut telemetry_buf: Vec<TelemetrySample> = Vec::with_capacity(8);
    let mut line_buf = String::new();
    let mut consecutive_errors = 0usize;

    while !stop_flag.load(Ordering::Relaxed) {
        let iter_start = Instant::now();

        let (
            mut motor_enabled,
            manual_v,
            deadzone_v,
            cur_cal,
            invert_motor,
            auto_drift_adjust,
            auto_zero_down,
            prev_theta_dot,
            auto_cal_cmd,
        ) = {
            let mut guard = shared.lock().unwrap();
            let cmd = guard.auto_cal_cmd;
            guard.auto_cal_cmd = AutoCalCommand::Idle;
            (
                guard.status.motor_enabled,
                guard.status.manual_voltage,
                guard.status.deadzone_voltage,
                calibration_from_status(&guard.status),
                guard.status.invert_motor,
                guard.status.auto_drift_adjust,
                guard.status.auto_zero_down,
                guard.status.theta_dot,
                cmd,
            )
        };
        let invert_sensor = cur_cal.invert_sensor;

        if auto_zero_down && !prev_auto_zero_down {
            connect_auto_zeroed = false;
            connect_still_time = 0.0;
            last_auto_vel_down = None;
        }
        prev_auto_zero_down = auto_zero_down;

        match auto_cal_cmd {
            AutoCalCommand::StartRequested if !motor_enabled => {
                auto_cal_runner = Some(AutoCalRunner::new(invert_motor));
                windup_rad = 0.0;
            }
            AutoCalCommand::CancelRequested => {
                auto_cal_runner = None;
            }
            _ => {}
        }
        if motor_enabled && auto_cal_runner.is_some() {
            auto_cal_runner = None;
            let mut guard = shared.lock().unwrap();
            guard.status.auto_cal_active = false;
            guard.status.auto_cal_stage.clear();
        }

        if calibration.as_ref() != Some(&cur_cal) {
            identification = Identification::default();
            last_delta = None;
            calibration = Some(cur_cal.clone());
            last_fall = None;
            prev_theta = None;
            theta_dot_filt = 0.0;
            kinematic_tracker.reset();
            estimate = None;
            upright = Default::default();
            rest_time = 0.;
        }
        if motor_enabled && !prev_motor_enabled {
            // Require a fresh sample before using the armed controller.
            estimate = None;
            windup_rad = 0.0;
            theta_eq = 0.0;
        }
        if !motor_enabled {
            theta_eq = 0.0;
        }
        prev_motor_enabled = motor_enabled;

        let windup_deg = windup_rad.to_degrees();
        if motor_enabled && windup_deg.abs() >= 260.0 {
            motor_enabled = false;
            let mut guard = shared.lock().unwrap();
            guard.status.motor_enabled = false;
            guard.status.applied_voltage = 0.0;
            guard.status.last_error = Some(format!(
                "Wire tangle guard tripped ({windup_deg:+.0}°). Untangle wire before re-enabling motor."
            ));
        }

        let (mode, max_v, ctrl_voltage, dz_eff, deadzone_v, eff_plant, config, in_upright) = {
            let mut rt = runtime.lock().unwrap();
            let eff_plant = crate::plant::effective_plant(rt.sim.params());
            let max_v = rt.sim.params().max_voltage.max(1.0);
            let mode = rt.ctrl.mode();
            let pfl = motor_enabled && rt.ctrl.uses_pfl();
            if pfl && !pfl_active {
                rt.ctrl.reset_active();
                sensor_valid = false;
            }
            pfl_active = pfl;
            let uses_observer = matches!(
                mode,
                ControlMode::Lqr | ControlMode::SwingUpLqr | ControlMode::Deadband
            );
            let config = rt.ctrl.control_params().hardware_lqr;
            let reference = (
                invert_motor,
                invert_sensor,
                config.identify,
                rt.sim.params().clone(),
            );
            if fit_reference.as_ref() != Some(&reference) {
                identification = Identification::default();
                fit_reference = Some(reference);
            }
            let passive = !motor_enabled && config.mode == ZeroMode::Fast;
            let settings = if passive {
                crate::upright::ObserverSettings::lqr(config)
            } else if mode == ControlMode::Deadband {
                crate::upright::ObserverSettings::deadband(rt.ctrl.control_params())
            } else if uses_observer {
                crate::upright::ObserverSettings::lqr(config)
            } else {
                Default::default()
            };
            if observer_mode != Some(mode) {
                if !passive {
                    estimate = None;
                    upright = Default::default();
                }
                observer_mode = Some(mode);
            }
            if !passive && (!uses_observer || !motor_enabled) {
                estimate = None;
                upright = Default::default();
            }
            upright.configure(settings);
            upright.set_passive(passive);
            let (theta_cur, rate) = estimate.unwrap_or((prev_theta.unwrap_or(0.0), theta_dot_filt));
            let is_balance_mode = matches!(
                mode,
                ControlMode::Deadband
                    | ControlMode::Lqr
                    | ControlMode::Lqi
                    | ControlMode::Pid
                    | ControlMode::Mpc
                    | ControlMode::SlidingMode
                    | ControlMode::SwingUpLqr
                    | ControlMode::SwingUpPid
            );
            let in_upright =
                motor_enabled && is_balance_mode && theta_cur.abs() < 0.35 && rate.abs() < 3.5;
            // When the upright observer's bias tracker is active, do not integrate a second trim.
            if uses_observer && config.mode != crate::models::ZeroMode::Off {
                theta_eq = 0.0;
            } else if in_upright {
                if theta_cur.abs() < 0.025 && theta_dot_filt.abs() < 0.025 {
                    // Gently relax setpoint only after settling so hand pushes feel immediate stiffness.
                    const K_STOP: f64 = 0.35;
                    theta_eq = (theta_eq + (theta_cur - theta_eq) * K_STOP * last_dt)
                        .clamp(-0.020, 0.020);
                } else if theta_dot_filt.abs() > 0.05 || theta_cur.abs() > 0.028 {
                    theta_eq *= (1.0 - 8.0 * last_dt).max(0.0);
                }
            } else {
                theta_eq *= 0.995;
            }
            let theta_ctrl = if in_upright {
                wrap_angle(theta_cur - theta_eq)
            } else {
                theta_cur
            };
            // A missing angle must stop a startup pulse immediately, even in
            // swing modes that do not use the upright observer.
            let missing_pfl_sample = pfl
                && (!sensor_valid
                    || prev_theta.is_none()
                    || last_sample_time.elapsed() > Duration::from_millis(20));
            let mut v = if missing_pfl_sample {
                prev_comp_v = 0.0;
                0.0
            } else if !motor_enabled
                || mode == ControlMode::None
                || (uses_observer && estimate.is_none())
            {
                0.0
            } else if mode == ControlMode::Manual {
                manual_v.clamp(-max_v, max_v)
            } else {
                rt.ctrl
                    .compute_hil_voltage(theta_ctrl, rate, phi_dot_est, in_upright, last_dt)
                    .clamp(-max_v, max_v)
            };
            if motor_enabled
                && rt.ctrl.is_swing_up()
                && !missing_pfl_sample
                && windup_deg.abs() > 190.0
                && windup_rad * prev_theta_dot > 0.0
            {
                v = max_v.copysign(prev_theta_dot);
            }
            let dz_eff = if in_upright {
                (deadzone_v * 0.70).max(0.0)
            } else {
                deadzone_v
            };
            (mode, max_v, v, dz_eff, deadzone_v, eff_plant, config, in_upright)
        };

        let cmd_str = if let Some(ref runner) = auto_cal_runner {
            if windup_deg.abs() >= 140.0 {
                auto_cal_runner = None;
                let mut guard = shared.lock().unwrap();
                guard.status.auto_cal_active = false;
                guard.status.auto_cal_stage =
                    format!("Aborted: angle excursion too large ({windup_deg:+.0}°)");
                "v 0\n".to_string()
            } else {
                let raw_v = runner.desired_voltage(max_v);
                let signed_v = if runner.invert_motor { -raw_v } else { raw_v };
                let permille = ((signed_v / max_v).clamp(-1.0, 1.0) * 1000.0).round() as i32;
                format!("v {permille}\n")
            }
        } else if !motor_enabled || !shared.lock().unwrap().status.motor_enabled {
            prev_comp_v = 0.0;
            "v 0\n".to_string()
        } else {
            let smooth_ctrl = if in_upright {
                ctrl_voltage
            } else {
                let max_step = 400.0 * last_dt.clamp(0.001, 0.05);
                prev_comp_v + (ctrl_voltage - prev_comp_v).clamp(-max_step, max_step)
            };
            prev_comp_v = smooth_ctrl;
            let compensated_v = compensate_deadzone(smooth_ctrl, dz_eff, max_v);
            let signed_v = if invert_motor {
                -compensated_v
            } else {
                compensated_v
            };
            let permille = ((signed_v / max_v).clamp(-1.0, 1.0) * 1000.0).round() as i32;
            format!("v {permille}\n")
        };

        if let Err(e) = port
            .write_all(cmd_str.as_bytes())
            .and_then(|_| port.flush())
        {
            let mut guard = shared.lock().unwrap();
            guard.status.last_error = Some(format!("Serial write error: {e}"));
            break;
        }

        line_buf.clear();
        sensor_valid = false;
        match reader.read_line(&mut line_buf) {
            Ok(n) if n > 0 => {
                let trimmed = line_buf.trim();
                let reading = parse_hil_line(trimmed);
                if reading.is_none() {
                    estimator.lock().unwrap().gap();
                    rest_time = 0.;
                    kinematic_tracker.reset();
                    prev_theta = None;
                    identification.gap();
                    estimate = None;
                    upright = Default::default();
                    consecutive_errors += 1;
                    let mut guard = shared.lock().unwrap();
                    guard.status.corrected_deg = None;
                    guard.status.falling = false;
                    guard.status.last_error = Some(
                        if trimmed == "HIL ERR" {
                            "AS5600 I2C read error"
                        } else {
                            "Invalid Pico sample"
                        }
                        .to_string(),
                    );
                    if consecutive_errors > 10 {
                        guard.status.motor_enabled = false;
                    }
                } else if let Some((raw_angle, status_byte, applied_permille, agc, mag)) = reading {
                    consecutive_errors = 0;
                    let now = Instant::now();
                    let dt = (now - last_sample_time).as_secs_f64().max(1e-4);
                    last_sample_time = now;
                    last_dt = dt;

                    let mut active_cal = cur_cal.clone();
                    let (mut theta, _) = active_cal.map_raw(raw_angle);
                    let previous = prev_theta;
                    let is_lqr = matches!(mode, ControlMode::Lqr | ControlMode::SwingUpLqr);
                    if let Some(pt) = prev_theta {
                        let dtheta = wrap_angle(theta - pt);
                        windup_rad += dtheta;
                        unwrapped_cal_theta += dtheta;
                    } else {
                        unwrapped_cal_theta = theta;
                    }
                    let (_th_smooth, kin_vel, kin_acc) = kinematic_tracker.update(theta, dt);
                    theta_ddot_filt = kin_acc;
                    if is_lqr && !config.filter {
                        if let Some(pt) = prev_theta {
                            theta_dot_filt = wrap_angle(theta - pt) / dt;
                        }
                    } else {
                        theta_dot_filt = kin_vel;
                    }

                    // Rest can differ from equilibrium under friction. Preserve explicit anchors.
                    let drift_from_down = wrap_angle(theta - PI);
                    if auto_drift_adjust
                        && allow_rest_zero(&active_cal, config.mode, motor_enabled)
                        && applied_permille == 0
                        && status_byte & 0x38 == 0x20
                        && (0.0005..=0.020).contains(&dt)
                        && theta_dot_filt.abs() < 0.06
                        && drift_from_down.abs() < 6.0_f64.to_radians()
                    {
                        rest_time += dt;
                        if rest_time >= 1.0 {
                            active_cal.offset_rad =
                                wrap_angle(active_cal.offset_rad + 0.05 * drift_from_down);
                            theta = active_cal.map_raw(raw_angle).0;
                            let mut guard = shared.lock().unwrap();
                            guard.status.offset_rad = active_cal.offset_rad;
                            calibration = Some(active_cal.clone());
                        }
                    } else {
                        rest_time = 0.;
                    }
                    prev_theta = Some(theta);

                    let md = (status_byte & (1 << 5)) != 0;
                    let ml = (status_byte & (1 << 4)) != 0;
                    let mh = (status_byte & (1 << 3)) != 0;

                    let applied_signed = (applied_permille as f64 / 1000.0) * max_v;
                    let applied_logical = if invert_motor {
                        -applied_signed
                    } else {
                        applied_signed
                    };

                    // Physics-based wheel-speed observer (identified motor/wheel dynamics)
                    let v_eff =
                        effective_motor_voltage(applied_logical, deadzone_v, phi_dot_est);
                    let tau_m = (eff_plant.n * eff_plant.kt / eff_plant.r.max(0.1))
                        * (v_eff - eff_plant.ke * eff_plant.n * phi_dot_est);
                    let phi_ddot =
                        (tau_m - eff_plant.b_w_eff * phi_dot_est) / eff_plant.i_w_eff.max(1e-6);
                    // Eliminate wheel acceleration as in Simulation::compute_dynamics.
                    // The newly acknowledged command acts over the NEXT sample interval.
                    let inertia = eff_plant.m11 - eff_plant.m12;
                    let healthy = md && inertia > 0.0;
                    sensor_valid = healthy && dt <= 0.020;

                    // Feed passive velocity-based equilibrium & 360-deg calibration estimator
                    let (
                        vel_down_deg,
                        vel_down_n,
                        vel_up_deg,
                        vel_up_n,
                        vel_up_neg_n,
                        vel_up_pos_n,
                        fit_ready,
                        fit_cov,
                        fit_mask,
                    ) = {
                        let mut est = estimator.lock().unwrap();
                        if inertia > 0.0 {
                            est.set_default_gravity(eff_plant.gravity_coeff / inertia);
                        }
                        if healthy
                            && applied_permille == 0
                            && (!motor_enabled || mode == ControlMode::None)
                        {
                            est.push_unforced(raw_angle, dt);
                        } else {
                            est.gap();
                        }
                        let (dd, dn) = est.down_estimate();
                        let (ud, un) = est.up_estimate();
                        let (uneg, upos) = est.up_side_counts();
                        (
                            dd,
                            dn,
                            ud,
                            un,
                            uneg,
                            upos,
                            est.fit_360_ready(),
                            est.coverage_pct(),
                            est.coverage_mask(),
                        )
                    };

                    let mut should_persist = false;
                    let mut should_emit = false;
                    let mut auto_cal_err = false;
                    let mut applied_invert_motor = invert_motor;

                    if let Some(mut runner) = auto_cal_runner.take() {
                        let step = runner.step(
                            md,
                            ml,
                            mh,
                            agc,
                            unwrapped_cal_theta,
                            theta_dot_filt,
                            dt,
                            max_v,
                            (vel_down_deg, vel_down_n),
                        );
                        if step.reset_estimator {
                            estimator.lock().unwrap().reset(invert_sensor);
                        }
                        if let Some(stage) = step.stage {
                            let mut guard = shared.lock().unwrap();
                            guard.status.auto_cal_stage = stage;
                            should_emit = true;
                        }
                        applied_invert_motor = runner.invert_motor;
                        match step.finished {
                            Some(Ok(outcome)) => {
                                active_cal.set_single_point(outcome.down_deg, 180.0, true);
                                theta = active_cal.map_raw(raw_angle).0;
                                connect_auto_zeroed = true;
                                last_auto_vel_down = Some(outcome.down_deg);
                                let health_note = if outcome.ml {
                                    " (ML=1: move magnet closer)"
                                } else if outcome.mh {
                                    " (MH=1: add magnet spacer)"
                                } else {
                                    ""
                                };
                                {
                                    let mut guard = shared.lock().unwrap();
                                    guard.status.deadzone_voltage = outcome.deadzone_v;
                                    guard.status.invert_motor = outcome.invert_motor;
                                    apply_calibration_to_status(&mut guard.status, &active_cal);
                                    guard.status.auto_cal_active = false;
                                    guard.status.auto_cal_stage = format!(
                                        "Complete: 180° @ {:.2}°, dz {:.2}V, AGC {}{}",
                                        outcome.down_deg,
                                        outcome.deadzone_v,
                                        outcome.agc,
                                        health_note
                                    );
                                }
                                calibration = Some(active_cal.clone());
                                should_persist = true;
                                should_emit = true;
                            }
                            Some(Err(err)) => {
                                auto_cal_err = true;
                                let mut guard = shared.lock().unwrap();
                                guard.status.auto_cal_active = false;
                                guard.status.auto_cal_stage = err.clone();
                                guard.status.last_error = Some(err);
                                should_emit = true;
                            }
                            None => {
                                let mut guard = shared.lock().unwrap();
                                guard.status.invert_motor = runner.invert_motor;
                                auto_cal_runner = Some(runner);
                            }
                        }
                    } else if auto_zero_down && !motor_enabled && healthy {
                        // Case 1: Velocity-proven downward equilibrium from any free swing
                        if vel_down_n >= 2 {
                            if let Some(vd) = vel_down_deg {
                                let changed_est = last_auto_vel_down.is_none_or(|prev| {
                                    wrap_angle((vd - prev).to_radians()).abs().to_degrees() >= 0.25
                                });
                                if changed_est {
                                    last_auto_vel_down = Some(vd);
                                    let uncalibrated = active_cal.offset_rad.abs() < 1e-6
                                        && active_cal.raw_down_deg.is_none()
                                        && active_cal.raw_up_deg.is_none()
                                        && !active_cal.has_harmonics();
                                    let cal_down_deg = active_cal.solve_raw_deg_for_target(PI);
                                    let diff_deg = wrap_angle((vd - cal_down_deg).to_radians())
                                        .abs()
                                        .to_degrees();
                                    let should_apply = uncalibrated
                                        || diff_deg > 6.0
                                        || (diff_deg > 0.8
                                            && !active_cal.has_harmonics()
                                            && active_cal.raw_up_deg.is_none());
                                    if should_apply {
                                        let clear_harm = uncalibrated || diff_deg > 6.0;
                                        active_cal.set_single_point(vd, 180.0, clear_harm);
                                        theta = active_cal.map_raw(raw_angle).0;
                                        connect_auto_zeroed = true;
                                        {
                                            let mut guard = shared.lock().unwrap();
                                            apply_calibration_to_status(
                                                &mut guard.status,
                                                &active_cal,
                                            );
                                        }
                                        calibration = Some(active_cal.clone());
                                        should_persist = true;
                                        should_emit = true;
                                    }
                                }
                            }
                        }

                        // Case 2: Quiet hanging on connect / magnet swap (without overwriting a good 360° map)
                        if !connect_auto_zeroed
                            && applied_permille == 0
                            && (0.0005..=0.025).contains(&dt)
                            && theta_dot_filt.abs() < 0.04
                        {
                            connect_still_time += dt;
                            if connect_still_time >= 0.70 {
                                connect_auto_zeroed = true;
                                let raw_deg = (raw_angle as f64) * 360.0 / AS5600_COUNTS;
                                let uncalibrated = active_cal.offset_rad.abs() < 1e-6
                                    && active_cal.raw_down_deg.is_none()
                                    && active_cal.raw_up_deg.is_none()
                                    && !active_cal.has_harmonics();
                                let has_rich_map =
                                    active_cal.has_harmonics() || active_cal.raw_up_deg.is_some();
                                let cal_down_deg = active_cal.solve_raw_deg_for_target(PI);
                                let diff_deg = wrap_angle((raw_deg - cal_down_deg).to_radians())
                                    .abs()
                                    .to_degrees();
                                let not_near_top = theta.abs() > 35.0_f64.to_radians();
                                if uncalibrated
                                    || (not_near_top
                                        && diff_deg > if has_rich_map { 8.0 } else { 1.5 })
                                {
                                    let clear_harm = uncalibrated || diff_deg > 8.0;
                                    active_cal.set_single_point(raw_deg, 180.0, clear_harm);
                                    theta = active_cal.map_raw(raw_angle).0;
                                    if clear_harm {
                                        estimator.lock().unwrap().reset(invert_sensor);
                                    }
                                    {
                                        let mut guard = shared.lock().unwrap();
                                        apply_calibration_to_status(&mut guard.status, &active_cal);
                                    }
                                    calibration = Some(active_cal.clone());
                                    should_persist = true;
                                    should_emit = true;
                                }
                            }
                        } else if theta_dot_filt.abs() >= 0.04 {
                            connect_still_time = 0.0;
                        }
                    }

                    let _ = applied_invert_motor;

                    if let Some(pt) = previous.filter(|_| {
                        config.identify && healthy && active_cal.offset_rad == cur_cal.offset_rad
                    }) {
                        let delta = wrap_angle(theta - pt);
                        let discontinuity = last_delta.is_some_and(|(prev, prev_dt)| {
                            (delta - prev * dt / prev_dt).abs() > 0.008 + 200. * dt * (dt + prev_dt)
                        });
                        if discontinuity {
                            identification.gap();
                        } else {
                            identification.sample(
                                dt,
                                delta,
                                eff_plant.gravity_coeff / inertia * (pt + 0.5 * delta).sin(),
                                previous_reaction / inertia,
                                eff_plant.b / inertia,
                            );
                        }
                        last_delta = Some((delta, dt));
                    } else {
                        last_delta = None;
                        identification.gap();
                    }
                    let reaction = previous_reaction * if is_lqr { config.motor } else { 1. };
                    let passive =
                        !motor_enabled && applied_permille == 0 && config.mode == ZeroMode::Fast;
                    let powered = motor_enabled && (is_lqr || mode == ControlMode::Deadband);
                    if healthy && (passive || powered) {
                        let rate = if passive {
                            kin_vel
                        } else {
                            estimate.map_or(theta_dot_filt, |(_, rate)| rate)
                        };
                        let gravity = eff_plant.gravity_coeff
                            * if passive || is_lqr {
                                config.gravity
                            } else {
                                1.
                            };
                        let drive = if passive { 0. } else { reaction };
                        estimate = Some(upright.update(
                            theta,
                            theta_dot_filt,
                            dt,
                            gravity / inertia,
                            (drive - eff_plant.b * rate) / inertia,
                        ));
                    } else {
                        estimate = None;
                        upright = Default::default();
                    }
                    previous_reaction = eff_plant.b_w_eff * phi_dot_est - 2.0 * tau_m;
                    phi_dot_est = (phi_dot_est + phi_ddot * dt).clamp(-35.0, 35.0);
                    phi_est += phi_dot_est * dt;
                    let wheel_torque_est = tau_m;

                    {
                        let mut guard = shared.lock().unwrap();
                        guard.status.max_voltage = max_v;
                        guard.status.raw_angle = raw_angle;
                        guard.status.raw_deg = (raw_angle as f64) * 360.0 / AS5600_COUNTS;
                        guard.status.theta_rad = theta;
                        guard.status.calibrated_deg = theta.to_degrees();
                        guard.status.corrected_deg = estimate.map(|(hat, _)| hat.to_degrees());
                        guard.status.zero_bias_deg = upright.zero_bias().to_degrees();
                        if upright.falling {
                            last_fall = Some(now);
                        }
                        guard.status.falling = last_fall
                            .is_some_and(|t| now.duration_since(t) < Duration::from_millis(800));
                        guard.status.theta_dot = theta_dot_filt;
                        guard.status.magnet_detected = md;
                        guard.status.magnet_too_weak = ml;
                        guard.status.magnet_too_strong = mh;
                        guard.status.agc = agc;
                        guard.status.magnitude = mag;
                        guard.status.applied_voltage = applied_logical;
                        guard.status.loop_hz = 1.0 / dt;
                        guard.status.identification = identification.fit;
                        guard.status.residual_torque = upright.residual.map(|a| a * inertia);
                        guard.status.reaction_torque =
                            estimate.filter(|_| powered).map(|_| reaction);
                        guard.status.crossings = upright.crossings;
                        guard.status.vel_est_down_deg = vel_down_deg;
                        guard.status.vel_est_down_samples = vel_down_n;
                        guard.status.vel_est_up_deg = vel_up_deg;
                        guard.status.vel_est_up_samples = vel_up_n;
                        guard.status.vel_est_up_neg_samples = vel_up_neg_n;
                        guard.status.vel_est_up_pos_samples = vel_up_pos_n;
                        guard.status.fit_360_ready = fit_ready;
                        guard.status.fit_360_coverage_pct = fit_cov;
                        guard.status.fit_360_bin_mask = fit_mask;
                        if !auto_cal_err {
                            guard.status.last_error = None;
                        }
                    }

                    if should_persist {
                        persist_hil_settings(&app, &runtime, &shared);
                    }
                    if should_emit {
                        last_status_emit = Instant::now();
                        let st = shared.lock().unwrap().status.clone();
                        let _ = app.emit("hil-status", st);
                    }

                    let sample = TelemetrySample {
                        time: start_time.elapsed().as_secs_f64(),
                        theta,
                        theta_dot: theta_dot_filt,
                        theta_ddot: theta_ddot_filt,
                        phi: phi_est,
                        phi_dot: phi_dot_est,
                        phi_ddot: 0.0,
                        voltage: applied_logical,
                        current: 0.0,
                        back_emf: 0.0,
                        motor_torque: wheel_torque_est,
                        wheel_torque: wheel_torque_est,
                        energy: 0.0,
                        kinetic_energy: 0.0,
                        potential_energy: 0.0,
                        angular_momentum: 0.0,
                        mode,
                        theta_hat: estimate.map(|(angle, _)| angle),
                        theta_dot_hat: estimate.map(|(_, rate)| rate),
                        phi_dot_hat: None,
                        ghost_theta: None,
                        ghost_theta_dot: None,
                        ghost_voltage: None,
                    };
                    telemetry_buf.push(sample);

                    if last_telemetry_emit.elapsed() >= Duration::from_millis(16) {
                        let batch = std::mem::take(&mut telemetry_buf);
                        last_telemetry_emit = Instant::now();
                        let _ = app.emit("telemetry-batch", batch);
                    }
                }
            }
            Ok(_) => {
                estimator.lock().unwrap().gap();
                rest_time = 0.;
                upright = Default::default();
                estimate = None;
            }
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {
                estimator.lock().unwrap().gap();
                rest_time = 0.;
                upright = Default::default();
                estimate = None;
            }
            Err(e) => {
                let mut guard = shared.lock().unwrap();
                guard.status.last_error = Some(format!("Serial read error: {e}"));
                break;
            }
        }

        // Never reuse the last balance command while awaiting a fresh sample.
        if matches!(
            mode,
            ControlMode::Deadband | ControlMode::Lqr | ControlMode::SwingUpLqr
        ) && (consecutive_errors > 0 || last_sample_time.elapsed() > Duration::from_millis(20))
        {
            estimate = None;
            prev_theta = None;
            theta_dot_filt = 0.;
            upright = Default::default();
            identification.gap();
        }

        if last_status_emit.elapsed() >= Duration::from_millis(80) {
            last_status_emit = Instant::now();
            let st = shared.lock().unwrap().status.clone();
            let _ = app.emit("hil-status", st);
        }

        let elapsed = iter_start.elapsed();
        let target = if motor_enabled || auto_cal_runner.is_some() {
            Duration::from_micros(1000)
        } else {
            Duration::from_millis(3)
        };
        if elapsed < target {
            std::thread::sleep(target - elapsed);
        }
    }

    let _ = port.write_all(b"stop\n");
    let _ = port.flush();

    let st = {
        let mut guard = shared.lock().unwrap();
        guard.status.connected = false;
        guard.status.motor_enabled = false;
        guard.status.applied_voltage = 0.0;
        guard.status.loop_hz = 0.0;
        guard.status.clone()
    };
    let _ = app.emit("hil-status", st);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::ControllerManager;
    use crate::models::{ControlParameters, SwingUpMethod};
    use crate::settings::printed_simulation;

    fn pfl_controller(mode: ControlMode) -> ControllerManager {
        let control = ControlParameters {
            swing_up_method: SwingUpMethod::Pfl,
            ..Default::default()
        };
        let mut controller = ControllerManager::new(printed_simulation(), control);
        controller.set_mode(mode);
        controller
    }

    #[test]
    fn pfl_startup_uses_elapsed_time_and_respects_wheel_limit() {
        for dt in [0.002, 0.004] {
            let mut ctrl = pfl_controller(ControlMode::SwingUpLqr);
            let limit = ctrl.control_params().swing_up_max_wheel_speed;
            // The wheel estimate passes 40% of its limit before the arm moves.
            for _ in 0..(0.100 / dt) as usize {
                assert_eq!(ctrl.compute_hil_voltage(PI, 0., 18., false, dt), 12.);
            }
            for _ in 0..(0.080 / dt) as usize {
                ctrl.compute_hil_voltage(PI, 0., 0., false, dt);
            }
            assert_eq!(ctrl.compute_hil_voltage(PI, 0., 0., false, dt), -12.);
            ctrl.reset_active();
            assert_eq!(ctrl.compute_hil_voltage(PI, 0., 0., false, dt), 12.);
            assert_eq!(ctrl.compute_hil_voltage(PI, 0., limit, false, dt), 0.);
            assert_eq!(ctrl.compute_hil_voltage(PI, 0., -limit, false, dt), 0.);
        }
    }

    #[test]
    fn pfl_replays_pico_swing_and_approach() {
        // Corrected angle (degrees), arm rate, estimated wheel rate, and the
        // next requested volts from a successful Pico swing before slew/deadzone.
        let samples = [
            (178.594_f64, -1.1150, 20.004, 10.7904),
            (175.693, 1.1928, 19.458, 8.9482),
            (-57.217, 9.6452, 22.210, 12.0000),
            (-50.537, 6.3969, 15.955, -0.1626),
            (-25.137, 2.8441, -3.104, -2.8782),
        ];
        for mode in [
            ControlMode::SwingUp,
            ControlMode::EnergySwingUp,
            ControlMode::SwingUpPid,
            ControlMode::SwingUpLqr,
        ] {
            let mut ctrl = pfl_controller(mode);
            for (angle, rate, wheel, expected) in samples {
                let v = ctrl.compute_hil_voltage(angle.to_radians(), rate, wheel, false, 0.002);
                assert!((v - expected).abs() < 0.02, "{mode:?} at {angle}°: {v}");
            }
        }
    }

    #[test]
    fn pfl_hands_off_to_existing_balance_feedback() {
        for (swing, balance) in [
            (ControlMode::SwingUpLqr, ControlMode::Lqr),
            (ControlMode::SwingUpPid, ControlMode::Pid),
        ] {
            let mut ctrl = pfl_controller(swing);
            let mut reference = pfl_controller(balance);
            let wheel = 4.0;
            let expected = reference.compute_voltage(0.02, -0.1, 0.45 * wheel, 0.);
            let captured = ctrl.compute_hil_voltage(0.02, -0.1, wheel, true, 0.002);
            assert!((captured - expected).abs() < 1e-10);
        }
    }

    #[test]
    fn stillness_adjustment_yields_to_gravity_and_calibration() {
        let mut cal = SensorCalibration::default();
        assert!(allow_rest_zero(&cal, ZeroMode::Classic, false));
        assert!(!allow_rest_zero(&cal, ZeroMode::Fast, false));
        assert!(!allow_rest_zero(&cal, ZeroMode::Classic, true));
        cal.set_single_point(94., 180., false);
        assert!(!allow_rest_zero(&cal, ZeroMode::Classic, false));
        cal.set_from_two_points(284., 94.);
        assert!(!allow_rest_zero(&cal, ZeroMode::Off, false));
    }

    #[test]
    fn test_calibrate_180_deg_down_and_upright_mapping() {
        // Suppose pendulum hanging down reads raw_angle = 1024 (90 deg)
        let raw_down = 1024u16;
        let offset = compute_offset_for_target(raw_down, 180.0, false);

        // At raw_down, calibrated angle should be +/- 180 deg (+/- pi rad)
        let theta_down = raw_to_calibrated_rad(raw_down, offset, false);
        assert!((theta_down.abs() - PI).abs() < 1e-6);

        // Rotating 180 deg (2048 counts) to 3072 should map to 0 rad (upright)
        let raw_up = 3072u16;
        let theta_up = raw_to_calibrated_rad(raw_up, offset, false);
        assert!(theta_up.abs() < 1e-6);
    }

    #[test]
    fn test_calibrate_inverted_sensor() {
        let raw_down = 3000u16;
        let offset = compute_offset_for_target(raw_down, 180.0, true);
        let theta_down = raw_to_calibrated_rad(raw_down, offset, true);
        assert!((theta_down.abs() - PI).abs() < 1e-6);

        let raw_up = (raw_down + 2048) % 4096;
        let theta_up = raw_to_calibrated_rad(raw_up, offset, true);
        assert!(theta_up.abs() < 1e-6);
    }

    #[test]
    fn test_parse_hil_line() {
        let parsed = parse_hil_line("HIL 1984 27 -500 80 2078").unwrap();
        assert_eq!(parsed, (1984, 0x27, -500, 80, 2078));
        assert!(parse_hil_line("HIL ERR").is_none());
        assert!(parse_hil_line("HIL 4096 27 0 80 2078").is_none());
    }

    #[test]
    fn test_compensate_deadzone() {
        assert_eq!(compensate_deadzone(0.0, 4.5, 12.0), 0.0);
        assert_eq!(compensate_deadzone(0.02, 4.5, 12.0), 0.0);
        assert!((compensate_deadzone(3.0, 0.0, 12.0) - 3.0).abs() < 1e-9);
        // Smooth ramp below 0.8V: 0.4V -> 0.5 * 4.5 = 2.25V
        assert!((compensate_deadzone(0.4, 4.5, 12.0) - 2.25).abs() < 1e-9);
        // Above 0.8V: 6.4V -> 4.5 + ((6.4 - 0.8)/(12 - 0.8))*(12 - 4.5) = 8.25V
        assert!((compensate_deadzone(6.4, 4.5, 12.0) - 8.25).abs() < 1e-9);
        assert!((compensate_deadzone(12.0, 4.5, 12.0) - 12.0).abs() < 1e-9);
        assert!((compensate_deadzone(-6.4, 4.5, 12.0) + 8.25).abs() < 1e-9);
    }

    #[test]
    fn test_effective_motor_voltage_and_autocal_polarity_flip() {
        assert_eq!(effective_motor_voltage(3.5, 5.8, 0.0), 0.0);
        assert!((effective_motor_voltage(8.0, 5.8, 0.0) - (8.0 - 5.8 * 0.68)).abs() < 1e-9);
        assert!((effective_motor_voltage(-8.0, 2.0, 0.0) + (8.0 - 2.86)).abs() < 1e-9);
        assert!((effective_motor_voltage(8.0, 5.8, 10.0) - (8.0 - 5.8 * 0.68)).abs() < 1e-9);

        // Simulate AutoCalRunner stepping through deadzone & polarity inversion check
        let mut runner = AutoCalRunner::new(false);
        let dt = 0.02;
        let mut theta = 0.0;
        let mut vel = 0.0;
        let mut vel_down = (None, 0);
        let mut outcome = None;
        for step_idx in 0..500 {
            let v = runner.desired_voltage(12.0);
            let physical_v = if runner.invert_motor { -v } else { v };
            // Breakaway friction around 5.0V; wire with inverted motor (+v pushes +theta)
            if physical_v.abs() > 5.0 {
                vel += physical_v * 0.8 * dt;
            } else {
                vel *= 0.85;
            }
            theta += vel * dt;
            if step_idx > 260 {
                vel_down = (Some(95.5), 3);
            }
            let res = runner.step(true, false, false, 80, theta, vel, dt, 12.0, vel_down);
            if let Some(fin) = res.finished {
                outcome = Some(fin.unwrap());
                break;
            }
        }
        let res = outcome.expect("auto-cal should complete");
        assert!((res.deadzone_v - 4.8 * 0.80).abs() < 0.5, "dz={}", res.deadzone_v);
        assert!(res.invert_motor, "inverted wiring should flip invert_motor");
        assert_eq!(res.down_deg, 95.5);
    }
}
