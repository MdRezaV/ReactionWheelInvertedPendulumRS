use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufRead, BufReader, Write};
use std::time::{Duration, Instant};

use reaction_wheel_inverted_pendulum_lib::controller::ControllerManager;
use reaction_wheel_inverted_pendulum_lib::hil::{
    compensate_deadzone, effective_motor_voltage, AutoCalRunner,
};
use reaction_wheel_inverted_pendulum_lib::models::{
    ControlMode, ControlParameters, SimulationParameters, ZeroMode,
};
use reaction_wheel_inverted_pendulum_lib::plant::effective_plant;
use reaction_wheel_inverted_pendulum_lib::sensor_cal::{KinematicTracker, SensorCalibration};
use reaction_wheel_inverted_pendulum_lib::simulation::wrap_angle;
use reaction_wheel_inverted_pendulum_lib::upright::{ObserverSettings, Upright};
use serde::Deserialize;

#[derive(Deserialize)]
#[serde(default)]
struct Settings {
    simulation: SimulationParameters,
    control: ControlParameters,
    hil_deadzone_voltage: f64,
    hil_offset_rad: f64,
    hil_invert_sensor: bool,
    hil_invert_motor: bool,
    hil_harmonics: [f64; 8],
    hil_raw_up_deg: Option<f64>,
    hil_raw_down_deg: Option<f64>,
    hil_nonlinear_rms_deg_s2: Option<f64>,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            simulation: SimulationParameters::default(),
            control: ControlParameters::default(),
            hil_deadzone_voltage: 4.5,
            hil_offset_rad: 0.0,
            hil_invert_sensor: false,
            hil_invert_motor: false,
            hil_harmonics: [0.0; 8],
            hil_raw_up_deg: None,
            hil_raw_down_deg: None,
            hil_nonlinear_rms_deg_s2: None,
        }
    }
}

fn parse_hil_line(line: &str) -> Option<(u16, u8, i32, u8, u16)> {
    let mut parts = line.split_whitespace();
    if parts.next()? != "HIL" {
        return None;
    }
    let raw_angle: u16 = parts.next()?.parse().ok()?;
    let status: u8 = u8::from_str_radix(parts.next()?, 16).ok()?;
    let applied_permille: i32 = parts.next()?.parse().ok()?;
    let agc: u8 = parts.next()?.parse().ok()?;
    let mag: u16 = parts.next()?.parse().ok()?;
    Some((raw_angle, status, applied_permille, agc, mag))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mode_arg = args.get(1).map(String::as_str).unwrap_or("swing_up_lqr");
    let dur_s: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(10.0);
    let disturb = args.iter().any(|a| a == "--disturb");
    let dz_override: Option<f64> = args
        .get(3)
        .filter(|s| *s != "--disturb")
        .and_then(|s| s.parse().ok());

    let home = std::env::var("HOME").unwrap();
    let raw_cfg = std::fs::read_to_string(format!("{home}/.config/com.rwip.controllab/settings.json"))
        .expect("read settings.json");
    let cfg: Settings = serde_json::from_str(&raw_cfg).expect("parse settings.json");

    let cal = SensorCalibration {
        offset_rad: cfg.hil_offset_rad,
        invert_sensor: cfg.hil_invert_sensor,
        harmonics: cfg.hil_harmonics,
        raw_up_deg: cfg.hil_raw_up_deg,
        raw_down_deg: cfg.hil_raw_down_deg,
        nonlinear_rms_deg_s2: cfg.hil_nonlinear_rms_deg_s2,
    };

    if mode_arg == "calibrate" {
        run_auto_cal_cli(&cfg, &format!("{home}/.config/com.rwip.controllab/settings.json"));
        return;
    }

    let mut ctrl = ControllerManager::new(cfg.simulation.clone(), cfg.control.clone());
    let mode = match mode_arg {
        "lqr" => ControlMode::Lqr,
        "deadband" => ControlMode::Deadband,
        _ => ControlMode::SwingUpLqr,
    };
    ctrl.set_mode(mode);

    let eff = effective_plant(&cfg.simulation);
    let max_v = cfg.simulation.max_voltage.max(1.0);
    let deadzone_v = dz_override.unwrap_or(cfg.hil_deadzone_voltage);
    let config = cfg.control.hardware_lqr;

    let mut port = serialport::new("/dev/ttyACM0", 115_200)
        .timeout(Duration::from_millis(120))
        .open()
        .expect("open /dev/ttyACM0");
    let _ = port.write_data_terminal_ready(true);
    std::thread::sleep(Duration::from_millis(100));
    let _ = port.clear(serialport::ClearBuffer::All);
    port.write_all(b"ping\n").unwrap();
    port.flush().unwrap();

    let mut reader = BufReader::new(port.try_clone().unwrap());
    let mut line = String::new();
    reader.read_line(&mut line).unwrap();
    assert_eq!(line.trim(), "PONG", "expected PONG, got {line}");

    let log_path = "/home/ed/.gemini/antigravity/brain/4f0c482c-1812-46c5-bd11-4ace4221d46e/scratch/hil_run.csv";
    let mut log = File::create(log_path).unwrap();
    writeln!(log, "t,raw_deg,theta_deg,theta_dot,phi_dot,ctrl_v,comp_v,permille,theta_hat_deg,theta_dot_hat,bias_deg,falling,in_upright").unwrap();

    let start = Instant::now();
    let mut last_sample = Instant::now();
    let mut prev_theta: Option<f64> = None;
    let mut windup_rad: f64 = 0.0;
    let mut tracker = KinematicTracker::default();
    let mut upright = Upright::default();
    upright.configure(ObserverSettings::lqr(config));
    upright.set_passive(false);
    let mut estimate: Option<(f64, f64)> = None;
    let mut phi_dot_est = 0.0;
    let mut theta_eq = 0.0;
    let mut prev_comp_v = 0.0;
    let mut previous_reaction = 0.0;
    let mut theta_dot_filt = 0.0;
    let mut min_abs_deg = 180.0_f64;
    let mut upright_time = 0.0_f64;
    let mut consec_upright = 0.0_f64;
    let mut max_consec_upright = 0.0_f64;
    let mut first_upright_s: Option<f64> = None;
    let disturb_times: &[(f64, f64)] = &[(10.0, 8.0), (18.0, -8.0), (26.0, 9.0), (34.0, -9.0)];

    println!("Running {mode_arg} for {dur_s}s (deadzone={deadzone_v:.2}V, raw_up={:?}, disturb={disturb})", cal.raw_up_deg);

    while start.elapsed().as_secs_f64() < dur_s {
        let iter_start = Instant::now();
        let windup_deg = windup_rad.to_degrees();
        if windup_deg.abs() >= 260.0 {
            println!("WIRE TANGLE GUARD at {windup_deg:+.1} deg!");
            break;
        }

        let (theta_cur, rate) = estimate.unwrap_or((prev_theta.unwrap_or(PI), theta_dot_filt));
        let in_upright = theta_cur.abs() < 0.35 && rate.abs() < 3.5;
        let theta_ctrl = if in_upright {
            wrap_angle(theta_cur - theta_eq)
        } else {
            theta_cur
        };
        let phi_dot_fb = if in_upright {
            config.wheel * phi_dot_est
        } else if matches!(mode, ControlMode::SwingUpLqr) && theta_cur.abs() < 0.85 {
            phi_dot_est
        } else {
            0.0
        };

        let mut v = if estimate.is_none() {
            0.0
        } else {
            ctrl.compute_voltage(theta_ctrl, rate, phi_dot_fb, 0.0).clamp(-max_v, max_v)
        };
        if disturb && in_upright {
            let t_now = start.elapsed().as_secs_f64();
            for &(t0, kick_v) in disturb_times {
                if (t0..t0 + 0.08).contains(&t_now) {
                    v = (v + kick_v).clamp(-max_v, max_v);
                }
            }
        }
        if matches!(mode, ControlMode::SwingUpLqr)
            && windup_deg.abs() > 190.0
            && windup_rad * theta_dot_filt > 0.0
        {
            v = max_v.copysign(theta_dot_filt);
        }

        let dz_eff = if in_upright { (deadzone_v * 0.70).max(0.0) } else { deadzone_v };
        let smooth_v = if in_upright {
            v
        } else {
            let dt_slew = last_sample.elapsed().as_secs_f64().clamp(0.001, 0.05);
            let max_step = 400.0 * dt_slew;
            prev_comp_v + (v - prev_comp_v).clamp(-max_step, max_step)
        };
        prev_comp_v = smooth_v;
        let comp_v = compensate_deadzone(smooth_v, dz_eff, max_v);
        let signed_v = if cfg.hil_invert_motor { -comp_v } else { comp_v };
        let permille = ((signed_v / max_v).clamp(-1.0, 1.0) * 1000.0).round() as i32;

        port.write_all(format!("v {permille}\n").as_bytes()).unwrap();
        port.flush().unwrap();

        line.clear();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            continue;
        }
        let Some((raw_angle, status, applied_permille, _, _)) = parse_hil_line(line.trim()) else {
            continue;
        };

        let now = Instant::now();
        let dt = (now - last_sample).as_secs_f64().max(1e-4);
        last_sample = now;

        let (theta, _) = cal.map_raw(raw_angle);
        if let Some(pt) = prev_theta {
            windup_rad += wrap_angle(theta - pt);
        }
        prev_theta = Some(theta);
        let (_, kin_vel, _) = tracker.update(theta, dt);
        theta_dot_filt = kin_vel;

        let healthy = (status & (1 << 5)) != 0;
        let applied_signed = (applied_permille as f64 / 1000.0) * max_v;
        let applied_logical = if cfg.hil_invert_motor { -applied_signed } else { applied_signed };

        let v_eff = effective_motor_voltage(applied_logical, deadzone_v, phi_dot_est);
        let tau_m = (eff.n * eff.kt / eff.r.max(0.1)) * (v_eff - eff.ke * eff.n * phi_dot_est);
        let phi_ddot = (tau_m - eff.b_w_eff * phi_dot_est) / eff.i_w_eff.max(1e-6);
        let inertia = eff.m11 - eff.m12;
        let reaction = previous_reaction * config.motor;
        let gravity = eff.gravity_coeff * config.gravity;

        if healthy {
            let r_prev = estimate.map_or(theta_dot_filt, |(_, r)| r);
            estimate = Some(upright.update(
                theta,
                theta_dot_filt,
                dt,
                gravity / inertia,
                (reaction - eff.b * r_prev) / inertia,
            ));
        } else {
            println!("UNHEALTHY status=0x{status:02X} raw={raw_angle} at t={:.3}s", start.elapsed().as_secs_f64());
            estimate = None;
            upright = Default::default();
        }

        previous_reaction = eff.b_w_eff * phi_dot_est - 2.0 * tau_m;
        phi_dot_est = (phi_dot_est + phi_ddot * dt).clamp(-35.0, 35.0);
        if config.mode == ZeroMode::Off {
            if in_upright {
                if theta.abs() < 0.025 && theta_dot_filt.abs() < 0.025 {
                    const K_STOP: f64 = 0.35;
                    theta_eq = (theta_eq + (theta - theta_eq) * K_STOP * dt).clamp(-0.020, 0.020);
                } else if theta_dot_filt.abs() > 0.05 || theta.abs() > 0.028 {
                    theta_eq *= (1.0 - 8.0 * dt).max(0.0);
                }
            } else {
                theta_eq *= 0.995;
            }
        } else {
            theta_eq = 0.0;
        }

        min_abs_deg = min_abs_deg.min(theta.abs().to_degrees());
        if theta.abs() < 0.25 {
            if first_upright_s.is_none() {
                first_upright_s = Some(start.elapsed().as_secs_f64());
            }
            upright_time += dt;
            consec_upright += dt;
            max_consec_upright = max_consec_upright.max(consec_upright);
        } else {
            consec_upright = 0.0;
        }
        let (th_hat, thd_hat) = estimate.unwrap_or((theta, theta_dot_filt));
        writeln!(
            log,
            "{:.4},{:.2},{:.2},{:.3},{:.2},{:.2},{:.2},{},{:.2},{:.3},{:.2},{},{}",
            start.elapsed().as_secs_f64(),
            (raw_angle as f64) * 360.0 / 4096.0,
            theta.to_degrees(),
            theta_dot_filt,
            phi_dot_est,
            v,
            comp_v,
            applied_permille,
            th_hat.to_degrees(),
            thd_hat,
            upright.zero_bias().to_degrees(),
            if upright.falling { 1 } else { 0 },
            if theta.abs() < cfg.control.upright_angle_threshold { 1 } else { 0 }
        ).unwrap();

        let elapsed = iter_start.elapsed();
        if elapsed < Duration::from_micros(1000) {
            std::thread::sleep(Duration::from_micros(1000) - elapsed);
        }
    }

    let _ = port.write_all(b"stop\n");
    let _ = port.flush();
    println!(
        "Done! min |theta| = {min_abs_deg:.2} deg, first_upright = {:.2} s, upright_total = {upright_time:.2} s, max_streak = {max_consec_upright:.2} s -> {log_path}",
        first_upright_s.unwrap_or(-1.0)
    );
}

fn run_auto_cal_cli(cfg: &Settings, settings_path: &str) {
    let max_v = cfg.simulation.max_voltage.max(1.0);
    let eff = effective_plant(&cfg.simulation);
    let inertia = eff.m11 - eff.m12;
    let mut cal = SensorCalibration {
        invert_sensor: cfg.hil_invert_sensor,
        ..Default::default()
    };
    let mut runner = AutoCalRunner::new(cfg.hil_invert_motor);
    let mut est = reaction_wheel_inverted_pendulum_lib::sensor_cal::VelocityEquilibriumEstimator::new(
        cfg.hil_invert_sensor,
        eff.gravity_coeff / inertia.max(1e-6),
    );
    let mut tracker = KinematicTracker::default();

    let mut port = serialport::new("/dev/ttyACM0", 115_200)
        .timeout(Duration::from_millis(120))
        .open()
        .expect("open /dev/ttyACM0");
    let _ = port.write_data_terminal_ready(true);
    std::thread::sleep(Duration::from_millis(100));
    let _ = port.clear(serialport::ClearBuffer::All);
    port.write_all(b"ping\n").unwrap();
    port.flush().unwrap();
    let mut reader = BufReader::new(port.try_clone().unwrap());
    let mut line = String::new();
    reader.read_line(&mut line).unwrap();
    assert_eq!(line.trim(), "PONG");

    let mut last_sample = Instant::now();
    let mut prev_theta: Option<f64> = None;
    let mut unwrapped_theta = 0.0_f64;
    let mut agc_min = u8::MAX;
    let mut agc_max = 0_u8;
    let mut mag_min = u16::MAX;
    let mut mag_max = 0_u16;
    let mut ml_hits = 0_u32;
    let mut mh_hits = 0_u32;

    loop {
        let iter_start = Instant::now();
        let raw_v = runner.desired_voltage(max_v);
        let signed_v = if runner.invert_motor { -raw_v } else { raw_v };
        let permille = ((signed_v / max_v).clamp(-1.0, 1.0) * 1000.0).round() as i32;
        port.write_all(format!("v {permille}\n").as_bytes()).unwrap();
        port.flush().unwrap();

        line.clear();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            continue;
        }
        let Some((raw_angle, status, applied_permille, agc, mag)) = parse_hil_line(line.trim()) else {
            continue;
        };
        let dt = (Instant::now() - last_sample).as_secs_f64().max(1e-4);
        last_sample = Instant::now();

        let md = (status & (1 << 5)) != 0;
        let ml = (status & (1 << 4)) != 0;
        let mh = (status & (1 << 3)) != 0;
        agc_min = agc_min.min(agc);
        agc_max = agc_max.max(agc);
        mag_min = mag_min.min(mag);
        mag_max = mag_max.max(mag);
        if ml { ml_hits += 1; }
        if mh { mh_hits += 1; }

        let (theta, _) = cal.map_raw(raw_angle);
        if let Some(pt) = prev_theta {
            unwrapped_theta += wrap_angle(theta - pt);
        }
        prev_theta = Some(theta);
        let (_, vel, _) = tracker.update(theta, dt);
        if md && applied_permille == 0 {
            est.push_unforced(raw_angle, dt);
        } else {
            est.gap();
        }
        let step = runner.step(md, ml, mh, agc, unwrapped_theta, vel, dt, max_v, est.down_estimate());
        if step.reset_estimator {
            est.reset(cfg.hil_invert_sensor);
        }
        if let Some(stage) = step.stage {
            println!("  [auto-cal] {stage}");
        }
        if let Some(fin) = step.finished {
            let _ = port.write_all(b"stop\n");
            let _ = port.flush();
            let outcome = fin.expect("auto-calibration failed");
            cal.set_single_point(outcome.down_deg, 180.0, true);
            println!(
                "AUTO-CAL RESULT: down={:.2} deg, offset={:.4} rad ({:.2} deg), deadzone={:.2} V, invert_motor={}, AGC=[{}..{}], MAG=[{}..{}], ml_hits={}, mh_hits={}",
                outcome.down_deg,
                cal.offset_rad,
                cal.offset_rad.to_degrees(),
                outcome.deadzone_v,
                outcome.invert_motor,
                agc_min,
                agc_max,
                mag_min,
                mag_max,
                ml_hits,
                mh_hits
            );
            let raw_json = std::fs::read_to_string(settings_path).unwrap();
            let mut val: serde_json::Value = serde_json::from_str(&raw_json).unwrap();
            val["hil_offset_rad"] = serde_json::json!(cal.offset_rad);
            val["hil_deadzone_voltage"] = serde_json::json!(outcome.deadzone_v);
            val["hil_invert_motor"] = serde_json::json!(outcome.invert_motor);
            val["hil_harmonics"] = serde_json::json!(cal.harmonics);
            val["hil_raw_down_deg"] = serde_json::json!(outcome.down_deg);
            val["hil_raw_up_deg"] = serde_json::Value::Null;
            val["hil_nonlinear_rms_deg_s2"] = serde_json::Value::Null;
            val["hil_auto_zero_down"] = serde_json::json!(true);
            std::fs::write(settings_path, serde_json::to_string_pretty(&val).unwrap() + "\n").unwrap();
            println!("Saved updated settings.json");
            break;
        }
        let elapsed = iter_start.elapsed();
        if elapsed < Duration::from_millis(3) {
            std::thread::sleep(Duration::from_millis(3) - elapsed);
        }
    }
}
