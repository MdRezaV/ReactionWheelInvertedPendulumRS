//! Local HIL observer. All angles in radians, rates in rad/s, time in seconds.
use crate::identification::Window;
use crate::models::{HardwareLqr, ZeroMode};
const DEG: f64 = std::f64::consts::PI / 180.0;
#[cfg(test)]
const TOP: f64 = 5.0 * DEG;
const ENCODER_STEP: f64 = std::f64::consts::TAU / 4096.0;
const BIAS_DEADBAND: f64 = 0.2 * DEG;
#[derive(Clone, Copy, PartialEq)]
pub struct ObserverSettings {
    pub config: HardwareLqr,
    pub top: f64,
    pub filter_s: f64,
    pub learning_rate: f64,
}

impl Default for ObserverSettings {
    fn default() -> Self {
        Self {
            config: HardwareLqr {
                mode: ZeroMode::Classic,
                ..Default::default()
            },
            top: 5.0 * DEG,
            filter_s: 0.007,
            learning_rate: 5.0 * DEG,
        }
    }
}

impl ObserverSettings {
    pub fn lqr(config: HardwareLqr) -> Self {
        Self {
            config,
            top: config.top_deg.to_radians(),
            filter_s: config.filter_ms * 0.001,
            learning_rate: 5. * DEG,
        }
    }
    pub fn deadband(p: &crate::models::ControlParameters) -> Self {
        Self {
            config: Self::default().config,
            top: p.db_top_deg.to_radians(),
            filter_s: p.db_filter_ms * 0.001,
            learning_rate: p.db_learn_deg_s.to_radians(),
        }
    }
}

// A short run of consistent gravity estimates distinguishes an accelerating
// departure from a hand release, a single impact, or steady travel.
#[derive(Default)]
struct FallEvidence {
    duration: f64,
    initial_rate: f64,
    initial_accel: f64,
    mean: f64,
}

impl FallEvidence {
    fn push(&mut self, dt: f64, rate: f64, accel: f64, candidate: f64) -> Option<f64> {
        if self.duration == 0.
            || self.initial_rate * rate <= 0.
            || (candidate - self.mean).abs() > 1.6 * DEG
        {
            *self = Self {
                duration: dt,
                initial_rate: rate,
                initial_accel: accel,
                mean: candidate,
            };
            return None;
        }
        self.duration += dt;
        self.mean += (candidate - self.mean) * dt / self.duration;
        if self.duration >= 0.065
            && rate.abs() - self.initial_rate.abs() > 0.4
            && accel.abs() - self.initial_accel.abs() > 0.6
        {
            return Some(self.mean);
        }
        None
    }
}

#[derive(Default)]
pub struct Upright {
    settings: ObserverSettings,
    window: Window,
    passive: bool,
    fall: FallEvidence,
    pending: Option<(f64, f64, f64)>, // candidate, direction, remaining seconds
    pub falling: bool,
    pub residual: Option<f64>,
    side: i8,
    pub crossings: u32,
    last: Option<f64>,
    bias: f64,
    rate: f64,
    slow_rate: f64,
    rate_lag: f64,
    acceleration: f64,
    slow_acceleration: f64,
    bias_error: f64,
    age: f64,
}

impl Upright {
    // Keep a validated zero across arming and subsequent swings. Never mix
    // powered and unpowered accelerations in the same gravity fit.
    pub fn set_passive(&mut self, passive: bool) {
        if passive != self.passive {
            self.passive = passive;
            self.clear_window();
        }
    }

    pub fn zero_bias(&self) -> f64 {
        self.bias
    }

    fn clear_window(&mut self) {
        self.pending = None;
        self.window.clear();
        self.fall = Default::default();
        self.falling = false;
        self.side = 0;
        self.rate_lag = 0.;
    }

    pub fn configure(&mut self, settings: ObserverSettings) {
        // Preserve the learned zero when tuning the rate filter on the fly.
        let old = self.settings.config;
        let next = settings.config;
        if next.mode != old.mode || next.jumps != old.jumps {
            *self = Self::default();
        } else if next.gravity != old.gravity
            || next.motor != old.motor
            || next.window_ms != old.window_ms
            || next.friction_deg != old.friction_deg
        {
            self.clear_window();
            self.bias_error = 0.;
            self.age = 0.;
        }
        self.bias = self.bias.clamp(-settings.top, settings.top);
        self.settings = settings;
    }

    // Model: acceleration = gravity * sin(theta) + drive, with drive including drag.
    // The encoder supplies BOTH measurements, so reject steps before differentiation.
    pub fn update(
        &mut self,
        angle: f64,
        fallback_rate: f64,
        dt: f64,
        gravity: f64,
        drive: f64,
    ) -> (f64, f64) {
        self.residual = None;
        let config = self.settings.config;
        let top = self.settings.top;
        let fast = config.mode == ZeroMode::Fast;
        // A biased measurement can already be outside the balance zone when
        // the arm starts falling. Use a wider arc for observation only.
        let arc = if fast { 30. * DEG } else { top };
        let fade = if fast { 35. * DEG } else { 2. * DEG };
        let weight = ((arc + fade - angle.abs()) / fade).clamp(0., 1.);
        let valid = (0.0005..=0.020).contains(&dt)
            && gravity > 0.
            && gravity.is_finite()
            && drive.is_finite();
        if !valid || weight == 0. || self.last.is_none() {
            *self = Self {
                settings: self.settings,
                passive: self.passive,
                bias: if valid && fast { self.bias } else { 0. },
                last: (weight > 0. && valid).then_some(angle),
                rate: fallback_rate,
                slow_rate: fallback_rate,
                ..Self::default()
            };
            return (angle - weight * self.bias, fallback_rate);
        }
        let last = self.last.unwrap();

        let previous_angle = last - self.bias;
        let delta = angle - last;
        self.last = Some(angle);
        let model = gravity * previous_angle.sin() + drive;
        let predicted_motion = (self.rate + 0.5 * model * dt) * dt;
        let innovation = delta - predicted_motion;
        let mut motion = delta;
        // Allow quantization, timing jitter and acceleration. Never hide fast capture.
        let gate = 3.0 * ENCODER_STEP + 0.35 * self.rate.abs() * dt + 50.0 * dt * dt;
        let jump_zone = if fast { 2. * top + DEG } else { top };
        let jumped = config.jumps
            && last.abs() <= jump_zone
            && angle.abs() <= jump_zone
            && self.rate.abs() < 1.5
            && innovation.abs() > gate
            && (self.bias + innovation).abs() <= top + ENCODER_STEP;
        if jumped {
            self.bias = (self.bias + innovation).clamp(-top, top);
            motion = predicted_motion;
        }
        let alpha = if config.filter {
            1.0 - (-dt / self.settings.filter_s).exp()
        } else {
            1.0
        };
        self.rate += alpha * (motion / dt - self.rate);

        if config.mode == ZeroMode::Fast {
            // An encoder difference measures interval-average velocity. The
            // low-pass retains (1-alpha) of the previous error plus the
            // difference between end velocity and that interval average.
            self.rate_lag = (1. - alpha) * self.rate_lag + (1. - 0.5 * alpha) * dt * model;
            // Compare measured acceleration and model with identical time
            // weighting. mid is independent of learned bias, so changing the
            // estimate cannot create a spurious velocity or acceleration.
            let mid = angle - 0.5 * motion;
            // A hand-guided reversal can resemble gravity briefly. Require
            // continued acceleration beyond the fit's speed range before
            // committing a passive zero. Expire stale evidence promptly.
            let mut confirmed = None;
            if let Some((candidate, sign, remaining)) = self.pending.take() {
                if !jumped && self.rate * sign >= 2.4 {
                    confirmed = Some(candidate);
                } else if !jumped && self.rate * sign > 0.8 && remaining > dt {
                    self.pending = Some((candidate, sign, remaining - dt));
                }
            }
            if angle.abs() > arc || last.abs() > arc || self.rate.abs() > 2.5 || jumped {
                self.clear_window();
            } else if self.window.push(
                dt,
                motion,
                gravity * mid.sin(),
                drive,
                config.window_ms * 0.001,
            ) {
                let [observed, predicted, motor, advance] = self.window.project(0.);
                let gravity_accel = observed - motor;
                let mean_angle = angle - advance;
                let mut inferred = gravity_accel / gravity + advance;
                let mut error = angle - self.bias - inferred;
                // During a passive fall sliding friction opposes velocity.
                // A stationary arm may be held or stuck, so it supplies no
                // absolute gravity reference, even after a long pause.
                let sign = self.rate.signum();
                let accelerating = (0.82..=2.4).contains(&self.rate.abs())
                    && gravity_accel * sign > 1.5
                    && observed * sign > 1.;
                let friction = config.friction_deg.to_radians().sin() * sign;
                let candidate =
                    ((predicted - gravity_accel) / gravity - friction) / mean_angle.cos();
                let bias = if accelerating && candidate.abs() <= top + 2. * DEG {
                    self.fall.push(dt, self.rate, gravity_accel, candidate)
                } else {
                    self.fall = Default::default();
                    None
                };
                self.falling = false;
                if let Some(bias) = bias {
                    if self.passive {
                        self.pending = Some((bias, sign, 0.070));
                    } else {
                        self.falling = true;
                        error = bias - self.bias;
                        inferred = angle - bias;
                    }
                }
                self.residual = Some(inferred * gravity);
                if !self.passive
                    && (self.falling
                        || (angle.abs() <= top
                            && last.abs() <= top
                            && error.abs() <= top * 1.5
                            && inferred.abs() <= top * 1.5))
                {
                    let excess = (error.abs() - config.band_deg.to_radians())
                        .max(0.)
                        .copysign(error);
                    let limit = config.limit.to_radians();
                    self.bias = (self.bias + dt * (config.gain * excess).clamp(-limit, limit))
                        .clamp(-top, top);
                    let corrected = angle - self.bias;
                    if corrected.abs() > 0.12 * DEG && inferred * corrected > 0. {
                        let side = corrected.signum() as i8;
                        if self.side != 0 && self.side != side {
                            self.crossings += 1;
                        }
                        self.side = side;
                    }
                }
            }
            if let Some(bias) = confirmed {
                self.falling = true;
                self.bias = bias.clamp(-top, top);
            }
            let lead = if config.filter && !self.passive {
                weight * config.lag_compensation * self.rate_lag.clamp(-1., 1.)
            } else {
                0.
            };
            return (angle - weight * self.bias, self.rate + lead);
        }
        if config.mode == ZeroMode::Off {
            return (angle - weight * self.bias, self.rate);
        }

        // Apply matched filters to modeled and observed acceleration. For a
        // first-order low pass, d(LP(rate))/dt = (rate - LP(rate))/tau.
        // Excess predicted acceleration near vertical implies positive angle bias.
        const TAU: f64 = 0.085;
        let k = dt / (TAU + dt);
        self.acceleration += alpha * (model - self.acceleration);
        self.slow_acceleration += k * (self.acceleration - self.slow_acceleration);
        self.slow_rate += k * (self.rate - self.slow_rate);
        let observed = (self.rate - self.slow_rate) / TAU;
        // Average the acceleration mismatch BEFORE applying the deadband.
        // A single encoder count can exceed the old stillness threshold at
        // 3 ms. Allow gentle balancing motion, but skip captures and impacts.
        if angle.abs() <= top
            && previous_angle.abs() <= top
            && self.slow_rate.abs() < 0.09
            && self.rate.abs() < 0.35
        {
            let error = (self.slow_acceleration - observed) / gravity;
            self.bias_error += k * (error - self.bias_error);
            self.age += dt;
            if self.age > 0.16 && !jumped {
                // Deadband only on zero learning. Keep full LQR feedback even
                // for tiny physical displacements on either side of vertical.
                let excess = (self.bias_error.abs() - BIAS_DEADBAND)
                    .max(0.0)
                    .copysign(self.bias_error);
                // Correct persistent startup offsets before wheel speed saturates.
                let correction =
                    (4.5 * excess).clamp(-self.settings.learning_rate, self.settings.learning_rate);
                self.bias = (self.bias + dt * correction).clamp(-top, top);
            }
        } else {
            self.age = 0.0;
            self.bias_error = 0.0;
        }
        (angle - weight * self.bias, self.rate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encoder(angle: f64) -> f64 {
        (angle / ENCODER_STEP).round() * ENCODER_STEP
    }

    #[test]
    fn replay_gravity_offsets() {
        // Run the same calibration and plant scales used during capture.
        // The final trace includes hand-guided reversals instead of free fall.
        let drops = include_str!("../../measurements/pico-drops.csv");
        let check = include_str!("../../measurements/pico-gravity-check.csv");
        let mut cal = crate::sensor_cal::SensorCalibration::default();
        cal.set_from_two_points(283.9583733514135, 94.2736816406249);
        for (csv, start, end, free) in [
            (drops, 20., 22., true),
            (drops, 28.8, 30.2, true),
            (drops, 76., 79., true),
            (drops, 86., 89., true),
            (check, 27., 31.8, true),
            (check, 37., 63., false),
        ] {
            for drift in [-5., 0., 5.] {
                let mut obs = Upright::default();
                obs.configure(ObserverSettings::lqr(HardwareLqr {
                    friction_deg: 3.3,
                    ..Default::default()
                }));
                obs.set_passive(true);
                let mut last = None;
                let mut onset = None;
                let mut detection = None;
                let mut tracker = crate::sensor_cal::KinematicTracker::default();
                for line in csv.lines().skip(1) {
                    let (time, count) = line.split_once(',').unwrap();
                    let t = time.parse::<f64>().unwrap();
                    if !(start..end).contains(&t) {
                        continue;
                    }
                    let dt = t - last.replace(t).unwrap_or(t - 0.003);
                    let angle = cal.map_raw(count.parse().unwrap()).0;
                    let measured = crate::simulation::wrap_angle(angle + drift * DEG);
                    let rate = tracker.update(measured, dt).1;
                    let (hat, _) = obs.update(measured, rate, dt, 57.47633, -0.43465 * rate);
                    if rate.abs() > 0.82 && angle.abs() < 15. * DEG {
                        onset.get_or_insert(t);
                    }
                    if obs.falling {
                        detection.get_or_insert((t, (hat - angle) / DEG));
                    }
                }
                if free {
                    let (t, error) = detection.expect("missed gravity-driven fall");
                    let delay = t - onset.unwrap();
                    eprintln!(
                        "release {start}s, injected {drift}°, delay {delay:.4}s, error {error:.3}°"
                    );
                    assert!((0.0..0.23).contains(&delay));
                    assert!(error.abs() < 0.65 && (obs.bias / DEG - drift).abs() < 0.65);
                } else {
                    assert!(detection.is_none());
                    assert_eq!(obs.bias, 0.);
                }
            }
        }
    }

    #[test]
    fn passive_hold_steps_rearming_and_gap() {
        let mut obs = Upright::default();
        obs.configure(ObserverSettings::lqr(Default::default()));
        obs.set_passive(true);
        let held = 2. * DEG;
        for _ in 0..500 {
            let (hat, rate) = obs.update(held, 0., 0.003, 56., 0.);
            assert_eq!(hat, held);
            assert_eq!(rate, 0.);
        }
        for shift in [5., -5., 5.] {
            let (hat, rate) = obs.update(held + shift * DEG, 0., 0.003, 56., 0.);
            assert!((hat - held).abs() < 0.05 * DEG && rate.abs() < 0.03);
        }
        // Preserve the learned offset on the way back, but do not move down.
        assert_eq!(
            obs.update(std::f64::consts::PI, 0., 0.003, 56., 0.).0,
            std::f64::consts::PI
        );
        obs.set_passive(false);
        assert!((obs.update(held + 5. * DEG, 0., 0.003, 56., 0.).0 - held).abs() < 0.05 * DEG);
        obs.update(held, 0., 0.1, 56., 0.);
        assert_eq!(obs.bias, 0.);
    }

    #[test]
    fn fast_zero_tracks_crossing_while_encoder_remains_positive() {
        let mut obs = Upright::default();
        obs.configure(ObserverSettings::lqr(Default::default()));
        let mut hat = 0.;
        for i in 0..=300 {
            let angle = (1.5 - 0.01 * i as f64) * DEG;
            // Constant speed requires an opposing motor reaction.
            let drive = -40. * angle.sin();
            hat = obs
                .update(
                    encoder(angle + 2. * DEG),
                    -0.01 * DEG / 0.003,
                    0.003,
                    40.,
                    drive,
                )
                .0;
            if i == 105 {
                assert!((hat - angle).abs() < 0.55 * DEG, "{hat}");
            }
        }
        assert!(hat < -DEG && obs.crossings == 1, "{hat} {}", obs.crossings);
    }

    #[test]
    fn input_filters_can_be_bypassed() {
        let mut obs = Upright::default();
        obs.configure(ObserverSettings::lqr(HardwareLqr {
            mode: ZeroMode::Off,
            filter: false,
            jumps: false,
            ..Default::default()
        }));
        obs.update(0., 0., 0.003, 40., 0.);
        assert_eq!(obs.update(DEG, 0., 0.003, 40., 0.), (DEG, DEG / 0.003));
    }

    #[test]
    fn reversal_with_residual_step() {
        for offset in [-2., -1., 2.] {
            let mut obs = Upright::default();
            for i in 0..=200 {
                let angle = (1.0 - (i as f64 * std::f64::consts::PI / 100.).cos()) * DEG;
                let (hat, rate) = obs.update(encoder(angle), 0., 0.003, 40., 0.);
                assert!((hat - angle).abs() < 0.05 * DEG);
                if i == 150 {
                    assert!(rate < -0.1);
                }
            }
            for _ in 0..100 {
                let (hat, rate) = obs.update(encoder(offset * DEG), 0., 0.003, 40., 0.);
                assert!(hat.abs() < 0.12 * DEG && rate.abs() < 0.08, "{hat} {rate}");
            }
        }
    }

    #[test]
    fn static_offset_and_real_torque_supported_tilt() {
        for tilt in [-2., 0., 2.] {
            let mut obs = Upright::default();
            let mut hat = 0.;
            for i in 0..1800 {
                let dt = if i % 2 == 0 { 0.003 } else { 0.005 };
                hat = obs
                    .update((tilt + 2.) * DEG, 0., dt, 40., -40. * (tilt * DEG).sin())
                    .0;
            }
            assert!((hat - tilt * DEG).abs() < 0.23 * DEG);
        }
    }

    #[test]
    fn slow_drift_at_rest() {
        let mut obs = Upright::default();
        let mut hat = 0.;
        for i in 0..3000 {
            let drift = (i as f64 / 900.).min(2.) * DEG;
            hat = obs.update(encoder(drift), 0., 0.003, 40., 0.).0;
            assert!(hat.abs() < 0.9 * DEG, "sample {i}: {hat}");
        }
        assert!(hat.abs() < 0.25 * DEG);
    }

    #[test]
    fn learns_offset_while_rocking_without_erasing_motion() {
        // Known acceleration and drive for a 1 Hz oscillation about vertical.
        let mut obs = Upright::default();
        let mut t: f64 = 0.;
        let frequency = std::f64::consts::TAU;
        for i in 0..1500 {
            let dt = if i % 2 == 0 { 0.003 } else { 0.005 };
            let previous = 0.65 * DEG * (frequency * t).sin();
            let drive = -frequency.powi(2) * previous - 40. * previous.sin();
            t += dt;
            let tilt = 0.65 * DEG * (frequency * t).sin();
            let (hat, _) = obs.update(encoder(tilt - 2. * DEG), 0., dt, 40., drive);
            if t > 4. {
                assert!(
                    (hat - tilt).abs() < 0.3 * DEG,
                    "t={t} hat={hat} tilt={tilt}"
                );
            }
        }
    }

    #[test]
    fn rejects_staircase_offset_before_differentiation() {
        let mut obs = Upright::default();
        obs.update(0., 0., 0.003, 40., 0.);
        for i in [1, 2, 3, 4, 3, 2, 1, 0, -1, -2, -3, -4] {
            let (hat, rate) = obs.update(encoder(i as f64 * 0.5 * DEG), 0., 0.003, 40., 0.);
            assert!(hat.abs() < 0.05 * DEG && rate.abs() < 0.05);
        }
    }

    #[test]
    fn tracks_real_fast_pass_through_top() {
        let mut obs = Upright::default();
        for i in -20..=20 {
            let tilt = i as f64 * 0.004 * 1.4;
            let (hat, rate) = obs.update(encoder(tilt), 1.4, 0.004, 40., 0.);
            assert!((hat - tilt).abs() < 0.05 * DEG);
            assert!((rate - 1.4).abs() < 0.2);
        }
    }

    #[test]
    fn configurable_zone_and_zero_tracking() {
        let mut obs = Upright::default();
        obs.configure(ObserverSettings {
            top: 3. * DEG,
            learning_rate: 0.,
            ..Default::default()
        });
        for _ in 0..1000 {
            assert_eq!(obs.update(DEG, 0., 0.003, 40., 0.).0, DEG);
        }
        // No step suppression outside the selected zone.
        assert_eq!(obs.update(4. * DEG, 0., 0.003, 40., 0.).0, 4. * DEG);
    }

    #[test]
    fn reset_on_gap_and_exit() {
        for (angle, dt) in [(2. * DEG, 0.1), (8. * DEG, 0.003)] {
            let mut obs = Upright::default();
            obs.update(0., 0., 0.003, 40., 0.);
            obs.update(2. * DEG, 0., 0.003, 40., 0.);
            assert_eq!(obs.update(angle, 1., dt, 40., 0.), (angle, 1.));
            assert_eq!(obs.bias, 0.);
        }
    }

    #[test]
    fn closed_loop_quantized_with_steps() {
        run_closed_loop(2., |i| match i {
            0..=299 => 0.,
            300..=699 => 2.,
            700..=1199 => -2.,
            _ => -1.,
        });
    }

    #[test]
    fn closed_loop_with_initial_bias() {
        for offset in [-2., 2.] {
            for tilt in [-2., 0., 2.] {
                run_closed_loop(tilt, |_| offset);
            }
        }
    }

    fn run_closed_loop(tilt: f64, offset_deg: impl Fn(usize) -> f64) {
        use crate::{
            controller::LQRController,
            models::{ControlParameters, SimulationParameters},
            plant::effective_plant,
            simulation::Simulation,
        };
        let p = SimulationParameters {
            initial_theta: tilt * DEG,
            ..Default::default()
        };
        let q = effective_plant(&p);
        let inertia = q.m11 - q.m12;
        let mut sim = Simulation::new(p.clone()).unwrap();
        let mut lqr = LQRController::default();
        let ctrl = ControlParameters::default();
        let mut obs = Upright::default();
        let mut drive = 0.;
        let mut wheel = 0.;
        for i in 0..2000 {
            let s = *sim.state();
            let offset = offset_deg(i);
            let (hat, rate) = obs.update(
                encoder(s[0] + offset * DEG),
                0.,
                0.003,
                q.gravity_coeff / inertia,
                drive,
            );
            let v = lqr.compute_voltage(hat, rate, 0.45 * wheel, 0.0, &p, &ctrl);
            let torque = q.n * q.kt / q.r * (v - q.ke * q.n * wheel);
            drive = (q.b_w_eff * wheel - 2. * torque - q.b * rate) / inertia;
            wheel = (wheel + 0.003 * (torque - q.b_w_eff * wheel) / q.i_w_eff).clamp(-35., 35.);
            for _ in 0..3 {
                sim.step(v, 0.);
            }
            assert!(s[0].abs() < TOP, "sample {i}: {s:?}");
            if i > 1500 {
                assert!(s[0].abs() < 0.5 * DEG, "sample {i}: {s:?}");
            }
        }
    }
}

#[cfg(test)]
mod comparison {
    use super::*;
    use crate::{
        controller::ControllerManager,
        hil::compensate_deadzone,
        models::{ControlMode, SimulationParameters},
        plant::effective_plant,
        simulation::Simulation,
    };

    // Quantized AS5600, delayed USB command, bridge voltage loss and an
    // estimated wheel rate.
    fn bench_response(
        ctrl: crate::models::ControlParameters,
        ms: usize,
        start: f64,
        offset: f64,
        dz: f64,
    ) -> (f64, f64, f64) {
        let p = SimulationParameters {
            pendulum_mass: 0.35,
            pendulum_length: 0.178486,
            wheel_mass: 0.12837,
            damping: 0.003393,
            wheel_damping: 0.004075,
            motor_resistance: 10.81241,
            motor_inductance: 0.00865,
            initial_theta: start * DEG,
            ..Default::default()
        };
        let dt = ms as f64 * 0.001;
        let q = effective_plant(&p);
        let inertia = q.m11 - q.m12;
        let mut sim = Simulation::new(p.clone()).unwrap();
        let cfg = ctrl.hardware_lqr;
        let mut controller = ControllerManager::new(p, ctrl);
        controller.set_mode(ControlMode::Lqr);
        let mut obs = Upright::default();
        obs.configure(ObserverSettings::lqr(cfg));
        let (mut drive, mut wheel, mut pending) = (0., 0., 0.);
        let (mut rms, mut effort) = (0., 0.);
        let mut peak = 0_f64;
        for i in 0..2500 / ms {
            let angle = sim.state()[0];
            let measured = ((angle + offset * DEG) / ENCODER_STEP).round() * ENCODER_STEP;
            let (hat, rate) = obs.update(
                measured,
                0.,
                dt,
                cfg.gravity * q.gravity_coeff / inertia,
                drive,
            );
            let command = controller.compute_voltage(hat, rate, cfg.wheel * wheel, 0.);
            let applied =
                std::mem::replace(&mut pending, compensate_deadzone(command, dz * 0.74, 12.));
            let v = (applied.abs() - 2.86).max(0.).copysign(applied);
            let torque = q.n * q.kt / q.r * (v - q.ke * q.n * wheel);
            drive = (cfg.motor * (q.b_w_eff * wheel - 2. * torque) - q.b * rate) / inertia;
            wheel = (wheel + dt * (torque - q.b_w_eff * wheel) / q.i_w_eff).clamp(-35., 35.);
            for _ in 0..ms {
                sim.step(v, 0.);
            }
            peak = peak.max(angle.abs() / DEG);
            if i * ms >= 1000 {
                rms += (angle / DEG).powi(2) * dt;
                effort += applied.powi(2) * dt;
            }
        }
        (peak, (rms / 1.5).sqrt(), (effort / 1.5).sqrt())
    }
    #[test]
    fn lqr_with_encoder_bias_and_delay() {
        let ctrl = crate::models::ControlParameters {
            lqr_q_theta: 5000.,
            lqr_q_theta_dot: 12.,
            lqr_q_phi_dot: 0.01,
            lqr_q_current: 1.44,
            lqr_r: 1.,
            hardware_lqr: HardwareLqr {
                filter_ms: 10.,
                wheel: 0.85,
                gain: 6.,
                motor: 0.5145463612042378,
                gravity: 0.8446613628107996,
                friction_deg: 3.3,
                ..Default::default()
            },
            ..Default::default()
        };
        ctrl.validate().unwrap();
        let mut total_rms = 0.;
        let mut total_volts = 0.;
        let mut count = 0;
        for ms in [3, 5] {
            for tilt in [-3., -2., -1., 1., 2., 3.] {
                for bias in [-1., 0., 1.] {
                    let (peak, rms, volts) = bench_response(ctrl.clone(), ms, tilt, bias, 5.8);
                    assert!(
                        peak < 4. && rms < 0.5,
                        "{ms} ms tilt={tilt}, bias={bias}, peak={peak}, rms={rms}"
                    );
                    total_rms += rms;
                    total_volts += volts;
                    count += 1;
                }
            }
        }
        eprintln!(
            "LQR: {count} starts, mean RMS {:.3} degrees, {:.3} V",
            total_rms / count as f64,
            total_volts / count as f64
        );
    }

    #[test]
    fn delayed_quantized_hardware_model() {
        for ms in [2, 3, 4, 5, 6] {
            let dt = ms as f64 * 0.001;
            for mode in [ControlMode::Lqr, ControlMode::Deadband] {
                for bias in [-2., 0., 2.] {
                    let p = SimulationParameters {
                        initial_theta: 2. * DEG,
                        ..Default::default()
                    };
                    let q = effective_plant(&p);
                    let inertia = q.m11 - q.m12;
                    let mut sim = Simulation::new(p.clone()).unwrap();
                    let mut controller = ControllerManager::new(p.clone(), Default::default());
                    controller.set_mode(mode);
                    let mut obs = Upright::default();
                    if mode == ControlMode::Lqr {
                        obs.configure(ObserverSettings::lqr(Default::default()));
                    }
                    if mode == ControlMode::Deadband {
                        obs.configure(ObserverSettings::deadband(controller.control_params()));
                    }
                    let mut drive = 0.;
                    let mut wheel = 0.;
                    let mut rms = 0.;
                    let mut effort = 0.;
                    // One sample of transport delay, then a simple bridge drop.
                    let mut pending = 0.;
                    let mut peak: f64 = 0.;
                    for i in 0..6000 / ms {
                        let s = *sim.state();
                        let offset = match i * ms {
                            0..=2099 => bias,
                            2100..=3899 => -2.,
                            _ => 2.,
                        };
                        let measurement =
                            ((s[0] + offset * DEG) / ENCODER_STEP).round() * ENCODER_STEP;
                        let (hat, rate) =
                            obs.update(measurement, 0., dt, q.gravity_coeff / inertia, drive);
                        let feedback = if mode == ControlMode::Lqr {
                            0.45 * wheel
                        } else {
                            wheel
                        };
                        let cmd = controller.compute_voltage(hat, rate, feedback, 0.);
                        let applied = std::mem::replace(
                            &mut pending,
                            compensate_deadzone(cmd, 4.5 * 0.74, 12.),
                        );
                        let v = (applied.abs() - 2.86).max(0.).copysign(applied);
                        let torque = q.n * q.kt / q.r * (v - q.ke * q.n * wheel);
                        drive = (q.b_w_eff * wheel - 2. * torque - q.b * rate) / inertia;
                        wheel = (wheel + dt * (torque - q.b_w_eff * wheel) / q.i_w_eff)
                            .clamp(-35., 35.);
                        for _ in 0..ms {
                            sim.step(v, 0.);
                        }
                        peak = peak.max(s[0].abs() / DEG);
                        if i * ms >= 2100 {
                            rms += (s[0] / DEG).powi(2);
                            effort += v * v;
                        }
                    }
                    if mode == ControlMode::Lqr {
                        assert!(
                            peak < 3. && (rms * dt / 3.9).sqrt() < 0.2,
                            "{ms} ms bias={bias} peak={peak}"
                        );
                    } else {
                        assert!(
                            peak < 3.0 && (rms * dt / 3.9).sqrt() < 0.35,
                            "{ms} ms bias={bias} peak={peak}"
                        );
                    }
                    eprintln!(
                        "{ms} {mode:?} bias={bias} peak={peak:.3} rms={:.3} effort={:.3}",
                        (rms * dt / 3.9).sqrt(),
                        (effort * dt / 3.9).sqrt()
                    );
                }
            }
        }
    }
}
