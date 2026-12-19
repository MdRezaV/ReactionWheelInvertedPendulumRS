//! Nonlinear AS5600 encoder calibration, smooth kinematic tracking, and
//! velocity-based downward (180 deg) and upright (0 deg) equilibrium estimation.

use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

use nalgebra::{DMatrix, DVector};
use serde::{Deserialize, Serialize};

use crate::simulation::wrap_angle;

pub const AS5600_COUNTS: f64 = 4096.0;

#[inline]
pub fn wrap_2pi(rad: f64) -> f64 {
    let mut r = rad % TAU;
    if r < 0.0 {
        r += TAU;
    }
    r
}

#[inline]
pub fn raw_count_to_signed_rad(raw_angle: u16, invert_sensor: bool) -> f64 {
    let r = (raw_angle as f64) * TAU / AS5600_COUNTS;
    if invert_sensor {
        -r
    } else {
        r
    }
}

#[inline]
pub fn raw_deg_to_signed_rad(raw_deg: f64, invert_sensor: bool) -> f64 {
    let r = raw_deg.to_radians();
    if invert_sensor {
        -r
    } else {
        r
    }
}

#[inline]
pub fn signed_rad_to_raw_deg(signed_rad: f64, invert_sensor: bool) -> f64 {
    let r = if invert_sensor {
        -signed_rad
    } else {
        signed_rad
    };
    wrap_2pi(r).to_degrees()
}

/// Maps raw encoder angle -> calibrated mechanical angle in [-pi, pi) with
/// optional 1st..4th harmonic distortion correction.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SensorCalibration {
    pub offset_rad: f64,
    pub invert_sensor: bool,
    /// [a1, b1, a2, b2, a3, b3, a4, b4] in radians of mechanical correction.
    pub harmonics: [f64; 8],
    pub raw_up_deg: Option<f64>,
    pub raw_down_deg: Option<f64>,
    pub nonlinear_rms_deg_s2: Option<f64>,
}

impl Default for SensorCalibration {
    fn default() -> Self {
        Self {
            offset_rad: 0.0,
            invert_sensor: false,
            harmonics: [0.0; 8],
            raw_up_deg: None,
            raw_down_deg: None,
            nonlinear_rms_deg_s2: None,
        }
    }
}

impl SensorCalibration {
    pub fn has_harmonics(&self) -> bool {
        self.harmonics.iter().any(|&v| v.abs() > 1e-9)
    }

    /// Evaluate unwrapped mechanical angle (relative to `offset_rad` and harmonics)
    /// and local derivative d(theta_mech)/d(signed_raw) for velocity scaling.
    pub fn map_signed_unwrapped(&self, signed_rad: f64) -> (f64, f64) {
        let mut theta = signed_rad - self.offset_rad;
        let mut deriv = 1.0;
        for k in 1..=4 {
            let ak = self.harmonics[2 * (k - 1)];
            let bk = self.harmonics[2 * (k - 1) + 1];
            if ak != 0.0 || bk != 0.0 {
                let kf = k as f64;
                let (s, c) = (kf * signed_rad).sin_cos();
                theta += ak * s + bk * c;
                deriv += kf * ak * c - kf * bk * s;
            }
        }
        (theta, deriv.max(0.2))
    }

    /// Map raw 12-bit AS5600 count into wrapped [-pi, pi) radians and local Jacobian.
    pub fn map_raw(&self, raw_angle: u16) -> (f64, f64) {
        let signed = raw_count_to_signed_rad(raw_angle, self.invert_sensor);
        let (theta, deriv) = self.map_signed_unwrapped(signed);
        (wrap_angle(theta), deriv)
    }

    pub fn peak_correction_deg(&self) -> f64 {
        if !self.has_harmonics() {
            return 0.0;
        }
        let mut max_err: f64 = 0.0;
        for i in 0..360 {
            let x = (i as f64) * TAU / 360.0;
            let mut corr = 0.0;
            for k in 1..=4 {
                let ak = self.harmonics[2 * (k - 1)];
                let bk = self.harmonics[2 * (k - 1) + 1];
                let kf = k as f64;
                corr += ak * (kf * x).sin() + bk * (kf * x).cos();
            }
            max_err = max_err.max(corr.abs());
        }
        max_err.to_degrees()
    }

    /// Single-point offset calibration (clears harmonic map if `clear_harmonics` is true).
    pub fn set_single_point(&mut self, raw_deg: f64, target_deg: f64, clear_harmonics: bool) {
        if clear_harmonics {
            self.harmonics = [0.0; 8];
        }
        let signed = raw_deg_to_signed_rad(raw_deg, self.invert_sensor);
        let (mapped, _) = self.map_signed_unwrapped(signed);
        // Shift offset so that `signed` maps to `target_deg`.
        let delta = wrap_angle(mapped - target_deg.to_radians());
        self.offset_rad = wrap_angle(self.offset_rad + delta);
        // Shifting the map invalidates the other anchor and the old fit score.
        self.raw_up_deg = None;
        self.raw_down_deg = None;
        self.nonlinear_rms_deg_s2 = None;
        if (target_deg - 180.0).abs() < 1e-3 {
            self.raw_down_deg = Some(wrap_2pi(raw_deg.to_radians()).to_degrees());
        } else if target_deg.abs() < 1e-3 {
            self.raw_up_deg = Some(wrap_2pi(raw_deg.to_radians()).to_degrees());
        }
    }

    /// Two-point exact calibration when both upright (0 deg) and downward (180 deg)
    /// raw angles are known. Uses a 1st-harmonic bridge when `|raw_up - raw_down - 180|`
    /// is non-zero (e.g. off-center magnet), making BOTH 0 deg and 180 deg exact.
    pub fn set_from_two_points(&mut self, raw_up_deg: f64, raw_down_deg: f64) {
        self.harmonics = [0.0; 8];
        self.nonlinear_rms_deg_s2 = None;

        let u = raw_deg_to_signed_rad(raw_up_deg, self.invert_sensor);
        let d = raw_deg_to_signed_rad(raw_down_deg, self.invert_sensor);
        let delta = wrap_angle(u - d - PI);
        let denom = (d - u).cos() - 1.0;

        if delta.abs() < 0.05_f64.to_radians()
            || denom.abs() < 0.5
            || delta.abs() > 35.0_f64.to_radians()
        {
            // Pure offset (average of u and d+PI)
            let mid_u = wrap_angle(u - 0.5 * delta);
            self.offset_rad = mid_u;
        } else {
            let c = delta / denom;
            self.harmonics[0] = c * u.sin();
            self.harmonics[1] = c * u.cos();
            self.offset_rad = wrap_angle(u + c);
        }

        self.raw_up_deg = Some(wrap_2pi(raw_up_deg.to_radians()).to_degrees());
        self.raw_down_deg = Some(wrap_2pi(raw_down_deg.to_radians()).to_degrees());
    }

    pub fn solve_raw_deg_for_target(&self, target_mech_rad: f64) -> f64 {
        let mut x = self.offset_rad + target_mech_rad;
        for _ in 0..24 {
            let (thm, fp) = self.map_signed_unwrapped(x);
            let err = wrap_angle(thm - target_mech_rad);
            x -= err / fp;
            if err.abs() < 1e-8 {
                break;
            }
        }
        signed_rad_to_raw_deg(x, self.invert_sensor)
    }
}

/// Critically damped 3rd-order kinematic tracking filter (alpha-beta-gamma)
/// operating on unwrapped radians. Smooths 1-LSB encoder quantization without
/// steady-state acceleration lag.
#[derive(Debug, Clone)]
pub struct KinematicTracker {
    initialized: bool,
    last_wrapped: f64,
    unwrapped_meas: f64,
    x: f64,
    v: f64,
    a: f64,
    wn: f64,
}

impl Default for KinematicTracker {
    fn default() -> Self {
        Self::new(11.0)
    }
}

impl KinematicTracker {
    pub fn new(bandwidth_hz: f64) -> Self {
        Self {
            initialized: false,
            last_wrapped: 0.0,
            unwrapped_meas: 0.0,
            x: 0.0,
            v: 0.0,
            a: 0.0,
            wn: TAU * bandwidth_hz.clamp(2.0, 40.0),
        }
    }

    pub fn reset(&mut self) {
        self.initialized = false;
        self.v = 0.0;
        self.a = 0.0;
    }

    #[allow(dead_code)]
    pub fn set_bandwidth_hz(&mut self, bandwidth_hz: f64) {
        self.wn = TAU * bandwidth_hz.clamp(2.0, 40.0);
    }

    /// Update tracker with wrapped angle in [-pi, pi) and dt in seconds.
    /// Returns (filtered_wrapped_theta, velocity_rad_s, accel_rad_s2).
    pub fn update(&mut self, wrapped_theta: f64, dt: f64) -> (f64, f64, f64) {
        if !self.initialized || !(0.0002..=0.05).contains(&dt) {
            self.initialized = true;
            self.last_wrapped = wrapped_theta;
            self.unwrapped_meas = wrapped_theta;
            self.x = wrapped_theta;
            self.v = 0.0;
            self.a = 0.0;
            return (wrapped_theta, 0.0, 0.0);
        }

        let d = wrap_angle(wrapped_theta - self.last_wrapped);
        self.last_wrapped = wrapped_theta;
        self.unwrapped_meas += d;

        let x_p = self.x + self.v * dt + 0.5 * self.a * dt * dt;
        let v_p = self.v + self.a * dt;
        let r = self.unwrapped_meas - x_p;

        let lam = (-self.wn * dt).exp();
        let one_m = 1.0 - lam;
        let alpha = 1.0 - lam * lam * lam;
        let beta = 1.5 * one_m * one_m * (1.0 + lam);
        let gamma = 0.5 * one_m * one_m * one_m;

        self.x = x_p + alpha * r;
        self.v = v_p + (beta / dt) * r;
        self.a += (2.0 * gamma / (dt * dt)) * r;

        (wrap_angle(self.x), self.v, self.a)
    }
}

#[derive(Debug, Clone, Copy)]
struct TurnPoint {
    t: f64,
    signed_unwrapped: f64,
    kind: i8, // +1 local max, -1 local min
}

#[derive(Debug, Clone, Copy)]
struct SwingSample {
    t: f64,
    signed_unwrapped: f64,
    raw_vel: f64,
    coverage_bin: Option<u8>,
    segment_id: u32,
}

#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct Fit360Result {
    pub calibration: SensorCalibration,
    pub rms_before_deg_s2: f64,
    pub rms_after_deg_s2: f64,
    pub gravity_rad_s2: f64,
    pub damping_per_s: f64,
    pub coulomb_rad_s2: f64,
    pub peak_correction_deg: f64,
    pub raw_up_deg: f64,
    pub raw_down_deg: f64,
}

// Local quadratic fits give the change in angular velocity without
// differencing noisy endpoint velocities or assuming uniform USB timing.
struct Fall {
    direction: f64,
    windows: Vec<(f64, f64)>, // signed angle and acceleration at window center
}

impl Fall {
    fn fit(samples: &VecDeque<SwingSample>, direction: f64) -> Option<Self> {
        use nalgebra::{Matrix3, Vector3};
        let end = samples.back()?;
        let mut windows = Vec::new();
        let mut fastest = 0_f64;
        let mut slowest = f64::MAX;
        for i in 0..=10 {
            let center = end.t - 0.08 - i as f64 * 0.02;
            let mut normal = Matrix3::zeros();
            let mut rhs = Vector3::zeros();
            let mut first = 1_f64;
            let mut last = -1_f64;
            for s in samples.iter().rev() {
                let u = (s.t - center) / 0.08;
                if u < -1. || s.segment_id != end.segment_id {
                    break;
                }
                if u > 1. {
                    continue;
                }
                first = first.min(u);
                last = last.max(u);
                let row = Vector3::new(1., u, u * u);
                normal += row * row.transpose();
                rhs += row * (s.signed_unwrapped - end.signed_unwrapped);
            }
            if first > -0.85 || last < 0.85 || normal[(0, 0)] < 10. {
                continue;
            }
            let coeff = normal.lu().solve(&rhs)?;
            let speed = direction * coeff[1] / 0.08;
            let acc = 2. * coeff[2] / 0.08_f64.powi(2);
            if (0.7..=1.8).contains(&speed) && direction * acc > 1. {
                fastest = fastest.max(speed);
                slowest = slowest.min(speed);
                windows.push((end.signed_unwrapped + coeff[0], acc));
            }
        }
        (windows.len() >= 3 && fastest - slowest >= 0.35).then_some(Self { direction, windows })
    }

    fn zero(&self, gravity: f64) -> Option<f64> {
        let estimates = self
            .windows
            .iter()
            .filter_map(|&(theta, acc)| {
                let ratio = acc / gravity;
                (ratio.abs() < 0.5).then(|| (theta - ratio.asin()).to_degrees())
            })
            .collect();
        consensus(&estimates, 1.5, 3).map(f64::to_radians)
    }
}

fn consensus(values: &VecDeque<f64>, tolerance_deg: f64, min: usize) -> Option<f64> {
    let center = circular_median_deg(values)?;
    let inliers: VecDeque<_> = values
        .iter()
        .copied()
        .filter(|x| wrap_angle((x - center).to_radians()).abs().to_degrees() <= tolerance_deg)
        .collect();
    if inliers.len() < min || 2 * inliers.len() <= values.len() {
        return None;
    }
    circular_median_deg(&inliers)
}

/// Continuously estimates downward (180 deg) and upright (0 deg) equilibria
/// from unforced velocity trajectories, and buffers swing data for full 360 deg
/// nonlinear harmonic calibration.
pub struct VelocityEquilibriumEstimator {
    invert_sensor: bool,
    t_accum: f64,
    segment_id: u32,
    raw_tracker: KinematicTracker,
    has_prev_raw: bool,
    prev_signed_wrapped: f64,
    signed_unwrapped: f64,
    extremum: Option<TurnPoint>,
    fall_armed: bool,
    turns: VecDeque<TurnPoint>,
    down_cycles: VecDeque<(f64, f64)>,
    falls: VecDeque<Fall>,
    swing_buf: VecDeque<SwingSample>,
    down: Option<f64>,
    up: (Option<f64>, u32),
    up_side_counts: (u32, u32),
    /// Current gravity acceleration estimate (rad/s^2), updated from plant fallback or swings.
    g0_est: f64,
    b_est: f64,
    coul_est: f64,
    bin_counts: [u32; 12],
}

impl Default for VelocityEquilibriumEstimator {
    fn default() -> Self {
        Self::new(false, 50.0)
    }
}

impl VelocityEquilibriumEstimator {
    pub fn new(invert_sensor: bool, default_g0: f64) -> Self {
        Self {
            invert_sensor,
            t_accum: 0.0,
            segment_id: 0,
            raw_tracker: KinematicTracker::new(16.0),
            has_prev_raw: false,
            prev_signed_wrapped: 0.0,
            signed_unwrapped: 0.0,
            extremum: None,
            fall_armed: true,
            turns: VecDeque::with_capacity(16),
            down_cycles: VecDeque::with_capacity(64),
            falls: VecDeque::with_capacity(32),
            swing_buf: VecDeque::with_capacity(14000),
            down: None,
            up: (None, 0),
            up_side_counts: (0, 0),
            g0_est: default_g0.clamp(10.0, 200.0),
            b_est: 0.30,
            coul_est: 1.50,
            bin_counts: [0; 12],
        }
    }

    pub fn set_default_gravity(&mut self, g0: f64) {
        if g0.is_finite() && (10.0..=200.0).contains(&g0) && self.down_cycles.is_empty() {
            self.g0_est = g0;
        }
    }

    pub fn reset(&mut self, invert_sensor: bool) {
        self.invert_sensor = invert_sensor;
        self.t_accum = 0.0;
        self.segment_id = 0;
        self.raw_tracker.reset();
        self.has_prev_raw = false;
        self.signed_unwrapped = 0.0;
        self.extremum = None;
        self.fall_armed = true;
        self.turns.clear();
        self.down_cycles.clear();
        self.falls.clear();
        self.swing_buf.clear();
        self.down = None;
        self.up = (None, 0);
        self.up_side_counts = (0, 0);
        self.bin_counts = [0; 12];
    }

    pub fn gap(&mut self) {
        self.segment_id = self.segment_id.wrapping_add(1);
        self.raw_tracker.reset();
        self.has_prev_raw = false;
        self.turns.clear();
        self.extremum = None;
        self.fall_armed = true;
    }

    pub fn down_estimate(&self) -> (Option<f64>, u32) {
        (self.down, self.down_cycles.len() as u32)
    }

    pub fn up_estimate(&self) -> (Option<f64>, u32) {
        self.up
    }

    pub fn up_side_counts(&self) -> (u32, u32) {
        self.up_side_counts
    }

    pub fn coverage_pct(&self) -> f64 {
        let covered = self.bin_counts.iter().filter(|&&c| c >= 8).count();
        (covered as f64 / 12.0) * 100.0
    }

    pub fn coverage_mask(&self) -> u16 {
        let mut mask = 0_u16;
        for (i, &c) in self.bin_counts.iter().enumerate() {
            if c >= 8 {
                mask |= 1 << i;
            }
        }
        mask
    }

    pub fn fit_360_ready(&self) -> bool {
        let covered = self.bin_counts.iter().filter(|&&c| c >= 8).count();
        covered >= 8 && self.swing_buf.len() >= 600
    }

    /// Feed one unforced raw sensor sample. Call `gap()` whenever motor is enabled
    /// or sensor health fails.
    pub fn push_unforced(&mut self, raw_angle: u16, dt: f64) {
        if raw_angle >= 4096 || !(0.0005..=0.025).contains(&dt) {
            self.gap();
            return;
        }
        self.t_accum += dt;

        let signed_wrapped = wrap_angle(raw_count_to_signed_rad(raw_angle, self.invert_sensor));
        let (_, raw_vel, _) = self.raw_tracker.update(signed_wrapped, dt);

        if !self.has_prev_raw {
            self.has_prev_raw = true;
            self.prev_signed_wrapped = signed_wrapped;
            self.signed_unwrapped = signed_wrapped;
            return;
        }

        let d = wrap_angle(signed_wrapped - self.prev_signed_wrapped);
        self.prev_signed_wrapped = signed_wrapped;
        self.signed_unwrapped += d;

        if self.swing_buf.len() >= 14000 {
            if let Some(bin) = self.swing_buf.pop_front().and_then(|s| s.coverage_bin) {
                self.bin_counts[bin as usize] -= 1;
            }
        }
        let coverage_bin = (raw_vel.abs() > 0.25).then_some((raw_angle * 12 / 4096) as u8);
        if let Some(bin) = coverage_bin {
            self.bin_counts[bin as usize] += 1;
        }
        self.swing_buf.push_back(SwingSample {
            coverage_bin,
            t: self.t_accum,
            signed_unwrapped: self.signed_unwrapped,
            raw_vel,
            segment_id: self.segment_id,
        });

        self.track_turn(raw_vel);
        // One vote per accelerating departure. Save the fit even before we
        // know down, so the first release works with a completely wrong offset.
        if raw_vel.abs() < 0.5 {
            self.fall_armed = true;
        } else if self.fall_armed && raw_vel.abs() >= 2.6 {
            self.fall_armed = false;
            if let Some(fall) = Fall::fit(&self.swing_buf, raw_vel.signum()) {
                if self.falls.len() == 32 {
                    self.falls.pop_front();
                }
                self.falls.push_back(fall);
                self.update_up();
            }
        }
    }

    fn track_turn(&mut self, velocity: f64) {
        let here = TurnPoint {
            t: self.t_accum,
            signed_unwrapped: self.signed_unwrapped,
            kind: if velocity > 0. { 1 } else { -1 },
        };
        let Some(peak) = self.extremum else {
            if velocity.abs() > 0.15 {
                self.extremum = Some(here);
            }
            return;
        };
        let advance = (here.signed_unwrapped - peak.signed_unwrapped) * peak.kind as f64;
        if advance > 0. {
            self.extremum = Some(TurnPoint {
                kind: peak.kind,
                ..here
            });
        }
        // Confirm a velocity reversal with real travel, not count jitter.
        if advance > -0.6_f64.to_radians() || velocity * peak.kind as f64 > -0.1 {
            return;
        }
        self.extremum = Some(here);
        if self.turns.len() == 3 {
            self.turns.pop_front();
        }
        self.turns.push_back(peak);
        if self.turns.len() < 3 {
            return;
        }
        let (a, b, c) = (self.turns[0], self.turns[1], self.turns[2]);
        let (dt1, dt2) = (b.t - a.t, c.t - b.t);
        let first = (b.signed_unwrapped - a.signed_unwrapped).abs();
        let second = (c.signed_unwrapped - b.signed_unwrapped).abs();
        if !(0.20..=1.10).contains(&dt1)
            || !(0.20..=1.10).contains(&dt2)
            || (dt1 - dt2).abs() > 0.12 * dt1
            || !(6.0..=130.0).contains(&first.to_degrees())
            || !(0.42..=1.04).contains(&(second / first))
        {
            return;
        }
        // The two adjacent half-cycle centers have opposite friction bias.
        let mid = (a.signed_unwrapped + 2. * b.signed_unwrapped + c.signed_unwrapped) / 4.;
        if self.down_cycles.len() == 48 {
            self.down_cycles.pop_front();
        }
        let span = (first + second) / 2.;
        self.down_cycles
            .push_back((signed_rad_to_raw_deg(mid, self.invert_sensor), span));
        // Magnet eccentricity biases a symmetric raw midpoint by O(amplitude²).
        // Prefer small-amplitude local cycles (<=35 deg span, ~±17.5 deg) once available.
        let mut centers: VecDeque<_> = self
            .down_cycles
            .iter()
            .filter(|(_, span)| span.to_degrees() <= 35.)
            .map(|&(center, _)| center)
            .collect();
        if centers.len() < 2 {
            centers = self
                .down_cycles
                .iter()
                .filter(|(_, span)| span.to_degrees() <= 55.)
                .map(|&(center, _)| center)
                .collect();
        }
        if centers.len() < 2 {
            centers = self.down_cycles.iter().map(|&(center, _)| center).collect();
        }
        self.down = consensus(&centers, 1.5, 2);
        let g = (TAU / (dt1 + dt2)).powi(2) * (1. + span.powi(2) / 32.);
        if (10.0..=200.).contains(&g) {
            self.g0_est = if self.down_cycles.len() == 1 {
                g
            } else {
                0.7 * self.g0_est + 0.3 * g
            };
        }
        self.update_up();
    }

    fn update_up(&mut self) {
        let mut sides = [VecDeque::new(), VecDeque::new()];
        if let Some(down) = self.down {
            let reference = raw_deg_to_signed_rad(down, self.invert_sensor) + PI;
            for fall in &self.falls {
                if let Some(zero) = fall.zero(self.g0_est) {
                    if wrap_angle(zero - reference).abs().to_degrees() < 25. {
                        sides[usize::from(fall.direction > 0.)]
                            .push_back(signed_rad_to_raw_deg(zero, self.invert_sensor));
                    }
                }
            }
        }
        // At similar speeds, friction shifts the apparent zero in opposite
        // directions. Give each direction equal weight regardless of duration.
        let neg_n = sides[0].len() as u32;
        let pos_n = sides[1].len() as u32;
        self.up_side_counts = (neg_n, pos_n);
        let count = neg_n + pos_n;
        let pair = consensus(&sides[0], 2., 1).zip(consensus(&sides[1], 2., 1));
        self.up = (
            pair.and_then(|(a, b)| {
                let diff = wrap_angle((b - a).to_radians()).to_degrees();
                (diff.abs() <= 16.).then(|| (a + diff / 2.).rem_euclid(360.))
            }),
            count,
        );
    }

    /// Fit a full 360-deg harmonic calibration map (orders 0 -> 4) from recorded unforced motion.
    pub fn fit_360_calibration(&self, approx_offset_rad: f64) -> Result<Fit360Result, String> {
        if self.swing_buf.len() < 400 {
            return Err(
                "Not enough unforced swing samples yet (swing pendulum first).".to_string(),
            );
        }

        // Extract ~100ms monotonic windows from swing_buf
        let samples: Vec<SwingSample> = self.swing_buf.iter().copied().collect();
        let mut windows: Vec<(usize, usize, usize)> = Vec::new();
        let mut bin_win_counts = [0usize; 12];

        let mut i = 0usize;
        while i + 20 < samples.len() {
            let s0 = samples[i];
            let mut j = i + 1;
            while j < samples.len()
                && samples[j].segment_id == s0.segment_id
                && (samples[j].t - s0.t) < 0.095
            {
                j += 1;
            }
            if j < samples.len()
                && samples[j].segment_id == s0.segment_id
                && (0.06..=0.14).contains(&(samples[j].t - s0.t))
                && (j - i) >= 8
            {
                let mut ok = true;
                let sign0 = s0.raw_vel.signum();
                for k in i..=j {
                    if samples[k].raw_vel.abs() < 0.22 || samples[k].raw_vel * sign0 <= 0.0 {
                        ok = false;
                        break;
                    }
                }
                if ok {
                    let mid_th = samples[(i + j) / 2].signed_unwrapped;
                    let deg = signed_rad_to_raw_deg(mid_th, self.invert_sensor);
                    let bin = ((deg / 30.0).floor() as usize).min(11);
                    bin_win_counts[bin] += 1;
                    windows.push((i, j, bin));
                    i += 5;
                    continue;
                }
            }
            i += 3;
        }

        if windows.len() < 40 {
            return Err(
                "Need more smooth swing motion across angles before fitting 360° map.".to_string(),
            );
        }
        let non_empty_bins = bin_win_counts.iter().filter(|&&c| c > 0).count();
        if non_empty_bins < 7 {
            return Err(format!(
                "Only {non_empty_bins}/12 angle sectors covered; swing higher past sides and top."
            ));
        }

        let weights: Vec<f64> = windows
            .iter()
            .map(|&(_, _, b)| 1.0 / (bin_win_counts[b] as f64).sqrt())
            .collect();

        // Parameter vector p: [off, g0, b, coul, a1, b1, a2, b2, a3, b3, a4, b4]
        let init_off = match self.down {
            Some(d) => wrap_angle(raw_deg_to_signed_rad(d, self.invert_sensor) + PI),
            None => approx_offset_rad,
        };
        let mut p = [0.0_f64; 12];
        p[0] = init_off;
        p[1] = self.g0_est;
        p[2] = self.b_est;
        p[3] = self.coul_est;

        // Pre-filter obvious hand-push windows against nominal pendulum gravity before fitting harmonics:
        // keep windows whose nominal Order-0 discrepancy is within 18 rad/s^2 (~1030 deg/s^2).
        let mut active_mask = vec![true; windows.len()];
        let eval_res_masked = |params: &[f64; 12], order: usize, mask: &[bool]| -> Vec<f64> {
            let off = params[0];
            let g0 = params[1];
            let b = params[2];
            let coul = params[3];
            let mut res = Vec::with_capacity(windows.len());
            for ((&(i0, i1, _), &w), &keep) in windows.iter().zip(&weights).zip(mask) {
                if !keep {
                    continue;
                }
                let mut rhs = 0.0;
                let mut fp0 = 1.0;
                let mut fp1 = 1.0;
                let mut prev_integrand = 0.0;
                for k in i0..=i1 {
                    let th_r = samples[k].signed_unwrapped;
                    let mut thm = th_r - off;
                    let mut fp = 1.0;
                    for h in 1..=order {
                        let ak = params[4 + 2 * (h - 1)];
                        let bk = params[4 + 2 * (h - 1) + 1];
                        let hf = h as f64;
                        let (s, c) = (hf * th_r).sin_cos();
                        thm += ak * s + bk * c;
                        fp += hf * ak * c - hf * bk * s;
                    }
                    if k == i0 {
                        fp0 = fp;
                    }
                    if k == i1 {
                        fp1 = fp;
                    }
                    let vm = fp * samples[k].raw_vel;
                    let integrand = g0 * thm.sin() - b * vm - coul * vm.signum();
                    if k > i0 {
                        let dt = samples[k].t - samples[k - 1].t;
                        rhs += 0.5 * (prev_integrand + integrand) * dt;
                    }
                    prev_integrand = integrand;
                }
                let dv = fp1 * samples[i1].raw_vel - fp0 * samples[i0].raw_vel;
                let dt_w = samples[i1].t - samples[i0].t;
                res.push(w * (dv - rhs) / dt_w);
            }
            res
        };

        // Pass 0: filter out hand-push/impact windows using initial Order-0 residual
        {
            let r0 = eval_res_masked(&p, 0, &active_mask);
            let mut abs_unw: Vec<f64> = r0
                .iter()
                .zip(&weights)
                .map(|(&r, &w)| (r / w).abs())
                .collect();
            abs_unw.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let mad = abs_unw[abs_unw.len() / 2];
            let thresh = (4.0 * mad).clamp(16.0, 26.0);
            for (idx, (&r, &w)) in r0.iter().zip(&weights).enumerate() {
                if (r / w).abs() > thresh {
                    active_mask[idx] = false;
                }
            }
            let kept = active_mask.iter().filter(|&&k| k).count();
            if kept < 40 {
                return Err("Too many disturbed/hand-pushed segments; let the pendulum swing freely without touching it.".to_string());
            }
        }

        let active_weights: Vec<f64> = weights
            .iter()
            .zip(&active_mask)
            .filter_map(|(&w, &k)| if k { Some(w) } else { None })
            .collect();

        let unweighted_rms = |res: &[f64]| -> f64 {
            let sum: f64 = res
                .iter()
                .zip(&active_weights)
                .map(|(&r, &w)| (r / w).powi(2))
                .sum();
            (sum / (res.len().max(1) as f64)).sqrt()
        };

        let mut rms_before = 0.0;
        let mut rms_final = 0.0;

        for order in 0..=4 {
            let na = 4 + 2 * order;
            let iters = if order == 0 { 25 } else { 30 };
            for _ in 0..iters {
                let r = eval_res_masked(&p, order, &active_mask);
                let mut jac = DMatrix::<f64>::zeros(r.len(), na);
                let eps = 1e-5;
                for col in 0..na {
                    let mut p2 = p;
                    p2[col] += eps;
                    let r2 = eval_res_masked(&p2, order, &active_mask);
                    for row in 0..r.len() {
                        jac[(row, col)] = (r2[row] - r[row]) / eps;
                    }
                }
                let mut jtj = jac.transpose() * &jac;
                for col in 4..na {
                    jtj[(col, col)] += 0.01;
                }
                jtj[(0, 0)] += 1e-6;
                jtj[(1, 1)] += 1e-3;
                let r_vec = DVector::from_column_slice(&r);
                let jtr = jac.transpose() * r_vec;
                let Some(step) = jtj.lu().solve(&(-jtr)) else {
                    break;
                };
                let mut step_norm = 0.0;
                for col in 0..na {
                    let d = 0.6 * step[col];
                    p[col] += d;
                    step_norm += d * d;
                }
                if step_norm.sqrt() < 1e-6 {
                    break;
                }
            }
            let r = eval_res_masked(&p, order, &active_mask);
            let rms = unweighted_rms(&r);
            if order == 0 {
                rms_before = rms;
            }
            rms_final = rms;
        }

        if !(10.0..=200.0).contains(&p[1]) || !p[1].is_finite() {
            return Err(
                "360° fit produced invalid gravity scale; try swinging cleanly without bumping."
                    .to_string(),
            );
        }

        let mut cal = SensorCalibration {
            offset_rad: wrap_angle(p[0]),
            invert_sensor: self.invert_sensor,
            harmonics: [p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11]],
            raw_up_deg: None,
            raw_down_deg: None,
            nonlinear_rms_deg_s2: Some(rms_final.to_degrees()),
        };

        // Verify strict monotonicity across 360 deg
        for i in 0..360 {
            let x = (i as f64) * TAU / 360.0;
            let (_, deriv) = cal.map_signed_unwrapped(x);
            if deriv < 0.35 {
                return Err(
                    "Fitted encoder map was non-monotonic; collect smoother swing data."
                        .to_string(),
                );
            }
        }

        let raw_up_deg = cal.solve_raw_deg_for_target(0.0);
        let raw_down_deg = cal.solve_raw_deg_for_target(PI);
        cal.raw_up_deg = Some(raw_up_deg);
        cal.raw_down_deg = Some(raw_down_deg);

        Ok(Fit360Result {
            peak_correction_deg: cal.peak_correction_deg(),
            calibration: cal,
            rms_before_deg_s2: rms_before.to_degrees(),
            rms_after_deg_s2: rms_final.to_degrees(),
            gravity_rad_s2: p[1],
            damping_per_s: p[2],
            coulomb_rad_s2: p[3],
            raw_up_deg,
            raw_down_deg,
        })
    }
}

fn circular_median_deg(samples: &VecDeque<f64>) -> Option<f64> {
    if samples.is_empty() {
        return None;
    }
    let (mut sx, mut sy) = (0.0, 0.0);
    for &deg in samples {
        let r = deg.to_radians();
        sx += r.cos();
        sy += r.sin();
    }
    let mean_rad = sy.atan2(sx);
    let mut diffs: Vec<f64> = samples
        .iter()
        .map(|&d| wrap_angle(d.to_radians() - mean_rad))
        .collect();
    diffs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let med = (diffs[(diffs.len() - 1) / 2] + diffs[diffs.len() / 2]) / 2.;
    Some(wrap_2pi(mean_rad + med).to_degrees())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_point_bridge_maps_both_0_and_180_accurately() {
        let mut cal = SensorCalibration::default();
        cal.set_from_two_points(283.0, 94.0);
        let raw_up = ((283.0 / 360.0) * AS5600_COUNTS).round() as u16;
        let raw_down = ((94.0 / 360.0) * AS5600_COUNTS).round() as u16;
        let (th_up, _) = cal.map_raw(raw_up);
        let (th_down, _) = cal.map_raw(raw_down);
        assert!(
            th_up.to_degrees().abs() < 0.15,
            "th_up={}",
            th_up.to_degrees()
        );
        assert!(
            (th_down.abs() - PI).to_degrees().abs() < 0.15,
            "th_down={}",
            th_down.to_degrees()
        );
    }

    #[test]
    fn kinematic_tracker_suppresses_staircase_and_tracks_ramp() {
        let mut tr = KinematicTracker::new(11.0);
        let dt = 0.0033;
        // Hold steady -> 1 LSB bounce -> should stay quiet
        for i in 0..100 {
            let tick = if i % 7 == 0 { 1.0 } else { 0.0 } * (TAU / AS5600_COUNTS);
            let (_, v, _) = tr.update(tick, dt);
            if i > 20 {
                assert!(v.abs() < 0.15, "v={v}");
            }
        }
        // Constant velocity ramp at 4 rad/s
        for i in 0..150 {
            let th = wrap_angle(4.0 * (i as f64) * dt);
            let (_, v, _) = tr.update(th, dt);
            if i > 40 {
                assert!((v - 4.0).abs() < 0.15, "v={v}");
            }
        }
    }

    #[test]
    fn velocity_estimator_finds_down_and_up_and_360_from_synthetic_eccentric_pendulum() {
        // Synthetic pendulum with g0=56, eccentric sensor (+4 deg sin + 2 deg cos(2x))
        let mut est = VelocityEquilibriumEstimator::new(false, 56.0);
        let true_off = 278.0_f64.to_radians();
        let dt = 0.004;
        let (mut th_m, mut w) = (0.04_f64, 0.0_f64); // Start near top and fall through full circle!
        let mut t = 0.0;
        let encode = |th_mech: f64| -> u16 {
            // Invert th_mech = raw - true_off + 0.07*sin(raw) - 0.03*cos(2*raw)
            let mut r = th_mech + true_off;
            for _ in 0..10 {
                let f = r - true_off + 0.07 * r.sin() - 0.03 * (2.0 * r).cos() - th_mech;
                let fp = 1.0 + 0.07 * r.cos() + 0.06 * (2.0 * r).sin();
                r -= f / fp;
            }
            ((wrap_2pi(r) / TAU) * AS5600_COUNTS).round() as u16 % 4096
        };

        // 1. Fall from near top across full swing for 8s
        for _ in 0..2000 {
            let acc = 56.0 * th_m.sin() - 0.3 * w - 1.2 * w.tanh();
            w += acc * dt;
            th_m += w * dt;
            t += dt;
            est.push_unforced(encode(th_m), dt);
        }
        // 2. Lift back near top and fall the other way for 4s
        est.gap();
        th_m = -0.05;
        w = 0.0;
        for _ in 0..1200 {
            let acc = 56.0 * th_m.sin() - 0.3 * w - 1.2 * w.tanh();
            w += acc * dt;
            th_m += w * dt;
            t += dt;
            est.push_unforced(encode(th_m), dt);
        }
        let _ = t;

        let (down_deg, n_down) = est.down_estimate();
        let (up_deg, n_up) = est.up_estimate();
        assert!(n_down >= 3 && down_deg.is_some(), "n_down={n_down}");
        assert!(n_up >= 2 && up_deg.is_some(), "n_up={n_up}");
        assert!(est.fit_360_ready(), "coverage={}", est.coverage_pct());
        let fit = est.fit_360_calibration(true_off).unwrap();
        assert!(
            fit.rms_after_deg_s2 < fit.rms_before_deg_s2 * 0.5,
            "{fit:?}"
        );
        // True raw for th_m=0 and th_m=PI:
        let expected_up = signed_rad_to_raw_deg((encode(0.0) as f64) * TAU / 4096.0, false);
        let expected_down = signed_rad_to_raw_deg((encode(PI) as f64) * TAU / 4096.0, false);
        for (raw, expected) in [
            (up_deg.unwrap(), expected_up),
            (down_deg.unwrap(), expected_down),
        ] {
            assert!(
                wrap_angle((raw - expected).to_radians()).abs().to_degrees() < 1.,
                "{raw} expected {expected}"
            );
        }
        assert!(
            wrap_angle((fit.raw_up_deg - expected_up).to_radians())
                .abs()
                .to_degrees()
                < 0.8,
            "up={} expected={}",
            fit.raw_up_deg,
            expected_up
        );
        assert!(
            wrap_angle((fit.raw_down_deg - expected_down).to_radians())
                .abs()
                .to_degrees()
                < 0.8,
            "down={} expected={}",
            fit.raw_down_deg,
            expected_down
        );
    }

    #[test]
    fn pico_drop_pairs_agree_after_reset_inversion_and_wrap() {
        // Two independent pairs, second pair in reverse order. The resting
        // readings differ by >5 degrees. The by-eye vertical hold was ~284.55.
        let mut est = VelocityEquilibriumEstimator::default();
        for (start, end, split, invert, shift) in [
            (14., 37., 27., false, 0u16),
            (67., 95., 84., true, 0),
            (14., 37., 27., true, 865), // upright close to the encoder seam
            (67., 95., 84., false, 3022), // down close to the seam
        ] {
            est.reset(invert);
            let mut last = None;
            for line in include_str!("../../measurements/pico-drops.csv")
                .lines()
                .skip(1)
            {
                let (time, count) = line.split_once(',').unwrap();
                let t = time.parse::<f64>().unwrap();
                if !(start..end).contains(&t) {
                    continue;
                }
                let raw = (count.parse::<u16>().unwrap() + shift) % 4096;
                if let Some(prev) = last {
                    est.push_unforced(raw, t - prev);
                }
                last = Some(t);
                if t < split {
                    assert_eq!(est.up_estimate().0, None, "one direction is insufficient");
                }
            }
            let down = est.down_estimate().0.unwrap();
            let (up, count) = est.up_estimate();
            let up = up.unwrap();
            assert_eq!(count, 2);
            let rotation = shift as f64 * 360. / AS5600_COUNTS;
            for (raw, expected) in [(down, 94.4), (up, 284.)] {
                assert!(
                    wrap_angle((raw - rotation - expected).to_radians())
                        .abs()
                        .to_degrees()
                        < 0.4,
                    "{raw} {rotation}"
                );
            }
            let mut cal = SensorCalibration {
                invert_sensor: invert,
                ..Default::default()
            };
            cal.set_from_two_points(up, down);
            for (raw, target) in [(up, 0.), (down, PI)] {
                let count = (raw * AS5600_COUNTS / 360.).round() as u16 % 4096;
                assert!(wrap_angle(cal.map_raw(count).0 - target).abs().to_degrees() < 0.05);
            }
        }
    }

    #[test]
    fn idle_noise_and_disconnected_arcs_do_not_calibrate() {
        let mut est = VelocityEquilibriumEstimator::default();
        for i in 0..3000 {
            est.push_unforced([4095, 0, 1, 0][i % 4], 0.003);
        }
        for _ in 0..8 {
            for i in 0..150 {
                let x = 1000. + 300. * (PI * i as f64 / 150.).cos();
                est.push_unforced(x.round() as u16, 0.003);
            }
            est.gap();
        }
        assert_eq!(est.down_estimate(), (None, 0));
        assert_eq!(est.up_estimate(), (None, 0));
        assert!(est.coverage_pct() > 0.);
        assert_ne!(est.coverage_mask(), 0);
        for _ in 0..15000 {
            est.push_unforced(700, 0.003);
        }
        assert_eq!(est.coverage_pct(), 0.);
        assert_eq!(est.coverage_mask(), 0);
        assert_eq!(est.up_side_counts(), (0, 0));
    }

    #[test]
    fn replay_pico_capture_when_env_set() {
        let Ok(path) = std::env::var("PICO_CAPTURE_CSV") else {
            return;
        };
        let raw_csv = std::fs::read_to_string(&path).unwrap();
        let mut est = VelocityEquilibriumEstimator::new(false, 56.0);
        let mut prev_t: Option<f64> = None;
        for line in raw_csv.lines().skip(1) {
            let mut cols = line.split(',');
            let Some(t_str) = cols.next() else { continue };
            let Some(raw_str) = cols.next() else { continue };
            let t: f64 = t_str.parse().unwrap();
            let raw: u16 = raw_str.parse().unwrap();
            if let Some(pt) = prev_t {
                est.push_unforced(raw, t - pt);
            }
            prev_t = Some(t);
        }
        let (down, nd) = est.down_estimate();
        let (up, nu) = est.up_estimate();
        eprintln!(
            "REAL PICO: down={down:?} (n={nd}), up={up:?} (n={nu}), cov={:.1}%, ready={}",
            est.coverage_pct(),
            est.fit_360_ready()
        );
        assert!(nd >= 5 && down.is_some());
        assert!(nu >= 2 && up.is_some());
        if est.fit_360_ready() {
            let fit = est.fit_360_calibration(0.0).unwrap();
            eprintln!(
                "REAL 360 FIT: rms {:.1}->{:.1} deg/s^2, g0={:.2}, peak_corr={:.2} deg, up={:.2}, down={:.2}",
                fit.rms_before_deg_s2,
                fit.rms_after_deg_s2,
                fit.gravity_rad_s2,
                fit.peak_correction_deg,
                fit.raw_up_deg,
                fit.raw_down_deg
            );
            assert!(fit.rms_after_deg_s2 < fit.rms_before_deg_s2 * 0.85);
        }
    }
}
