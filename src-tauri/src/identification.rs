//! Infer acceleration from an encoder window without twice differentiating counts.
//! Integrate each model term twice, then project displacement onto t²/2 after
//! removing constant position and velocity. All terms get the same time weighting.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

#[derive(Default)]
pub struct Window {
    rows: VecDeque<(f64, f64, f64, f64)>,
    duration: f64,
}

impl Window {
    pub fn clear(&mut self) {
        self.rows.clear();
        self.duration = 0.;
    }

    pub fn push(&mut self, dt: f64, motion: f64, gravity: f64, drive: f64, span: f64) -> bool {
        self.rows.push_back((dt, motion, gravity, drive));
        self.duration += dt;
        while self.duration - self.rows[0].0 >= span {
            self.duration -= self.rows.pop_front().unwrap().0;
        }
        self.duration >= span && self.rows.len() >= 6
    }

    // The last component is the weighted displacement from the start, used
    // to transport a near-vertical gravity estimate to the current time.
    pub fn project(&self, damping: f64) -> [f64; 4] {
        let mut pos = [0.; 3];
        let mut vel = [0.; 3];
        let mut t = 0.;
        let mut y = 0.;
        let mut drag = 0.;
        let mut sums = [[0.; 3]; 5];
        let mut t3 = 0.;
        let mut t4 = 0.;
        for &(dt, delta, g, drive) in &self.rows {
            for (i, a) in [g, drive, y + 0.5 * delta].into_iter().enumerate() {
                pos[i] += (vel[i] + 0.5 * a * dt) * dt;
                vel[i] += a * dt;
            }
            drag -= damping * dt * (y + 0.5 * delta);
            t += dt;
            y += delta;
            t3 += t * t * t;
            t4 += t * t * t * t;
            for (s, v) in sums.iter_mut().zip([1., y - drag, pos[0], pos[1], pos[2]]) {
                s[0] += v;
                s[1] += v * t;
                s[2] += v * t * t;
            }
        }
        // Include the origin (t = 0) in the regression.
        let [n, t1, t2] = sums[0];
        let n = n + 1.;
        let slope = (t3 - t1 * t2 / n) / (t2 - t1 * t1 / n);
        let intercept = (t2 - slope * t1) / n;
        let norm = 0.5 * (t4 - slope * t3 - intercept * t2);
        let component = |i: usize| {
            let [a, b, c] = sums[i];
            (c - slope * b - intercept * a) / norm
        };
        [component(1), component(2), component(3), y - component(4)]
    }
}

#[derive(Default, Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Fit {
    pub windows: usize,
    pub motor: f64,
    pub gravity: f64,
    pub score: f64,
    pub ready: bool,
}

#[derive(Default)]
pub struct Identification {
    window: Window,
    rows: VecDeque<[f64; 3]>,
    pub fit: Fit,
}

impl Identification {
    pub fn gap(&mut self) {
        self.window.clear();
    }

    // Passive, non-overlapping windows. Motor and gravity columns are nominal
    // angular accelerations; the fitted multipliers are dimensionless.
    pub fn sample(&mut self, dt: f64, delta: f64, gravity: f64, motor: f64, damping: f64) {
        if !(0.0005..=0.020).contains(&dt) || delta.abs() > 18. * dt + 0.006 {
            self.gap();
            return;
        }
        if !self.window.push(dt, delta, gravity, motor, 0.14) {
            return;
        }
        let [observed, g, m, _] = self.window.project(damping);
        self.window.clear();
        if g.abs() + m.abs() < 0.8 {
            return;
        }
        if self.rows.len() == 160 {
            self.rows.pop_front();
        }
        self.rows.push_back([g, m, observed]);
        self.fit = self.solve();
    }

    fn solve(&self) -> Fit {
        let mut fit = Fit {
            windows: self.rows.len(),
            ..Default::default()
        };
        if fit.windows < 24 {
            return fit;
        }
        let (mut gg, mut gm, mut mm, mut gy, mut my) = (0., 0., 0., 0., 0.);
        for (i, &[g, m, y]) in self.rows.iter().enumerate() {
            if i % 4 == 3 {
                continue;
            }
            gg += g * g;
            gm += g * m;
            mm += m * m;
            gy += g * y;
            my += m * y;
        }
        let det = gg * mm - gm * gm;
        if gg < 30. || mm < 15. || det < 0.08 * gg * mm {
            return fit;
        }
        fit.gravity = (mm * gy - gm * my) / det;
        fit.motor = (gg * my - gm * gy) / det;
        let mut error = 0.;
        let mut power = 0.;
        let mut motor_power = 0.;
        for &[g, m, y] in self.rows.iter().skip(3).step_by(4) {
            error += (y - fit.gravity * g - fit.motor * m).powi(2);
            power += y * y;
            motor_power += m * m;
        }
        fit.score = 1. - error / power.max(1e-9);
        fit.ready = (0.5..=1.5).contains(&fit.gravity)
            && (0.4..=2.).contains(&fit.motor)
            && fit.score > 0.8
            && motor_power > 3.
            && error < 0.35 * motor_power;
        fit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovers_motor_and_gravity_from_quantized_motion() {
        // Pendulum about the downward equilibrium with two forcing frequencies.
        let mut id = Identification::default();
        let (mut t, mut x, mut rate, mut last) = (0_f64, 0_f64, 0_f64, 0_f64);
        let tick = std::f64::consts::TAU / 4096.;
        for i in 0..4000 {
            let dt = if i % 3 == 0 { 0.004 } else { 0.003 };
            let motor = 6. * (9. * t).sin() + 4. * (15. * t).cos();
            let gravity = -40. * x.sin();
            let a = 0.87 * gravity + 1.21 * motor - 0.2 * rate;
            x += dt * (rate + 0.5 * dt * a);
            rate += dt * a;
            let encoder = (x / tick).round() * tick;
            id.sample(
                dt,
                encoder - last,
                -40. * ((encoder + last) * 0.5).sin(),
                motor,
                0.2,
            );
            last = encoder;
            t += dt;
        }
        let fit = id.fit;
        assert!(fit.ready, "{fit:?}");
        assert!(
            (fit.motor - 1.21).abs() < 0.04 && (fit.gravity - 0.87).abs() < 0.04,
            "{fit:?}"
        );
    }

    #[test]
    fn rejects_unexcited_or_collinear_data() {
        let mut id = Identification::default();
        for _ in 0..3000 {
            id.sample(0.003, 0., 0., 0., 0.);
        }
        assert_eq!(id.fit.windows, 0);
        for _ in 0..3000 {
            id.sample(0.003, 0., 4., -4., 0.);
        }
        assert!(id.fit.windows >= 24 && !id.fit.ready);
    }
    #[test]
    fn fits_simulated_motor_response() {
        use crate::{models::SimulationParameters, plant::effective_plant, simulation::Simulation};
        let p = SimulationParameters {
            initial_theta: std::f64::consts::PI - 0.35,
            ..Default::default()
        };
        let q = effective_plant(&p);
        let inertia = q.m11 - q.m12;
        let mut sim = Simulation::new(p).unwrap();
        let mut id = Identification::default();
        let dt = 0.003;
        let mut wheel = 0.;
        let tick = std::f64::consts::TAU / 4096.;
        for i in 0..5000 {
            let angle = (sim.state()[0] / tick).round() * tick;
            let t = i as f64 * dt;
            let v = 5. * (t * 12.).sin() + 3. * (t * 19.).cos();
            let torque = q.n * q.kt / q.r * (v - q.ke * q.n * wheel);
            let reaction = (q.b_w_eff * wheel - 2. * torque) / inertia;
            wheel += dt * (torque - q.b_w_eff * wheel) / q.i_w_eff;
            for _ in 0..3 {
                sim.step(v, 0.);
            }
            let delta =
                crate::simulation::wrap_angle((sim.state()[0] / tick).round() * tick - angle);
            id.sample(
                dt,
                delta,
                q.gravity_coeff / inertia * (angle + 0.5 * delta).sin(),
                reaction,
                q.b / inertia,
            );
        }
        assert!(id.fit.ready, "{:?}", id.fit);
        assert!(
            (id.fit.motor - 1.).abs() < 0.15 && (id.fit.gravity - 1.).abs() < 0.1,
            "{:?}",
            id.fit
        );
    }
}
