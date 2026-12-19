use std::f64::consts::PI;

use nalgebra::SMatrix;

use crate::models::{ControlMode, SimulationParameters, Solver, TelemetrySample};
use crate::plant::{effective_plant, EffectivePlant};

const DEAD_ZONE: f64 = 1e-8;
type StepMap = [[f64; 5]; 5];

#[inline]
pub fn wrap_angle(angle: f64) -> f64 {
    if (-PI..PI).contains(&angle) {
        angle
    } else {
        ((angle + PI).rem_euclid(2.0 * PI)) - PI
    }
}

/// Coupled electro-mechanical reaction wheel inverted pendulum.
/// State vector: [theta, theta_dot, phi, phi_dot, i_a]
pub struct Simulation {
    params: SimulationParameters,
    eff: EffectivePlant,
    state: [f64; 5],
    time: f64,
    last_voltage: f64,
    last_external_torque: Option<f64>,
    fast_map: Option<StepMap>,
}

impl Simulation {
    pub fn new(params: SimulationParameters) -> Result<Self, String> {
        params.validate()?;
        let eff = effective_plant(&params);
        let fast_map = Self::prepare_solver(&params, &eff)?;
        let mut sim = Self {
            params,
            eff,
            state: [0.0; 5],
            time: 0.0,
            last_voltage: 0.0,
            last_external_torque: None,
            fast_map,
        };
        sim.reset();
        Ok(sim)
    }

    fn prepare_solver(
        p: &SimulationParameters,
        q: &EffectivePlant,
    ) -> Result<Option<StepMap>, String> {
        if q.i_p <= 0.0 {
            return Err(format!(
                "Pendulum inertia must be positive, got {:.6e}",
                q.i_p
            ));
        }
        if q.i_w <= 0.0 {
            return Err(format!("Wheel inertia must be positive, got {:.6e}", q.i_w));
        }
        if q.l <= 0.0 {
            return Err(format!(
                "Motor inductance must be positive, got {:.6e}",
                q.l
            ));
        }
        if q.r <= 0.0 {
            return Err(format!(
                "Motor resistance must be positive, got {:.6e}",
                q.r
            ));
        }
        let det = q.m11 * q.m22 - q.m12 * q.m12;
        if !det.is_finite() || det <= 0.0 {
            return Err(format!(
                "Inertia matrix determinant must be positive, got {det:.6e}"
            ));
        }
        if p.solver == Solver::Rk5 {
            return Ok(None);
        }

        // Only gravity depends on position. Hold total applied torque and
        // voltage constant for a step, then the coupled motor, friction and
        // inertia equations are linear. Exponentiate once per configuration.
        // Columns 5 and 6 are constant inputs with zero time derivatives.
        let mut generator = SMatrix::<f64, 7, 7>::zeros();
        let columns = [1, 3, 4, 5, 6];
        for j in columns {
            let mut basis = [0.0; 7];
            basis[j] = 1.0;
            let rate = dynamics(q, basis[1], basis[3], basis[4], basis[5], basis[6]);
            for i in 0..5 {
                generator[(i, j)] = rate[i] * p.time_step;
            }
        }
        if !generator.iter().all(|v| v.is_finite()) {
            return Err("Invalid motor or inertia coefficients for this time step".into());
        }
        let transition = generator.exp();
        // Omit the identity columns for theta and phi. Rows 0 and 2 give
        // angular increments, the other three rows give absolute values.
        let map: StepMap = std::array::from_fn(|i| columns.map(|j| transition[(i, j)]));
        if !map.iter().flatten().all(|v| v.is_finite()) {
            return Err("Invalid motor or inertia coefficients for this time step".into());
        }
        Ok(Some(map))
    }

    pub fn reset(&mut self) {
        let p = &self.params;
        self.state = [
            p.initial_theta,
            p.initial_theta_dot,
            p.initial_phi,
            p.initial_phi_dot,
            p.initial_current,
        ];
        self.time = 0.0;
        self.last_voltage = 0.0;
        self.last_external_torque = None;
    }

    pub fn update_params(&mut self, params: SimulationParameters) -> Result<(), String> {
        params.validate()?;
        let eff = effective_plant(&params);
        self.fast_map = Self::prepare_solver(&params, &eff)?;
        self.params = params;
        self.eff = eff;
        Ok(())
    }

    pub fn set_interaction_state(
        &mut self,
        theta: Option<f64>,
        theta_dot: Option<f64>,
    ) -> Result<(), String> {
        if let Some(th) = theta {
            if !th.is_finite() {
                return Err(format!("theta must be finite, got {th}"));
            }
            self.state[0] = wrap_angle(th);
        }
        if let Some(td) = theta_dot {
            if !td.is_finite() {
                return Err(format!("theta_dot must be finite, got {td}"));
            }
            self.state[1] = td;
        }
        self.state[3] = 0.0;
        self.state[4] = 0.0;
        self.last_voltage = 0.0;
        self.last_external_torque = None;
        Ok(())
    }

    #[inline]
    pub fn state(&self) -> &[f64; 5] {
        &self.state
    }

    #[inline]
    pub fn time(&self) -> f64 {
        self.time
    }

    #[inline]
    pub fn time_step(&self) -> f64 {
        self.params.time_step
    }

    #[inline]
    #[allow(dead_code)]
    pub fn cached_energy(&self) -> f64 {
        let (ke, pe) = self.compute_energy_components();
        ke + pe
    }

    #[inline]
    pub fn state_is_finite(&self) -> bool {
        self.state.iter().all(|v| v.is_finite())
    }

    #[inline]
    pub fn params(&self) -> &SimulationParameters {
        &self.params
    }

    pub fn compute_energy_components(&self) -> (f64, f64) {
        let theta = self.state[0];
        let theta_dot = self.state[1];
        let phi_dot = self.state[3];
        let q = &self.eff;
        let ke = 0.5
            * (q.m11 * theta_dot * theta_dot
                + 2.0 * q.m12 * theta_dot * phi_dot
                + q.m22 * phi_dot * phi_dot);
        let pe = q.gravity_coeff * (theta.cos() - 1.0);
        (ke, pe)
    }

    pub fn get_telemetry(&self, mode: ControlMode) -> TelemetrySample {
        let (ke, pe) = self.compute_energy_components();
        let q = &self.eff;
        let phi_dot = self.state[3];
        let i_a = self.state[4];
        let back_emf = q.ke * q.n * phi_dot;
        let motor_torque = q.kt * i_a;
        let wheel_torque = q.n * q.kt * i_a;
        let angular_momentum = q.m11 * self.state[1] + q.m12 * phi_dot;

        // Evaluate derived quantities only for samples that leave the solver.
        let (theta_ddot, phi_ddot) = match self.last_external_torque {
            Some(torque) => {
                let d = self.derivative(&self.state, self.last_voltage, torque);
                (d[1], d[3])
            }
            None => (0.0, 0.0),
        };

        TelemetrySample {
            time: self.time,
            theta: self.state[0],
            theta_dot: self.state[1],
            theta_ddot,
            phi: self.state[2],
            phi_dot,
            phi_ddot,
            voltage: self.last_voltage,
            current: i_a,
            back_emf,
            motor_torque,
            wheel_torque,
            energy: ke + pe,
            kinetic_energy: ke,
            potential_energy: pe,
            angular_momentum,
            mode,
            theta_hat: None,
            theta_dot_hat: None,
            phi_dot_hat: None,
            ghost_theta: None,
            ghost_theta_dot: None,
            ghost_voltage: None,
        }
    }

    #[inline]
    fn derivative(&self, s: &[f64; 5], voltage: f64, external_torque: f64) -> [f64; 5] {
        let torque = external_torque + self.eff.gravity_coeff * s[0].sin();
        dynamics(&self.eff, s[1], s[3], s[4], torque, voltage)
    }

    /// Keep the controller, disturbances and observer on the requested clock.
    /// The fast path samples nonlinear gravity at the predicted midpoint.
    pub fn step(&mut self, voltage: f64, external_torque: f64) {
        let dt = self.time_step();
        let v = voltage.clamp(-self.params.max_voltage, self.params.max_voltage);
        self.last_voltage = if v.abs() >= DEAD_ZONE { v } else { 0.0 };
        self.last_external_torque = Some(external_torque);

        if let Some(map) = &self.fast_map {
            let [theta, rate, phi, speed, current] = self.state;
            let mid_angle = theta + 0.5 * dt * rate;
            let torque = external_torque + self.eff.gravity_coeff * mid_angle.sin();
            let apply = |row: &[f64; 5]| {
                row[0] * rate + row[1] * speed + row[2] * current + row[3] * torque + row[4] * v
            };
            self.state = [
                theta + apply(&map[0]),
                apply(&map[1]),
                phi + apply(&map[2]),
                apply(&map[3]),
                apply(&map[4]),
            ];
        } else {
            // Resolve the fast electrical transient without resampling feedback.
            // Validation bounds the requested step to at most ten L/R constants.
            let tau = self.eff.l / self.eff.r;
            let n = (dt / tau).ceil().clamp(1.0, 10.0) as usize;
            for _ in 0..n {
                self.rk5_step(dt / n as f64, v, external_torque);
            }
        }
        self.state[0] = wrap_angle(self.state[0]);
        self.state[2] = wrap_angle(self.state[2]);
        self.time += dt;
    }

    /// Butcher's six-stage fifth-order Runge–Kutta method.
    fn rk5_step(&mut self, dt: f64, v: f64, torque: f64) {
        let s = self.state;
        let f = |x: [f64; 5]| self.derivative(&x, v, torque);
        let k1 = f(s);
        let k2 = f(std::array::from_fn(|i| s[i] + dt * k1[i] / 4.0));
        let k3 = f(std::array::from_fn(|i| s[i] + dt * (k1[i] + k2[i]) / 8.0));
        let k4 = f(std::array::from_fn(|i| s[i] + dt * (k3[i] - 0.5 * k2[i])));
        let k5 = f(std::array::from_fn(|i| {
            s[i] + dt * (3.0 * k1[i] + 9.0 * k4[i]) / 16.0
        }));
        let k6 = f(std::array::from_fn(|i| {
            s[i] + dt / 7.0
                * (-3.0 * k1[i] + 2.0 * k2[i] + 12.0 * k3[i] - 12.0 * k4[i] + 8.0 * k5[i])
        }));
        for i in 0..5 {
            self.state[i] += dt / 90.0
                * (7.0 * k1[i] + 32.0 * k3[i] + 12.0 * k4[i] + 32.0 * k5[i] + 7.0 * k6[i]);
        }
    }
}

#[inline]
fn dynamics(
    q: &EffectivePlant,
    theta_dot: f64,
    phi_dot: f64,
    current: f64,
    torque: f64,
    voltage: f64,
) -> [f64; 5] {
    let wheel_torque = q.n * q.kt * current;
    let f1 = torque - wheel_torque - q.b * theta_dot;
    let f2 = wheel_torque - q.b_w_eff * phi_dot;
    let det = q.m11 * q.m22 - q.m12 * q.m12;
    let theta_ddot = (q.m22 * f1 - q.m12 * f2) / det;
    let phi_ddot = (q.m11 * f2 - q.m12 * f1) / det;
    let di_dt = (voltage - q.r * current - q.ke * q.n * phi_dot) / q.l;
    [theta_dot, theta_ddot, phi_dot, phi_ddot, di_dt]
}
