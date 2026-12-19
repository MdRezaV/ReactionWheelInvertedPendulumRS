use crate::models::SimulationParameters;

/// Resolved physical quantities with all nullable fallbacks applied.
#[derive(Debug, Clone, Copy)]
#[allow(dead_code)]
pub struct EffectivePlant {
    pub l_com: f64,
    pub i_p: f64,
    pub i_w: f64,
    pub n: f64,
    pub kt: f64,
    pub ke: f64,
    pub r: f64,
    pub l: f64,
    pub b: f64,
    pub i_w_eff: f64,
    pub b_w_eff: f64,
    pub m11: f64,
    pub m12: f64,
    pub m22: f64,
    pub gravity_coeff: f64,
}

pub fn effective_plant(p: &SimulationParameters) -> EffectivePlant {
    let l_com = p.pendulum_com_length.unwrap_or(p.pendulum_length / 2.0);
    let i_p = p
        .pendulum_inertia
        .unwrap_or((1.0 / 3.0) * p.pendulum_mass * p.pendulum_length.powi(2));
    let i_w = p.wheel_inertia.unwrap_or(
        0.5 * p.wheel_mass * (p.wheel_outer_radius.powi(2) + p.wheel_inner_radius.powi(2)),
    );

    let n = p.gear_ratio;
    let i_w_eff = i_w + p.motor_rotor_inertia * n * n;
    let b_w_eff = p.wheel_damping + p.motor_viscous_friction * n * n;

    let m11 = i_p + p.wheel_mass * p.pendulum_length.powi(2) + i_w_eff;
    let m12 = i_w_eff;
    let m22 = i_w_eff;

    let gravity_coeff = (p.pendulum_mass * l_com + p.wheel_mass * p.pendulum_length) * p.gravity;

    EffectivePlant {
        l_com,
        i_p,
        i_w,
        n,
        kt: p.motor_constant,
        ke: p.motor_constant,
        r: p.motor_resistance,
        l: p.motor_inductance,
        b: p.damping,
        i_w_eff,
        b_w_eff,
        m11,
        m12,
        m22,
        gravity_coeff,
    }
}
