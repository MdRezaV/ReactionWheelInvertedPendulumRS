# Mathematics of the reaction-wheel inverted pendulum

A reaction wheel changes the arm’s motion by accelerating a rotor mounted on the arm. To balance upright, the controller must correct tilt before gravity increases it, while leaving enough wheel speed and voltage for the next correction. This guide follows that physics through the control laws, sensor estimates and recorded experiments.

Start with [the equations of motion](02-dynamics.md) for a derivation, or follow [the first millisecond of a balance experiment](15-experiments.md#first-millisecond-of-lqr-control) for a numerical example. Equations use LaTeX math in Markdown. Unless marked otherwise, angles are in radians, rates in rad/s, time in seconds and physical parameters in SI units.

## Find a topic

| Chapter | What it explains |
|---|---|
| [01 · Geometry and inertia](01-geometry.md) | Bore spacing, center of mass, solid and ideal inertias, parallel-axis shift, mass scaling |
| [02 · Equations of motion](02-dynamics.md) | Gear reflection, back EMF, coupled acceleration, energy, angular momentum and torque signs |
| [03 · Sampled simulation](03-simulation.md) | Angle wrapping, disturbances, impulses, midpoint gravity, matrix exponential, fifth-order integration and release speed |
| [04 · Upright balance](04-balance.md) | PID, deadband, sliding mode, linearization, LQR, LQI, Bryson weights, anti-windup and the Riccati equation |
| [05 · Predictive control](05-predictive-control.md) | Voltage-constrained prediction, matrix discretization, terminal cost and accelerated projected gradients |
| [06 · Swing-up and capture](06-swing-up.md) | Energy pumping, partial feedback linearization, turning-point pulses, braking, wheel limits and handover |
| [07 · State observers](07-observers.md) | Quantization, measurement noise, fixed gains, the extended Kalman filter and covariance updates |
| [08 · Stability and performance](08-analysis.md) | Poles, Bode response, margins, recovery maps, settling criteria, overshoot and power |
| [09 · Automatic tuning](09-tuning.md) | Trial design, objective functions, penalties, search factors and stopping criteria |
| [10 · Encoder references](10-encoder.md) | Raw counts, harmonic corrections, inverse maps, velocity tracking, damped swings and opposed falls |
| [11 · Full-turn calibration](11-full-turn-calibration.md) | Sector weighting, integral residuals, impact rejection and nonlinear least squares |
| [12 · Hardware feedback](12-hardware.md) | What is measured, voltage compensation, duty, motor losses, wheel estimates, polarity and drift |
| [13 · System identification](13-identification.md) | Fitting curvature without twice differentiating counts, separating gravity from drive and validating both scales |
| [14 · Upright zero tracking](14-upright-zero.md) | Encoder jumps, matched filters, lag compensation, friction, fall evidence and bounded bias learning |
| [15 · Worked experiments](15-experiments.md) | Reference parameters, controller comparisons, recovery grids, solver accuracy and recorded sensor replays |
| [16 · Spatial mathematics](16-spatial-math.md) | Rigid transformations, perspective, inverse projection, visibility, apparent layers and plot scales |

## Core notation

The upright position is $\theta=0$. Positive $\theta$ leans right in a front view. Hanging is $\theta=\pm\pi$. The arm and the wheel each have an angle, but the motor responds to their **relative** motion.

| Symbol | Meaning | Unit |
|---|---|---|
| $\theta,\omega$ | Arm angle and angular rate | rad, rad/s |
| $\phi,\nu$ | Wheel angle and rate relative to the arm | rad, rad/s |
| $\theta+\phi,\omega+\nu$ | Wheel angle and rate relative to the fixed frame | rad, rad/s |
| $i,u,V$ | Armature current, applied voltage and voltage magnitude limit | A, V, V |
| $J,W$ | Arm plus wheel orbital inertia, and effective wheel spin inertia | kg·m² |
| $G$ | Peak gravitational torque $(m_pc+m_w\ell)g$ | N·m |
| $b,B_w$ | Pivot and effective wheel viscous coefficients | N·m·s/rad |
| $k,e$ | Geared torque constant $nK_t$ and back-EMF constant $nK_e$ | N·m/A, V·s/rad |
| $R,L$ | Electrical resistance and inductance | Ω, H |
| $\tau,\tau_d$ | Geared motor torque $ki$ and external pivot torque | N·m |
| $h$ | Sample interval | s |
| $\Omega$ | Wheel speed threshold | rad/s |

The full state is $(\theta,\omega,\phi,\nu,i)^\top$. A wheel angle shift changes no acceleration, so the four-state balance and observer models use $(\theta,\omega,\nu,i)^\top$. Integral balance adds accumulated tilt as its fifth state. A hat denotes an estimate. A superscript $+$ denotes an updated value.

## The equations at a glance

For the project’s torque convention, the nonlinear plant is

$$
\begin{aligned}
\dot\theta &=\omega,& \dot\phi&=\nu,\\
J\dot\omega &= G\sin\theta+\tau_d-b\omega+B_w\nu-2ki,\\
W(\dot\omega+\dot\nu)&=ki-B_w\nu,\\
L\dot i&=u-Ri-e\nu .
\end{aligned}
$$

The [mechanical derivation](02-dynamics.md#mechanical-equations) explains why $-2ki$ appears here and how it affects a power balance. The motor term deserves particular attention when comparing the simulated model with a physical assembly.

Use $[x]_+=\max(x,0)$, $C(x)=\min(1,[x]_+)$ and $\operatorname{sat}_a(x)=\min(a,\max(-a,x))$. The shortest signed angle is $w(x)=((x+\pi)\bmod 2\pi)-\pi$. Degree conversion multiplies radians by $180/\pi$. Wheel rpm equals $30\nu/\pi$.

## Four distinctions that affect the results

- **Printed and ideal geometry.** The printed pivot spacing is 130.186 mm. The ideal benchtop uses 300 mm. The [measured solid properties](01-geometry.md) determine inertia per unit mass. The reference masses remain assumptions.
- **Arm energy and total energy.** [Swing-up](06-swing-up.md#energy-available-to-the-arm) uses the arm energy deficit. The [mechanical energy reading](02-dynamics.md#energy-and-momentum-checks) also includes wheel spin.
- **Linear stability and recovery.** Negative real parts describe small unsaturated perturbations. The [nonlinear grid example](15-experiments.md#same-recovery-grid-with-different-geometry) shows which tested initial conditions recover with voltage limits.
- **Calibration and bias.** The [encoder map](10-encoder.md) relates raw counts to mechanical angle over a turn. The [local zero estimate](14-upright-zero.md) can correct a changing bias near the top. A drop in acceleration residual alone does not establish absolute vertical.
