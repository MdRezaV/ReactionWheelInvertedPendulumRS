# How voltage accelerates the arm and wheel

A positive arm angle leans right from upright. Gravity increases a small positive tilt. Positive motor current accelerates the wheel in the positive direction and produces a negative contribution to arm acceleration.

## Coordinates and parameters

The full state is $s=(\theta,\omega,\phi,\nu,i)^\top$. The wheel angle $\phi$ is relative to the arm. Its inertial angle is $\theta+\phi$, so its absolute angular speed is $\omega+\nu$. The shaft center at distance $\ell$ has position and velocity in rightward and upward coordinates

$$
\mathbf r_w=\ell(\sin\theta,\cos\theta),\qquad
\dot{\mathbf r}_w=\ell\omega(\cos\theta,-\sin\theta).
$$

| Symbol | Meaning | Reference value |
|---|---|---:|
| $\theta,\omega=\dot\theta$ | Arm angle and rate | [Initial angle](01-geometry.md), 0 rad/s |
| $\phi,\nu=\dot\phi$ | Relative wheel angle and rate | 0 rad, 0 rad/s |
| $i$ | Armature current | 0 A initially |
| $g$ | Gravitational acceleration | 9.81 m/s² |
| $b$ | Pivot viscous coefficient | 0.001 N·m·s/rad |
| $b_w,b_m$ | Wheel and motor viscous coefficients | 0.0005, 0.001 N·m·s/rad |
| $J_m$ | Motor rotor inertia | $5\times10^{-5}$ kg·m² |
| $n$ | Motor speed divided by wheel speed | 1 |
| $R,L$ | Armature resistance and inductance | 1.2 Ω, 0.0005 H |
| $K_t,K_e$ | Torque constant and back electromotive force constant | 0.347 N·m/A, 0.347 V·s/rad |
| $V$ | Voltage magnitude limit | 12 V |
| $u,\tau_d$ | Applied voltage and external pivot torque | V, N·m |

All masses, dimensions, inertias, $g,n,R,L,K_t,V$ and the time step are positive. Damping coefficients may be zero. The geometric constraints are $0<c\le\ell$ and $0<r_i<r_o$. Initial tilt lies in $[-\pi,\pi]$.

## Reduce the physical parameters

Four combinations separate the orbital motion from spin. Use the [arm and wheel inertias](01-geometry.md) before reflecting the motor.

$$
\begin{aligned}
J &= I_p+m_w\ell^2, & W &= I_w+n^2J_m,\\
G &= (m_pc+m_w\ell)g, & B_w &= b_w+n^2 b_m.
\end{aligned}
$$

The factor $n^2$ comes from squaring motor speed $n\nu$ in kinetic energy and viscous power. The model lumps reflected rotor inertia into $W$. Write $k=nK_t$ and $e=nK_e$ for the wheel-side torque and back-EMF constants.

| Derived quantity | Benchtop | Printed parts |
|---|---:|---:|
| $J$ (kg·m²) | 0.0525000 | 0.01081216 |
| $W$ (kg·m²) | 0.00071250 | 0.000866248 |
| $G$ (N·m) | 2.20725 | 0.6437561 |
| $B_w$ (N·m·s/rad) | 0.0015 | 0.0015 |
| $\sqrt{G/J}$ (s⁻¹) | 6.48405 | 7.71622 |

## Electrical dynamics

Resistance, inductance and back electromotive force (EMF) share the applied voltage. The motor and geared wheel torques differ by $n$.

$$
L\dot i=u-Ri-e\nu,\qquad
u_{\rm emf}=e\nu,\qquad \tau_m=K_ti,\qquad \tau=ki.
$$

At constant $u,\nu$, the electrical time constant is $\tau_e=L/R$. The exact fixed-speed solution is

$$
i_\infty=\frac{u-e\nu}{R},\qquad
i(t)=i_\infty+(i(0)-i_\infty)\exp(-t/\tau_e).
$$

This explains three useful estimates. At the reference settings $\tau_e=0.41667$ ms, the zero-speed steady current at 12 V is 10 A, and the zero-current speed at 12 V is $V/e=34.5821$ rad/s (330.24 rpm). These are model scales. The current can differ during a transient. At $u=0$ a moving wheel still generates back EMF and can brake electrically.

## Mechanical equations

The kinetic energy $T$ and gravitational potential $U$ use upright as the zero of potential.

$$
T=\tfrac12 J\omega^2+\tfrac12 W(\omega+\nu)^2,\qquad
U=G(\cos\theta-1).
$$

Expanding the square gives the inertia matrix $M$. Its determinant $D$ stays positive for positive $J,W$.

$$
M=\begin{bmatrix}J+W&W\\W&W\end{bmatrix},\quad
D=M_{11}M_{22}-M_{12}^2=JW,\quad
M^{-1}=\frac1D\begin{bmatrix}W&-W\\-W&J+W\end{bmatrix}.
$$

The generalized gravity torque is $-\partial U/\partial\theta=G\sin\theta$. The project uses the following right-hand sides, including the direct reaction term $-\tau$ in the first row.

$$
M\begin{bmatrix}\dot\omega\\\dot\nu\end{bmatrix}=
\begin{bmatrix}f_1\\f_2\end{bmatrix}
=\begin{bmatrix}
G\sin\theta+\tau_d-b\omega-\tau\\
\tau-B_w\nu
\end{bmatrix}.
$$

Subtracting row two from row one eliminates wheel acceleration. Row two then gives the absolute wheel acceleration. The complete differential equations reduce to

$$
\begin{aligned}
\dot\theta&=\omega, &
\dot\phi&=\nu,\\
\dot\omega&=\frac{G\sin\theta+\tau_d-b\omega+B_w\nu-2ki}{J},\\
\dot\nu&=\frac{ki-B_w\nu}{W}-\dot\omega,\\
\dot i&=\frac{u-Ri-e\nu}{L}.
\end{aligned}
$$

**Why the factor of two matters.** The motor contributes $-\tau$ directly to $f_1$ and $+\tau$ to the subtracted $f_2$. With a purely internal motor couple, virtual work would instead be $-\tau\,d\theta+\tau\,d(\theta+\phi)=\tau\,d\phi$. That convention would remove the direct term from $f_1$ and leave a single $-\tau$ in $J\dot\omega$. The equations above describe the project’s convention. The linear model and the hardware reaction estimate use the same factor of two. Treat it as a modeling assumption when comparing with physical measurements.

## Energy and momentum checks

Mechanical energy and generalized angular momentum about the pivot are

$$
\begin{aligned}
E &= \tfrac12[(J+W)\omega^2+2W\omega\nu+W\nu^2]+G(\cos\theta-1),\\
H &= \frac{\partial T}{\partial\omega}=(J+W)\omega+W\nu.
\end{aligned}
$$

At rest, $E=0$ upright and $E=-2G$ hanging. A negative reading is expected. The relative coordinate is cyclic, so the absolute wheel orientation never enters the accelerations.

Multiply the two mechanical rows by $\omega$ and $\nu$ respectively and add $\dot U$. This gives a direct check on signs.

$$
\begin{aligned}
\dot H&=G\sin\theta+\tau_d-b\omega-\tau,\\
\dot E&=\tau_d\omega-b\omega^2-B_w\nu^2+\tau(\nu-\omega),\\
\frac{d}{dt}\left(E+\tfrac12 Li^2\right)
&=ui-Ri^2+\tau_d\omega-b\omega^2-B_w\nu^2-\tau\omega.
\end{aligned}
$$

The last line uses $K_e=K_t$ numerically in SI. The extra $-\tau\omega$ and the $-\tau$ in $\dot H$ follow from the direct reaction term. An energy comparison that only subtracts copper and viscous losses will miss this contribution. The displayed energy excludes magnetic storage $\tfrac12Li^2$.

Acceleration readings after a step evaluate the equations at the new state using the last applied voltage and disturbance torque. At initialization or after manual repositioning the acceleration fields read zero until a step occurs. The instantaneous acceleration predicted by the equations can already be nonzero.

## Two limiting cases

1. **Release from rest.** With $i=\omega=\nu=\tau_d=0$, $\dot\omega=G\sin\theta/J$ and $\dot\nu=-\dot\omega$. The printed reference at 15° starts at $+15.4101$ rad/s². Initially the wheel’s absolute angular acceleration is zero.
2. **Small tilts.** Near upright $\sin\theta\simeq\theta$, so the gravity-only equation is $\ddot\theta=(G/J)\theta$. Near hanging, $\theta=\pi+\delta$ gives $\ddot\delta\simeq-(G/J)\delta$. The same scale $\sqrt{G/J}$ describes exponential departure in one case and oscillation in the other. The full electrical and damping terms shift the [actual poles](08-analysis.md).

[Guide](README.md) · [Previous](01-geometry.md) · [Next](03-simulation.md)
