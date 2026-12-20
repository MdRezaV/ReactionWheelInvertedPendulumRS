# Balancing near upright

The balance laws all aim for $\theta=0$. Each chooses motor voltage from a different combination of angle, rates, current and accumulated error. Positive current reduces arm acceleration in the [plant equations](02-dynamics.md), so a positive tilt can call for a positive voltage.

## Common limits and open-loop cases

Use $\operatorname{sat}_a(v)=\min(a,\max(-a,v))$. In ordinary simulation the wheel-speed guard returns zero controller voltage whenever $\lvert\nu\rvert>\Omega$, before any mode-specific law. The reference $\Omega=34.56$ rad/s is about 330 rpm. The guard sees the feedback value, which may be an estimate. It does not constrain wheel momentum directly.

With feedback off, $u_c=0$. Manual operation uses $u_c=\operatorname{sat}_V(u_{\rm manual})$. In either case back EMF and external disturbances can still change the state. [Hardware control](12-hardware.md) uses additional conditions and estimated motor quantities.

## Proportional, integral and derivative feedback

For the proportional–integral–derivative (PID) law, let $z$ accumulate angle in rad·s. Test saturation with the old integral.

$$
v_0=K_p\theta+K_d\omega+K_i z,\qquad
z^+=\begin{cases}
z+h\theta & \lvert v_0\rvert<V\ \text{or}\ v_0\theta<0,\\
z & \text{otherwise}.
\end{cases}
$$

$$
u_c=\operatorname{sat}_V(K_p\theta+K_d\omega+K_i z^+).
$$

This conditional integration prevents windup. A positive saturated output blocks further positive integration but still lets negative tilt unwind the accumulated term. The reference gains $(K_p,K_i,K_d)=(15,0.2,2.5)$ are nonnegative. At $\theta=0.05$, $\omega=z=0$ and $h=0.001$, the first voltage is $0.75001$ V.

## Continuous deadband

A deadband of half-width $a$ removes the inner portion of the angle response while preserving its continuity.

$$
D_a(x)=\operatorname{sgn}(x)[\lvert x\rvert-a]_+,\qquad
u_c=\operatorname{sat}_V(K_aD_a(\theta)+K_\omega\omega+K_\nu\nu).
$$

The reference values are $a=0.1^\circ$ converted to radians and $(K_a,K_\omega,K_\nu)=(180,28,0.5)$. At $0.05^\circ$ with $\omega=0.1$ rad/s and $\nu=2$ rad/s, the command is still $3.8$ V. Only the tilt term vanishes. The [hardware zero estimator](14-upright-zero.md) has a separate learning deadband.

## Sliding-mode feedback

The sliding variable combines arm angle, arm rate and relative wheel rate.

$$
s_c=c_1\theta+c_2\omega+c_3\nu,\qquad
u_c=\operatorname{sat}_V\left[-k_s\operatorname{sat}_1(s_c/\epsilon)-\eta s_c\right].
$$

Inside $\lvert s_c\rvert\le\epsilon$ the switching term becomes linear with slope $-k_s/\epsilon$. Outside, its magnitude stays at $k_s$. This boundary layer softens the discontinuity that can cause chattering. Reference values are $(c_1,c_2,c_3)=(10,5,1)$, $k_s=2$, $\eta=0.5$, $\epsilon=0.05$. The minus signs are part of this law. For the same 0.05 rad release it requests $-2.25$ V. The formula alone gives no guarantee of reaching the sliding surface under voltage saturation.

## Linearization for state feedback

The wheel angle drops out because no acceleration depends on it. Use the four-state column $x=(\theta,\omega,\nu,i)^\top$ in this exact order. Around upright with zero external torque, replace $\sin\theta$ by $\theta$. Then $\dot x=Ax+Bu$ where

$$
A=\begin{bmatrix}
0&1&0&0\\
G/J&-b/J&B_w/J&-2k/J\\
-G/J&b/J&-B_w(1/W+1/J)&k(1/W+2/J)\\
0&0&-e/L&-R/L
\end{bmatrix},
\qquad B=\begin{bmatrix}0\\0\\0\\1/L\end{bmatrix}.
$$

External torque would add $(0,1/J,-1/J,0)^\top\tau_d$. For a local Jacobian at arbitrary tilt, replace only the two occurrences of $G$ in the first column by $G\cos\theta$.

## Linear quadratic regulator

The continuous linear quadratic regulator (LQR) minimizes a weighted quadratic cost for the unsaturated linear model.

$$
\mathcal J=\int_0^\infty (x^\top Qx+r u^2)\,dt,\quad
Q=\operatorname{diag}(q_\theta,q_\omega,q_\nu,q_i),\quad Q\succeq0,\quad r>0.
$$

Here $r$ penalizes voltage. The electrical resistance remains $R$. For value function $x^\top P x$, minimizing the terms in $u$ gives $2ru+2B^\top Px=0$. Substitution gives the continuous algebraic Riccati equation (CARE) and the feedback row $K$.

$$
A^\top P+PA-PBr^{-1}B^\top P+Q=0,\qquad
K=r^{-1}B^\top P,\qquad u_c=\operatorname{sat}_V(-Kx).
$$

A stabilizing solution has all eigenvalues of $A-BK$ strictly in the left half-plane. That test applies to the continuous unsaturated linearization. A failed LQR gain calculation falls back to PID for ordinary control.

### Bryson weights from tolerances

A useful starting point gives equal normalized cost to each state at its chosen tolerance. Let

$$
i_*=\frac{V}{R},\qquad \rho=\frac{k i_*}{G},\qquad
\theta_*=\arcsin\!\left(\operatorname{clip}_{[\sin(0.02),\sin(0.15)]}(\rho)\right).
$$

The torque ratio uses a single wheel torque as a scale. The floor keeps the angle weight finite for a weak motor. The ceiling keeps the design local.

$$
\omega_*=\theta_*\sqrt{G/J},\qquad
\nu_*=0.15V/e,\qquad q_j=\left(\frac{V}{x_{*,j}}\right)^2,\quad r=1.
$$

Dividing every raw weight by $1/V^2$ leaves the optimum unchanged. This follows because multiplying the entire cost by a positive constant preserves the minimizing input.

| Weight set | $q_\theta$ | $q_\omega$ | $q_\nu$ | $q_i$ | $r$ |
|---|---:|---:|---:|---:|---:|
| Stored reference weights | 6400 | 152.22562 | 0.341056 | 1.44 | 1 |
| Bryson, benchtop | 6400 | 152.22562 | 5.351511 | 1.44 | 1 |
| Bryson, printed | 6400 | 107.49073 | 5.351511 | 1.44 | 1 |

For the benchtop with the stored weights, $K\simeq(-309.0482,-48.1741,-0.82875,0.56132)$. At rest with tilt 0.05 rad, $-Kx=15.4524$ V. The command clips to 12 V. A fresh Bryson design on that same plant gives $K\simeq(-989.7035,-154.4324,-2.02359,0.77716)$. The different wheel weight explains the large change.

## Linear quadratic integral control

Linear quadratic integral (LQI) control augments the four-state model with $\dot z=\theta$. The added state can oppose persistent bias when the available actuation permits it.

$$
A_a=\begin{bmatrix}A&0_{4\times1}\\e_1^\top&0\end{bmatrix},\qquad
B_a=\begin{bmatrix}B\\0\end{bmatrix},\qquad
Q_a=\operatorname{diag}(q_\theta,q_\omega,q_\nu,q_i,q_z).
$$

Here $e_1^\top=(1,0,0,0)$. The reference $q_z=500$. The Riccati design floors each state weight and the input cost at $10^{-9}$, then forms the gain with the requested $r$. Write the gain as $(K_x,K_z)$. The sign of the integral contribution changes the anti-windup test.

$$
\begin{aligned}
v_0&=-K_xx-K_z z,\\
z^+&=\begin{cases}
z+h\theta & \lvert v_0\rvert<V\ \text{or}\ v_0K_z\theta>0,\\
z & \text{otherwise},
\end{cases}\\
u_c&=\operatorname{sat}_V(-K_x x-K_z z^+).
\end{aligned}
$$

A failed LQI gain calculation also falls back to PID. Wheel-speed and voltage limits still apply.

## Extracting the stabilizing Riccati solution

For a possibly matrix-valued input cost $R_u$, set $D_u=BR_u^{-1}B^\top$. The stable invariant subspace of the Hamiltonian has columns spanning the graph of $P$.

$$
\mathcal H=\begin{bmatrix}A&-D_u\\-Q&-A^\top\end{bmatrix},
\qquad
\mathcal H\begin{bmatrix}I\\P\end{bmatrix}
=\begin{bmatrix}I\\P\end{bmatrix}(A-D_uP).
$$

The lower block of this identity is precisely the CARE. The matrix sign separates stable and unstable eigenvalues. Starting with $Z_0=\mathcal H$, balance each iterate and its inverse by their Frobenius norms.

$$
\gamma_j=\sqrt{\frac{\lVert Z_j^{-1}\rVert_F}{\lVert Z_j\rVert_F}},\qquad
Z_{j+1}=\tfrac12(\gamma_jZ_j+\gamma_j^{-1}Z_j^{-1}).
$$

Convergence requires $\lVert Z_{j+1}-Z_j\rVert_F/\max(\lVert Z_{j+1}\rVert_F,10^{-12})<10^{-12}$. The four-state control solve allows 100 iterations. The general solve for LQI and the [observer](07-observers.md) allows 120.

Partition the limit $S$ into four equal blocks. On the stable subspace $S$ acts as $-I$. Both block rows therefore constrain the same unknown.

$$
\begin{bmatrix}S_{12}\\S_{22}+I\end{bmatrix}P_0
\simeq-\begin{bmatrix}S_{11}+I\\S_{21}\end{bmatrix},\qquad
P=\tfrac12(P_0+P_0^\top).
$$

A singular-value least-squares solve uses threshold $10^{-12}$. Symmetrizing removes numerical skew. Reject singular inversions, nonconvergence, nonfinite results or excessive relative residual

$$
\frac{\lVert A^\top P+PA-PD_uP+Q\rVert_F}{1+\lVert Q\rVert_F}.
$$

The residual limit is $10^{-4}$ for four-state control and $10^{-3}$ for the general solve. Four-state LQR also checks the closed-loop poles explicitly.

[Guide](README.md) · [Previous](03-simulation.md) · [Next](05-predictive-control.md)
