# Estimating motion from angle and current

The simulation observers estimate $x=(\theta,\omega,\nu,i)^\top$ from two measurements. Changes in angle reveal arm rate. The back-EMF term in the current equation carries information about wheel speed. The [hardware estimator](12-hardware.md) has different measurements and assumptions.

## Synthetic sensor readings

For $b_q$ encoder bits, define the quantizer and measurement matrix

$$
\delta_q=\frac{2\pi}{2^{b_q}},\qquad
\mathcal Q(\theta)=\delta_q\operatorname{round}(\theta/\delta_q),\qquad
H=\begin{bmatrix}1&0&0&0\\0&0&0&1\end{bmatrix}.
$$

For $b_q=0$ or $b_q\ge24$ the quantizer passes the angle unchanged. The reference 12-bit step is $0.00153398$ rad or $0.087890625^\circ$. Independent standard Gaussian draws $Z_1,Z_2$ use the [Box–Muller formula](03-simulation.md).

$$
y=\begin{bmatrix}
w(\mathcal Q(\theta)+\sigma_\theta Z_1)\\
i+0.005 Z_2
\end{bmatrix},\qquad
r(y,x)=\begin{bmatrix}
w(y_1-\theta)\\ y_2-i
\end{bmatrix}.
$$

Angle noise follows quantization. The reference $\sigma_\theta=0.002$ rad. Nonpositive noise scale adds no angle noise. The wheel-angle noise setting does not enter either measurement. Wrapped innovation prevents a small error across the half-turn from becoming a full-turn correction.

Both observers use the nonlinear four-state derivative $f(x,u)$ obtained by dropping $\dot\phi$ from the [mechanical model](02-dynamics.md). They know the clipped voltage, including voltage disturbances. They omit the external torque, so a torque disturbance appears as a model error. A reset seeds the estimate from the current state and sets $P_0=0.05I_4$.

## Fixed-gain observer

The Luenberger observer uses a steady-state Kalman–Bucy gain from the upright linearization. Let $\sigma_*=\max(\sigma_\theta,10^{-4})$. Its design covariances are

$$
Q_o=\operatorname{diag}(0.01,2,5,1),\qquad
R_o=\operatorname{diag}(\sigma_*^2,0.01^2).
$$

The design current standard deviation is twice the actual synthetic current noise. The dual of the [control Riccati equation](04-balance.md) gives

$$
AP+PA^\top-PH^\top R_o^{-1}HP+Q_o=0,\qquad
L_o=PH^\top R_o^{-1}.
$$

The substitution is $A\mapsto A^\top$ and $B\mapsto H^\top$ in the control problem. If the gain cannot be obtained, the fixed alternative is

$$
L_o=\begin{bmatrix}
25&0\\150&0\\-20&0\\0&30
\end{bmatrix}.
$$

For each new measurement, hold $y,u$ fixed over four equal corrections of length $\delta=h/4$. Each uses

$$
\hat x^+=\hat x+\delta\big[f(\hat x,u)+L_o r(y,\hat x)\big].
$$

Wrap the angle after each correction. The gain stays fixed for a given design while the predicted gravity remains nonlinear. The four substeps reduce the interval seen by the fast electrical dynamics.

## Extended Kalman filter

The extended Kalman filter (EKF) updates its gain from the evolving uncertainty. It uses four midpoint predictions followed by one measurement correction.

### State and covariance prediction

Start with $x_0=\hat x$, $F_0=I$. For $j=0,\ldots,3$ use

$$
\begin{aligned}
m_j&=x_j+\tfrac{\delta}{2}f(x_j,u),\\
x_{j+1}&=x_j+\delta f(m_j,u),\\
F_{j+1}&=(I+\delta A(\theta_{j+1}))F_j.
\end{aligned}
$$

Wrap $\theta_{j+1}$ after every substep. The local Jacobian $A(\theta)$ is the [upright matrix](04-balance.md) with $G$ replaced by $G\cos\theta$ in its first column. The state prediction uses second-order midpoint integration. The covariance transition uses a product of first-order factors evaluated at the substep ends.

$$
\hat x^-=x_4,\quad
Q_d=h\,\operatorname{diag}(10^{-7},10^{-3},5\times10^{-3},10^{-4}),\qquad
P^-=F_4PF_4^\top+Q_d.
$$

### Innovation and Joseph covariance update

The diagonal floors below keep measurement uncertainty positive even when angle noise is disabled.

$$
\begin{aligned}
R_d&=\operatorname{diag}(\sigma_*^2+10^{-7},0.005^2+10^{-6}),\\
S&=HP^-H^\top+R_d,\quad K_o=P^-H^\top S^{-1},\\
\hat x^+&=\hat x^-+K_o r(y,\hat x^-),\\
P^+&=(I-K_oH)P^-(I-K_oH)^\top+K_oR_dK_o^\top .
\end{aligned}
$$

Wrap the corrected angle. If $S$ cannot be inverted, retain the prediction and its covariance. The Joseph form writes the covariance as a sum of two positive semidefinite contributions, reducing sensitivity to cancellation.

## Timing and interpretation

A sample uses the previous estimate for feedback if estimated feedback is enabled. The plant then advances, and its new angle and current generate the measurement for the next correction. With observation enabled only for comparison, the controller still uses the true state.

The plotted angle error subtracts the two signed angles directly in degrees. A spike near ±180° can therefore coexist with a small innovation. For physical error comparisons use $w(\theta-\hat\theta)$.

[Guide](README.md) · [Previous](06-swing-up.md) · [Next](08-analysis.md)
