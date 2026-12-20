# Estimating the upright zero during motion

A shifted encoder zero can make a vertical arm look tilted. A real tilt can also persist under motor torque. The local estimator compares measured motion with gravity, motor reaction and drag to distinguish the two. It keeps this short-term bias separate from the [full-turn encoder calibration](10-encoder.md).

## Parameters and observation region

Write $y$ for calibrated angle, $z$ for estimated zero bias, $v$ for filtered rate and $h$ for measured elapsed seconds. The [hardware model](12-hardware.md) supplies gravity scale $g_a>0$ and drive acceleration $d_a$ including pivot drag. Angles in the formulas are radians. Degree values below specify thresholds to convert first.

| Quantity | Initial hardware model | Allowed range |
|---|---:|---:|
| Half-width and bias bound $a$ | 8° | 1–10° |
| Velocity filter time $\tau_v$ | 7 ms | 1–30 ms |
| Lag fraction $\lambda$ | 0.5 | 0–1 |
| Sliding friction equivalent angle $f$ | 0° | 0–8° |
| Gravity window | 85 ms | 60–250 ms |
| Correction gain $K$ | 10 s⁻¹ | 1–40 s⁻¹ |
| Correction rate limit $r$ | 25°/s | 1–90°/s |
| Learning deadband $d$ | 0.15° | 0–1° |
| Motor multiplier $\gamma_m$ | 1 | 0.4–2 |
| Gravity multiplier $\gamma_g$ | 1 | 0.5–1.5 |
| Wheel feedback $\gamma_w$ | 0.45 | 0–1 |

The reset values in the hardware settings panel and lab presets use $a=5^\circ$ and $K=14$ s⁻¹. The initial model uses the values in the table. Both start with fast tracking, rate filtering, jump rejection and identification enabled.

Powered deadband balance uses classic tracking with its own $a=5^\circ$, $\tau_v=7$ ms and learning limit 5°/s. Its limits are 1–10°, 1–30 ms and 0–15°/s respectively. Its angle deadband spans 0–0.8° and its three feedback gains range from zero to 500, 100 and 1.5.

Fast tracking observes a wider arc than the balance region. Use $(A,F)=(30^\circ,35^\circ)$ in fast mode and $(a,2^\circ)$ otherwise. The returned estimate fades toward the original calibration outside the arc.

$$
w_a=C\!\left(\frac{A+F-\lvert y\rvert}{F}\right),\qquad
\hat\theta=y-w_a z .
$$

Valid samples require finite $g_a,d_a$, positive $g_a$ and $0.5\le h\le20$ ms. At initialization, after an invalid interval or with zero weight, the rate returns to its base estimate. Only a valid fast-mode exit retains bias. A change between passive and powered motion clears the acceleration window so its samples never span both regimes.

## Reject a step before differentiating it

From the previous calibrated angle $y_-$ and bias, predict a short displacement under constant acceleration.

$$
\begin{aligned}
a_p&=g_a\sin(y_--z)+d_a,\\
m_p&=hv+\tfrac12 h^2a_p,\qquad
\epsilon=(y-y_-)-m_p,\\
q&=2\pi/4096,\qquad
T=3q+0.35\lvert v\rvert h+50h^2 .
\end{aligned}
$$

The threshold allows three counts, extra travel proportional to speed and a quadratic acceleration allowance. Let the jump region be $a_j=2a+1^\circ$ in fast mode and $a_j=a$ otherwise. Treat a displacement as a jump only when rejection is enabled and all of the following hold.

$$
\max(\lvert y\rvert,\lvert y_-\rvert)\le a_j,\quad
\lvert v\rvert<1.5,\quad
\lvert\epsilon\rvert>T,\quad
\lvert z+\epsilon\rvert\le a+q.
$$

On a jump set $z\leftarrow\operatorname{sat}_a(z+\epsilon)$ and use motion $m=m_p$. Otherwise take $m=y-y_-$. The low-pass rate update is

$$
\alpha=1-\exp(-h/\tau_v),\qquad
v^+=v+\alpha(m/h-v).
$$

Bypassing the filter sets $\alpha=1$. Tracking off stops continuous bias learning. Jump rejection can still change $z$ if enabled. At rest with $h=3$ ms the jump threshold is about 0.2895°. A lone count falls below it.

## Classic correction near rest

Classic tracking compares acceleration estimates with matched filtering. Define a smoother $\mathcal L_\rho(s,x)=s+\rho(x-s)$ with previous smoothed value $s$. Let $\tau=0.085$ s and $\kappa=h/(\tau+h)$.

$$
\begin{aligned}
a_f^+&=\mathcal L_\alpha(a_f,a_p),\qquad
a_s^+=\mathcal L_\kappa(a_s,a_f^+),\\
v_s^+&=\mathcal L_\kappa(v_s,v^+),\qquad
a_{\rm obs}=(v^+-v_s^+)/\tau .
\end{aligned}
$$

The last expression follows from the first-order filter identity $\dot v_s=(v-v_s)/\tau$. A persistent excess of modeled acceleration suggests positive bias near the top. Accumulate evidence only when

$$
\lvert y\rvert\le a,\quad \lvert y_--z_{\rm old}\rvert\le a,\quad
\lvert v_s^+\rvert<0.09,\quad \lvert v^+\rvert<0.35.
$$

Outside this region the evidence age and averaged error return to zero. Inside, average the error **before** applying the deadband.

$$
\bar e^+=\mathcal L_\kappa\left(\bar e,\frac{a_s^+-a_{\rm obs}}{g_a}\right).
$$

After more than 0.16 s of qualifying motion and with no jump on this sample, use the [continuous deadband](04-balance.md) $D_d(x)=\operatorname{sgn}(x)[\lvert x\rvert-d]_+$.

$$
z^+=\operatorname{sat}_a\left(z+h\,\operatorname{sat}_{r_c}(4.5D_{0.2^\circ}(\bar e^+))\right).
$$

The classic LQR limit $r_c$ is 5°/s. Deadband balance uses its own learning limit. The learning deadband leaves the LQR feedback sensitive to small physical tilts.

## Fast correction from a moving window

Fast tracking separates the error in rate caused by filter lag from the error in position caused by bias. An encoder difference measures interval-average rate. Under constant acceleration the end rate exceeds the average by $\tfrac12ha_p$. Passing that discrepancy and the previous lag through the rate filter gives

$$
l^+=(1-\alpha)l+(1-\tfrac12\alpha)ha_p .
$$

For powered filtered observations return $\hat\omega=v^++w_a\lambda\operatorname{sat}_1(l^+)$. With passive observation or filtering disabled, return $v^+$. The predicted lead stays separate from the rate used to collect evidence.

### Recover gravity acceleration

A jump, an endpoint outside ±30° or $\lvert v^+\rvert>2.5$ rad/s clears the window, pending evidence, side memory and lag. Otherwise use a sliding window covering the selected time and at least six intervals. Its midpoint measurement $y_m=y-m/2$ does not subtract the learned bias. A change in the bias estimate alone therefore cannot create a fictitious displacement.

Apply the [curvature projection](13-identification.md) to the accumulated motion and to the double integrals of $g_a\sin y_m$ and $d_a$. Drag is already in $d_a$, so the projection uses zero extra damping. Denote the outputs by $Y,G_w,M_w,A_y$.

$$
a_g=Y-M_w,\qquad \bar y=y-A_y,\qquad
\theta_{\rm inf}=a_g/g_a+A_y,\qquad e_z=y-z-\theta_{\rm inf}.
$$

The small-angle approximation $a_g/g_a\simeq\theta$ gives a mean tilt. The advance $A_y$ transports that mean to the current sample. The residual torque reading is $Jg_a\theta_{\rm inf}$. It represents the inferred gravity contribution at the present tilt.

### Distinguish a fall from a push

With $s=\operatorname{sgn}(v^+)$ and equivalent friction angle $f$, a candidate bias is

$$
z_*=\frac{(G_w-a_g)/g_a-s\sin f}{\cos\bar y}.
$$

The denominator comes from $\sin(y-z)\simeq\sin y-z\cos y$. The friction term accounts for acceleration opposing the direction of motion. Only accelerating departures qualify.

$$
0.82\le\lvert v^+\rvert\le2.4,\qquad
s a_g>1.5,\qquad sY>1,\qquad \lvert z_*\rvert\le a+2^\circ.
$$

A failed qualification clears the accumulating fall evidence. Start a new run if the direction changes or the candidate departs by more than 1.6° from the running mean. For duration $T$ before the latest sample, the time-weighted mean obeys

$$
\bar z_*^+=\bar z_*+\frac{h}{T+h}(z_*-\bar z_*).
$$

Accept evidence after at least 65 ms if speed magnitude has increased by more than 0.4 rad/s and $\lvert a_g\rvert$ by more than 0.6 rad/s² since the run began.

- **Passive observation** holds the candidate for up to 70 ms. It needs continued motion in the same direction above 0.8 rad/s and confirmation at a directed rate of at least 2.4 rad/s without a jump. Confirmation sets $z=\operatorname{sat}_a(\bar z_*)$ directly. A stationary hold alone cannot supply this proof of a fall.
- **Powered observation** uses accepted fall evidence immediately as $e_z=\bar z_*-z$ and $\theta_{\rm inf}=y-\bar z_*$. Without fall evidence, correction requires both measured endpoints inside $\pm a$, $\lvert e_z\rvert\le1.5a$ and $\lvert\theta_{\rm inf}\rvert\le1.5a$.

### Bound learning and count crossings

On each eligible powered sample,

$$
z^+=\operatorname{sat}_a\left(z+h\,\operatorname{sat}_r(KD_d(e_z))\right).
$$

For example, at $h=3$ ms, $K=10$ s⁻¹, $d=0.15^\circ$ and $e_z=1^\circ$, the bias changes by $0.0255^\circ$ before the absolute bound. At the reference 25°/s rate limit, the largest per-sample change is 0.075°.

Use the corrected side only if $\lvert y-z^+\rvert>0.12^\circ$ and $\theta_{\rm inf}(y-z^+)>0$. A change from a previously confirmed opposite side counts as a zero crossing. This requires agreement between position and inferred gravity. The recent-fall indication lasts 0.8 s after the last detection.

Changes to the motor scale, gravity scale, window length or friction clear accumulated evidence. Changing the tracking mode or jump rejection resets the local estimate. A velocity-filter adjustment can preserve a learned zero, subject to the current bound.

[Guide](README.md) · [Previous](13-identification.md) · [Next](15-experiments.md)
