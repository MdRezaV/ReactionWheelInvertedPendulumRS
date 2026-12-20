# Interpreting stability and performance

Three different questions lead to three different tests. Poles describe the local linear model. A recovery sweep tests finite nonlinear trajectories. The live metrics summarize the records still present in the observation window.

## Poles and frequency response

Use the [four-state matrices](04-balance.md) and the LQR gain for the selected weights. This analysis always compares $A$ with $A-BK$, even when a different controller drives the nonlinear experiment.

$$
\det(\lambda I-A)=0,\qquad
\det(\lambda I-(A-BK))=0.
$$

A mode with $\lambda=\sigma+j\omega_d$ has an envelope proportional to $e^{\sigma t}$. For $\sigma<0$ the decay time constant is $-1/\sigma$. A positive real part gives local exponential growth.

| Plant with stored weights | Open-loop poles (s⁻¹) | LQR poles (s⁻¹) |
|---|---|---|
| Benchtop | $6.393,-6.404,-156.912,-2245.230$ | $-5.720,-6.476,-230.433,-3282.162$ |
| Printed | $7.156,-7.175,-144.974,-2256.969$ | $-3.062,-6.456,-524.043,-3255.819$ |

For angular frequency $\xi$ in rad/s, define the state response to a unit voltage phasor, the angle transfer and the loop transfer

$$
p(j\xi)=(j\xi I-A)^{-1}B,\qquad
G_\theta(j\xi)=e_1^\top p(j\xi),\qquad
\mathcal L(j\xi)=Kp(j\xi).
$$

Here $e_1^\top=(1,0,0,0)$. The loop transfer uses the gain before the negative feedback sign. For each of the 72 frequencies $\xi_j=0.1(1000/0.1)^{j/71}$, $j=0,\ldots,71$, the Bode coordinates for either response $z$ are

$$
m=20\log_{10}\max(\lvert z\rvert,10^{-12}),\qquad
p=\frac{180}{\pi}\arg z.
$$

The floor gives a minimum of −240 dB. Frequency in cycles per second is $\xi/(2\pi)$.

### What the reported margins measure

Use successive samples $(m_0,p_0),(m_1,p_1)$ of the **loop** response. A gain crossover satisfies $m_0\ge0>m_1$ or $m_0\le0<m_1$. Linear interpolation of the sampled phase gives

$$
f=\frac{-m_0}{m_1-m_0},\quad
p_c=p_0+f(p_1-p_0),\quad
\mathrm{PM}=w_{360}(180+p_c),
$$

where $w_{360}(x)=((x+180)\bmod360)-180$ in degrees. For a phase jump $\lvert p_1-p_0\rvert>180^\circ$ across the principal-phase cut, the gain-margin estimate is

$$
\mathrm{GM}_{\rm dB}=-\tfrac12(m_0+m_1).
$$

A secondary phase test asks for opposite signs with both phases within 15° of −180°. Principal phases cannot satisfy both conditions together. The wrap jump is the effective detector.

The last detected crossing supplies each reported margin. A missing crossing leaves the margin unspecified. For example, the benchtop with stored weights gives about 146.66° phase margin and no sampled gain margin. Coarse spacing, direct interpolation of wrapped phases and the open-loop unstable pole limit what these numbers establish. Use the actual poles for the local stability check.

### A separate check for sampled feedback

The pole table above assumes continuously updated feedback. A held voltage gives a different stability test. As a mathematical cross-check, use the [constant-input transition](05-predictive-control.md#prediction-interval-and-horizon) at the actual control interval $h$. In the unsaturated neighborhood of upright,

$$
x_{j+1}=\left(e^{Ah}-\left[\int_0^h e^{At}B\,dt\right]K\right)x_j
=D_h x_j .
$$

Every eigenvalue of $D_h$ must lie inside the unit circle for asymptotic decay. This follows by applying $D_h$ repeatedly to an eigenvector. The factor per sample for its mode is $\lambda$, with amplitude proportional to $\lvert\lambda\rvert^j$.

For printed geometry with the stored weights, the negative real eigenvalue is about $-0.44069$ at 1 ms, $-0.89282$ at 2 ms and $-1.28966$ at 3 ms. At 3 ms that mode alternates sign and grows. This example satisfies the electrical step bound $h\le10L/R$ and still loses local sampled stability. It assumes ideal full-state feedback. The [hardware estimates and scaling](12-hardware.md) describe a different loop.

For a numerical check, release the printed model from $10^{-8}$ rad with zero rates and current. At 3 ms with the fast method, the currents after steps 59 and 60 are about $+1.56537$ A and $-2.01864$ A. Their ratio is $-1.28956$. The drive remains below 2.79 V through step 60, so clipping does not explain the growth.

## Nonlinear recovery map

The sweep samples a rectangle in initial arm angle and angular rate. Let $a$ be the angular extent clipped to 5°–180° and then converted to radians. Let $v$ be the rate extent clipped to 0.5–20 rad/s. Each dimension has 5–45 points, including both endpoints.

$$
\theta_j=-a+\frac{2aj}{N_\theta-1},\qquad
\omega_l=-v+\frac{2vl}{N_\omega-1}.
$$

The standard grids have $17\times15=255$ or $25\times21=525$ points. They span ±6 rad/s and ±45° for balance or ±175° for swing-up with LQR. Every trial starts with $\phi=\nu=i=0$, a fresh controller and no disturbance. It uses [RK5](03-simulation.md) for $\lfloor T/h\rfloor$ steps.

| Criterion | Balance and other modes | Swing-up modes |
|---|---|---|
| Horizon $T$ | 3 s | 6 s |
| Early fall | Pre-step $\lvert\theta\rvert>\pi/2$ | Passing horizontal is allowed |
| Divergence | Nonfinite state fails | Same |
| Success | No failure and final $\lvert\theta\rvert<0.1$ rad | Same |

The success fraction is $N_{\rm success}/(N_\theta N_\omega)$. The maximum excursion uses the initial and pre-step angles. A successful cell can have a large final rate because the endpoint test uses angle alone. The sampled rectangle is a finite-time recovery estimate, with the other three initial states fixed.

For a separate settling measure, count consecutive pre-step samples satisfying $\lvert\theta\rvert<0.035$ rad and $\lvert\omega\rvert<0.25$ rad/s. Reset the count on exit. On first reaching $\lfloor0.25/h\rfloor$ samples, record $\max(0,t-0.25)$ s. A later exit does not erase the first hold. Only successful cells retain a settling time. For shading, missing times use 2.5 s and the normalized value is $C(t_s/3)$.

## Live step metrics

The live window contains up to 12,000 samples. Fewer than five samples give no step statistics. Let $N$ be the record count, indices start at zero, and $s_0=\operatorname{sgn}(\theta_0)$ with zero treated as positive.

$$
\begin{aligned}
V_{\rm peak}&=\max_j\lvert u_j\rvert,\\
P_{\rm rms}&=\sqrt{\frac1N\sum_{j=0}^{N-1}(u_j i_j)^2},\\
a_{\rm opp}&=\max\big(\{0\}\cup\{\lvert\theta_j\rvert:s_0\theta_j<0\}\big).
\end{aligned}
$$

Overshoot is $100a_{\rm opp}/\lvert\theta_0\rvert$ percent for $\lvert\theta_0\rvert>0.005$ rad and zero otherwise. Root mean square (RMS) power weights positive and negative electrical power equally after squaring. Net electrical energy would require integrating the signed product $ui$ over time.

For live settling let $j_*$ be the last index with $\lvert\theta_j\rvert>0.035$ rad, or zero when none exists. Report $t_{j_*}-t_0$ only when $j_*<N-10$ and the final angle lies inside the band. This measures the last exit relative to the start of the retained window. Ten subsequent samples can cover different durations at different recording rates.

| Use | Angle criterion | Rate criterion | Time criterion |
|---|---|---|---|
| [Swing-up capture](06-swing-up.md) | Below $a$ | Below $v$ | Instantaneous |
| Recovery success | Below 0.1 rad | None | Final sample |
| Recovery settling | Below 0.035 rad | Below 0.25 rad/s | First qualifying hold of about 0.25 s |
| Live settling | At most 0.035 rad | None | At least ten samples after last exit |
| [Swing-up tuning](09-tuning.md) | Below 0.1 rad | Below 0.5 rad/s | Hold for at least 0.3 s |

The phase portrait uses signed angle in degrees horizontally and rate in degrees per second vertically. Its shaded rectangle represents capture thresholds. Crossing the ±180° cut breaks the plotted path. Wheel speed in rpm is $30\nu/\pi$. The torque metric is motor torque $K_t i$, while wheel torque is $nK_ti$.

[Guide](README.md) · [Previous](07-observers.md) · [Next](09-tuning.md)
