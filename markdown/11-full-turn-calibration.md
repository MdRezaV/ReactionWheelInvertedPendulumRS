# Fitting the full-turn encoder correction

A magnet can introduce periodic angle error around a revolution. The full-turn calibration asks which periodic correction makes measured changes in velocity consistent with gravity and friction during unforced motion. The residual is an angular acceleration.

## Motion coverage and valid windows

Use the [signed raw angle and 16 Hz rate estimate](10-encoder.md). Retain up to 14,000 samples after the first sample of each continuous segment. Divide raw counts $c$ into 12 sectors with index $j=\lfloor12c/4096\rfloor$. A sample contributes to coverage only when $\lvert v_{\rm raw}\rvert>0.25$ rad/s. Expired samples lose their votes.

$$
\text{coverage}=100\frac{\#\{j:n_j\ge8\}}{12}\%,\qquad
\text{sector mask}=\sum_{j:n_j\ge8}2^j .
$$

Readiness requires 600 retained samples and at least eight covered sectors. The fit itself has distinct tests for whether the motion constrains the parameters.

- At least 400 retained samples must be available.
- Each candidate window stays within one segment. Its endpoint is the first sample at least 95 ms after the start. Duration must be 60–140 ms, with at least eight intervals.
- The raw rate stays in one direction and has magnitude at least 0.22 rad/s throughout. A reversal would change the dry-friction sign.
- Candidate starts advance by five samples after an accepted window and three after a rejection, while at least 20 later samples remain.
- At least 40 accepted windows must span at least seven sectors according to their middle samples.

Let $n_b$ count accepted windows in sector $b$. Each window there receives weight $w_b=1/\sqrt{n_b}$. Squaring residuals then gives each sector the same total pre-rejection weight. A densely sampled arc near hanging cannot dominate solely through sample count.

## Compare integrated acceleration with velocity change

At order $m=0,\dots,4$, the parameter vector is

$$
p=(o,g_0,\beta,c_f,a_1,b_1,\ldots,a_m,b_m)^\top.
$$

Start with $o=w(x_{\rm down}+\pi)$ for a known signed hanging reference, or the available approximate offset. Use the current angular gravity estimate, $\beta=0.30$ s⁻¹, $c_f=1.50$ rad/s² and zero harmonics. The order-$m$ map $F_m$ keeps the first $m$ pairs from the [encoder map](10-encoder.md).

At sample $j$ the corrected angle, speed and assumed unforced acceleration are

$$
\theta_j=F_m(x_j),\qquad
v_j=F'_m(x_j)v_{{\rm raw},j},\qquad
a_j^*=g_0\sin\theta_j-\beta v_j-c_f\operatorname{sgn}(v_j).
$$

For a window from index $l$ through $r$, integrate the acceleration by trapezoids using the measured timestamps. Subtract that prediction from the endpoint velocity change, then divide by the window duration.

$$
\begin{aligned}
I_{lr}&=\sum_{j=l+1}^{r}\frac{a_{j-1}^*+a_j^*}{2}(t_j-t_{j-1}),\\
e_{lr}&=\frac{v_r-v_l-I_{lr}}{t_r-t_l},\qquad
r_{lr}=w_b e_{lr}.
\end{aligned}
$$

This integral compares two velocity changes. It avoids estimating instantaneous acceleration from adjacent quantized angles. The map derivative at **both** endpoints matters because a distorted angle also distorts speed.

## Reject impacts before fitting shape

With the initial order-zero parameters, sort the absolute unweighted errors $\lvert e_{lr}\rvert$. Let $m_e$ be the middle value, using the upper middle for an even count. Reject any window above

$$
T_e=\operatorname{clip}_{[16,26]}(4m_e)\quad\mathrm{rad/s^2}.
$$

At least 40 windows must survive. Keep their original weights and membership fixed across the harmonic orders. A fixed mask makes the before and after comparisons meaningful. A hand push is less likely to become a feature of the angle map.

## Add one harmonic pair at a time

Fit the four base parameters first. Each successive order adds a sine and cosine pair, reaching 12 unknowns. For the weighted residual column $r$, use a forward difference with $\epsilon=10^{-5}$ for every active coordinate.

$$
J_{:,j}\simeq\frac{r(p+\epsilon e_j)-r(p)}{\epsilon}.
$$

A damped Gauss–Newton step solves

$$
(J^\top J+D)\,\Delta p=-J^\top r,\qquad
D=\operatorname{diag}(10^{-6},10^{-3},0,0,0.01,\ldots,0.01),\qquad
p^+=p+0.6\Delta p.
$$

The harmonic diagonal terms limit the size of the step in weakly observed directions. The damping acts on the increment. It does not impose a penalty on the final coefficient magnitudes. Use up to 25 steps at order zero and 30 at each higher order. A singular step or $\lVert0.6\Delta p\rVert_2<10^{-6}$ ends the current order.

## Interpret the fit

The before score uses the optimized order-zero map. The after score uses order four. Both report the **unweighted** root mean square (RMS) on the same retained windows.

$$
\mathrm{RMS}_{\deg/\mathrm{s}^2}
=\frac{180}{\pi}\sqrt{\frac1N\sum_{j=1}^N(r_j/w_j)^2}.
$$

The final gravity scale must be finite and in $[10,200]$ rad/s². At $x_j=2\pi j/360$, $j=0,\ldots,359$, the slope must stay at least 0.35. This one-degree grid checks for local folding at sampled angles. It cannot rule out an excursion between samples. The peak reported correction excludes the constant offset.

$$
c_{\rm peak}=\frac{180}{\pi}\max_j\lvert F_4(x_j)-x_j+o\rvert.
$$

Invert the fitted map at 0 and $\pi$ for the implied raw references. Their values can differ from a two-point calibration because the fit minimizes discrepancies throughout the motion. In the [recorded drop example](15-experiments.md), the RMS falls from 361.1 to 174.3 °/s². This describes model consistency on those windows. It gives no direct bound on the absolute angle error.

[Guide](README.md) · [Previous](10-encoder.md) · [Next](12-hardware.md)
