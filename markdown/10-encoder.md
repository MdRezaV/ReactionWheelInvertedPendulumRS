# From encoder counts to gravity references

The AS5600 supplies a cyclic position. One calibration fixes a constant offset. Two references can also correct a half-turn error. Free oscillations and accelerating departures estimate those references even when friction shifts the final resting position.

## Angle map and its inverse

For count $c_r\in\{0,\dots,4095\}$, let $\sigma_s=+1$ for normal sensor direction and $-1$ for reversed direction. Define $w$ as the [signed angle wrap](03-simulation.md) and $w_+(x)=x\bmod 2\pi$ in $[0,2\pi)$.

$$
x=\sigma_s\frac{2\pi c_r}{4096},\qquad
d_{\rm raw}(x)=\frac{180}{\pi}w_+(\sigma_s x).
$$

A 12-bit count corresponds to $360^\circ/4096=0.087890625^\circ$. The unwrapped calibration map with offset $o$ and up to four harmonics is

$$
\begin{aligned}
F(x)&=x-o+\sum_{j=1}^{4}(a_j\sin jx+b_j\cos jx),\\
F'(x)&=1+\sum_{j=1}^{4}j(a_j\cos jx-b_j\sin jx),\\
\theta&=w(F(x)).
\end{aligned}
$$

The harmonic coefficients are in radians. A coefficient magnitude above $10^{-9}$ marks an active correction. Local rate scaling follows $\dot\theta=F'(x)\dot x$ away from the wrap. The reported local slope has a floor of 0.2. The [full-turn fit](11-full-turn-calibration.md) uses the analytic derivative directly.

For a target angle $\theta_*$, start at $x_0=o+\theta_*$. Wrapped Newton steps find the corresponding raw angle

$$
x_{j+1}=x_j-\frac{w(F(x_j)-\theta_*)}{\max(0.2,F'(x_j))}.
$$

Stop after an error magnitude below $10^{-8}$ rad or 24 steps. Convert the result with $d_{\rm raw}$. Wrapping the error lets a target near 0° converge from either side.

## One reference or two

A single known position gives $o^+=w(o+w(F(x)-\theta_*))$. With no harmonics, this reduces to $w(x-\theta_*)$. For example, count 1024 is 90° in the normal direction. If that position hangs down, $o=-90^\circ$ and count 3072 maps to upright.

Shifting the offset invalidates any previous second reference and fit score. Targets within 0.001° of 0° or 180° supply the corresponding raw anchor. Reversing sensor direction invalidates both anchors, the harmonic coefficients and the accumulated free-swing evidence.

For two signed raw angles $u$ at upright and $d$ at hanging, define

$$
\Delta=w(u-d-\pi),\qquad D=\cos(d-u)-1.
$$

A pure offset cannot satisfy both targets when $\Delta\ne0$. Use a first harmonic centered on $u$ with amplitude $c=\Delta/D$.

$$
a_1=c\sin u,\quad b_1=c\cos u,\quad o=w(u+c),\quad
F(x)\equiv x-u+c(\cos(x-u)-1)\pmod{2\pi}.
$$

All higher harmonics vanish. Substitution gives $F(u)\equiv0$ and $F(d)\equiv d-u+\Delta\equiv\pi$. For $\lvert\Delta\rvert<0.05^\circ$, $\lvert D\rvert<0.5$ or $\lvert\Delta\rvert>35^\circ$, use the midpoint offset $w(u-\Delta/2)$ and zero harmonics. This avoids an ill-conditioned or implausibly large correction.

**Worked pair.** One recorded gravity check uses $u=283.95837^\circ$, $d=94.27368^\circ$. The normal-direction mismatch is $9.68469^\circ$, giving $c=-4.87710^\circ$ and $o=-80.91873^\circ$. The first-harmonic pair in degrees is $(4.73308,-1.17644)$. Convert those values to radians before evaluating $F$.

## Smooth rates from uneven samples

Let the measured wrapped angle be $y_j$ and elapsed time be $h$. Accumulate the shortest increments $Y_j=Y_{j-1}+w(y_j-y_{j-1})$. At startup or for $h$ outside 0.2–50 ms, initialize position to the measurement and both derivatives to zero.

A third-order position, velocity and acceleration tracker predicts constant acceleration

$$
x_p=x+hv+\tfrac12 h^2a,\qquad v_p=v+ha,\qquad r=Y_j-x_p .
$$

Set bandwidth $f$ in Hz, limited to 2–40. The calibrated tracker uses 11 Hz, while free-swing detection uses 16 Hz on signed raw angles. The repeated-pole gains depend on the actual interval.

$$
\begin{aligned}
\lambda&=\exp(-2\pi f h),\\
\alpha&=1-\lambda^3,\quad
\beta=\tfrac32(1-\lambda)^2(1+\lambda),\quad
\gamma=\tfrac12(1-\lambda)^3,\\
x^+&=x_p+\alpha r,\quad v^+=v_p+\beta r/h,\quad
a^+=a+2\gamma r/h^2.
\end{aligned}
$$

Wrap only the output position. At 3 ms, one count divided directly by time is already about 0.511 rad/s. Smoothing a prediction error makes the rate less sensitive to this staircase.

## Consensus across the encoder seam

For raw angles $x_j$ in radians, form a circular mean direction $m$ and the median of offsets from it.

$$
m=\operatorname{atan2}\left(\sum_j\sin x_j,\sum_j\cos x_j\right),\qquad
c=w_+\left(m+\operatorname{median}_j w(x_j-m)\right).
$$

For even counts the median averages the two central offsets. Keep values with $\lvert w(x_j-c)\rvert$ within the chosen tolerance. Require the specified minimum number and a strict majority of all candidates. Recompute the same circular statistic over the survivors. This treats 359° and 1° as neighbors.

## Find hanging from damped swings

Use unforced samples with detected magnet, positive $J$, zero acknowledged motor drive and either disarmed control or no feedback mode. Counts must be in range and intervals must lie in 0.5–25 ms. A gap breaks the continuous angle record, turn sequence and local rate estimate. Completed votes can survive gaps.

Begin tracking an extremum above 0.15 rad/s in magnitude. Confirm it only after at least 0.6° of reverse travel and 0.1 rad/s of reverse speed. Three successive unwrapped turning angles $a,b,c$ give half-periods $T_1,T_2$ and spans $s_1=\lvert b-a\rvert$, $s_2=\lvert c-b\rvert$. Accept a triple when all four conditions hold.

$$
\begin{aligned}
0.20&\le T_1,T_2\le1.10\ \mathrm{s},&
\lvert T_1-T_2\rvert&\le0.12 T_1,\\
6^\circ&\le s_1\le130^\circ,&0.42&\le s_2/s_1\le1.04 .
\end{aligned}
$$

Average the two adjacent half-cycle centers. Their friction errors tend to have opposite signs.

$$
x_{\rm down}=\frac{a+2b+c}{4},\quad
s=\frac{s_1+s_2}{2},\qquad
g_0=\left(\frac{2\pi}{T_1+T_2}\right)^2\left(1+\frac{s^2}{32}\right).
$$

The period correction uses $s$ in radians, approximately twice the oscillation amplitude. A sinusoidal sensor error biases symmetric midpoints at second order in amplitude. Of the last 48 votes, prefer spans at most 35°. If fewer than two qualify, widen to 55°, then to all votes. Use 1.5° consensus with a minimum of two.

The angular gravity scale $g_0$ has units rad/s². Before accepted cycles it can use $G/J$ in the range 10–200. The first cycle uses its valid estimate directly. Later valid values in that range update the scale as $0.7g_{\rm old}+0.3g_0$.

## Find upright from opposed falls

A departure becomes eligible below 0.5 rad/s and contributes at most one candidate when speed reaches 2.6 rad/s. A new segment starts eligible. Up to 32 fitted departures can contribute, including those recorded before hanging was known.

For departure direction $\sigma=\operatorname{sgn}(v)$, consider 11 overlapping windows centered at $t_c=t_{\rm end}-0.08-0.02j$ seconds, $j=0,\ldots,10$. Normalize time by $u=(t-t_c)/0.08$. Fit a quadratic by least squares over $\lvert u\rvert\le1$ in the same segment.

$$
x(t)-x_{\rm end}\simeq c_0+c_1u+c_2u^2,\quad
x_c=x_{\rm end}+c_0,\quad
v_c=c_1/0.08,\quad a_c=2c_2/0.08^2.
$$

Each window needs at least ten observations spanning $u\le-0.85$ to $u\ge0.85$. Keep windows with $0.7\le\sigma v_c\le1.8$ and $\sigma a_c>1$. Require at least three with a directed speed range of at least 0.35 rad/s.

Near the top $a_c\simeq g_0\sin(x_c-x_{\rm up})$. For $\lvert a_c/g_0\rvert<0.5$, each window gives a vote $x_c-\arcsin(a_c/g_0)$. A 1.5° consensus of at least three gives the departure’s estimate. Accept departures within 25° of the antipode of the hanging estimate.

Separate the two directions and take 2° consensus within each, minimum one per side. For the resulting raw-angle estimates $u_-,u_+$ require $\lvert w(u_+-u_-)\rvert\le16^\circ$. The final upright reference is

$$
u_{\rm pair}=w_+\left(u_-+\tfrac12 w(u_+-u_-)\right).
$$

The two directions have equal weight even if one has more observations. This reduces opposite friction biases and prevents a single long fall from determining upright.

[Guide](README.md) · [Previous](09-tuning.md) · [Next](11-full-turn-calibration.md)
