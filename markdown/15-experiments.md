# Numerical examples and recorded experiments

These examples give reference numbers for checking signs, units, timing and interpretation. The simulation results use the stated model parameters. The encoder replays use recorded samples. The delay experiments use synthetic measurements.

## Reference experiments

Unless a row changes a parameter, these presets use the [ideal benchtop](01-geometry.md), [reference motor](02-dynamics.md), stored balance weights, 1 ms step and zero initial rates, wheel angle and current.

| Experiment | Controller | Initial angle | Other changes |
|---|---|---:|---|
| Benchtop | LQR | 0.05 rad | 12 V |
| Heavy wheel | LQR | 0.26 rad | $m_w=0.6$ kg, $r_o=0.09$ m |
| Weak motor | MPC | 0.1 rad | $V=6$ V, $R=2$ Ω, $N=24$, $\Delta=0.01$ s |
| Swing-up | Energy with LQR capture | 3.05 rad | $k_E=1.5$, $a=0.3$ rad, $v=1.5$ rad/s |
| Integral balance | LQI | 0.12 rad | $q_z=500$ |

The initial printed-parts experiment uses 15°, no control and the measured shape factors instead. The 330 rpm label refers to a speed scale, while the initial wheel is stationary.

### First millisecond of LQR control

For the benchtop, $s_0=(0.05,0,0,0,0)^\top$. With the stored weights the [LQR law](04-balance.md) clips the first request to 12 V. At the exact initial instant $\dot i=12/0.0005=24{,}000$ A/s, but $\dot\omega=+2.10127$ rad/s² because the current is still zero.

After one [fast step](03-simulation.md) the predicted values are

$$
\theta=0.04996962,\quad \omega=-0.0780364,\quad
\nu=3.02925,\quad i=8.61981,\quad E=0.00050753\ \mathrm{J}.
$$

The arm rate has reversed relative to its initial acceleration. Using the full-step initial derivative alone would give an implausible 24 A and miss this reversal. The electrical transient matters within a millisecond.

### Same release with different feedback

These 3 s benchtop runs use the fast method, true-state feedback and no disturbances. Angles are wrapped radians. The peak uses all 3,000 post-step samples.

| Law | First voltage (V) | Angle at 1 s | Angle at 3 s | Peak absolute angle |
|---|---:|---:|---:|---:|
| Off | 0 | −1.05951 | −2.03377 | 3.14043 |
| PID | 0.75001 | −2.08815 | 0.05634 | 3.14107 |
| LQR | 12 | −0.000405 | $-8.47\times10^{-9}$ | 0.04997 |
| Deadband | 8.68584 | −0.002490 | −0.000645 | 0.04998 |
| LQI | 12 | −0.000458 | −0.000048 | 0.04997 |
| MPC | 8.26087 | −0.000473 | $-1.56\times10^{-8}$ | 0.04998 |
| Sliding mode | −2.25 | −0.70659 | 1.81139 | 3.13944 |

The PID example ends within 0.1 rad of upright after passing through hanging. Looking only at the final angle would miss the fall. The [balance recovery test](08-analysis.md) rejects that trajectory when it first passes horizontal.

### A separate hardware balance measure

The bench disturbance experiment adds signed voltage pulses to feedback while $\lvert\theta_c\rvert<0.35$ rad and $\lvert\omega_c\rvert<3.5$ rad/s. Its nominal pulse schedule is

$$
d(t)=\sum_{(t_j,A_j)}A_j\mathbf 1\{t_j\le t<t_j+0.08\},\qquad
(t_j,A_j)\in\{(10,8),(18,-8),(26,9),(34,-9)\}.
$$

Times are seconds and amplitudes are volts. The sum clips with the feedback request before [drive compensation](12-hardware.md). These 80 ms voltage pulses differ from the 60-step torque kicks in simulation.

For calibrated angles $\theta_j$ and measured intervals $h_j$, the bench totals use $b_j=\mathbf 1\{\lvert\theta_j\rvert<0.25\}$. Total upright time is $\sum_j b_jh_j$. The longest continuous stay is the maximum of $s_j=b_j(s_{j-1}+h_j)$ starting at zero. First entry is the earliest time with $b_j=1$. The minimum absolute tilt is $\min_j\lvert\theta_j\rvert$. These diagnostics use a wider band than the [recovery map](08-analysis.md).

## Same recovery grid with different geometry

Apply LQR with the stored weights to both plants, recomputing the gain for each. Use the RK5 recovery test with a 1 ms step for 3 s. The table shows first qualifying hold times in seconds for the benchtop. A cross means the recovery test failed.

| Initial rate (rad/s) | −15° | −7.5° | 0° | +7.5° | +15° |
|---:|---:|---:|---:|---:|---:|
| +2 | 0.358 | × | × | × | × |
| +1 | 0.272 | 0.234 | 0.011 | × | × |
| 0 | × | 0.238 | 0.000 | 0.238 | × |
| −1 | × | × | 0.011 | 0.234 | 0.272 |
| −2 | × | × | × | × | 0.358 |

The benchtop succeeds in 11 of 25 cells (44%). The printed geometry succeeds in 25 of 25 on this particular grid. At $+15^\circ$ and $+2$ rad/s its reported hold begins at 0.644 s. With $-2$ rad/s it begins at 0.299 s. Equal tilt with the opposite initial rate can require a different braking impulse.

The symmetry about the center follows from reversing all signed states and voltage together. With no external torque the equations and these feedback limits preserve that symmetry. The measured wheel and arm dimensions change $J,W,G$ and the gain simultaneously.

## Integration accuracy over three seconds

For printed geometry, compare the two solvers every 10 ms over 3 s. Define the maximum circular difference in degrees

$$
e_{\max}=\frac{180}{\pi}\max_j\lvert w(\theta_{{\rm fast},j}-\theta_{{\rm RK5},j})\rvert .
$$

All cases use 15° initial angle except LQR, which uses 0.05 rad. Manual voltage is 3.75 V with $R=2$ Ω. Other cases use $R=1.2$ Ω.

| Control | $h=1$ ms | $h=2$ ms |
|---|---:|---:|
| Off | 0.001183° | 0.004687° |
| Manual | 0.000524° | 0.001975° |
| LQR | 0.00000746° | 0.00002994° |
| Swing-up with LQR | 0.00003711° | 0.00014865° |

These are discrepancies between two predictions over the selected interval. They do not bound error against a physical device. A separate conservation check sets all three viscous coefficients to zero, $K_t=K_e=10^{-9}$, tilt 0.3 rad and zero input. The RK5 energy change over 500 steps of 1 ms stays below $10^{-6}$ J.

## What the three recordings contain

For timestamps $t_j$ the typical spacing below is the median of $t_j-t_{j-1}$. A long gap starts a new continuous segment for [encoder calibration](10-encoder.md).

| Recording | Rows | Median spacing | Longest gap | Observed quantities |
|---|---:|---:|---:|---|
| [Drops](../measurements/pico-drops.csv) | 18,256 | 3.1330 ms | 30.0032 s | Time and raw count |
| [Gravity check](../measurements/pico-gravity-check.csv) | 11,666 | 3.1283 ms | 5.2029 s | Time and raw count |
| [Hanging](../measurements/pico-hanging.csv) | 3,155 | 3.2933 ms | 9.0086 ms | Time, angle from down in degrees, applied volts |

The hanging trace spans 10.42853 s. The recorded down-relative angle ranges from −1.23047° to 5.00977°. Its sample mean is 1.93644° and population standard deviation is 0.96477°. The applied voltage ranges from −7.8 to 7.8 V with RMS 4.83432 V. The presence of drive means this whole trace cannot serve as an unforced gravity fit.

### Drop calibration versus full-turn fit

Using the full drop recording, normal polarity and initial $g_0=56$ rad/s² gives 22 retained downward cycle votes and four accepted upright departures. All 12 coverage sectors qualify. The two estimates below answer different questions.

| Estimate | Raw upright | Raw hanging |
|---|---:|---:|
| Direction-balanced departures and swing centers | 283.95837° | 94.10889° |
| Inverse of the fitted fourth-order map | 281.05° | 93.85° |

The [full-turn fit](11-full-turn-calibration.md) gives $g_0=56.12$ rad/s² and a peak correction of 6.19°. The unweighted acceleration RMS falls from 361.1 to 174.3 °/s², a reduction of about 51.7%. The roughly 2.91° difference between upright estimates remains relevant. A better fit to free motion does not independently establish absolute upright.

### Detecting an injected zero shift

The following replay uses the separate two-point pair $283.958373^\circ,94.273682^\circ$, angular gravity 57.47633 rad/s², drive $-0.43465v$ and a 3.3° friction equivalent. Add each bias to the calibrated trace, wrap the angle and apply [passive fast correction](14-upright-zero.md).

Delay starts at the first sample with base speed above 0.82 rad/s and original tilt within 15°. Errors below are corrected angle minus the original calibrated angle at detection. Each interval includes its start and excludes its end.

| Recording interval (s) | Delay (ms) | Error with −5° | Error with 0° | Error with +5° |
|---|---:|---:|---:|---:|
| Drops 20–22 | 156.4 | +0.221° | +0.259° | +0.207° |
| Drops 28.8–30.2 | 134.7 | +0.389° | +0.328° | +0.356° |
| Drops 76–79 | 216.1 | +0.372° | +0.314° | +0.341° |
| Drops 86–89 | 153.8 | −0.492° | −0.467° | −0.535° |
| Gravity check 27–31.8 | 140.9 | +0.440° | +0.368° | +0.401° |

The hand-guided reversals from 37 to 63 s in the gravity check produce no confirmed fall for any of the three shifts. These comparisons measure recovery of an added bias relative to the original trace.

## Synthetic checks under quantization and delay

The following trials isolate effects that are difficult to separate in the recordings.

**Eccentric encoder.** Use mechanical angle $\theta=x-278^\circ+0.07\sin x-0.03\cos(2x)$ with angles in radians after converting the offset. Generate motion from $\ddot\theta=56\sin\theta-0.3\omega-1.2\tanh\omega$. Update rate first and then angle at 4 ms. Invert the map and quantize to 4096 counts. Two releases start at 0.04 and −0.05 rad from rest, with 8 s and 4.8 s of motion. The fitted RMS is less than half the order-zero RMS. The inferred raw anchors are within 0.8° of the synthetic anchors.

**Independent gravity and drive.** For angle $x$ relative to hanging, use $g=-40\sin x$ and $m=6\sin(9t)+4\cos(15t)$. Generate $a=0.87g+1.21m-0.2\dot x$ over 4,000 intervals cycling through 4, 3 and 3 ms. Integrate with constant acceleration per interval and quantize the angle. The [two-parameter fit](13-identification.md) recovers both multipliers within 0.04. A pair of constant opposite columns $g=4,m=-4$ gives determinant zero and cannot identify the gains.

**One-sample drive delay.** Use a 2° initial benchtop tilt with 2–6 ms control intervals in 1 ms increments. The quantized angle has an initial bias of −2°, 0° or +2°, then −2° from 2.1 s and +2° from 3.9 s. Delay the compensated drive by one sample. These trials use $0.74d$ as the compensation threshold, $d=4.5$ V and a fixed 2.86 V drop. The live [hardware model](12-hardware.md) uses different coefficients. Over the final 3.9 s the angle RMS $\sqrt{h\sum_j\theta_{j,\deg}^2/3.9}$ stays below 0.2° for LQR and 0.35° for deadband in these trials.

### Second motor model

A separate 36-case LQR comparison combines intervals of 3 or 5 ms, initial tilts of ±1°, ±2° or ±3° and biases of −1°, 0° or +1°. It uses the same one-sample delay, 0.74 compensation factor and 2.86 V drop as the preceding synthetic check.

| Quantity | Values for the comparison |
|---|---|
| Ideal shapes | $m_p=0.35$ kg, $\ell=0.178486$ m, $m_w=0.12837$ kg |
| Viscous coefficients | $b=0.003393$, $b_w=0.004075$ N·m·s/rad |
| Motor | $R=10.81241$ Ω, $L=0.00865$ H, $d=5.8$ V |
| Feedback costs | $Q=\operatorname{diag}(5000,12,0.01,1.44)$, $r=1$ |
| Observer | 10 ms rate filter, $\gamma_w=0.85$, $K=6$ s⁻¹, $f=3.3^\circ$ |
| Model scales | $\gamma_m=0.51454636$, $\gamma_g=0.84466136$ |

Over the final 1.5 s of nominal 2.5 s trials, the mean of the per-trial RMS values is 0.075° for tilt and 1.993 V for delayed compensated drive. These values describe that simulated setup only.

[Guide](README.md) · [Previous](14-upright-zero.md) · [Next](16-spatial-math.md)
