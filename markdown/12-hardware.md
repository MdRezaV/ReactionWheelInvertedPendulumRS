# Hardware feedback and motor calibration

In hardware-in-the-loop (HIL) operation, the encoder measures arm position. The arm rate, wheel motion and torque are estimates. Distinguish the controller’s request, the compensated drive, the voltage reconstructed from duty, and the estimated voltage left after driver losses.

## Which state reaches the controller?

Let $h$ denote elapsed time between valid readings, with a 0.1 ms floor. The reported sample rate is $1/h$. The nominal intervals are 1 ms during drive or calibration and 3 ms otherwise. The physical estimator uses measured intervals. Integrators and pulse lengths in the [controller laws](04-balance.md) use the configured control step, which can differ.

The base tilt $\theta$ comes from the [calibrated encoder](10-encoder.md). The base rate $\omega_f$ uses its 11 Hz tracker. For LQR and swing-up with LQR, disabling the filter uses $w(\theta_j-\theta_{j-1})/h$ when a previous angle exists. Acceleration still comes from the tracker.

LQR, swing-up with LQR and deadband control use [local upright estimates](14-upright-zero.md) when powered. These modes wait for a fresh estimate after arming. Other modes use calibrated angle and base rate. Call the selected pair $(\theta_c,\omega_c)$.

The hardware balance region requires an armed balancing mode, $\lvert\theta_c\rvert<0.35$ rad and $\lvert\omega_c\rvert<3.5$ rad/s. It applies to PID, LQR, LQI, MPC, sliding mode, deadband and the two hybrid swing-up modes. This region controls compensation and feedback scaling. The [hybrid capture test](06-swing-up.md) has its own thresholds.

| Condition, in order | Relative wheel rate supplied to feedback |
|---|---|
| Deadband | $\hat\nu$ |
| Inside balance region, LQR or swing-up with LQR | $\gamma_w\hat\nu$, reference $\gamma_w=0.45$ |
| Inside balance region, remaining modes | $0.45\hat\nu$ |
| Outside, swing-up with LQR and $\lvert\theta_c\rvert<0.85$ rad | $\hat\nu$ |
| Otherwise | 0 |

Current feedback is zero because the hardware record has no armature-current measurement. A wheel-speed cutoff therefore sees the scaled or omitted rate. Manual drive uses its own bounded voltage.

### Small equilibrium trim

Let $z$ be an adjustable equilibrium angle. It starts at zero on arming, clears when disarmed, and stays zero for the three local-estimator modes when the hardware zero mode is active. This avoids integrating a second correction on top of bias learning.

Otherwise, inside the balance region and with both $\lvert\theta_c\rvert<0.025$ rad and $\lvert\omega_f\rvert<0.025$ rad/s, update

$$
z^+=\operatorname{sat}_{0.020}\left(z+0.35h(\theta_c-z)\right).
$$

If $\lvert\omega_f\rvert>0.05$ or $\lvert\theta_c\rvert>0.028$ inside the region, multiply $z$ by $[1-8h]_+$. Between these bands the trim stays fixed. Outside the region it decays by a factor 0.995 per sample. Feedback uses $w(\theta_c-z)$ inside and $\theta_c$ outside.

## From requested voltage to duty

Use the hardware voltage scale $V=\max(1,V_{\rm configured})$ and nominal deadzone $d$, initially 4.5 V. Outside the balance region the request $u_c$ first passes through a slew limit

$$
u_s=u_{s,\rm old}+\operatorname{sat}_{400\,\operatorname{clip}_{[0.001,0.05]}(h)}
(u_c-u_{s,\rm old}).
$$

This limits the change to 1.2 V at 3 ms. Inside the region $u_s=u_c$ and the deadzone becomes $0.70d$. Let $d_e$ be the resulting deadzone bounded to $[0,\max(0,V-0.1)]$. Put $x=\lvert u_s\rvert$.

$$
u_{\rm comp}=\operatorname{sgn}(u_s)
\begin{cases}
0 & x<0.05,\\
\min(x,V) & d_e=0,\\
d_e x/0.8 & 0.05\le x<0.8,\\
d_e+(V-d_e)C\left(\dfrac{x-0.8}{\max(V-0.8,0.1)}\right)&x\ge0.8 .
\end{cases}
$$

The cases use the first matching condition. The ramp reaches the deadzone at 0.8 V and avoids jumping to full breakaway voltage at the first small request. There is still a small discontinuity at 0.05 V.

Motor polarity $\sigma_m=\pm1$ is independent of sensor polarity. The signed request in thousandths of full scale is

$$
p=\operatorname{round}\left(1000\operatorname{sat}_1(\sigma_m u_{\rm comp}/V)\right).
$$

Values with $\lvert p\rvert<5$ produce zero drive. Otherwise the direction follows the sign and the pulse-width modulation (PWM) level is $\lfloor6249\lvert p\rvert/1000\rfloor$. A 125 MHz clock over 6250 counts gives 20 kHz. A separate integer-percentage bench pulse uses $\lfloor6249d_\%/100\rfloor$ with $0\le d_\%\le100$ and duration limited to 50–5000 ms.

Reconstruct the acknowledged logical voltage as $u_a=\sigma_m Vp_{\rm ack}/1000$. It is a duty-based estimate. The effective motor model then subtracts a voltage drop based on the **full** nominal deadzone.

$$
d_{\rm loss}=\max(0.68d,2.86),\qquad
u_{\rm eff}=\operatorname{sgn}(u_a)[\lvert u_a\rvert-d_{\rm loss}]_+ .
$$

For $V=12$, $d=4.5$ and $u_s=0.8$ V, the compensated drive is 4.5 V outside balance or 3.15 V inside. With positive polarity the latter rounds to 263 thousandths, giving 3.156 V acknowledged and 0.096 V effective. The empirical compensation and loss models are distinct.

## Wheel-rate and reaction estimates

Use [wheel-side constants](02-dynamics.md) $k,e,W,B_w$. The steady-current approximation gives a geared torque estimate. The wheel model omits the arm acceleration term present in the coupled simulation.

$$
\begin{aligned}
\hat\tau_j&=\frac{k}{\max(R,0.1)}(u_{{\rm eff},j}-e\hat\nu_j),\\
a_{\nu,j}&=\frac{\hat\tau_j-B_w\hat\nu_j}{\max(W,10^{-6})},\\
T_j&=B_w\hat\nu_j-2\hat\tau_j,\\
\hat\nu_{j+1}&=\operatorname{sat}_{35}(\hat\nu_j+h a_{\nu,j}),\\
\hat\phi_{j+1}&=\hat\phi_j+h\hat\nu_{j+1}.
\end{aligned}
$$

The newly acknowledged command belongs to the **next** interval. The just-observed arm displacement therefore pairs with $T_{j-1}$. A one-sample timing error can look like a motor scale error or a changing zero.

For the local observer, write $\ddot\theta=g_a\sin\theta+d_a$ and choose the terms below. The base damping is $b$, and $\omega_r$ is the prior corrected rate when available, otherwise the base rate. Passive tracking uses the kinematic rate.

| Situation | $g_a$ | $d_a$ |
|---|---|---|
| Powered LQR or swing-up with LQR | $\gamma_gG/J$ | $(\gamma_mT_{j-1}-b\omega_r)/J$ |
| Powered deadband | $G/J$ | $(T_{j-1}-b\omega_r)/J$ |
| Passive fast estimate, zero drive | $\gamma_gG/J$ | $-b\omega_r/J$ |

The multipliers start at 1. [Identification](13-identification.md) estimates them from nominal terms. The hardware torque fields both report $\hat\tau_j$. Hardware current, back EMF, wheel acceleration, energies and momentum have zero placeholders. In particular, zero displayed RMS power cannot establish zero electrical consumption. The hardware wheel angle accumulates without the simulation’s periodic wrap.

## Automatic breakaway and polarity estimates

The following thresholds describe the calibration experiment. The probe voltages bypass ordinary slew and deadzone remapping. The overall time allowance is 20 s.

1. **Detection.** Check magnet detection after 0.35 s. The separate weak and strong field flags describe signal quality. The gain indicator flags values below 30 or above 170.
2. **Breakaway.** The first probe is 2.6 V. Each attempt follows 0.16 s below 0.08 rad/s or a 1.4 s wait. A probe lasts 0.20 s followed by up to 0.12 s of observation. A displacement of at least 0.9° and peak speed of at least 0.25 rad/s together count as movement. After a miss, the next probe is 0.4 V higher, up to $\min(V-0.4,10.5)$ V.
3. **Sliding threshold.** If the first moving probe is $v_m$ and the last stuck one is $v_s$, estimate $v_{\rm static}=(v_s+v_m)/2$. With no stuck probe, use $[v_m-0.15]_+$. The empirical sliding deadzone is $\operatorname{clip}_{[0,\max(V-0.5,0.5)]}(0.85v_{\rm static})$.
4. **Polarity.** The same quiet test has a 1.2 s wait limit. A positive $\min(d+2.2,V)$ V pulse lasts 0.14 s, followed by 0.12 s observation. Positive logical drive should decrease tilt. A positive unwrapped displacement of at least 1.5° reverses the motor polarity convention.
5. **Hanging reference.** Excitation lasts 0.62 s with $-V\operatorname{sgn}(\omega_f)$ above 0.18 rad/s in magnitude and $+V$ otherwise. Fresh unforced swings determine [the hanging reference](10-encoder.md). Accept a valid estimate after 3.2 s with at least four cycle votes or 4.4 s with three. At 5.2 s any valid estimate suffices. Success sets a single 180° reference and clears earlier harmonics.

## Automatic zero and drift rules

A stable resting angle may differ from the gravity equilibrium. The following three procedures have different evidence requirements.

**Free-swing update.** With automatic hanging calibration enabled, a detected magnet, positive $J$ and disarmed motor, consider a downward consensus from at least two votes. Reconsider a prior candidate after a change of at least 0.25°. Let $\delta$ be the absolute shortest raw-angle difference from the current inverse-map prediction for hanging. Apply a single-point update for an uncalibrated map, $\delta>6^\circ$, or $\delta>0.8^\circ$ with neither harmonics nor an upright reference. Clear harmonics in the first two cases.

**Quiet connection.** A separate initial estimate uses 0.70 s of quiet readings with zero acknowledged drive, intervals of 0.5–25 ms and $\lvert\omega_f\rvert<0.04$. An uncalibrated map has $\lvert o\rvert<10^{-6}$ rad, no anchors and no active harmonics. Otherwise the angle must exceed 35° in magnitude and $\delta$ must exceed 8° with harmonics or an upright reference, or 1.5° without either. A fresh map or $\delta>8^\circ$ clears any harmonic correction.

**Optional slow drift.** This requires disarmed control, zero drive, a detected magnet without weak or strong flags, no anchors, no harmonics and fast zero tracking disabled. Over intervals of 0.5–20 ms require $\lvert\omega_f\rvert<0.06$ and $\lvert w(\theta-\pi)\rvert<6^\circ$. After one continuous second each qualifying reading updates $o^+=w(o+0.05w(\theta-\pi))$.

## Excursion and timing thresholds

Signed accumulated travel is $\Psi^+=\Psi+w(\theta_j-\theta_{j-1})$. Reversing motion unwinds this sum. Arming or starting automatic calibration sets a fresh reference.

| Condition | Effect in the model |
|---|---|
| Calibration excursion $\lvert\Psi\rvert\ge140^\circ$ | End calibration drive |
| Armed swing-up, $\lvert\Psi\rvert>190^\circ$ and $\Psi\omega_f>0$ | Request $V\operatorname{sgn}(\omega_f)$ to oppose further travel |
| Armed excursion $\lvert\Psi\rvert\ge260^\circ$ | Disable drive |
| Invalid reading or age over 20 ms in a local-estimator mode | Discard the balance estimate until fresh data |
| More than ten consecutive invalid records | Disable drive |
| Active duty without a new drive command for over 400 ms | Motor watchdog requests stop |

These are thresholds in the project. They do not measure actual cable tension, winding temperature or available braking torque.

[Guide](README.md) · [Previous](11-full-turn-calibration.md) · [Next](13-identification.md)
