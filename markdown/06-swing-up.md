# Raising the arm and catching it

Swing-up needs enough arm energy to reach the top, low enough arrival speed for balance, and wheel-speed capacity for the catch. These three goals explain the separate pumping, braking and tapering rules.

## Energy available to the arm

Use $J=I_p+m_w\ell^2=M_{11}-M_{12}$ and $G_s=G\,\operatorname{clip}_{[0.5,1.5]}(\gamma_g)$, where $\gamma_g$ is the gravity multiplier, initially 1. This multiplier changes the swing-up estimate even in simulation. The physical plant still uses $G$.

$$
E_p=\tfrac12J\omega^2+G_s(\cos\theta-1),\qquad
\Delta E=-E_p .
$$

This energy omits $\tfrac12W(\omega+\nu)^2$. A fast wheel can give high total [mechanical energy](02-dynamics.md) while the arm still lacks the height to reach upright. The bottom at rest has deficit $2G_s$. Solving $E_p=0$ gives the ideal coasting speed

$$
v_b(\theta)=\sqrt{\frac{2G_s(1-\cos\theta)}{J}}.
$$

At the bottom the printed reference needs about 15.43 rad/s in this lossless estimate. Along the actual simulated trajectory,

$$
\dot E_p=\omega\left[(G-G_s)\sin\theta+\tau_d-b\omega+B_w\nu-2ki\right].
$$

For positive $\omega$, positive current removes arm energy through the last term. The signs explain why a braking voltage can have the same sign as the arm rate. Back EMF and inductance can delay the desired current.

## Which law has priority?

Use $a$ for the capture half-angle, $v$ for the capture speed, $\Omega$ for the wheel-speed limit and $V$ for the voltage limit. Defaults are $a=0.35$ rad, $v=2$ rad/s and $\Omega=34.56$ rad/s. Write $C(x)=\operatorname{clip}_{[0,1]}(x)$, $p=\lvert\theta\rvert$, $q=\lvert\omega\rvert$, $s=\lvert\nu\rvert$, and $u_b=V\operatorname{sgn}(\omega)$ for full braking.

The following decisions use the first applicable rule.

1. **Overspeed.** The swing-up law itself returns zero for $s>1.5\Omega$. Normal simulation already blocks any controller at $s>\Omega$. The distinction matters in [tuning trials](09-tuning.md), which evaluate swing-up directly.
2. **Capture.** A hybrid switches to its LQR or PID law when $p<a$ **and** $q<v$. It rechecks both strict inequalities each sample. There is no separate release threshold. Pure swing-up has no balancing law.
3. **Excess energy.** Except for partial feedback linearization, when $E_p>0$ and $q>v$, use $u_b\min(1,0.3+(q-v)/\max(v,0.5))$.
4. **Rapid passage near the top.** For any method, when $p<3a$ and $q>2v$, use $u_b\min(1,0.5+(q-2v)/\max(v,0.5))$.
5. **No wheel capacity.** At $s\ge\Omega$, return zero.
6. **Ordinary swing.** Evaluate one of the three methods below. Apply the two final fades only to this branch.

The angle fade equals $p/\max(a,10^{-9})$ inside $p<a$ and 1 elsewhere. The wheel fade is $C((\Omega-s)/(0.2\Omega))$. Multiply the method’s bounded output by both. The wheel fade starts at 80% of the limit. The earlier capture and brake commands bypass these fades.

## Energy pumping

With gain $k_E=1.2$ and $\Delta E\ge0$, the voltage depends on **relative wheel rate**.

$$
u_0=-k_E\Delta E\,\nu+\begin{cases}
0.3V\,d & s<0.5,\\
0 & s\ge0.5,
\end{cases}\qquad
d=\begin{cases}
\operatorname{sgn}(\sin\theta)&\lvert\sin\theta\rvert>10^{-6},\\
1&\text{otherwise}.
\end{cases}
$$

The excitation breaks the zero-speed equilibrium. At an exact bottom start it supplies $+3.6$ V with the reference motor. Apply a method-specific fade before clipping

$$
u_E=\operatorname{sat}_V\left(u_0\, C\left(\frac{\Omega-s}{0.4\Omega}\right)\right).
$$

This first fade starts at 60%. At $s=0.9\Omega$ its factor is 0.25 and the common factor is 0.5. If clipping is inactive and the arm is outside the angle fade, one eighth of $u_0$ remains.

For $\Delta E<0$, if an earlier brake has not taken priority, use a rate-proportional torque target and the steady-current voltage estimate

$$
\tau_* = 0.8 k_E\min\left(4,1+\frac{\lvert\Delta E\rvert}{\max(G,10^{-6})}\right)\omega,
\qquad u_E=\operatorname{sat}_V(R\tau_*/k+e\nu).
$$

The normalization here uses the nominal $G$. These are empirical gains across two different laws. They do not imply monotone energy convergence.

## Partial feedback linearization

Partial feedback linearization (PFL) chooses an arm acceleration, estimates a compatible wheel acceleration and converts the required torque to voltage. It then modifies that voltage to avoid a fast arrival.

### Break a bottom stall

The stall region requires $\lvert\sin\theta\rvert<0.18$, $p>\pi-0.18$ and $q<0.35$. Count successive evaluations in this region, starting with positive drive direction. Outside it the count returns to zero. At count 160 or when $s>0.4\Omega$ inside the region, reverse the drive direction and set the count to 2. At count 2 or above the method requests full voltage in that direction. This timing is in evaluations, so 160 uninterrupted evaluations last 0.16 s at 1 ms.

### Shape acceleration with the energy deficit

Define $G_0=\max(G_s,10^{-6})$, $d_E=C(-E_p/(2G_0))$. With $k_p=5$, $k_d=2$,

$$
\alpha_*=k_d\omega(0.25+0.75d_E)-k_p\sin\theta(1-d_E).
$$

When the deficit is large the positive rate term reinforces motion. As the deficit shrinks the restoring term grows. The approximate inverse uses

$$
\beta_*=\frac{G_s\sin\theta-M_{11}\alpha_*}{M_{12}},\quad
\tau_{m,*}=\frac{M_{12}\alpha_*+M_{22}\beta_*}{n},\quad
u=\frac{R\tau_{m,*}}{K_t}+e\nu .
$$

For $\lvert M_{12}\rvert<10^{-12}$ the inverse gives way to zero voltage. Substituting $M_{12}=M_{22}=W$ gives $n\tau_{m,*}=G_s\sin\theta-J\alpha_*$. This simplified inverse omits friction, current transients and the direct reaction term in the first plant row. It is an approximate feedforward law.

### Reduce drive, then brake

Let $u_e=\operatorname{sat}_V(e\nu)$ be the nominal voltage for zero steady current within the supply range. The three corrections below act successively on $u$.

1. On a climb toward upright ($\theta\omega<0$) with $p<1.65$, compare $q$ with $0.85v_b+0.20$. For positive excess $x=q-(0.85v_b+0.20)$, reduce pumping first and blend in braking.

$$
\begin{aligned}
f&=C((1.65-p)/0.35),\qquad m=C(1-x/0.22),\\
b_f&=C((x-0.15)/0.80),\\
u_d&=u_e+(u_b-u_e)b_f+(u-u_e)m,\\
u&\leftarrow u+f(u_d-u).
\end{aligned}
$$

2. When $E_p>0$ and either $\theta\omega<0$ or $p>1$, allow some excess energy lower down. Blend the remainder into full braking.

$$
E_{\min}=0.12G_s C((p-1.35)/1.2),\qquad
u\leftarrow u+(u_b-u)C\left(\frac{E_p-E_{\min}}{0.28G_0}\right).
$$

3. Reserve wheel speed for capture. Let $s_h=\max(0.24\Omega,5)$. For $p<0.42$, $s>s_h-3$ and $u\nu>0$, attenuate only the difference from $u_e$.

$$
f_a=C((0.42-p)/0.12),\quad m_h=C((s_h-s)/3),\quad
u\leftarrow u_e+(u-u_e)[1-f_a(1-m_h)].
$$

Finally bound $u$ to $\pm V$ before the common fades. Centering the blend on back EMF avoids treating zero volts as zero torque on a spinning motor.

## Turning-point impulses

A turning point requires $\omega_{\rm old}>0,\ \omega\le0$ or $\omega_{\rm old}<0,\ \omega\ge0$. Starting at exactly zero rate alone does not count. For a crossing with $p>0.05$ and $\Delta E>0$, choose

$$
u_{\rm pulse}=V\operatorname{sgn}(\theta),\qquad
N_{\rm pulse}=\max(1,\lfloor T_{\rm pulse}/h\rfloor).
$$

The crossing sample counts toward the pulse. A qualifying crossing with no deficit cancels it. During a pulse, $s>0.9\Omega$ cancels the remaining drive. Otherwise each evaluation uses one pulse sample until the count expires. Between impulses the requested voltage is zero.

At $T_{\rm pulse}=0.05$ s and $h=1$ ms the nominal pulse lasts 50 evaluations. The pulse uses full supply magnitude before fades. The separate zero-velocity gain setting of 8 does not scale that magnitude. Only a change of sign, the energy test, duration and the common limits affect this method.

[Guide](README.md) · [Previous](05-predictive-control.md) · [Next](07-observers.md)
