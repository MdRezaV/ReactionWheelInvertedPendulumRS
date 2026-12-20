# How automatic tuning ranks a controller

The tuner minimizes a score over nonlinear [RK5 trajectories](03-simulation.md). Balance and swing-up have different trials and costs. Scores compare candidates for the same task and initial conditions.

## Three balance trials

Let $\theta_0$ be the requested initial angle, 5° if unspecified. Each trial lasts 3 s, with $\lfloor3/h\rfloor$ steps and $\omega=\phi=i=0$ initially. The trial costs add with equal weight.

| Trial | Initial tilt | Initial relative wheel rate |
|---|---:|---:|
| Primary | $\theta_0$ | 0 |
| Larger tilt | $\min(2\theta_0,0.4\pi)$ | 0 |
| Spinning wheel | $\theta_0$ | 5 rad/s |

The larger-angle cap is one-sided. For negative requests the formula still takes the minimum. The plotted response samples the primary trial every tenth step. The cost uses all the steps, including the other two trials.

Let $N_\times$ count strict sign reversals $\theta_{j-1}\theta_j<0$ among pre-step angles. A sample at exactly zero creates no reversal. Let $\mathbf 1\{P\}$ equal one when $P$ holds and zero otherwise. For a completed trial,

$$
\begin{aligned}
J_b={}&h\sum_j(t_j\lvert\theta_j\rvert+10^{-3}u_j^2)\\
&+5[N_\times-1]_+\\
&+50\mathbf 1\{\lvert\theta_f\rvert>0.05\}
+50\mathbf 1\{\lvert\nu_f\rvert>10\}.
\end{aligned}
$$

The first term is the integral of time-weighted absolute error with a voltage-effort penalty. A late error matters more than an equal early error. The first crossing is free. Persistent oscillations, residual tilt and stored wheel speed carry separate costs.

At a pre-step tilt beyond $\pi/2$ or a nonfinite ensuing state, keep the accumulated running score and add $10^4(1+(3-t_j)/3)$. Earlier falls cost more. Invalid initial models or failed LQR designs receive $10^4$ per trial. These trials evaluate the bounded PID or LQR voltage directly, without the common simulation speed cutoff.

## One swing-up trial

The duration is 8 s. If the requested angle has magnitude at most $\pi/2$, the initial angle becomes $\pi-0.05$ rad. Otherwise the trial uses the request. All other states start at zero. The [hybrid controller](06-swing-up.md) retains its own speed and braking rules.

Define the running effort and wheel penalty

$$
J_0=h\sum_j\left(10^{-3}u_j^2+2[\lvert\nu_j\rvert-\Omega]_+\right).
$$

A successful hold begins at $t_s$ when $\lvert\theta\rvert<0.1$ rad and $\lvert\omega\rvert<0.5$ rad/s. Both conditions must persist through a sample $t_c$ with $t_c-t_s\ge0.3$ s. An interrupted attempt starts again. Once confirmed, the first $t_s$ stays fixed.

$$
J_{\rm success}=J_0+5t_s+
h\sum_{t_j>t_c}(t_j-t_s)\lvert\theta_j\rvert+
50\mathbf 1\{\lvert\nu_f\rvert>10\}.
$$

The time penalty uses the beginning of the hold. The post-capture error sum begins after confirmation. A later departure increases that sum but does not revoke the success. If no hold succeeds,

$$
J_{\rm miss}=J_0+10^4+50h\sum_j(1-\cos\theta_j).
$$

The shaping term ranges from 0 upright to 2 hanging and is continuous across the angle cut. It distinguishes failed attempts that approached the top from those that stayed low. A nonfinite state, invalid model or failed initial LQR design instead gives $10^4$ directly. That flat penalty can be smaller than the score of a completed miss.

## Multiplicative coordinate search

Start PID gains and swing parameters at their selected values. For LQR targets start from [Bryson weights](04-balance.md) with $r=1$. The search varies only the four state weights on the LQR side. In a hybrid it varies the swing quantities first and the balance quantities afterward.

| Search order within each group | Lower bound | Upper bound |
|---|---:|---:|
| Swing wheel limit $\Omega$ (rad/s) | 5 | 200 |
| Capture angle $a$ (rad) | 0.05 | 0.5 |
| Capture rate $v$ (rad/s) | 0.2 | 3 |
| Energy gain for non-PFL methods | 0.1 | 20 |
| PFL proportional gain | 0.5 | 100 |
| PFL rate gain | 0.1 | 50 |
| PID $K_p,K_i,K_d$ | 0 | 1000 |
| LQR $q_\theta,q_\omega,q_\nu,q_i$ | 0 | 200000 |

Partial feedback linearization (PFL) uses its two gains in place of the energy gain. The turning-point method also receives the energy-gain search coordinate, although its pulse law does not use it. Changing that coordinate alone cannot improve a deterministic turning-point trial.

For coordinate value $p$ and lower bound $l$, a candidate is $p'=\max(l,fp)$. Skip values above the upper bound or with $\lvert p'-p\rvert<10^{-15}$. The factor sequence for PID and both hybrid targets is

$$
(0.25,0.5,0.75,1.25,1.5,2,3,5).
$$

Pure LQR adds 0.1 at the start and 10 at the end. Each strict improvement immediately becomes the basis for the next factor. Thus two accepted factors of 1.5 and 2 multiply the original value by 3. A zero initial gain with zero lower bound stays zero under every multiplicative trial.

Stop after a complete pass without improvement or after ten passes. The result is the best tested candidate for these scenarios. The finite set of directions and initial states gives no global optimality or recovery guarantee. The [recovery map](08-analysis.md) tests a wider set of initial conditions.

[Guide](README.md) · [Previous](08-analysis.md) · [Next](10-encoder.md)
