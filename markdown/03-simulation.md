# How a sampled experiment evolves

The controller chooses a voltage once per step of length $h$. Both integration methods hold voltage and disturbance torque constant over that step. They differ in how they treat gravity and the much faster electrical transient.

## Angles, limits and time

Use the following operations throughout the guide.

$$
\begin{aligned}
\operatorname{clip}_{[a,b]}(x)&=\min(b,\max(a,x)),\\
\operatorname{sat}_a(x)&=\operatorname{clip}_{[-a,a]}(x),\qquad
C(x)=\operatorname{clip}_{[0,1]}(x),\\
[x]_+&=\max(x,0),\qquad
w(x)=((x+\pi)\bmod 2\pi)-\pi .
\end{aligned}
$$

The modulo has a nonnegative remainder. After each full step, $\theta,\phi$ wrap to $[-\pi,\pi)$. Rates stay continuous across that cut. The signed degree display chooses $+180^\circ$ at the half-turn. The shortest signed displacement is $w(\theta_2-\theta_1)$, equivalently $\operatorname{atan2}(\sin\Delta,\cos\Delta)$ up to the half-turn tie. For example, 179° to −179° is a forward 2° turn.

The electrical constraint is $0<h\le10L/R$. With the reference motor the upper bound is 4.1667 ms. The nominal step is 1 ms. A smaller step also shortens the control hold, so changing $h$ can alter the closed-loop trajectory even with exact integration.

## Disturbances and saturation

Let $t$ be simulation time, $A$ amplitude, $f$ frequency in Hz, $d$ duty fraction and $p=ft-\lfloor ft\rfloor$. Each disturbance contributes either volts or N·m.

| Signal | Instantaneous value |
|---|---|
| Constant | $A$ |
| Sine | $A\sin(2\pi ft)$ |
| Pulse | $A$ when $p<d$, otherwise zero |
| Sawtooth | $A(2p-1)$ |
| Gaussian | $\mu+\sigma Z$ |

For independent uniform draws $U_1,U_2$ in $[0,1)$, the Box–Muller transform gives the Gaussian sample

$$
Z=\sqrt{-2\ln\max(U_1,10^{-12})}\cos(2\pi U_2).
$$

The floor prevents $\ln 0$. The noise scale is per draw. Periodic phases follow absolute simulation time, including when a disturbance starts partway through a run. A duration of $N>0$ steps lasts $Nh$, and zero duration means continuous application.

$$
u=\operatorname{sat}_V\left(u_c+\sum_j d_{V,j}\right),\qquad
\tau_d=\sum_j d_{\tau,j}.
$$

The controller already limits $u_c$. An added voltage can still drive the motor when feedback commands zero. Recorded simulation voltages below $10^{-8}$ V in magnitude read as zero. The physical integration uses the clipped value.

**Kick example.** The two directions use $\pm0.6$ N·m for 60 steps. At 1 ms the angular impulse is $\pm0.036$ N·m·s. The isolated direct contribution to $\Delta\omega$ is impulse divided by $J$, about $\pm0.686$ rad/s for the benchtop. Gravity, motor action and drag also act during those 60 ms.

## Fast propagation with midpoint gravity

Only the sine of the tilt makes the [plant](02-dynamics.md) nonlinear. Predict the midpoint tilt and freeze the combined torque for one step.

$$
\theta_m=\theta+\tfrac12 h\omega,\qquad
q=G\sin\theta_m+\tau_d .
$$

Introduce two constant coordinates $\dot q=\dot u=0$. For $z=(\theta,\omega,\phi,\nu,i,q,u)^\top$ the frozen system has $\dot z=Fz$. Its nonzero rows follow directly from the equations of motion.

$$
F=\begin{bmatrix}
0&1&0&0&0&0&0\\
0&-b/J&0&B_w/J&-2k/J&1/J&0\\
0&0&0&1&0&0&0\\
0&b/J&0&-B_w(1/W+1/J)&k(1/W+2/J)&-1/J&0\\
0&0&0&-e/L&-R/L&0&1/L\\
0&0&0&0&0&0&0\\
0&0&0&0&0&0&0
\end{bmatrix}.
$$

Then $z^+=\exp(hF)z$. The $\theta$ and $\phi$ columns of this exponential are identity columns. This leaves a five-by-five map from $(\omega,\nu,i,q,u)$ to $(\Delta\theta,\omega^+,\Delta\phi,\nu^+,i^+)$. Add the two increments to the previous angles before wrapping.

The exponential solves the frozen linear system exactly in exact arithmetic. The midpoint approximation still introduces gravity error. Freezing gravity at the predicted midpoint captures its first-order change over the step without freezing wheel speed or current.

## Fifth-order Runge–Kutta reference

To resolve the electrical transient, divide the control interval into

$$
m=\operatorname{clip}_{[1,10]}\left(\left\lceil h/\tau_e\right\rceil\right),
\qquad \delta=h/m.
$$

At 1 ms with the reference motor, $m=3$. For each subinterval use the full nonlinear derivative $f(s)$ with held $u,\tau_d$. The six slopes include gravity at their own angles.

$$
\begin{aligned}
k_1&=f(s),\\
k_2&=f(s+\delta k_1/4),\\
k_3&=f(s+\delta(k_1+k_2)/8),\\
k_4&=f(s+\delta(k_3-k_2/2)),\\
k_5&=f(s+\delta(3k_1+9k_4)/16),\\
k_6&=f(s+\delta(-3k_1+2k_2+12k_3-12k_4+8k_5)/7),\\
s^+&=s+\frac{\delta}{90}(7k_1+32k_3+12k_4+32k_5+7k_6).
\end{aligned}
$$

The substeps refine the trajectory without adding feedback measurements. Both the [recovery map](08-analysis.md) and [automatic tuning](09-tuning.md) use this reference method. To compare solvers, use the same $h$ and compute $\lvert w(\theta_{\rm fast}-\theta_{\rm RK5})\rvert$ at equal times.

## Sampling and controlled comparisons

At playback multiplier $a\in[0.001,10]$, elapsed wall time $\Delta t$ adds simulated seconds to a fractional remainder $r$.

$$
T=r+a\,\operatorname{clip}_{[0,0.1]}(\Delta t),\quad
n=\lfloor T/h\rfloor,\quad r^+=T-nh .
$$

At most 1,000 whole steps advance per interval. Any excess whole steps drop out. Retaining $r^+$ prevents slow playback from losing fractional steps. Live records use stride $\max(1,\operatorname{round}(0.004/h))$ and include the last partial group. Thus a 19 ms interval at 1 ms can yield times 4, 8, 12, 16 and 19 ms. Summary statistics weight those records equally.

The comparison trajectory starts at the configured initial state. It has its own feedback history and shares the same disturbance draws. It uses its own true state even when the main run uses [estimated feedback](07-observers.md). Its reported voltage includes disturbances before the final plant clipping. Reset both together for matched initial conditions.

For a preview of duration $T$, the step count is $N=\min(20000,\operatorname{round}(T/h))$. The preview includes the initial state, then takes a sample every $\max(1,\lceil N/500\rceil)$ steps and includes the endpoint. Its time span can be less than $T$ when the step cap binds.

A manual release prescribes a new state. In screen coordinates with downward $y$, the pointer angle is $\operatorname{atan2}(x-x_p,y_p-y)$ plus the initial grasp offset. For consecutive angles separated by $\Delta t$ seconds the release-rate estimate is

$$
\omega^+=\operatorname{sat}_{20}\left(0.6\omega+
0.4\frac{\operatorname{atan2}(\sin\Delta\theta,\cos\Delta\theta)}
{\max(\Delta t,0.001)}\right).
$$

The estimate starts at zero. Cancellation or more than 85 ms without movement gives zero release rate. The held state preserves $\phi$ and clears $\nu,i$. This deliberate state change can add or remove energy independently of the motor.

[Guide](README.md) · [Previous](02-dynamics.md) · [Next](04-balance.md)
