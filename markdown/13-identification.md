# Identifying motor and gravity scales from motion

Differentiating a quantized angle twice magnifies count noise by roughly $1/h^2$. The alternative here fits curvature to displacement and compares it with the double integrals of the model terms. All terms receive the same time weighting, including under irregular sampling.

## A window of relative motion

For elapsed intervals $h_j$ and wrapped angle increments $\delta_j$, define $t_0=y_0=0$ and

$$
t_j=t_{j-1}+h_j,\qquad
y_j=y_{j-1}+\delta_j,\qquad
y_{m,j}=y_{j-1}+\delta_j/2 .
$$

Suppose the arm obeys $\ddot y=\gamma_g g(t)+\gamma_m m(t)-\beta\dot y$. The nominal gravity and motor accelerations for identification are

$$
g_j=\frac GJ\sin(\theta_{j-1}+\delta_j/2),\quad
m_j=\frac{T_{j-1}}J,\quad
\beta=\frac bJ .
$$

Here $T_{j-1}$ is the [previous nominal motor reaction](12-hardware.md). The multipliers are dimensionless. They absorb mismatches in the assumed gravity, inertia and motor response. These observations alone cannot separate every individual physical parameter.

For a piecewise constant acceleration sequence $a_j$, define $\mathcal I_2[a]$ by its exact displacement over each interval, starting from $p_0=v_0=0$.

$$
p_j=p_{j-1}+h_j v_{j-1}+\tfrac12 h_j^2a_j,\qquad
v_j=v_{j-1}+h_j a_j,\qquad \mathcal I_2[a]_j=p_j .
$$

Apply this to $g$, $m$ and the midpoint displacement $y_m$. Because $y(0)=0$, integrating the viscous term twice gives $-\beta\int_0^t y(s)\,ds$. Its numerical contribution is

$$
d_j=-\beta\sum_{l=1}^j h_l y_{m,l}.
$$

The corrected displacement $y-d$ contains the gravity and motor terms plus an unknown linear contribution from starting velocity.

## Remove offset and initial velocity

Fit $t^2$ to a straight line and keep the residual. Let $S_k=\sum_j t_j^k$ and $N$ count all sample times **including the origin**.

$$
a=\frac{S_3-S_1S_2/N}{S_2-S_1^2/N},\qquad
b_0=\frac{S_2-aS_1}{N},\qquad
q_j=t_j^2-at_j-b_0 .
$$

By least-squares orthogonality $\sum q_j=\sum q_j t_j=0$. Define a curvature projection

$$
\mathcal P(z)=
\frac{\sum_j q_j z_j}{\tfrac12\sum_j q_j t_j^2}
=\frac{\sum_j t_j^2 z_j-a\sum_j t_jz_j-b_0\sum_j z_j}
{\tfrac12(S_4-aS_3-b_0S_2)} .
$$

For any $z(t)=z_0+v_0t+\frac12 a_0t^2$, the constant and linear terms vanish, leaving $\mathcal P(z)=a_0$. This identity holds for uneven timestamps. For time-varying acceleration, $\mathcal P(\mathcal I_2[a])$ is a weighted estimate over the window.

The window yields three comparable accelerations and a displacement correction

$$
Y=\mathcal P(y-d),\quad
G_w=\mathcal P(\mathcal I_2[g]),\quad
M_w=\mathcal P(\mathcal I_2[m]),\quad
A_y=y_{\rm end}-\mathcal P(\mathcal I_2[y_m]).
$$

The fourth quantity converts a mean tilt back to the current tilt in [fast zero tracking](14-upright-zero.md). It has angular units because its input to double integration is displacement.

**Check by hand.** Take equally spaced times $0,h,2h$. The residual is proportional to $(1,-2,1)$. The projection becomes $(z_0-2z_1+z_2)/h^2$. Longer windows use more than three counts to estimate the same curvature.

## Which observations carry information?

Normal motion supplies samples without dedicated excitation pulses. Each window must cover at least 0.14 s and six intervals. Remove old intervals only while the remaining span still covers the target. For identification, completed windows do not overlap.

- Use detected magnet, positive inertia, enabled collection and an unchanged calibration offset over each interval.
- Reject $h$ outside 0.5–20 ms or $\lvert\delta\rvert>18h+0.006$ rad.
- Break the window when $\lvert\delta-\delta_{\rm old}h/h_{\rm old}\rvert>0.008+200h(h+h_{\rm old})$. This compares displacements at matching durations.
- Discard a completed window if $\lvert G_w\rvert+\lvert M_w\rvert<0.8$ rad/s². Keep the most recent 160 informative windows.

A sample gap breaks the current integration. Changes of calibration, motor or sensor sign, collection status or plant parameters can invalidate the fit history. At least 24 retained windows are necessary.

## Two-parameter least squares

For each retained window $j$, abbreviate $(G_w,M_w,Y)$ as $(g_j,m_j,y_j)$. Reserve every fourth window, starting with the fourth, for validation. On the other windows fit $y_j\simeq\gamma_g g_j+\gamma_m m_j$ without a constant.

Let $S_{uv}=\sum_{\rm train}u_j v_j$. The normal equations and determinant are

$$
\begin{bmatrix}S_{gg}&S_{gm}\\S_{gm}&S_{mm}\end{bmatrix}
\begin{bmatrix}\gamma_g\\\gamma_m\end{bmatrix}
=\begin{bmatrix}S_{gy}\\S_{my}\end{bmatrix},
\qquad D=S_{gg}S_{mm}-S_{gm}^2 .
$$

Require $S_{gg}\ge30$, $S_{mm}\ge15$ and $D\ge0.08S_{gg}S_{mm}$. The determinant ratio is $1-\cos^2\alpha$ for the angle between the two data columns. Nearly parallel or opposite columns cannot distinguish motor response from gravity, even with large signals.

$$
\gamma_g=\frac{S_{mm}S_{gy}-S_{gm}S_{my}}D,\qquad
\gamma_m=\frac{S_{gg}S_{my}-S_{gm}S_{gy}}D .
$$

On the reserved windows compute

$$
\begin{aligned}
E_v&=\sum_{\rm val}(y_j-\gamma_g g_j-\gamma_m m_j)^2,\\
P_y&=\sum_{\rm val}y_j^2,\quad P_m=\sum_{\rm val}m_j^2,\\
S_v&=1-E_v/\max(P_y,10^{-9}).
\end{aligned}
$$

The reported percentage is $100S_v$. The denominator uses raw signal energy without subtracting the mean, so this differs from centered $R^2$. A poor prediction can give a negative score.

All of the following must hold together for the fit to qualify.

$$
0.5\le\gamma_g\le1.5,\qquad
0.4\le\gamma_m\le2,\qquad
S_v>0.8,\qquad P_m>3,\qquad E_v<0.35P_m .
$$

The last two tests protect against a high overall score explained almost entirely by gravity. The fitted scales are candidates for the hardware observer. Accepting them changes the gravity and reaction estimates. The swing-up energy calculation also uses the gravity scale. The physical $J$, $W$, $G$ and motor constants remain unchanged.

[Guide](README.md) · [Previous](12-hardware.md) · [Next](14-upright-zero.md)
