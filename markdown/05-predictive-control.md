# Predicting a voltage-limited trajectory

Model predictive control (MPC) chooses a sequence of future voltages for the [linearized plant](04-balance.md). It applies the first voltage and predicts again at the next control sample. This makes the voltage limit part of the optimization.

## Prediction interval and horizon

Let $N$ be the number of predictions and $\Delta$ their spacing. The reference horizon is $20\times0.01=0.20$ s. The allowed request is $2\le N\le60$ and $\Delta>0$. The effective design clips $N$ to $[5,40]$ and $\Delta$ to $[0.002,0.05]$ s. The control sample $h$ can be much shorter than $\Delta$.

For a constant voltage over one prediction interval,

$$
x_{j+1}=A_dx_j+B_du_j,\qquad
A_d=\exp(A\Delta),\qquad B_d=\int_0^\Delta\exp(At)B\,dt.
$$

The electrical pole can make $\lVert A\Delta\rVert_F$ large. Choose the smallest $s\ge0$ with $\lVert A\rVert_F\Delta/2^s\le0.25$, stopping at 16 halvings. For $\delta=\Delta/2^s$ use the two related series

$$
A_\delta\simeq\sum_{j=0}^6\frac{(A\delta)^j}{j!},\qquad
B_\delta\simeq\delta\sum_{j=0}^6\frac{(A\delta)^j}{(j+1)!}B.
$$

Two equal intervals with the same input give $A_{2\delta}=A_\delta^2$ and $B_{2\delta}=(I+A_\delta)B_\delta$. Repeating this doubling $s$ times avoids a direct inverse of $A$ and keeps the initial series argument small.

## Eliminate the predicted states

Stack $X=(x_1^\top,\dots,x_N^\top)^\top$ and $U=(u_0,\dots,u_{N-1})^\top$. Substituting the recurrence gives $X=S_x x_0+S_u U$ with

$$
S_x=\begin{bmatrix}A_d\\A_d^2\\\vdots\\A_d^N\end{bmatrix},
\qquad
S_u=\begin{bmatrix}
B_d&0&\cdots&0\\
A_dB_d&B_d&\cdots&0\\
\vdots&\vdots&\ddots&\vdots\\
A_d^{N-1}B_d&A_d^{N-2}B_d&\cdots&B_d
\end{bmatrix}.
$$

In block row $j=1,\ldots,N$, column $l=0,\ldots,N-1$ contributes $A_d^{j-1-l}B_d$ when $l<j$ and zero otherwise. A future command cannot affect an earlier state.

Use the same $Q$ as LQR and $r_m=\max(r,10^{-6})$. The terminal penalty $P$ comes from the continuous Riccati equation with $r_m$. If that solve fails, $P=10Q$.

$$
\bar Q=\operatorname{diag}(\underbrace{\Delta Q,\dots,\Delta Q}_{N-1},P),
\qquad \bar R=\Delta r_m I_N .
$$

The terminal state receives $P$ alone. The running costs scale with time. Substitute for $X$ in $\frac12(X^\top\bar QX+U^\top\bar RU)$ and discard the term independent of $U$.

$$
\begin{aligned}
H_0&=S_u^\top\bar Q S_u+\bar R,\qquad H=\tfrac12(H_0+H_0^\top),\\
F&=S_u^\top\bar Q S_x,\\
\min_{\lvert u_j\rvert\le V}\quad &\tfrac12 U^\top H U+(Fx_0)^\top U .
\end{aligned}
$$

The problem now has $N$ scalar unknowns. The only hard constraints in this prediction are the voltage bounds. Wheel speed and current carry quadratic penalties. The separate [wheel-speed guard](04-balance.md) can still suppress the applied command.

## Accelerated projected gradient

For the quadratic objective the gradient is $HY+Fx_0$. An upper bound on the largest eigenvalue of the symmetric Hessian is the largest absolute row sum

$$
L_H=\max_j\sum_l\lvert H_{jl}\rvert .
$$

This bound gives a step size without requiring an eigendecomposition. An invalid linear model or nonpositive or nonfinite bound gives zero command.

Shift the previous sequence left one position, repeat its last entry and clip each entry to $[-V,V]$. This warm start uses the previous plan’s second move as the first guess. A fresh plan starts at zero. Set $Y_0=U_0$ and $t_0=1$, where subscripts now count optimization iterations.

$$
\begin{aligned}
U_{j+1}&=\operatorname{sat}_V\left(Y_j-\frac{HY_j+Fx_0}{L_H}\right),\\
t_{j+1}&=\frac{1+\sqrt{1+4t_j^2}}2,\\
Y_{j+1}&=U_{j+1}+\frac{t_j-1}{t_{j+1}}(U_{j+1}-U_j).
\end{aligned}
$$

This accelerated scheme uses the fast iterative shrinkage-thresholding algorithm (FISTA) with projection onto the voltage box. The extrapolated $Y$ may leave the box. Every projected $U$ is feasible. The first entry after 25 iterations is an approximate constrained control, with no convergence tolerance implied by that fixed count.

**Numerical check.** With the benchtop, stored weights, $x_0=(0.05,0,0,0)^\top$ and a fresh 20-step plan, the first voltage is about 8.26087 V. The first unconstrained LQR request for that state exceeds 12 V.

[Guide](README.md) · [Previous](04-balance.md) · [Next](06-swing-up.md)
