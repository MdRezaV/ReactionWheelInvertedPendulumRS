# Spatial geometry, projections and plot scales

The shape of the printed assembly and the state of the moving pendulum answer different questions. Spatial dimensions here are in millimeters. The [dynamics](02-dynamics.md) use meters and can describe a different arm length from the one shown.

## Rigid rotations and tangents

Let $\ell_d=130.18591856$ mm denote the distance between the printed bores. In a rightward and upward plane, a positive tilt turns the arm clockwise. Use the rotation

$$
R(a)=\begin{bmatrix}\cos a&\sin a\\-\sin a&\cos a\end{bmatrix}.
$$

The arm tip is $R(\theta)(0,\ell_d)^\top$. A point $\mathbf p$ fixed on the wheel relative to its center has global position

$$
\mathbf p_g=R(\theta)(0,\ell_d)^\top+R(\theta+\phi)\mathbf p .
$$

Since $R(\theta)R(\phi)=R(\theta+\phi)$, the inertial spin rate is $\omega+\nu$. This same identity accounts for the kinetic-energy cross term. In downward-positive drawing coordinates, a radial point and tangent are

$$
\mathbf p(a,r)=(r\sin a,-r\cos a),\qquad
\frac{\partial\mathbf p}{\partial a}=r(\cos a,\sin a).
$$

The unit tangent dotted with the unit radius is zero. The flat velocity arrow uses $7\omega(\cos\theta,\sin\theta)$ and the spatial view projects $8\omega(\cos\theta,-\sin\theta)$ in the upward-positive plane. The spatial arrow appears above 0.005 rad/s in magnitude. These lengths emphasize direction. Physical tip speed is $\ell\lvert\omega\rvert$ in m/s.

The wheel-torque arc spans $\operatorname{sat}_6(5\tau)$ radians for $\lvert\tau\rvert>0.001$ N·m. The energy and voltage indicators use $\operatorname{sat}_1(E/(2G))$ and $\operatorname{sat}_1(u/V)$. The entire drop from upright to hanging corresponds to one negative energy scale.

## Recover a point from a flat projection

For a drawing of width $W_d$, height $H_d$ and zoom $z$, the pivot and scale are

$$
(c_x,c_y)=\left(\frac{W_d}{2},\frac{H_d+45}{2}\right),\qquad
s=z\max\left(0.1,\min\left(\frac{H_d-105}{483},\frac{W_d-50}{480}\right)\right).
$$

For a point $(x,y)$, subtract the pivot and divide by $s$ to obtain $(u,v)$. The inverse rotation gives arm-local coordinates

$$
a=u\cos\theta+v\sin\theta,\qquad
b=-u\sin\theta+v\cos\theta.
$$

The wheel region satisfies $a^2+(b+\ell_d)^2<70^2$. The arm approximation uses $\lvert a\rvert<20$ and $-\ell_d<b<94$. The polar angle itself is $\operatorname{atan2}(x-c_x,c_y-y)$. The [release-rate calculation](03-simulation.md) takes its shortest angular increments.

## Perspective and inverse projection

Let $A$ be azimuth, $B$ elevation, $z$ zoom and $s$ the separation fraction from 0 to 1. The reference viewing angles in degrees are

| View | $A$ | $B$ |
|---|---:|---:|
| Perspective | −26 | 13 |
| Front | 0 | 0 |
| Side | −90 | 2 |
| Rear | 180 | 6 |
| Top | −20 | 85 |
| Separated assembly | −58 | 13 |

Axial offsets are $72s$ for the arm, $77.065+96s$ for the wheel relative to the arm, $14s$ for the mount and $-35s$ for the stand. Separation changes only the drawing. For perspective field of view 31°, the required height $H$ and eye distance $D$ are

$$
H=\max\left(\frac{505H_d}{\max(1,H_d-72)},\frac{475H_d}{W_d}\right)
\frac{1+0.16s}{z},\qquad
D=\frac{H}{2\tan(31^\circ/2)}.
$$

From target $C=(x_0,y_0-21,z_0+34+68s)$, the eye is

$$
O=C+D(\sin A\cos B,\sin B,\cos A\cos B).
$$

A point with camera coordinates $(X,Y,Z)$, where $Z>0$ denotes forward distance, maps to normalized coordinates

$$
x_n=\frac{X}{Z\tan(31^\circ/2)}\frac{H_d}{W_d},\quad
y_n=\frac{Y}{Z\tan(31^\circ/2)},\quad
(x,y)=\left(\tfrac{W_d}{2}(1+x_n),\tfrac{H_d}{2}(1-y_n)\right).
$$

For the inverse, intersect a ray $O+t\mathbf d$ with the plane $Z_{\rm world}=67$ using $t=(67-O_z)/d_z$. For a forward intersection $P$ more than 5 mm from the axis use $\operatorname{atan2}(P_x,P_y)$. Close to the pivot small position errors cause large angular errors. The last angle remains preferable there.

Choose the closest equivalent azimuth by $A_* = A+w(A_{\rm requested}-A)$. A smoothed coordinate moves by $0.2(x_*-x)$ at each update, leaving a fraction $0.8^j$ of its initial error after $j$ updates. Differences below 0.0005 go directly to the target. Zoom factors multiply, with limits 0.65–4 for the flat view and 0.6–4.5 for perspective.

## Surface visibility and apparent print layers

The measured shape retains its original [mass properties](01-geometry.md). For the spatial approximation, a plane with unit normal $\mathbf n$ and offset $d$ contributes squared distance $(\mathbf n^\top\mathbf x+d)^2$ to the quadric error of a candidate point. The simplified solids must remain closed with relative volume change below 0.001. Shared edges longer than 6 mm can split at $(A+B)/2$ on both adjoining faces. This adds surface samples without moving the original plane.

To estimate diffuse visibility, distribute $N=384$ ray directions over the unit sphere by a golden-angle spiral. For $j=0,\ldots,N-1$,

$$
\psi_j=j\pi(3-\sqrt5),\quad z_j=\frac{2(j+0.5)}{N}-1,\quad
r_j=\sqrt{1-z_j^2},\quad
\mathbf d_j=(r_j\cos\psi_j,r_j\sin\psi_j,z_j).
$$

At surface point $P$ with unit normal $\mathbf n$, start at $P+0.035\mathbf n$ to avoid intersecting the same surface immediately. Let $v_j$ be 1 for an unobstructed ray and 0 otherwise. The cosine-weighted visibility and resulting gray value are

$$
a=\operatorname{clip}_{[0.06,1]}\left(\frac4N\sum_j v_j[\mathbf n^\top\mathbf d_j]_+\right),\qquad
c=\operatorname{round}(255a^{1.28}).
$$

The factor 4 normalizes the unoccluded sphere average because the integral of positive cosine over a hemisphere is $\pi$ and sphere area is $4\pi$.

Define a smooth transition $S_{a,b}(x)=t^2(3-2t)$ for $t=C((x-a)/(b-a))$. Let $\mathcal W(f)=\lvert\partial f/\partial x_{\rm screen}\rvert+\lvert\partial f/\partial y_{\rm screen}\rvert$ approximate the change across one pixel. In part-local coordinates the layer phase is $l=4z$, giving 0.25 mm spacing. Brightness scales by

$$
1-0.041\cos(2\pi l)\big[1-S_{0.18,0.8}(\mathcal W(l))\big].
$$

When the layer period becomes too small to resolve, the cosine contrast approaches zero. This reduces aliasing while retaining the pattern on larger views.

### Contact shadows and grid spacing

For distance beyond a disk define $D(P,C,r)=[\lVert P-C\rVert-r]_+$. On the assembled face $41<z<65.5$, the contact multiplier subtracts three contributions from 1. Each contribution has form $a\exp(-kD)$.

| Contact | Center | Radius | $a$ | $k$ |
|---|---|---:|---:|---:|
| Counterweight | $(0,-74.31)$ | 14 | 0.40 | 0.27 |
| Pivot | $(0,0)$ | 10 | 0.36 | 0.25 |
| Motor seat | $(0,130.186)$ | 28 | 0.26 | 0.06 |
| Hub, on its own face $9.9<z<10.1$ | $(0,0)$ | 8.5 | 0.43 | 0.6 |

On the ground plane let $P=(X,Z)$, $q=P-(0,2-35s)$ and $d=[\lVert[\lvert q\rvert-(84,60)]_+\rVert-11]_+$ with componentwise absolute values and positive parts. The floor shadow combines short and broad exponential tails with a displaced Gaussian.

$$
0.54e^{-0.23d}+0.32e^{-0.048d}
+0.19\exp(-0.000049\lVert q-(-62,-48)\rVert^2).
$$

For grid coordinate $u$ the distance to the nearest line in pixel units is $d(u)=\lvert\operatorname{frac}(u-0.5)-0.5\rvert/\max(\mathcal W(u),10^{-4})$. With $g(x,y)=1-S_{0.08,0.98}(\min(d(x),d(y)))$, the grid contribution is

$$
[0.11g(P/40)+0.035g(P/200)]\,[1-S_{90,650}(\lVert P\rVert)].
$$

These terms describe appearance only. They do not change friction, inertia or sensed position.

## Plot coordinates and readable intervals

For duration $T$ in 0.5, 1, 2, 5 or 10 s, take $t_{\rm end}=\max(T,t_{\rm last})$ and $t_{\rm start}=t_{\rm end}-T$. The horizontal fraction is $(t-t_{\rm start})/T$ for time traces and $0.5+\theta_{\deg}/360$ for the phase portrait. The vertical fraction measured down from the top is $(y_{\max}-y)/(y_{\max}-y_{\min})$.

The vertical range includes zero and both compared series. For extremes $l\le0\le u$, center it on zero if $\min(-l,u)>0.3\max(-l,u)$ or for the phase portrait. A symmetric span is $2\max(-l,u)$ with a minimum 800°/s span for phase. Otherwise the span is $u-l$.

Divide the span by four rows for a plot taller than 80 pixels and two otherwise. For a desired interval $d>0$, set $b=10^{\lfloor\log_{10}d\rfloor}$ and choose the smallest $b m\ge d$ with

$$
m\in\{1,1.5,2,2.5,3,4,5,6,8,10\}.
$$

A zero span uses a unit interval. The limits round out to multiples of this step. This scaling affects presentation only. The [performance metrics](08-analysis.md) use the underlying samples.

[Guide](README.md) · [Previous](15-experiments.md)
