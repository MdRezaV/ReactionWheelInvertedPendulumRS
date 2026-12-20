# From dimensions to inertia

The arm rotates about a bearing. The wheel spins about a second, moving axis. The distance between those axes sets the wheel’s gravitational lever arm. The distribution of material about each axis sets its rotational inertia.

## Which length goes into the equations?

Use $m_p$ for the arm mass, $m_w$ for the wheel mass, $\ell$ for pivot-to-shaft spacing and $c$ for the arm’s center-of-mass distance from the pivot. Use $I_p$ about the pivot and $I_w$ about the wheel shaft. The stationary sensor mount contributes to neither.

| Quantity | Ideal benchtop | Printed parts |
|---|---:|---:|
| $\ell$ (m) | 0.30 | 0.13018591856 |
| $c$ (m) | 0.15 | 0.03307595712 |
| Inner rim radius $r_i$ (m) | 0.020 | 0.065 |
| Outer radius $r_o$ (m) | 0.070 | 0.070 |
| $I_p/m_p$ (m²) | 0.030 | 0.00657506550986 |
| $I_w/m_w$ (m²) | 0.00265 | 0.00326499110201 |
| Initial angle for the reference run | 0.05 rad | 15° |

The printed dimensions describe the first run with no saved settings. The benchtop preset uses ideal shapes. Both examples assume $m_p=1$ kg and $m_w=0.25$ kg. **The masses are assumptions.** The [solid measurements](../measurements/printed-parts.csv) give geometry, area, volume and mass-normalized inertia. They exclude hardware and make no measurement of infill or density.

### Ideal shapes

A uniform rod pivoted at one end has linear density $m_p/\ell$. For a uniform annulus, each radial strip has mass proportional to $r\,dr$. Thus

$$
c=\frac{\ell}{2},\qquad
I_p=\frac{m_p}{\ell}\int_0^\ell s^2\,ds=\frac{m_p\ell^2}{3},
$$

$$
I_w=m_w\frac{\int_{r_i}^{r_o}r^3\,dr}{\int_{r_i}^{r_o}r\,dr}
=\frac{m_w}{2}(r_i^2+r_o^2).
$$

Each formula supplies a missing quantity independently. A specified pivot inertia already includes the pivot offset. Changing $c$ alone changes gravity but leaves an independently specified $I_p$ unchanged.

### Measured shapes

The [full measurement record](../measurements/printed-parts.json) uses millimeters and parallel shaft axes along $X$. A cross-section perpendicular to the shaft gives points $(y_j,z_j)$. Fit a circle by minimizing

$$
\sum_j \left(2y_j a+2z_j b+d-y_j^2-z_j^2\right)^2.
$$

Expanding the circle equation gives center $(a,b)$ and $d=r^2-a^2-b^2$. The reported radius uses the mean distance to the fitted center, rounded to 0.001 mm. The distance standard deviation must be at most 0.001 mm. This prevents a visibly noncircular contour from supplying a shaft center.

For pivot $P$, motor bore $M$ and projected centroid $C$ in the $YZ$ plane, the measured values in mm are

$$
\begin{aligned}
P&=(5.17592906,-0.00000041),\\
M&=(5.00357469,-130.18580488),\\
C&=(5.00152293,-33.07549772).
\end{aligned}
$$

Then $\ell=10^{-3}\lVert M-P\rVert_2$ and $c=10^{-3}\lVert C-P\rVert_2$. The model treats both distances as aligned with the arm. The arm extends 157.18581 mm to one end and 93.08697 mm to the other. Using the full 250.27277 mm height as $\ell$ would overstate the wheel’s orbital inertia by a factor of about 3.70.

| Feature | Measured size in mm |
|---|---|
| Arm | 17 beam thickness, 10 pivot bore, 24 motor bore, 10 pin diameter at 74.31309 spacing |
| Wheel | 140 diameter, 20 depth, 5 rim width, 16 hub radius, 4 shaft diameter, 24.65 hub recess diameter |
| Spokes | Five pockets, 9 axial thickness near radius 40 |
| Mount | 10 shaft diameter, 30 bearing seat, four 10 mounting holes, four 4 sensor holes |
| Hole pitch along $Y,Z$ | Mounting 21.69962 × 25.54355, sensor 16.29198 × 16.20248 |

The pitch is the range of fitted center coordinates along each axis. The pivot and mount centers agree to within 0.001 mm. The arm and wheel volumes are 145.604967 and 70.35121633 cm³. For a uniform solid, $m=\rho V$ with density and volume in compatible units.

### Volume, area and centroid from a closed surface

The shape factors can be derived directly from a closed, consistently oriented triangular surface. For triangle vertices $\mathbf a,\mathbf b,\mathbf c$ measured from a common origin, its signed tetrahedral volume and surface area are

$$
v_j=\tfrac16\mathbf a\cdot(\mathbf b\times\mathbf c),\qquad
A_j=\tfrac12\lVert(\mathbf b-\mathbf a)\times(\mathbf c-\mathbf a)\rVert.
$$

Sum the signed volumes before taking the magnitude. Interior contributions cancel even when the origin lies outside the solid. With outward orientation the volume, surface area and volume centroid are

$$
V_s=\sum_j v_j,\qquad A_s=\sum_j A_j,\qquad
\mathbf c_s=\frac{\sum_j v_j(\mathbf a_j+\mathbf b_j+\mathbf c_j)}{4V_s}.
$$

The fourth vertex is the origin. For coordinates in mm, divide the volume by 1,000 for cm³ and the area by 100 for cm². The measured areas are 303.92641 cm² for the arm, 343.53755 cm² for the wheel and 270.73050 cm² for the mount.

## Why the parallel-axis shift matters

For uniform density on a closed solid of volume $V_s$ and centroid $\mathbf c_s$, write $\mathbf r=\mathbf p-\mathbf c_s$. The mass-normalized inertia tensor is

$$
\frac{\mathbf I_C}{m}
=\frac{1}{V_s}\int_{V_s}
(\lVert\mathbf r\rVert^2\mathbf 1_3-\mathbf r\mathbf r^\top)\,dV,
\qquad
\frac{I_{C,xx}}m=\frac{1}{V_s}\int_{V_s}(r_y^2+r_z^2)\,dV.
$$

Here $\mathbf 1_3$ denotes the identity matrix. An axial displacement along $X$ contributes zero perpendicular distance. Shift the arm axis from its centroid to the pivot with the parallel-axis theorem. The cross term vanishes because the mean centroid-relative displacement is zero.

$$
\frac{I_p}{m_p}=10^{-6}\left(5481.04657032+33.07595712^2\right)
\simeq0.00657506551\ \mathrm{m^2}.
$$

The wheel uses its centroidal $X$ axis. Its hub and spokes pull mass inward. Treating the whole wheel as a 65–70 mm annulus gives $0.0045625$ m² per unit mass, about 40% above the measured shape factor.

**Mass scaling.** With fixed geometry, doubling mass doubles inertia. For example, 0.145 kg of arm and 0.073 kg of wheel give $I_p\simeq9.534\times10^{-4}$ and $I_w\simeq2.383\times10^{-4}$ kg·m². These are illustrative masses. Changing the printed span releases the arm’s matched $c,I_p$ to the rod formulas. Changing either wheel radius releases its matched inertia to the annulus formula. The matching tolerance is an absolute difference below $10^{-10}$ in SI units. Independent custom inertias stay independent.

## Coordinate alignment and outline accuracy

Subtract each part’s axis origin first. The moving parts use coordinates $(Y,-Z,-X)$ and the fixed mount uses $(-Y,Z,-X)$. A rotation through $\operatorname{atan2}(M_y-P_y,-(M_z-P_z))$ in the moving front plane aligns the fitted bores vertically.

For a contour between endpoints $A,B$, the nearest point to $P_j$ on the chord is

$$
A+u_j(B-A),\qquad
u_j=\operatorname{clip}_{[0,1]}
\frac{(P_j-A)^\top(B-A)}{\max(10^{-12},\lVert B-A\rVert^2)}.
$$

The outline splits at the largest perpendicular deviation until every remaining deviation is below 0.045 mm. Drawing coordinates round to 0.01 mm. The mass properties come from the original solids before this approximation.

[Guide](README.md) · [Next](02-dynamics.md)
