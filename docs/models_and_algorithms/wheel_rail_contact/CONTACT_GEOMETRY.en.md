[中文](CONTACT_GEOMETRY.md)

# Contact geometry

This document describes the geometric part of the ORVD wheel-rail contact model. Given the four pose scalars produced by pose reduction, `ContactGeometrySolver::Solve` returns a set of contact patches. Each patch contains position, penetration, cross-sectional overlap area, width along the rail surface, longitudinal chord length, local angles, wheel and rail curvatures and a rail material reference point. Forces, materials and loads are handled by subsequent models. The core implementation is in [`contact_geometry.cc`](../../../libs/wheel_rail_contact/src/contact_geometry.cc).

## 1. Scope

The model answers three questions in sequence:

1. What visible outline does a surface-of-revolution wheel present to the rail cross-section at the given yaw?
2. Over which transverse intervals does the projected outline interpenetrate the rail surface?
3. What are the area, centroid, width, normal, curvatures and longitudinal chord length of each interpenetration interval?

The model does not compute pressure distributions, normal force or tangential force. Irregularities have already entered the relative placement through pose reduction. See [Wheel-rail pose reduction and irregularity inputs](WHEEL_RAIL_POSE_REDUCTION.en.md) for the input pose, [Normal contact force](NORMAL_CONTACT_FORCE.en.md) for normal loading and [Creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md) for the contact frame and creepages.

## 2. Notation

The cross-section is the $`y`$–$`z`$ plane of the rail profile frame $`T_\ell`$: the transverse coordinate is $`Y`$, the vertical coordinate $`Z`$ is positive downward, and the longitudinal direction is the $`x`$ axis of the rail profile frame. Pose roll $`\varphi`$, pose yaw $`\beta`$, pose lateral offset $`d_y`$ and upward-positive vertical raise $`d_z^{\uparrow}`$ are the shared pose-scalar symbols and are not repeated in the table below. The decoded planar translation is written $`t_y,t_z`$ here, and it is not the same pair of quantities as the pose scalars $`d_y,d_z^{\uparrow}`$. The table below gives the remaining symbols used in this document.

| Symbol | Meaning | Implementation quantity |
|---|---|---|
| $`\eta`$ | Side-resolved transverse wheel-profile station | `lateral_meters` of the control nodes |
| $`\eta_i,h_i,h'_i`$ | Station, height and profile slope of the wheel control nodes | the three columns of `WheelProfileControlNodes` |
| $`h(\eta)`$ | Wheel-surface height, the natural cubic spline through the control nodes | `wheel_surface_` |
| $`r_0`$ | Nominal rolling radius | `nominal_rolling_radius_meters` |
| $`r(\eta)`$ | Local rolling radius $`r_0+h(\eta)`$ | `r` in `Projection::Project` |
| $`\eta_c,r_c,x_c`$ | Station, local rolling radius and longitudinal coordinate of the centroid on the wheel | `wheel_station_meters`, `rolling_radius_meters`, `wheel_longitudinal_meters` |
| $`\tau`$ | Circumferential angle measured from directly below the axle | `sine` in `Projection` is $`\sin\tau`$ |
| $`t_y,t_z`$ | Transverse and vertical coordinates of the lowest point of the nominal rolling circle relative to the rail-profile datum | `Projection::lateral`, `Projection::vertical` |
| $`z_r(Y)`$ | Rail cross-section height, a natural cubic spline | `rail_surface_` |
| $`H(Y)`$ | Single-valued envelope of the projected outline, a natural cubic spline | `envelope_` of `ContactGeometryWorkspace` |
| $`w_b`$ | Envelope bin width | `envelope_bin_width_meters` |
| $`g(Y)`$ | Vertical interpenetration: wheel envelope minus rail surface | `gap` in `FindOverlaps` |
| $`\delta_v,\delta_n`$ | Vertical and normal penetration | `vertical_penetration_meters`, `normal_penetration_meters` |
| $`A`$ | Cross-sectional overlap area | `cross_section_area_square_meters` |
| $`W_c,W_a`$ | Transverse span of the interpenetration interval and its width along the rail surface | `chord_width_meters`, `arc_width_meters` |
| $`Y_c,Z_c`$ | Area centroid of the overlap region | `centroid_lateral_meters`, `centroid_vertical_meters` |
| $`Y_d`$ | Transverse coordinate of the deepest interpenetration | `Overlap::deepest` |
| $`x_R,Y_R,Z_R`$ | Coordinates of the rail material reference point `R` in the rail profile frame | `rail_reference_longitudinal_meters`, `rail_reference_lateral_meters`, `rail_reference_vertical_meters` |
| $`\alpha_r,\alpha,\gamma`$ | Rail profile slope angle, nominal cross-section slope angle and common-normal angle | `rail_profile_slope_angle_radians`, `rail_slope_angle_radians`, `common_normal_angle_radians` |
| $`c_r`$ | Cant magnitude carried by contact geometry itself | `rail_cant_radians` |
| $`\varsigma`$ | Side sign, $`+1`$ on the right and $`-1`$ on the left | mathematical encoding of `WheelSide` |
| $`L`$ | Longitudinal chord length at the deepest point | `longitudinal_length_meters` |

## 3. Model

### 3.1 Wheel-surface nodes, pose and projection

The wheel profile is first laid into a set of control nodes $`(\eta_i,h_i,h'_i)`$, and the rail profile into nodes of its own; the construction is given in [Profiles and interpolants](PROFILES_AND_INTERPOLANTS.en.md), section 3.5. Both node sets ascend in that side's transverse coordinate. Two natural cubic splines are built from them: the wheel-surface height $`h(\eta)`$ and the rail-surface height $`z_r(Y)`$. The spline $`h(\eta)`$ serves the curvature and the local radius at the deepest point; the projection reads only the nodes' own $`\eta_i`$, $`h_i`$ and $`h'_i`$. Without resampling, $`h'_i`$ is the nodal slope of this spline; with resampling, it is the ratio of the two coordinate derivatives of the parametric splines. Both splines hold the endpoint value constant outside the knot interval.

In the wheel-profile datum frame, the surface of revolution is

```math
\mathbf p_w(\eta,\tau)=
\begin{bmatrix}
r(\eta)\sin\tau
\\ \eta
\\ r(\eta)\cos\tau
\end{bmatrix},
\qquad
r(\eta)=r_0+h(\eta),
```

The origin lies on the axle, and $`\tau=0`$ is the position directly below the axle. The pose offsets are first restored to a planar translation through the encoding of pose reduction:

```math
t_y=d_y\cos\varphi+d_z^{\uparrow}\sin\varphi,
\qquad
t_z=d_y\sin\varphi-d_z^{\uparrow}\cos\varphi.
```

This two-dimensional map is a self-inverse reflection with determinant $`-1`$. Under the encoding in section 3.5 of the pose-reduction document, $`(t_y,t_z)`$ are the coordinates, in the cross-section of the rail profile frame, of the point obtained by moving the wheel-profile datum on the axle down by $`r_0`$ along the wheel's own radial direction, namely the lowest point of the nominal rolling circle. They are not the pose scalars: at $`\varphi=0`$ one has $`t_y=d_y`$ and $`t_z=-d_z^{\uparrow}`$, at a general pose $`t_y`$ and $`d_y`$ also differ, and this document does not interchange them. Let $`x_w=r\sin\tau`$ and $`z_w=r\cos\tau-r_0`$. Yaw and roll project the point into the cross-section of the rail profile frame as

```math
\widetilde y=\sin\beta\,x_w+\cos\beta\,\eta,
```

```math
Y=\cos\varphi\,\widetilde y-\sin\varphi\,z_w+t_y,
\qquad
Z=\sin\varphi\,\widetilde y+\cos\varphi\,z_w+t_z.
```

Apart from the translation $`(t_y,t_z)`$, these two expressions are the transverse and vertical components of the rotation $`R_x(\varphi)R_z(\beta)`$ applied to $`(x_w,\eta,z_w)^{\mathsf T}`$: a turn through $`\beta`$ about the vertical axis of the wheel-profile frame, followed by a turn through $`\varphi`$ about the rail longitudinal axis. The same rotation gives the longitudinal coordinate of the point in the rail profile frame, relative to the wheel-profile datum:

```math
X=\cos\beta\,x_w-\sin\beta\,\eta .
```

The projection is taken along the longitudinal axis of the rail profile frame; the longitudinal coordinate does not enter the cross-section.

### 3.2 Visible outline

In the rail profile frame the rail is a cylinder along the longitudinal axis, so whether the wheel interpenetrates it, and at which transverse positions, depends only on the projection of the wheel along that axis onto the cross-section. The boundary of the projected region on the side facing the rail is called the visible outline.

Regard the projection of section 3.1 as a map $`(\eta,\tau)\mapsto(Y,Z)`$. The two tangent vectors of the surface of revolution are

```math
\frac{\partial\mathbf p_w}{\partial\eta}=
\begin{bmatrix}h'\sin\tau\\1\\h'\cos\tau\end{bmatrix},
\qquad
\frac{\partial\mathbf p_w}{\partial\tau}=
\begin{bmatrix}r\cos\tau\\0\\-r\sin\tau\end{bmatrix},
```

and their cross product is $`-r\,\mathbf n_w`$, where $`\mathbf n_w=(\sin\tau,\,-h',\,\cos\tau)^{\mathsf T}`$ is along the outward normal of the surface of revolution. The Jacobian determinant of the map equals the longitudinal component of the rotated cross product; the roll about the longitudinal axis leaves that component unchanged, so

```math
\frac{\partial(Y,Z)}{\partial(\eta,\tau)}
=-r\left(\cos\beta\sin\tau+\sin\beta\,h'\right).
```

Where the determinant is nonzero the map is locally invertible, and such a point falls in the interior of the projected region. The boundary of the projected region can therefore come only from points where the determinant vanishes, or from the two ends of the profile. A vanishing determinant means that the normal of the surface of revolution is orthogonal to the rail longitudinal direction, which gives the visible-outline condition

```math
\sin\tau_s=-\tan\beta\,h'(\eta).
```

The condition does not contain the roll. On one rolling circle it has the two solutions $`\tau_s`$ and $`\pi-\tau_s`$; the lower half circle, which faces the rail, takes the one with $`\cos\tau_s\ge0`$. The implementation applies this condition at the control nodes only and extends it to every finite pose:

```math
\sin\tau_s(\eta_i)=
\mathop{\mathrm{clamp}}\!\left(-\tan\beta\,h'_i,-1,1\right),
\qquad
\cos\tau_s=\sqrt{1-\sin^2\tau_s}.
```

When $`\beta=0`$, $`\tau_s=0`$, and the visible outline is the wheel profile at its lowest circumferential position. Nonzero yaw moves sloped profile points circumferentially and changes both projected coordinates $`Y`$ and $`Z`$. If $`|\tan\beta\,h'_i|>1`$, clamping sets $`\sin\tau_s=\pm1`$; this is a numerical continuation that selects a circumferential boundary direction, not a real root of the normal-orthogonality equation.

Each control node thereby yields one projected point $`(Y_i,Z_i)`$. The sampling density of the visible outline is the density of the control nodes; there is no separate outline sample count.

### 3.3 Post-projection smoothing and the binned envelope

When the wheel has been resampled, the projected point list is first smoothed once: the projected points are taken as the control vertices of a uniform cubic B-spline, and each interior point is replaced by the value of the curve at the corresponding knot,

```math
(Y_i,Z_i)\leftarrow\frac{(Y_{i-1},Z_{i-1})+4\,(Y_i,Z_i)+(Y_{i+1},Z_{i+1})}{6},
\qquad 1\le i\le n-2,
```

where the quantities on the right-hand side take their values before smoothing and the first and last points are unchanged. The smoothing is placed after the projection: smoothing the meridian first and then projecting would change the visible outline at nonzero yaw. A wheel that has not been resampled skips this step.

The projected point list may fold in $`Y`$ under yaw and roll and then need not define a single-valued function. After the list is sorted ascending in $`Y`$, it is binned with width $`w_b`$:

```math
k(Y)=\left\lfloor\frac{Y-Y_{\min}}{w_b}\right\rfloor .
```

Each nonempty bin retains only the projected point with greatest $`Z`$, namely the outermost branch capable of contacting the rail; among points of equal $`Z`$ the one that appears first is taken. The retained coordinates are the point's own $`(Y_i,Z_i)`$, not the bin center; $`w_b`$ is a competition scale for folded branches rather than a resampling step. When fewer than two points are retained, the pose has no contact patch.

The envelope $`H(Y)`$ is the natural cubic spline through the retained points; the form of its segment polynomials and the solution for the nodal slopes are given in [Profiles and interpolants](PROFILES_AND_INTERPOLANTS.en.md), section 3.2. It varies with the pose and is refitted at every solve.

### 3.4 Interpenetration intervals

Over the interval covered by both the wheel envelope and the rail surface, the vertical interpenetration is

```math
g(Y)=H(Y)-z_r(Y).
```

The criterion for contact is $`g(Y)>0`$; there is no gap threshold. Each maximal connected interval on which $`g>0`$ is one contact patch; adjacent intervals are not merged. Determining the contact region from the geometric interpenetration of the undeformed profiles is the starting point of the virtual-penetration family of approximate contact methods, reviewed by [Piotrowski and Chollet](https://doi.org/10.1080/00423110500141144).

To find these intervals, the knots of the two splines divide the common interval into subintervals. On each subinterval $`H`$ and $`z_r`$ are each a single cubic polynomial, and so is $`g`$. Let a subinterval $`[a,b]`$ have length $`\Delta`$, local parameter $`t=(Y-a)/\Delta`$, and endpoint values and derivatives $`g_a,g_b,g'_a,g'_b`$. In the Bernstein basis $`g`$ reads

```math
g=\sum_{k=0}^{3}b_k\binom{3}{k}t^k(1-t)^{3-k},
\qquad
(b_0,b_1,b_2,b_3)=\left(g_a,\ g_a+\frac{\Delta g'_a}{3},\ g_b-\frac{\Delta g'_b}{3},\ g_b\right).
```

The four basis functions are nonnegative on $`[0,1]`$ and sum to one, so the value of $`g`$ is a convex combination of the four coefficients and lies between the smallest and the largest of them; this is the [convex-hull property](https://doi.org/10.1016/j.cagd.2012.03.001) of the Bernstein form. When none of the four coefficients is positive, $`g`$ is nonpositive over the whole subinterval and the subinterval is skipped. The condition is sufficient only: a positive coefficient does not mean that the subinterval contains interpenetration, and the subinterval is then examined piece by piece as follows.

With $`u=\Delta g'_a`$ and $`v=\Delta g'_b`$,

```math
g=c_3t^3+c_2t^2+u\,t+g_a,
\qquad
c_3=u+v-2(g_b-g_a),
\qquad
c_2=3(g_b-g_a)-2u-v,
```

and the stationary points satisfy the quadratic equation $`3c_3t^2+2c_2t+u=0`$. For $`c_3\ne0`$, a nonpositive discriminant $`D=c_2^2-3c_3u`$ means that $`g`$ is monotone on the subinterval and has no extremum; for $`D>0`$ the two roots are taken as

```math
t_1=\frac{q}{3c_3},
\qquad
t_2=\frac{u}{q},
\qquad
q=-c_2-\mathop{\mathrm{sgn}}(c_2)\sqrt{D},
```

where $`\mathop{\mathrm{sgn}}`$ is taken positive at $`c_2=0`$. The second root follows from the product of the roots, $`u/(3c_3)`$, which avoids subtracting two nearly equal numbers. For $`c_3=0`$ the polynomial $`g`$ is at most quadratic, and for $`c_2\ne0`$ its only stationary point is $`t=-u/(2c_2)`$. Only roots inside $`(0,1)`$ are used; they are the extrema of $`g`$ in the interior of the subinterval and split it into at most three monotone pieces. The sign is then checked in turn at the extrema and at the right end:

- when $`g`$ changes from nonpositive to positive, bisection within that monotone piece gives the left edge of an interpenetration interval;
- when $`g`$ changes from positive to nonpositive, the same bisection gives the right edge, which completes one contact patch.

On a monotone piece $`g`$ changes sign at most once, and when one end is positive and the other is not there is exactly one sign change. When $`g`$ vanishes exactly at one end, that end is the edge; otherwise bisection keeps the sign change bracketed and stops when the two ends of the bracket are adjacent floating-point numbers or when $`g`$ vanishes exactly at the midpoint. An edge is therefore located to floating-point resolution, with no separate tolerance or iteration limit.

The values of $`g`$ at the extrema and at the knots also update the maximum interpenetration $`\delta_v`$ of the interval and its position $`Y_d`$. Since $`g`$ is continuous and piecewise cubic, its maximum over an interpenetration interval can be attained only at a stationary point in the interior of a subinterval or at an end of a subinterval; all these points are examined, so $`\delta_v`$ is the maximum of $`g`$ over the interval, not a sampled approximation. A narrow contact that lies entirely between two adjacent knots, with no interpenetration at either of them, is not missed either: if $`g>0`$ somewhere on a subinterval, at least one Bernstein coefficient is positive and the subinterval is not skipped; and if $`g`$ is nonpositive at both ends and positive inside, it has an interior maximum with a positive value.

When an interpenetration interval extends to an endpoint of the common interval, that endpoint itself is its edge. When the envelope and the rail surface have no common interval, the pose has no contact patch.

### 3.5 Area, centroid and width

On an interpenetration interval $`[Y_a,Y_b]`$ define

```math
A=\int_{Y_a}^{Y_b}g\,dY,
\qquad
S_y=\int_{Y_a}^{Y_b}Y\,g\,dY,
\qquad
S_z=\int_{Y_a}^{Y_b}\frac{H^2-z_r^2}{2}\,dY,
```

```math
Y_c=\frac{S_y}{A},
\qquad
Z_c=\frac{S_z}{A}.
```

Here $`A`$ is the cross-sectional overlap area, $`S_y,S_z`$ are the first area moments of the overlap region and $`(Y_c,Z_c)`$ is its area centroid; $`Z_c`$ equals the mean of the mid-height $`(H+z_r)/2`$ of the two curves weighted by $`g`$. The knots of the two splines cut the interpenetration interval into pieces $`[a_k,b_k]`$, on each of which $`H`$ and $`z_r`$ are each a single cubic polynomial. The three integrals are evaluated piece by piece with four-point Gauss–Legendre quadrature. With the midpoint $`m_k=(a_k+b_k)/2`$ and the half-length $`\lambda_k=(b_k-a_k)/2`$ of a piece, an integrand $`f`$, and the quadrature nodes and weights $`\xi_j`$ and $`w_j`$,

```math
\int_{a_k}^{b_k}f\,dY\approx
\lambda_k\sum_{j=1}^{2}w_j\left[f(m_k-\lambda_k\xi_j)+f(m_k+\lambda_k\xi_j)\right],
```

```math
\xi_{1,2}=\sqrt{\frac37\mp\frac27\sqrt{\frac65}},
\qquad
w_{1,2}=\frac{18\pm\sqrt{30}}{36}.
```

An $`n`$-point Gauss rule is exact for polynomials of degree at most $`2n-1`$ ([DLMF §3.5(v)](https://dlmf.nist.gov/3.5#v)), so the four-point rule is exact up to degree seven. On each piece the three integrands are polynomials of degree three, four and six respectively, and the rule is applied piece by piece without crossing a knot; apart from rounding and the floating-point resolution of the edges, the results are therefore the area and first moments of the region between the two splines.

The transverse span and the width along the rail surface are

```math
W_c=Y_b-Y_a,
\qquad
W_a=\sum_k\left(b_k-a_k\right)\sqrt{1+z_r'(m_k)^2},
```

where the sum runs over the same pieces: the transverse length of each piece is converted onto the rail surface with the rail slope at its midpoint. This is the midpoint rule, piece by piece, for the rail arc length $`\int_{Y_a}^{Y_b}\sqrt{1+z_r'^2}\,dY`$, with an error of second order in the piece length. $`W_a`$ is the width used by the normal force law. An interval whose area is not positive emits no contact patch.

### 3.6 Angles, position on the wheel and curvatures

Define the rail profile slope angle, the nominal cross-section slope angle and the common-normal angle at the centroid by

```math
\alpha_r=\arctan z_r'(Y_c),
\qquad
\alpha=\alpha_r-\varsigma c_r,
\qquad
\gamma=\alpha_r-\varphi,
```

where $`\varsigma=+1`$ denotes the right side and $`\varsigma=-1`$ the left. The angle $`\alpha_r`$ is the slope angle of the rail surface within the rail profile frame; the contact frame is composed from it and the spatial attitude of the rail profile frame, see [Creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md). The angle $`\alpha`$ superimposes the nominal rail cant on $`\alpha_r`$; it is a reported quantity only and enters no force computation. Here $`c_r`$ is the cant magnitude carried by contact geometry itself; it and the cant magnitude $`\phi_c`$ used to lay the rail are two separately given constants. The angle $`\gamma`$ is the inclination of the rail-surface normal relative to the wheel-profile axes: the pose roll already contains the rail attitude, so cant is not added to it again.

The position of the centroid on the wheel is recovered from the point $`(Y_c,H(Y_c))`$ of the envelope at the transverse coordinate $`Y_c`$, in two steps. The first step removes the translation and the roll:

```math
\widetilde y_c=\cos\varphi\,(Y_c-t_y)+\sin\varphi\,(H(Y_c)-t_z),
\qquad
\rho_c=r_0-\sin\varphi\,(Y_c-t_y)+\cos\varphi\,(H(Y_c)-t_z).
```

This step is the exact inverse of the roll and translation of section 3.1. If the point is the projection of a point at $`(\eta,\tau)`$ on the surface of revolution, then

```math
\widetilde y_c=\sin\beta\,r\sin\tau+\cos\beta\,\eta,
\qquad
\rho_c=r\cos\tau,
```

where $`\rho_c`$ is the component, along the direction directly below the axle, of the radial distance from that point to the axle. When the circumferential angle $`\tau`$ is known, the exact solution of these two relations is $`r=\rho_c/\cos\tau`$ and $`\eta=(\widetilde y_c-\sin\beta\,\rho_c\tan\tau)/\cos\beta`$.

The second step needs the circumferential angle, and the envelope does not keep the circumferential angles of its points. The model estimates it from the common-normal angle, with $`\tan\gamma`$ in place of the profile slope in the visible-outline condition,

```math
\sin\tau_c=-\tan\beta\,\tan\gamma ,
```

and takes the wheel station, the local rolling radius and the longitudinal coordinate on the wheel as

```math
\eta_c=\frac{\widetilde y_c-\sin\beta\,\sin\tau_c\,\rho_c}{\cos\beta},
\qquad
r_c=\frac{\rho_c}{\sqrt{1-\sin^2\tau_c}},
\qquad
x_c=-\sin\beta\,\tan\gamma\;r_c .
```

The second step is a local approximate recovery of the position on the wheel, not the inverse of the projection. It contains four approximations:

1. The circumferential angle of the envelope point itself is fixed by the wheel-surface slope there through the visible-outline condition; the model uses instead the angle $`\gamma`$ given by the rail-surface normal at $`Y_c`$. The tangents of the wheel and rail curves are parallel where $`g'=0`$, for example at a deepest interpenetration in the interior of the interval; the centroid is in general not such a point.
2. The wheel and rail normals are parallel when the rotated outward normal of the surface of revolution, $`R_x(\varphi)R_z(\beta)\,\mathbf n_w`$, has the direction of the rail-surface normal $`(0,-\sin\alpha_r,\cos\alpha_r)^{\mathsf T}`$. A vanishing longitudinal component is the visible-outline condition; requiring in addition that the ratio of the transverse and vertical components agree with the rail-surface normal, and eliminating $`h'`$, gives $`\tan\tau=-\sin\beta\tan\gamma`$, and the corresponding profile slope is $`h'=\cos\beta\cos\tau\tan\gamma`$. The expression for $`\tau_c`$ puts $`\tan\gamma`$ in place of this $`h'`$; $`\tau_c`$ differs from the solution of $`\tan\tau=-\sin\beta\tan\gamma`$ by $`-\beta^3\tan\gamma/(2\cos^2\gamma)`$ and terms of higher order.
3. The yaw term of $`\eta_c`$ uses $`\rho_c\sin\tau_c`$, whereas the exact solution uses $`\rho_c\tan\tau_c=r_c\sin\tau_c`$; $`\eta_c`$ therefore differs from the exact solution at the same $`\tau_c`$ by $`\tan\beta\,\rho_c\,(\tan\tau_c-\sin\tau_c)`$, a quantity of fourth order in $`\beta`$. The radius $`r_c=\rho_c/\cos\tau_c`$ has the form of the exact solution.
4. The longitudinal coordinate of a point of the surface of revolution in the wheel-profile frame is $`r\sin\tau`$. From $`-\sin\beta\tan\gamma=\cos\beta\sin\tau_c`$ one has $`x_c=\cos\beta\,r_c\sin\tau_c`$, which carries one more factor $`\cos\beta`$ than $`r_c\sin\tau_c`$.

At $`\beta=0`$ one has $`\tau_c=0`$, and the second step reduces to $`\eta_c=\widetilde y_c`$, $`r_c=\rho_c`$ and $`x_c=0`$, which is exact for the envelope point.

Both profile curvatures use the planar-curve expression

```math
\kappa=\frac{z''}{(1+z'^2)^{3/2}}.
```

Wheel curvature is evaluated on $`h`$ at $`\eta_c`$, and rail curvature on $`z_r`$ at $`Y_c`$. They belong to their respective profile coordinates and should not be read as the same global curvature component.

### 3.7 Rail material reference point

Each patch carries a material reference point `R` on the undeformed rail surface; subsequent stages form the two body velocities at this point and also apply the contact force at it. Its coordinates in the rail profile frame are

```math
x_R=\cos\beta\,x_c-\sin\beta\left[\cos\varphi\,\eta_c-\sin\varphi\,(r_c-r_0)\right],
\qquad
Y_R=Y_c,
\qquad
Z_R=z_r(Y_c).
```

The transverse coordinate is that of the centroid of the overlap region, and the vertical coordinate is the height of the undeformed rail surface there: `R` is a rail reference point, not a wheel-surface point or a pressure centroid.

The longitudinal coordinate comes from the position of the centroid on the wheel. The first term of $`x_R`$ is the component of the wheel longitudinal coordinate $`x_c`$ along the rail longitudinal direction; the bracket is a transverse quantity composed from the wheel station $`\eta_c`$ and the radial offset $`r_c-r_0`$ by the pose roll, and multiplied by $`\sin\beta`$ it gives the longitudinal offset due to yaw. The whole expression is the longitudinal component obtained by first rolling the point $`(x_c,\eta_c,r_c-r_0)^{\mathsf T}`$ through $`\varphi`$ about the longitudinal axis and then turning it through $`\beta`$ about the vertical axis of the rail profile frame. The projection of section 3.1 applies the two rotations in the opposite order and gives the longitudinal coordinate $`X=\cos\beta\,r\sin\tau-\sin\beta\,\eta`$. The two agree to first order in the angles: the first term has $`x_c`$ in place of $`r\sin\tau`$ (item 4 of section 3.6), and the second terms differ by $`\sin\beta\,[(1-\cos\varphi)\,\eta_c+\sin\varphi\,(r_c-r_0)]`$.

The pose scalars do not contain the longitudinal coordinate $`c_x`$ of the wheel-profile datum; see [Wheel-rail pose reduction and irregularity inputs](WHEEL_RAIL_POSE_REDUCTION.en.md), section 3.5. Hence $`x_R`$ is a longitudinal offset from the plane through the wheel-profile datum that is parallel to the rail cross-section, and it is used directly as the longitudinal coordinate in the rail profile frame. Under the profile-coordinate convention, once the iteration of the section station has finished (section 3.7 of the same document), $`c_x`$ is within its tolerance and the two coincide; the track-station convention gives no such guarantee, and the two differ by $`c_x`$.

### 3.8 Longitudinal chord length

The longitudinal scale is one chord at the deepest interpenetration, given in closed form. Its geometric basis is to replace, at the deepest point, the rail by its tangent plane and the wheel by the rolling circle through the wheel station there.

At $`Y_d`$ take the rail slope $`s_d=z_r'(Y_d)`$ and the common-normal angle $`\gamma_d=\arctan s_d-\varphi`$. Applying the two steps of section 3.6 to the envelope point $`(Y_d,H(Y_d))`$, with $`\gamma_d`$ in place of $`\gamma`$, gives the wheel station $`\eta_d`$ there; the local rolling radius is taken from the wheel-surface spline, $`r_d=r_0+h(\eta_d)`$.

The tangent plane at $`Y_d`$ contains the rail longitudinal direction, and its trace in the cross-section is the tangent line through $`(Y_d,z_r(Y_d))`$ with slope $`s_d`$; the envelope point lies $`\delta_v`$ directly below the point of tangency. The normal distance from the envelope point to the tangent line, and the distance from the envelope point back to the tangent line along the wheel's own radial direction $`(\sin\varphi,-\cos\varphi)`$ towards the axle, are respectively

```math
\delta_n=\frac{\delta_v}{\sqrt{1+s_d^2}},
\qquad
d_w=\frac{\delta_v}{\cos\varphi+s_d\sin\varphi}=\frac{\delta_n}{\cos\gamma_d}.
```

The second expression follows from the condition $`\delta_v-d_w\cos\varphi=s_d\,d_w\sin\varphi`$ that the point $`(Y_d+d_w\sin\varphi,\ z_r(Y_d)+\delta_v-d_w\cos\varphi)`$, reached after moving back by $`d_w`$, lies on the tangent line.

At $`\beta=0`$ the plane of the rolling circle contains the rail longitudinal direction. The tangent plane cuts this plane in a straight line parallel to the longitudinal direction at distance $`r_d-d_w`$ from the center of the circle, and the chord that it cuts from the circle has length $`2\sqrt{r_d^2-(r_d-d_w)^2}=2\sqrt{2r_dd_w-d_w^2}`$. The model takes

```math
L=2\sqrt{2\,r_d\,d_w-\delta_n^{\,2}} ,
```

with $`\delta_n`$ rather than $`d_w`$ in the quadratic term: the radicand exceeds that of the circular chord by $`d_w^2\sin^2\gamma_d`$, and the relative difference in $`L`$ is about $`d_w\sin^2\gamma_d/(4r_d)`$.

The expression for $`L`$ does not contain the yaw. For $`\beta\ne0`$ the chord that the tangent plane cuts from the same rolling circle spans, along the rail longitudinal direction,

```math
L_\beta=2\cos\beta\cos\tau_d\sqrt{2\,r_d\,d-d^2},
\qquad
\tan\tau_d=-\sin\beta\tan\gamma_d,
\qquad
d=\frac{\delta_n}{\sqrt{\cos^2\gamma_d+\sin^2\beta\sin^2\gamma_d}}.
```

The derivation is as follows. For the point of the rolling circle at circumferential angle $`\tau`$, the part of its depth along the rail-surface normal that varies with $`\tau`$ is $`r_d\,(\cos\gamma_d\cos\tau-\sin\beta\sin\gamma_d\sin\tau)`$, which is greatest at $`\tau_d`$. For a smooth surface of revolution and a cylindrical rail surface, the normals of the two surfaces are parallel at a deepest point in the interior of the interval, and this greatest depth is $`\delta_n`$; the model finds the deepest point on an envelope that has been sampled, smoothed and rebuilt as a spline, and $`g'=0`$ guarantees directly only that the tangents of the two rebuilt curves are parallel there. The two points where the circle leaves the plane are symmetric about $`\tau_d`$, $`d`$ is the sagitta of this chord in the plane of the rolling circle, and the difference of the longitudinal coordinates $`X=\cos\beta\,r_d\sin\tau-\sin\beta\,\eta_d`$ of the two points is $`L_\beta`$. At $`\beta=0`$ one has $`d=d_w`$, and $`L_\beta`$ is the circular chord above.

For shallow contact and small yaw, a joint expansion in $`d_w/r_d`$ and $`\beta`$ at fixed $`\gamma_d`$ gives

```math
\frac{L-L_\beta}{L_\beta}
=\frac{d_w}{4r_d}\sin^2\gamma_d
+\beta^2\left(\frac12+\frac34\tan^2\gamma_d\right)
+O\!\left(\frac{d_w^2}{r_d^2}+\beta^2\frac{d_w}{r_d}+\beta^4\right).
```

The first term comes from $`\delta_n`$ in the quadratic term and is present at zero yaw as well; the second is the additional difference caused by yaw. Neither term is negative, so to this order $`L`$ is not smaller than $`L_\beta`$.

The chord lies on the rolling circle at the wheel station $`\eta_d`$ of the deepest point: it reflects the radius and penetration of this one station only, it is not the greatest chord length over the stations of the interpenetration interval, and it need not pass through the centroid of the overlap region. A positive $`d_w`$ requires $`\cos\varphi+s_d\sin\varphi>0`$, that is, $`|\gamma_d|<\pi/2`$; the radicand must also be positive.

### 3.9 Centroid, deepest point and reference point

A contact patch has three different representative points. The quantities evaluated at each are as follows.

| Point | Definition | Quantities evaluated at it or fixed by it |
|---|---|---|
| Area centroid $`(Y_c,Z_c)`$ of the overlap region | First area moments of the region between the two splines divided by its area, section 3.5 | $`\alpha_r,\alpha,\gamma`$ and the rail curvature are evaluated at $`Y_c`$; $`\eta_c,r_c,x_c`$ are recovered from the envelope point $`(Y_c,H(Y_c))`$, and the wheel curvature is evaluated there; $`Z_c`$ is reported only |
| Deepest interpenetration $`Y_d`$ | Point of maximum of $`g`$ over the interpenetration interval, section 3.4 | $`\delta_v=g(Y_d)`$, $`\delta_n`$ and the longitudinal chord length $`L`$ |
| Rail material reference point `R` | The point $`(x_R,Y_c,z_r(Y_c))`$ on the undeformed rail surface, section 3.7 | The wheel-rail relative velocity is formed at this point, and the contact force acts at it and is reduced about it; see [Single-wheel contact-model assembly and paired wrench](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md) |

$`Y_d`$ and $`Y_c`$ do not coincide in general; they are equal when the overlap region is symmetric about the vertical line through $`Y_d`$. `R` has the transverse coordinate of the centroid but not its vertical coordinate: $`Z_R`$ lies on the undeformed rail surface, whereas $`Z_c`$ is the area mean of the vertical coordinate over the overlap region. `R` is the reference point of the load; it is not the centroid of a pressure distribution, and the model computes no pressure distribution.

## 4. Algorithm structure

`ContactGeometrySolver::Solve` proceeds in this order:

1. Decode the pose offsets and project each control node into the rail cross-section under the visible-outline condition.
2. When the wheel has been resampled, smooth the projected point list once with the B-spline knot values.
3. Sort by transverse position and bin, retain the outermost point in each bin, and fit the natural cubic spline envelope to the retained points.
4. Sweep the common interval along the knots of the envelope and rail-surface splines, classify it subinterval by subinterval and locate the edges of the interpenetration intervals, the maximum interpenetration and its position.
5. In the same sweep, on each interpenetration interval, integrate the area and the two first moments piece by piece and accumulate the width along the rail surface.
6. From the centroid obtain the angles, wheel station, local radius, curvatures and rail material reference point; from the deepest point obtain the normal penetration and the longitudinal chord length.

The work done once at construction is the laying of the two control-node sets and the fitting of the two profile splines. For $`n_w`$ control nodes, $`n_e`$ envelope knots and $`n_r`$ rail knots, the work of one solve consists of $`O(n_w)`$ projection, sorting ($`O(n_w\log n_w)`$ when the point list is not already ordered), $`O(n_e)`$ envelope fitting and an $`O(n_e+n_r)`$ knot sweep; each sign change adds one bisection to floating-point resolution.

Contact patches are emitted in the sweep order of the interpenetration intervals, that is, in ascending transverse coordinate.

## 5. Discrete approximations, non-smoothness and applicability

- Within one contact patch the rail is treated as a cylinder along the longitudinal axis of the rail profile frame: the projection is taken along this axis, and the variation of the position and attitude of the rail section along the longitudinal direction does not enter contact geometry.
- The visible outline is sampled at the control nodes only, and the profile slope in the condition takes its nodal value; profile features narrower than the node spacing can be missed.
- The normal-orthogonality form requires $`|\tan\beta\,h'_i|\leq1`$; outside that domain, the model uses the clamped continuation $`\sin\tau_s=\pm1`$.
- The position of the centroid on the wheel (second step of section 3.6) is exact for the envelope point at $`\beta=0`$; the longitudinal coordinate of the reference point (section 3.7) is a longitudinal offset from the wheel-profile datum and is likewise exact at $`\beta=0`$. For $`\beta\ne0`$ both are local approximations; the orders of the individual approximations are given in those two sections. The circumferential angle at the centroid is not clamped, and the local rolling radius requires $`|\tan\beta\tan\gamma|<1`$.
- The smoothing of a resampled wheel moves each interior projected point by one sixth of its second difference; where the projected points are spaced nearly uniformly in arc length along the outline, with spacing $`\Delta s`$ and curvature $`\kappa`$, the projected outline therefore moves towards the center of curvature by about $`\kappa\,\Delta s^2/6`$.
- Binning uses $`w_b`$ to decide the transverse competition between projected branches; changing $`w_b`$ changes which folded branch is selected and also changes the envelope knots. Projected points that fall into one bin retain a single point whether or not they come from a fold, so the envelope knots are thinned where the transverse spacing of the projected points is smaller than $`w_b`$.
- The envelope is the natural cubic spline through the retained points, with no shape-preserving slope limiting. The edges, area and maximum of the interpenetration are all computed from this spline and the rail-surface spline; they are exact with respect to the two splines and, with respect to the true surface of revolution, limited by node density and smoothing.
- Contact is decided by $`g>0`$. As the pose varies continuously, an interpenetration interval can appear, vanish, split into two or form from two that join into one; the number of contact patches jumps accordingly, and the per-patch quantities are discontinuous there.
- A change of bin winner and a switch in the position of the deepest point likewise introduce piecewise structure.
- Each pose emits at most 16 contact patches; beyond that, the first 16 in sweep order are retained.
- Curvature requires meaningful local first and second derivatives and a nondegenerate curvature denominator. Near corners, near-vertical tangents or nonsmooth measured profiles make local curvature an unstable descriptor.
- The longitudinal chord length is a closed-form estimate at the deepest point: the tangent plane stands for the rail surface, one rolling circle stands for the wheel surface, and the yaw does not enter; see section 3.8. When $`\cos\varphi+s_d\sin\varphi\le0`$ or the radicand is not positive, it is not a finite positive number; the normal force law rejects a patch whose length is non-finite or nonpositive.
- The model describes a patch as a cross-sectional overlap interval combined with one longitudinal chord. It does not solve a three-dimensional elastic free-boundary problem; the normal and tangential models construct equivalent contact scales from this geometry.

## 6. Implementation mapping

| Theoretical object | Main implementation |
|---|---|
| Natural cubic spline values, derivatives and per-segment polynomials | [natural_cubic_spline.cc](../../../libs/wheel_rail_contact/src/natural_cubic_spline.cc) |
| Side resolution and resampling of the wheel and rail control nodes | [wheel_profile_preprocessing.cc](../../../libs/wheel_rail_contact/src/wheel_profile_preprocessing.cc) |
| Pose decoding, projection, removal of the roll and recovery of the position on the wheel | `Projection` in [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc): `Project` and `SectionAt` |
| Post-projection smoothing and the binned envelope | `SmoothOutline` and `MakeEnvelope` in the same file |
| Sweep of the interpenetration intervals, edge bisection and quadrature | `FindOverlaps`, `Edge` and `Overlap::Integrate` in the same file; for the extrema see `ForEachExtremum` in [profile_geometry_internal.h](../../../libs/wheel_rail_contact/src/profile_geometry_internal.h) |
| Angles, position on the wheel, curvatures, reference point and longitudinal chord length | `MakePatch` in the same file |
| Geometric input pose | [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc) |
| Consumption of the reference point, the rail profile slope angle and the local rolling radius | `WheelRailContactModel::Evaluate` in [wheel_rail_contact_model.cc](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
| Normal-law consumption of the area, the width along the rail surface and the longitudinal chord length | [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) |
