[中文](PROFILES_AND_INTERPOLANTS.md)

# Profiles and interpolants

This document describes the mathematical steps by which the ORVD wheel-rail contact layer turns a measured profile into an evaluable surface: side resolution of the point list, two piecewise-cubic interpolants, profile arc-length quadrature and inversion, resampling of a profile by cumulative chord length and a rail gauge datum derived from rail-profile geometry. Each formula either corresponds directly to a source computation or states its mathematical definition; a compact table at the end connects the theoretical objects to their implementation sites.

## 1. Scope

This document covers the six implementation units in `orvd::wheel_rail_contact` that carry those mathematical objects: `ProfilePoints` and `SideResolvedProfile`, `NaturalCubicSpline`, `MonotoneCubicInterpolant`, the profile arc-length algorithms, `WheelProfilePreprocessing` and `ComputeRailGaugeDatum`. It ends with the three kinds of quantities consumed by contact geometry and pose reduction: the wheel and rail control nodes, the natural cubic splines built on the nodes and one rail gauge datum for each rail. File formats, configuration fields and interface catalogs are outside the scope.

The following are explicitly out of scope. How contact geometry projects the wheel nodes, bins them, takes the envelope and finds the interpenetration intervals and contact patches belongs to [`CONTACT_GEOMETRY.en.md`](CONTACT_GEOMETRY.en.md); how the placement of the rail cross-section consumes the rail gauge datum belongs to [`WHEEL_RAIL_POSE_REDUCTION.en.md`](WHEEL_RAIL_POSE_REDUCTION.en.md); normal force, creepages, Kalker coefficients and FASTSIM each have their own document. Interpolation of track-irregularity sequences is not a profile matter; see [`TRACK_IRREGULARITY_SPECTRA.en.md`](../track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.en.md).

The theoretical data flow in the implementation is as follows. The authored points are first resolved to the physical right side. The wheel and the rail each have a resampling step: at a zero step the authored nodes are preserved, and at a positive step each of the two coordinates is fitted by a natural cubic spline in the cumulative chord-length parameter and points are taken anew at equal parameter intervals. The left nodes are the mirror image of the right nodes. Contact geometry builds one `NaturalCubicSpline` on each of the two node sets and, for the wheel, also takes the profile slope at every node. Independently, the authored rail points are rolled and measured against the measuring level at the specified depth to obtain `RailGaugeDatum`. Contact geometry and pose reduction then consume these derived representations rather than querying the authored point list directly.

`MonotoneCubicInterpolant` and the profile arc-length algorithms are independent mathematical units of this layer; the profile data flow above does not pass through them.

## 2. Notation

Frames, wheel sides and signs follow section 2.3 of [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md): profile coordinates are meters in the profile's own frame, lateral across the track, vertical positive downward; `WheelSide::kRight` keeps the authored sign and `WheelSide::kLeft` is the mirror image. The side sign $`\varsigma`$, the rail cant magnitude $`\phi_c`$ and the side-signed cant roll $`\phi_r`$ are registered in that same section and are used here unchanged, not redefined. The notation used in this document is listed below.

| Symbol | Meaning | Code |
|---|---|---|
| $`y`$, $`z`$ | lateral and vertical profile coordinates, in m, vertical positive downward | `lateral_meters`, `vertical_meters` |
| $`n`$, $`y_0\lt y_1\lt\cdots\lt y_{n-1}`$, $`z_i`$ | number of knots, the strictly increasing knots and their values | `knots`, `values` |
| $`h_i=y_{i+1}-y_i`$ | width of the $`i`$-th knot interval | `spacings` |
| $`\delta_i=(z_{i+1}-z_i)/h_i`$ | secant slope over the $`i`$-th interval | `secants` |
| $`m_i`$ | nodal first derivative, the nodal slope | `nodal_slopes` |
| $`\mu_i`$ | nodal second derivative, the moment | `moments` |
| $`t=(y-y_i)/h_i`$ | local parameter inside a segment | `local_parameter` |
| $`\varsigma`$ | side sign, $`+1`$ on the right and $`-1`$ on the left | `sign` in `ResolveForSide` |
| $`\sigma(a,b)`$, $`\Sigma_j`$ | arc length over an interval, cumulative arc length at each knot | `IntegrateProfileArcLength`, `cumulative` |
| $`u`$, $`u_i`$ | cumulative chord-length parameter and its values at the authored points | `ChordParameters` |
| $`\Delta`$ | resampling step | `equal_arc_length_rescan_step_meters` for the wheel, `rail_profile_rescan_step_meters` for the rail |
| $`\hat L`$, $`N`$ | estimate of the profile length and number of resampling segments | `total_arc_length_meters`, `segments` |
| $`G`$, $`d_g`$, $`\phi_c`$, $`\phi_r`$ | track gauge, gauge measuring depth, rail cant magnitude, side-signed cant roll | `track_gauge_meters`, `gauge_measuring_depth_meters`, `rail_cant_radians`, `roll_radians` |
| $`\tilde y(u)`$, $`\tilde z(u)`$ | profile coordinates after roll and their parametric splines | `y`, `z` in `LayRailProfile` |

## 3. Model

### 3.1 Point list, role and side resolution

A profile is the point list. `ProfilePoints` retains the authored order and signs together with a role `ProfileRole` (`kWheel` or `kRail`) and an identifier. The role selects the geometric operations that apply: wheel and rail node laying each accept only a profile of the corresponding role, the gauge datum is defined for a rail profile, and contact geometry distinguishes wheel from rail surfaces. A profile itself carries no station, side or vehicle.

The mathematical prerequisites are equal column lengths, at least two points with every coordinate finite and a lateral coordinate that is strictly monotone in authored order, either ascending or descending. A list that doubles back cannot first be sorted and then interpreted, because sorting changes the original geometric polyline into a different surface; repeated abscissae also make $`z(y)`$ multivalued. This prerequisite means the model cannot express an undercut shape (Section 6).

`ResolveForSide(side)` produces a `SideResolvedProfile`: the same points sorted ascending in the signed lateral coordinate. Writing $`\pi`$ for the permutation that orders $`\varsigma\,y`$ ascending,

```math
y^{(\varsigma)}_i=\varsigma\,y_{\pi(i)},\qquad z^{(\varsigma)}_i=z_{\pi(i)},\qquad \varsigma=\begin{cases}+1,&\texttt{kRight}\\ -1,&\texttt{kLeft}\end{cases}
```

which is `sign * lateral_meters_[order[index]]` in `ResolveForSide`. The right side can only change the order and never a sign; the left side negates the lateral coordinate and then sorts ascending. The track frame's lateral axis pointing right is the basis of the convention. Every interpolant whose independent variable is the lateral coordinate is built on a side-resolved list and never directly on the authored list, because such an interpolant needs a strictly increasing abscissa and the authored list is not required to have one.

Node laying always runs on the physical right side, and its result is then mirrored to the left (Section 3.5). The two sides therefore share one node set: every left node is the mirror image of a right node, and the left and right node sets are exactly symmetric numerically.

### 3.2 Natural cubic spline

`NaturalCubicSpline` is the base representation of a profile surface; for cubic spline interpolation and its natural boundary condition in general, see [de Boor's *A Practical Guide to Splines*](https://link.springer.com/book/9780387953663). Each segment is a cubic in the local parameter $`t=(y-y_i)/h_i`$, stored in scaled Hermite form:

```math
p_i(t)=c_{0,i}+c_{1,i}\,t+c_{2,i}\,t^{2}+c_{3,i}\,t^{3},\qquad t=\frac{y-y_i}{h_i}\in[0,1]
```

```math
\begin{aligned}
c_{0,i}&=z_i,
\\ c_{1,i}&=h_i\,m_i,
\\ c_{2,i}&=-3z_i+3z_{i+1}-2h_i\,m_i-h_i\,m_{i+1},
\\ c_{3,i}&=2z_i-2z_{i+1}+h_i\,m_i+h_i\,m_{i+1}
\end{aligned}
```

The four coefficients are, in order, `constant`, `linear`, `quadratic` and `cubic` of `SegmentCoefficients`. The first and second derivatives come from the same coefficients, in `EvaluateFirstDerivative` and `EvaluateSecondDerivative`:

```math
z'(y)=\frac{1}{h_i}\left(c_{1,i}+2c_{2,i}\,t+3c_{3,i}\,t^{2}\right),\qquad
z''(y)=\frac{1}{h_i^{2}}\left(2c_{2,i}+6c_{3,i}\,t\right)
```

The nodal slopes $`m_i`$ come from one of the two construction paths of `SolveNodalSlopes`. On strictly equally spaced data the two are analytically equivalent. If data merely fall within the finite-precision uniformity criterion below, however, the uniform path still substitutes $`h_0`$ for every actual spacing and the two paths no longer solve exactly the same interpolation problem. `SpacingsAreUniform` selects the path from the data:

```math
\left|h_i-h_0\right|\le\tau_{\mathrm{abs}}+\tau_{\mathrm{rel}}\,|h_0|\qquad\forall\,i
```

where the absolute tolerance $`\tau_{\mathrm{abs}}=10^{-12}`$ is in the units of the knot abscissa and the relative tolerance $`\tau_{\mathrm{rel}}=10^{-9}`$ is referenced to the first spacing $`h_0`$; the relative part lets one criterion serve grids whose spacings differ by several orders of magnitude. A grid that passes is constructed and located on the idealized grid $`y_0+i\,h_0`$. The difference between actual $`y_i`$ and idealized nodes is therefore a modelling approximation of this fast path, not merely a storage detail.

The uniform path solves a spacing-independent tridiagonal system directly for the slopes; the natural boundary condition is expressed in slopes and no moment ever appears:

```math
\begin{aligned}
2m_0+m_1&=\frac{3}{h}\,(z_1-z_0),
\\ m_{i-1}+4m_i+m_{i+1}&=\frac{3}{h}\,(z_{i+1}-z_{i-1}),\qquad 1\le i\le n-2,
\\ m_{n-2}+2m_{n-1}&=\frac{3}{h}\,(z_{n-1}-z_{n-2})
\end{aligned}
```

For $`n=2`$ both end slopes are the secant. The diagonal does not depend on spacing, avoiding direct placement of a very small $`h`$ on the diagonal of the moment system.

The general path solves the classical moment system over the interior nodes; the two end moments are left out of the system rather than added as rows, so the natural boundary condition holds exactly instead of approximately:

```math
h_{i-1}\mu_{i-1}+2\,(h_{i-1}+h_i)\,\mu_i+h_i\mu_{i+1}=6\,(\delta_i-\delta_{i-1}),\qquad 1\le i\le n-2,\qquad \mu_0=\mu_{n-1}=0
```

The slopes the segment form needs are then derived from the moments:

```math
m_i=\delta_i-\frac{h_i}{6}\,(2\mu_i+\mu_{i+1}),\quad 0\le i\le n-2,\qquad
m_{n-1}=\delta_{n-2}+\frac{h_{n-2}}{6}\,(\mu_{n-2}+2\mu_{n-1})
```

The behaviour outside the knot range is a deliberate choice and not polynomial continuation. A profile has no meaning beyond its last measured point, and a cubic continued past the flange root produces a surface that looks plausible and is not there. Hence:

```math
z(y)=\begin{cases}z_0,&y\le y_0\\ z_{n-1},&y\ge y_{n-1}\end{cases},\qquad
z'(y)=0\quad(y\lt y_0\ \lor\ y\gt y_{n-1}),\qquad
z''(y)=0\quad(y\le y_0\ \lor\ y\ge y_{n-1})
```

The value is held flat outside; the first derivative is zero only strictly outside and takes the one-sided interior slope at a boundary knot itself, so it has a step at an end when that slope is non-zero; the second derivative is exactly zero at and outside both boundary knots, which makes the natural boundary condition an exact value rather than rounding noise. The strict-versus-inclusive difference among the three predicates is the implementation's contract, not an oversight.

`nodal_slopes()` provides the slopes obtained during construction: a wheel profile that has not been resampled takes them as the profile slopes at its control nodes, and another Hermite representation may also reuse them on the same nodes. Knot values, knot slopes and interval widths together uniquely determine each cubic segment. Section 3.3 distinguishes the equality of these ideal piecewise polynomials from pointwise equality of their finite-precision public evaluators.

The spline also exposes, segment by segment, the knots `knot(i)` and the polynomial coefficients `polynomial(i)`. Contact geometry uses them to sweep along the knots of two splines in step, evaluating each segment directly without repeated location; the rail gauge datum uses them to find the extrema of the coordinates on each segment. The pose-dependent envelope spline is refitted by `Fit` at every pose, with the same mathematics of construction and evaluation.

### 3.3 Shape-preserving cubic interpolant

`MonotoneCubicInterpolant` uses the same scaled Hermite segment form as the natural cubic spline (the four coefficient formulas of Section 3.2 are identical); the differences lie in the source of nodal slopes and the rule for derivatives outside the knots. When constructed by the limited-slope rule of `FromValues`, it is generally $`C^1`$ rather than $`C^2`$, but every monotone data interval remains monotone and stays within the interval spanned by its endpoint values. The same conclusion holds for `FromNodalSlopes` only when the supplied slopes already satisfy the corresponding monotone-Hermite conditions; arbitrary finite slopes may overshoot. This trade-off targets a nearly discontinuous change in slope: a $`C^2`$ interpolant may respond with a ripple small in value but large in derivative.

`FromValues` derives the nodal slopes from the values themselves, with the rule `ComputeShapePreservingNodalSlopes`. At an interior node:

```math
m_i=\begin{cases}
0,&\delta_{i-1}\,\delta_i\le 0
\\ \dfrac{w_{\mathrm L}+w_{\mathrm R}}{\dfrac{w_{\mathrm L}}{\delta_{i-1}}+\dfrac{w_{\mathrm R}}{\delta_i}},&\text{otherwise}
\end{cases},\qquad
w_{\mathrm L}=2h_i+h_{i-1},\quad w_{\mathrm R}=h_i+2h_{i-1}
```

Where the two neighboring secants disagree in sign or either is zero the slope is set to zero, which is what keeps a flat run flat and a monotone run from reversing; otherwise it is a weighted harmonic mean, corresponding to `left_weight`, `right_weight` and `(left_weight + right_weight) / (left_weight / left_secant + right_weight / right_secant)` in the source. The source comment stresses that the doubled interval on each weight is the one on the far side of the secant that weight divides, and that pairing them the other way round is invisible on an equally spaced grid and wrong everywhere else. The endpoints use the one-sided three-point formula limited twice, in `EndpointSlope`:

```math
\tilde m_0=\frac{(2h_0+h_1)\,\delta_0-h_0\,\delta_1}{h_0+h_1},\qquad
m_0=\begin{cases}0,&\tilde m_0\,\delta_0\le 0\\ 3\delta_0,&\delta_0\,\delta_1\lt 0\ \land\ |\tilde m_0|\gt 3|\delta_0|\\ \tilde m_0,&\text{otherwise}\end{cases}
```

The right end applies the same rule with $`(h_{n-2},h_{n-3},\delta_{n-2},\delta_{n-3})`$; for $`n=2`$ both end slopes are the secant. The second limit is what keeps an end segment from overshooting the way an unlimited one-sided formula does.

The weighted harmonic mean at the interior nodes comes from [the local monotone piecewise cubic method of Fritsch and Butland](https://doi.org/10.1137/0905021); the same interior formula and the limited one-sided three-point endpoint formula are given in Chapter 3 of [Moler's *Numerical Computing with MATLAB*](https://doi.org/10.1137/1.9780898717952). Shape preservation follows from bounds on the ratios of the nodal slopes to the secant. On an interval with $`\delta_i\ne0`$ write $`r_{\mathrm L}=m_i/\delta_i`$ and $`r_{\mathrm R}=m_{i+1}/\delta_i`$; the segment form of Section 3.2 gives

```math
\begin{aligned}
z'(y)&=\delta_i\left[r_{\mathrm L}(1-t)^2+2\,(3-r_{\mathrm L}-r_{\mathrm R})\,t(1-t)+r_{\mathrm R}\,t^2\right]
\\ &=\delta_i\left[\left(\sqrt{r_{\mathrm L}}\,(1-t)-\sqrt{r_{\mathrm R}}\,t\right)^2+2\left(3-r_{\mathrm L}-r_{\mathrm R}+\sqrt{r_{\mathrm L}r_{\mathrm R}}\right)t(1-t)\right],
\end{aligned}
```

where the second equality uses $`r_{\mathrm L},r_{\mathrm R}\ge0`$. When $`0\le r_{\mathrm L},r_{\mathrm R}\le3`$, $`r_{\mathrm L}+r_{\mathrm R}-\sqrt{r_{\mathrm L}r_{\mathrm R}}\le\max(r_{\mathrm L},r_{\mathrm R})\le3`$, the bracket is non-negative for $`t\in[0,1]`$, $`z'`$ never takes the sign opposite to $`\delta_i`$, and the segment is monotone. This square is a subset of the monotonicity region of a cubic Hermite segment given by [Fritsch and Carlson](https://doi.org/10.1137/0717021). The slope rule above satisfies the condition: the weighted harmonic mean has the sign of both secants and a magnitude of at most $`3\min(|\delta_{i-1}|,|\delta_i|)`$; an endpoint slope is either zero or has the sign of the adjacent secant and a magnitude of at most three times it. On an interval with $`\delta_i=0`$ both end slopes are zero and the segment is constant.

`FromNodalSlopes` uses the supplied slopes directly, so those slopes determine whether the result is shape preserving. In exact arithmetic, if donor and recipient use the same knots, values and interval widths, the two endpoint values and slopes uniquely determine the same Hermite cubic on every interval: their **ideal piecewise polynomials** are identical. When the donor natural spline uses the uniform path, its segments use the ideal width $`h_0`$, while `MonotoneCubicInterpolant` uses the actual $`h_i`$, and even the segment polynomials generally differ.

Even when the ideal piecewise polynomials are identical, the two public evaluators need not agree bit for bit at every floating-point input. `NaturalCubicSpline::Locate` snaps a local parameter within `kLocalParameterSnap` of a knot onto that knot, whereas `MonotoneCubicInterpolant::Locate` only clamps the parameter to $`[0,1]`$. They can therefore use different $`t`$ values near knots, and the right-end evaluation paths also differ: the two representations cannot be described as the same pointwise function in finite precision.

There are two rules for derivatives outside the knots, chosen by the construction parameter `OutsideDerivativeRule`. The default `kHoldEndpointDerivative` holds the endpoint derivative outside, deliberately inconsistent with the flat value, which is the reading a consumer wants when it is extrapolating a surface it knows continues; `kZeroOutsideKnots` gives the consistent reading: the first derivative is zero strictly outside and the second derivative is zero at and outside the boundary knots. The first predicate is strict and the second inclusive, the same asymmetry the natural spline makes and for the same reason. The value is held flat under both rules.

### 3.4 Profile arc length

The profile curve is the graph of the spline $`z(y)`$, and its arc length is

```math
\sigma(a,b)=\int_a^b\sqrt{1+z'(y)^2}\,dy
```

The integrand is smooth inside a spline segment and loses higher-order smoothness across a knot, which decides the whole design: the quadrature rule is applied once per knot interval and never across one. A single rule spread over the whole profile would lose most of its accuracy at every knot, and, more to the point, the cumulative table and the station search must integrate the same way or the stations they agree on drift apart. `IntegrateProfileArcLength(profile, from, to)` applies a sixteen-point Gauss–Legendre rule over one interval, which is exact for polynomials of degree at most 31; the rule is symmetric, and each of the eight positive nodes is evaluated once on each side of the interval midpoint:

```math
\sigma(a,b)\approx\eta\sum_{k=1}^{8}w_k\left[\sqrt{1+z'(c-\eta\,\xi_k)^2}+\sqrt{1+z'(c+\eta\,\xi_k)^2}\right],\qquad c=\frac{a+b}{2},\quad \eta=\frac{b-a}{2}
```

which is `half_width * sum`, each term formed with `std::hypot(1.0, profile.EvaluateFirstDerivative(...))`. An empty or reversed interval (`!(to > from)`) returns zero; the function does not know where the knots are, and not spanning one is the caller's responsibility. The cumulative table is formed interval by interval in `AccumulateProfileArcLength`, $`\Sigma_0=0`$, $`\Sigma_{j+1}=\Sigma_j+\sigma(y_j,y_{j+1})`$. The inverse question, the lateral coordinate at which the arc length from the first knot reaches $`\sigma^\star`$, is answered by `FindLateralCoordinateAtArcLength`, which brackets the answer inside one knot interval and halves that bracket a fixed number of times (section 4.4).

### 3.5 Profile resampling and control nodes

`WheelProfilePreprocessing` turns an authored profile into the control nodes used by contact geometry. The wheel and the rail follow the same construction, each with its own step $`\Delta`$: `LayControlNodes` accepts only a wheel profile and `LayRailControlNodes` only a rail profile. Each node carries three quantities: the lateral coordinate, the vertical coordinate and the profile slope $`dz/dy`$.

A zero step preserves the authored nodes: the nodes are the authored points resolved to the right side, and the profile slope is the nodal slope of the natural cubic spline through those points.

At a positive step the profile is treated as a planar parametric curve and points are taken anew. The parameter is the cumulative chord length of the authored polyline:

```math
u_0=0,\qquad u_{i}=u_{i-1}+\sqrt{(y_i-y_{i-1})^2+(z_i-z_{i-1})^2},
```

and each of the two coordinates is fitted by a natural cubic spline in $`u`$, giving $`y(u)`$ and $`z(u)`$. Representing the profile as a parametric curve makes the node density follow curve length rather than the lateral projection: steep regions such as the flange are resolved at a curve-length density close to that of the tread. The curve length is estimated by a polyline inscribed in the parametric splines, with its vertices at $`2n`$ equal parameter intervals, $`n`$ being the number of authored points:

```math
\hat L=\sum_{k=1}^{2n}\left\lVert\mathbf p\!\left(\tfrac{k}{2n}u_{n-1}\right)-\mathbf p\!\left(\tfrac{k-1}{2n}u_{n-1}\right)\right\rVert,
\qquad \mathbf p(u)=\bigl(y(u),z(u)\bigr).
```

The number of segments is

```math
N=\left\lfloor\frac{\hat L}{\Delta}\right\rfloor+\begin{cases}1,&\text{wheel}\\0,&\text{rail}\end{cases}
```

That is, for the same estimated profile length and resampling step, the wheel takes one more segment than the rail. $`N\ge1`$ is a prerequisite of the construction; otherwise the step is unusable for that profile. The $`N+1`$ nodes are taken at equal parameter intervals:

```math
u^{(j)}=\frac{j}{N}\,u_{n-1},\qquad
y_j=y(u^{(j)}),\quad z_j=z(u^{(j)}),\quad
\left.\frac{dz}{dy}\right|_j=\frac{z'(u^{(j)})}{y'(u^{(j)})},\qquad 0\le j\le N.
```

The first and last nodes fall on the two ends of the parameter range and are the two endpoints of the authored profile. $`\Delta`$ is a target spacing, not an exact one: the nodes divide the chord-length parameter equally, and the mean spacing measured by $`\hat L`$ is $`\hat L/N`$, slightly less than $`\Delta`$ for the wheel and not less than $`\Delta`$ for the rail; the spacing of neighboring nodes along the true arc length is not guaranteed to be equal.

The left nodes are the right nodes reversed with the lateral coordinate negated, and the profile slope changes sign with it:

```math
y^{\mathrm L}_j=-\,y^{\mathrm R}_{N-j},\qquad z^{\mathrm L}_j=z^{\mathrm R}_{N-j},\qquad
\left.\frac{dz}{dy}\right|^{\mathrm L}_j=-\left.\frac{dz}{dy}\right|^{\mathrm R}_{N-j},\qquad 0\le j\le N.
```

On these nodes contact geometry builds a further natural cubic spline, with the lateral coordinate as its independent variable, as the continuous wheel or rail surface. It passes through the resampled nodes but generally not through the authored interior points. Resampling is therefore a rediscretization followed by reinterpolation, not a lossless reparameterization of the authored curve. The resampled lateral coordinates must still be strictly increasing for this spline to be constructed. The visible outline of the wheel is sampled at the control nodes only and uses the profile slopes at the nodes; see [Contact geometry](CONTACT_GEOMETRY.en.md), section 3.2.

### 3.6 Rail gauge datum

A track gauge is measured between the gauge faces of the two rails, not between the crowns: the gauge face of a rail is the point of its head nearest the track center within the range from the rail crown down to a stated depth below it. The lateral position of a rail-profile origin is therefore not simply half the gauge but half the gauge plus the distance from the gauge face to that origin. This distance depends jointly on rail shape, measuring depth and rail cant.

The construction is carried out once, on the right rail only. Under a positive cant the right rail leans toward the track center, which with the lateral axis pointing right and the vertical axis pointing down is a negative roll $`-\phi_c`$ about the forward axis. The right-side authored points are first rolled about the profile origin:

```math
\begin{bmatrix}\tilde y_i\\ \tilde z_i\end{bmatrix}=\begin{bmatrix}\cos\phi_c&\sin\phi_c\\ -\sin\phi_c&\cos\phi_c\end{bmatrix}\begin{bmatrix}y_i\\ z_i\end{bmatrix},
```

and then, with the cumulative chord length of the authored polyline before the roll as parameter, each of the two coordinates is fitted by a natural cubic spline, giving $`\tilde y(u)`$ and $`\tilde z(u)`$. The gauge face is measured on this smooth parametric curve and not on the polyline of the measured points: the laid rail head is a curve, and an intersection taken on the polyline would move with the density of the authored points.

The rail crown is the least vertical coordinate on the curve (the vertical axis points down), and the measuring level is $`z_{\mathrm{level}}=\min_u\tilde z(u)+d_g`$. The gauge face is the point nearest the track center on the part of the curve above the measuring level:

```math
y_{\mathrm{face}}=\min\left\{\tilde y(u):\ \tilde z(u)\le z_{\mathrm{level}}\right\}.
```

The least lateral coordinate of this part is taken, rather than the intersection of the curve with the measuring level, because the innermost point of the laid rail head may lie above the measuring level. The three outputs are

```math
\text{offset}=-\,y_{\mathrm{face}},\qquad
y_{\mathrm{datum}}=\varsigma\left(\frac{G}{2}+\text{offset}\right),\qquad
\phi_r=-\varsigma\,\phi_c
```

namely `gauge_face_offset_meters`, `lateral_datum_meters` and `roll_radians`. The left rail is the exact mirror image of the right rail: the offset is the same, the lateral datum and the roll are negated, and the laid profile coordinate lists are the reversed mirror image of those of the right rail. Equal left and right offsets are therefore a property of the construction and do not depend on any symmetry of the authored rail profile itself.

The construction requires $`G>0`$, $`d_g>0`$ and a finite $`\phi_c`$, and requires the curve to descend at least to the measuring level. A profile whose rail head reaches less than $`d_g`$ below the rail crown has no gauge face; the construction then terminates with an error that names the profile identifier and the measuring depth.

## 4. Algorithm

### 4.1 Side resolution

The mathematical prerequisites of an authored point list are equal column lengths, at least two points with every coordinate finite and a lateral coordinate that is strictly monotone in authored order. `ResolveForSide` builds an index array, sorts it by the key $`\varsigma y`$, and reads the points in that order. Pairwise-distinct lateral coordinates make the result unique. The process is $`O(n\log n)`$ and produces strictly increasing abscissae for every downstream interpolant.

### 4.2 Spline construction and evaluation

Spline construction forms positive spacings $`h_i`$, detects uniformity, solves for nodal slopes and forms the segment coefficients. The shared `SolveTridiagonal` uses Thomas elimination without pivoting; when the absolute value of an elimination pivot is below $`10^{-15}`$ the system is judged numerically singular and the construction terminates. Because the threshold is absolute, a general grid with extremely small spacing can be affected while the dimensionless diagonal system of the uniform path is not scaled in the same way. The uniform system has size $`n`$, the general moment system size $`n-2`$; for $`n=2`$ no system is required. Both construction paths are $`O(n)`$.

`Locate` maps an abscissa to a segment and local parameter. The uniform path takes `std::floor` of $`(y-y_0)/h_0`$ in $`O(1)`$; the general path uses `std::upper_bound` over the knots in $`O(\log n)`$. It then snaps the local parameter with the threshold `kLocalParameterSnap`, which is $`10^{-12}`$: $`t\le`$ `kLocalParameterSnap` goes to the current segment start $`t=0`$ and $`t\ge1-`$ `kLocalParameterSnap` to the next segment start (or to $`t=1`$ on the final segment). On the general path this stabilizes the tabulated value at a knot. Uniform-path location uses the idealized grid, so the same conclusion holds at an actual input knot only when its local displacement from the ideal knot is within the snap threshold. Values are held flat outside the domain; the first derivative is zero strictly outside but takes the one-sided interior slope at a boundary; the second derivative is zero at and outside both boundary knots.

The flat continuation may create non-smoothness at the two boundary knots: when an interior one-sided slope is non-zero, the first derivative jumps to zero outside that boundary; when the slope is zero, the first derivative is continuous. Returning zero for the second derivative at the boundary agrees with the natural boundary condition; the general path sets $`\mu_0=\mu_{n-1}=0`$ directly, and the two boundary equations of the uniform path are equivalent in exact arithmetic. The two construction paths are analytically equivalent on strictly uniform data, but their location formulas and rounding sequences differ, so their finite-precision results can still differ.

### 4.3 Shape-preserving slopes and segment location

`ComputeShapePreservingNodalSlopes` first forms every $`h_i`$ and $`\delta_i`$, then applies the one-sided endpoint formulas and weighted harmonic means of Section 3.3 to obtain $`m_i`$, in $`O(n)`$.

`MonotoneCubicInterpolant::Locate` always performs a binary search over actual knots. It has no uniform-grid path and no knot-snap tolerance. The local parameter is only restricted by

```math
t=\mathop{\mathrm{clamp}}\!\left(\frac{y-y_i}{h_i},0,1\right)
```

The left end uses the first segment at $`t=0`$ and the right end the last segment at $`t=1`$. The left value is therefore formed as $`c_0=z_0`$, while the right value is formed as $`c_0+c_1+c_2+c_3`$. The latter equals $`z_{n-1}`$ in exact arithmetic but floating-point summation does not promise bitwise equality with the stored endpoint value. Segment location is $`O(\log n)`$.

### 4.4 Arc-length quadrature and inverse search

The sixteen-point rule in `IntegrateProfileArcLength` is stored as eight positive nodes and weights, used symmetrically about the interval midpoint; the weights summing to two over the full set is the identity a reader can check against the table. The literals of the two arrays `kGaussLegendreAbscissae` and `kGaussLegendreWeights` are:

| $`k`$ | $`\xi_k`$ | $`w_k`$ |
|---|---|---|
| 1 | `0.095012509837637440185319335424958` | `0.189450610455068496285396723208283` |
| 2 | `0.281603550779258913230460501460496` | `0.182603415044923588866763667969219` |
| 3 | `0.458016777657227386342419442983577` | `0.169156519395002538189312079030359` |
| 4 | `0.617876244402643748446671764048791` | `0.149595988816576732081501730547479` |
| 5 | `0.755404408355003033895101194847442` | `0.124628971255533872052476282192017` |
| 6 | `0.865631202387831743880467897712393` | `0.095158511682492784809925107602246` |
| 7 | `0.944575023073232576077988415534608` | `0.062253523938647892862843836994378` |
| 8 | `0.989400934991649932596154173450333` | `0.027152459411754094851780572456018` |

`AccumulateProfileArcLength` applies the single-interval rule once to every strictly increasing knot interval, requiring $`O(16\,n)`$ derivative evaluations.

Given $`\sigma^\star\in[\Sigma_0,\Sigma_{n-1}]`$, `FindLateralCoordinateAtArcLength` uses `std::upper_bound` to find the unique cumulative-length interval $`j`$, sets the local target to $`\sigma^\star-\Sigma_j`$, and performs 64 bisections over $`[y_j,y_{j+1}]`$: the bracket width is halved each time, and after 64 halvings it is $`2^{-64}`$ of the width of that knot interval or has already shrunk to floating-point resolution. Each step compares $`\sigma(y_j,y_{\mathrm{mid}})`$ with the local target and returns the final bracket midpoint. Since $`\sqrt{1+z'^2}>0`$, arc length is strictly increasing in $`y`$ and the root in this interval is unique; every quadrature remains inside one spline segment. A fixed iteration count makes the discrete inverse a deterministic function of its inputs, but its result is still affected by quadrature and floating-point rounding and is not an analytic exact root.

### 4.5 Resampling

Let the step satisfy $`\Delta\ge0`$. `LayControlNodes` and `LayRailControlNodes` follow this procedure:

```text
right = authored.ResolveForSide(kRight)
if step == 0:
    nodes = (right.y, right.z, NaturalCubicSpline(right.y, right.z).nodal_slopes())
else:
    u = cumulative chord length of (right.y, right.z)
    y(u) = NaturalCubicSpline(u, right.y);  z(u) = NaturalCubicSpline(u, right.z)
    L_hat = length of the polyline through (y, z) at 2n equal intervals of u
    N = floor(L_hat / step) + (1 if wheel else 0)
    for j = 0 .. N:
        u_j = u.back * j / N
        nodes.append((y(u_j), z(u_j), z'(u_j) / y'(u_j)))
if side == kLeft: nodes = reverse(nodes) with y -> -y, slope -> -slope
```

In the right-side ordering the lateral coordinates of the authored points are strictly increasing, so the chord between two neighboring points has positive length; the chord-length parameter is therefore strictly increasing and the two parametric splines can always be constructed. Constructing the two splines is $`O(n)`$, the length estimate evaluates at $`2n+1`$ parameter points, and taking the nodes takes $`N+1`$ value and derivative evaluations.

### 4.6 Constructing the gauge datum

`LayRailProfile` first resolves the authored point list to the right side, computes the cumulative chord-length parameter, applies the roll and fits the two parametric splines. On every segment each of the two coordinates is a cubic polynomial, whose extrema follow from the quadratic equation for its derivative. Sorting all knots together with these extrema gives a set of cut points; between neighboring cut points both coordinates are monotone.

The rail crown is the least vertical coordinate over all cut points. The pieces are then processed one by one. The two ends of a piece are ordered by vertical coordinate into the higher end $`a`$ and the lower end $`b`$. When $`a`$ is below the measuring level the whole piece is skipped. Otherwise the lateral coordinate of $`a`$ enters the comparison; when $`b`$ is also above the measuring level the lateral coordinate of $`b`$ enters the comparison, and when $`b`$ is below the measuring level the equation $`\tilde z(u)=z_{\mathrm{level}}`$ is solved on $`[a,b]`$ by bisection to the floating-point limit and the lateral coordinate of the intersection enters the comparison. The lateral coordinate is monotone within a piece, so the least lateral coordinate over the part of the piece that satisfies $`\tilde z\le z_{\mathrm{level}}`$ is attained at one of these two endpoints. Sorting costs $`O(n\log n)`$; the rest is $`O(n)`$ plus one bisection per intersection.

`ComputeRailGaugeDatum` returns the datum from this result.

## 5. Implementation mapping

The table locates only the implementations that carry the central mathematical relations; it is not an interface or configuration reference.

| Theoretical object or algorithm | Main implementation | Source |
|---|---|---|
| Authored points and left/right side resolution | `ProfilePoints`, `SideResolvedProfile` | [`profile_points.cc`](../../../libs/wheel_rail_contact/src/profile_points.cc) |
| Natural cubic spline, uniformity detection, nodal slopes and knot snapping | `NaturalCubicSpline`, `SpacingsAreUniform`, `SolveNodalSlopes`, `Locate` | [`natural_cubic_spline.cc`](../../../libs/wheel_rail_contact/src/natural_cubic_spline.cc) |
| Shape-preserving slopes and Hermite interpolation | `ComputeShapePreservingNodalSlopes`, `MonotoneCubicInterpolant` | [`monotone_cubic_interpolant.cc`](../../../libs/wheel_rail_contact/src/monotone_cubic_interpolant.cc) |
| Single-segment arc length, cumulative length and inversion | `IntegrateProfileArcLength`, `AccumulateProfileArcLength`, `FindLateralCoordinateAtArcLength` | [`profile_arc_length.cc`](../../../libs/wheel_rail_contact/src/profile_arc_length.cc) |
| Resampling by cumulative chord length and left/right mirroring | `WheelProfilePreprocessing::LayControlNodes`, `LayRailControlNodes` | [`wheel_profile_preprocessing.cc`](../../../libs/wheel_rail_contact/src/wheel_profile_preprocessing.cc) |
| Cumulative chord-length parameter and extrema of a cubic polynomial | `ChordParameters`, `ForEachExtremum` | [`profile_geometry_internal.h`](../../../libs/wheel_rail_contact/src/profile_geometry_internal.h) |
| Gauge face and rail gauge datum on the laid parametric curve | `LayRailProfile`, `ComputeRailGaugeDatum` | [`rail_gauge_datum.cc`](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) |
| Wheel-surface and rail-surface splines built by contact geometry on the control nodes | construction of `ContactGeometrySolver` | [`contact_geometry.cc`](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |

## 6. Theoretical assumptions and range of applicability

- A profile is represented as a single-valued graph $`z(y)`$, and authored lateral coordinates must be strictly monotone. An undercut rail head or flange for which one $`y`$ maps to several $`z`$ values cannot be represented as one profile in this model.
- The natural cubic spline is $`C^2`$ in its interior and has zero endpoint moments. Flat continuation beyond the measured span generally makes the first derivative jump at both boundaries. This continuation does not imply material outside the measured profile.
- The uniform fast path idealizes every grid that passes its tolerance as $`y_0+i h_0`$. When actual knots differ from that ideal grid, this is a finite-precision geometric approximation; knot snapping also makes its pointwise floating-point function differ from the general path.
- The slope rule of `FromValues` produces a shape-preserving piecewise Hermite curve. `FromNodalSlopes` has the same property only when the supplied slopes satisfy the corresponding monotone-Hermite conditions; arbitrary finite slopes may overshoot.
- When natural-spline nodal slopes are reused, identical knots, values and interval widths guarantee only that the exact-arithmetic piecewise polynomials agree. Knot snapping, local-parameter clamping, right-end evaluation order and uniform-grid idealization can all prevent bitwise equality of public evaluation results.
- Arc length is approximated by fixed sixteen-point Gauss–Legendre quadrature on each spline segment, and inversion by 64 fixed bisections. Because the integrand is strictly positive, the arc-length map is strictly increasing and its inverse is unique within the knot interval; this does not turn the quadrature result into analytic arc length.
- Resampling takes points at equal parameter intervals along the two chord-length parametric splines and then constructs from these nodes a spline with the lateral coordinate as its independent variable; the latter generally does not pass through the authored interior points. The length estimate uses an inscribed polyline, so the node spacing is only approximately equal to the step. The resampled lateral coordinates must remain strictly increasing.
- The rail gauge datum is measured on the parametric spline curve of the laid right rail, taking the innermost point of the part above the measuring level. The left rail is the mirror image of the right rail by construction, with equal left and right offsets and opposite datums and rolls. The shape of the parametric splines between the authored points enters the result, and where the authored points are sparse the gauge-face position is affected by the interpolation.
