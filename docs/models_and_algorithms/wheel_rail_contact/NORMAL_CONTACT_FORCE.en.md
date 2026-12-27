[中文](NORMAL_CONTACT_FORCE.md)

# Normal contact force

This document explains how ORVD converts the geometry of one contact patch into a normal load. It constructs an equivalent penetration from the overlap cross-section, obtains elastic force and peak pressure from an elliptical Hertz relation, and adds velocity damping scaled by the current secant stiffness. The core law is `NormalContactLaw::Solve` in [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc), and its place in the complete contact chain is `WheelRailContactModel::Evaluate` in [wheel_rail_contact_model.cc](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc).

## 1. Scope

The normal law reads three geometric quantities: cross-sectional overlap area, the width of the interpenetration interval along the rail surface and the longitudinal chord length at the deepest point. It also reads normal approach speed. Its principal mechanical outputs are total normal force, elastic and damping components, longitudinal and lateral semi-axes, equivalent penetration and peak pressure.

See [Contact geometry](CONTACT_GEOMETRY.en.md) for construction of the geometric quantities, [Creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md) for approach speed and the contact frame, and [Tangential contact](TANGENTIAL_CONTACT_FASTSIM.en.md) for tangential consumption of the axes and normal load.

The model assumes two deformable elastic bodies of identical material, the wheel and the rail, and a constant penetration-equivalence factor. It is neither a full three-dimensional elastic free-boundary solution nor a [Hunt–Crossley](https://doi.org/10.1115/1.3423596) penetration-power damping law.

## 2. Notation

| Symbol | Meaning | Implementation quantity |
|---|---|---|
| $`A`$ | Planar cross-sectional overlap area | `cross_section_area_square_meters` |
| $`W`$ | Width of the interpenetration interval along the rail surface, denoted $`W_a`$ in the contact-geometry document | `arc_width_meters` |
| $`L`$ | Longitudinal chord length at the deepest point, from contact geometry | `longitudinal_length_meters` |
| $`h`$ | Equivalent height determined from $`(A,W)`$ by the cross-section relation | Return value of `EquivalentHeight` |
| $`f`$ | Penetration-equivalence factor | `penetration_equivalence_factor` |
| $`\delta_{\mathrm{eq}}`$ | Equivalent penetration | `equivalent_penetration_meters` |
| $`E,\nu`$ | Common Young's modulus and Poisson ratio of both bodies | `ContactMaterial` |
| $`E^*`$ | Effective contact modulus for two identical materials | `equivalent_modulus_pascals` |
| $`a,b`$ | Longitudinal and lateral semi-axes | `longitudinal_semi_axis_meters`, `lateral_semi_axis_meters` |
| $`K(m)`$ | Complete elliptic integral of the first kind with parameter $`m`$ | `CompleteEllipticIntegralFirstKind` |
| $`p_0^{\mathrm H}`$ | Peak pressure of the Hertzian elliptical contact | `maximum_pressure_pascals` |
| $`F_e,F_d,N`$ | Elastic, damping and total normal force | `elastic_force_newtons`, `damping_force_newtons`, `normal_force_newtons` |
| $`v_n`$ | Normal relative speed, positive in approach | `approach_speed_meters_per_second` |
| $`k_s`$ | Current secant stiffness $`F_e/\delta_{\mathrm{eq}}`$ | `secant_stiffness` |
| $`c_{\mathrm{ref}},k_{\mathrm{ref}}`$ | Reference damping and reference stiffness of the damping scaling | `reference_damping_newton_seconds_per_meter`, `reference_stiffness_newtons_per_meter` |
| $`\delta_{\mathrm{act}}`$ | Equivalent-penetration threshold above which the damping term is formed | `damping_activation_penetration_meters` |

## 3. Model

### 3.1 From geometric overlap to equivalent penetration

The quantity $`A`$ from contact geometry describes interpenetration of the two undeformed profiles. The approach in Hertz theory describes relative motion of the remote parts of two elastic bodies. The two are not the same quantity. The model first defines an equivalent height from $`A`$ and $`W`$ and then converts it into an approach with a constant factor.

The equivalent height $`h`$ is determined from area and width by the cross-section relation

```math
A=\frac23Wh+\frac{h^3}{2W}.
```

This is the relation the model adopts to define the equivalent height; the source calls it the EEC relation. $`A`$ is the planar area and $`W`$ the width measured along the rail surface. The right-hand side vanishes at $`h=0`$ and is strictly increasing and unbounded for $`h>0`$, so every $`A>0`$, $`W>0`$ corresponds to a unique positive root $`h`$ and there is no upper bound on area. For shallow contact, that is $`A\ll W^2`$,

```math
h=\frac{3A}{2W}\left[1-\frac{27}{16}\left(\frac{A}{W^2}\right)^2+O\!\left(\left(\frac{A}{W^2}\right)^4\right)\right].
```

The leading term $`\tfrac23Wh`$ is the area of a parabolic segment with base $`W`$ and height $`h`$, so in the shallow limit $`h`$ is the height of the parabolic segment with base $`W`$ and area $`A`$. The area of a circular segment with chord $`c`$ and height $`h`$ expands in $`h/c`$ as $`\tfrac23ch+\tfrac{8}{15}h^3/c+\cdots`$; taking the coefficient of the second term as $`\tfrac12`$ gives a common approximation to the area of a circular segment (see the MathWorld entry [Circular Segment](https://mathworld.wolfram.com/CircularSegment.html), which takes it from Harris and Stocker, Handbook of Mathematics and Computational Science), and the right-hand side of the model has the same form. In the model the width measured along the rail surface takes the place of the chord, and the relation serves only as the definition of $`h`$.

Equivalent penetration then follows from the constant factor:

```math
\delta_{\mathrm{eq}}=f h.
```

$`f`$ is the ratio of the Hertz approach to the equivalent height. The model takes it as a constant that does not vary with patch shape; this is the main approximation of this normal law. The default parameter of the model is $`f=1/0.55\approx1.818`$, and a project may specify another value. For fixed semi-axes the elastic force is proportional to $`\delta_{\mathrm{eq}}`$ (Section 3.3), so using $`h`$ itself as the approach would reduce the elastic force to $`1/f`$ of its value.

### 3.2 Semi-axes

The two semi-axes are taken directly from the two lengths supplied by contact geometry:

```math
b=\frac W2,
\qquad
a=\frac L2.
```

$`L`$ is the longitudinal chord length at the deepest point of interpenetration; its closed form is given in Section 3.8 of [Contact geometry](CONTACT_GEOMETRY.en.md). The normal law does not estimate the longitudinal scale separately: a patch whose $`L`$ is non-finite or non-positive produces no normal force.

### 3.3 Elliptical Hertz relation

For two bodies with the same $`E,\nu`$,

```math
\frac1{E^*}=
\frac{2(1-\nu^2)}{E}.
```

The output axes retain fixed meanings: $`a`$ is longitudinal and $`b`$ is lateral, irrespective of their relative magnitudes. Sorting is local to the normal law and does not change the fixed meaning of the emitted axes; the sorted copies enter the elliptic parameter, $`p_0^{\mathrm H}`$ and $`F_e`$ alike:

```math
a_{\max}=\max(a,b),
\qquad
a_{\min}=\min(a,b),
```

```math
\rho=\frac{a_{\min}}{a_{\max}},
\qquad
m=1-\rho^2.
```

The quantity $`m`$ is eccentricity squared—the elliptic parameter—not the modulus. The complete elliptic integral of the first kind is

```math
K(m)=
\int_0^{\pi/2}
\frac{d\varphi}
{\sqrt{1-m\sin^2\varphi}}.
```

The $`\varphi`$ in this integral is a dummy variable of integration, unrelated to the pose roll.

An elliptical Hertz contact with semi-axes $`a_{\max}\ge a_{\min}`$ has a semi-ellipsoidal pressure distribution, whose peak $`p_0`$ is related to the approach $`\delta`$ of the two bodies and to the load $`P`$ by

```math
\delta=\frac{p_0\,a_{\min}K(m)}{E^*},
\qquad
P=\frac23\pi a_{\max}a_{\min}p_0 .
```

The theory originates in Hertz, [Ueber die Berührung fester elastischer Körper](https://doi.org/10.1515/crll.1882.92.156); the two relations are given in [Chapter 4](https://doi.org/10.1017/CBO9781139171731.005) of Johnson, *Contact Mechanics*. The model uses only these two relations: the approach is taken as $`\delta_{\mathrm{eq}}`$ and the semi-axes are the geometric lengths of Section 3.2, not solved from curvatures and load. Peak pressure and elastic normal force are therefore

```math
p_0^{\mathrm H}=
\frac{\delta_{\mathrm{eq}}E^*}
     {a_{\min}K(m)},
```

```math
F_e=
\frac23\pi a_{\max}a_{\min}p_0^{\mathrm H}.
```

Equivalently,

```math
F_e=
\frac{2\pi}{3}
\frac{a_{\max}E^*\delta_{\mathrm{eq}}}{K(m)}.
```

Inverting $`F_e=\frac23\pi a_{\max}a_{\min}p_0^{\mathrm H}`$ gives $`p_0^{\mathrm H}=3F_e/(2\pi ab)`$. [Tangential contact](TANGENTIAL_CONTACT_FASTSIM.en.md) instead denotes the peak of its FASTSIM paraboloidal pressure by $`p_0^{\mathrm F}=2N/(\pi ab)`$. On the same pair of semi-axes their ratio is

```math
\frac{p_0^{\mathrm F}}{p_0^{\mathrm H}}=\frac{4N}{3F_e},
```

which equals $`4/3`$ only when $`N=F_e`$. The superscripts explicitly distinguish the peaks of the two pressure shapes.

In the circular limit $`a=b`$, $`m=0`$ and $`K(0)=\pi/2`$, giving

```math
F_e=\frac43E^*a\,\delta_{\mathrm{eq}}.
```

For fixed axes, $`F_e`$ is linear in $`\delta_{\mathrm{eq}}`$. The complete wheel-rail system is also nonlinear because contact geometry changes patch shape and scale with state.

### 3.4 Damping and the no-tension condition

The current secant stiffness is

```math
k_s=\frac{F_e}{\delta_{\mathrm{eq}}}.
```

The damping coefficient scales with its square root:

```math
c=c_{\mathrm{ref}}
\sqrt{\frac{k_s}{k_{\mathrm{ref}}}},
\qquad
F_d=cv_n.
```

This term is formed only when $`\delta_{\mathrm{eq}}>\delta_{\mathrm{act}}`$; otherwise $`F_d=0`$. $`\delta_{\mathrm{act}}`$ is a small positive threshold that avoids forming a secant stiffness at vanishing penetration. The total force obeys the no-tension condition

```math
N=\max(0,F_e+F_d).
```

If separation is fast enough to make the unclipped sum negative, the local normal law sets $`N=0`$ and rewrites the reported damping component as $`F_d=-F_e`$, preserving

```math
F_e+F_d=N.
```

For the local normal law, this remains a unilateral-contact result with valid geometry and zero normal load. The complete physical chain passes only patches with $`N>0`$ into the creepage and tangential-contact stages. Thus $`N=0`$ means that a geometric candidate becomes inactive during force assembly, not that it remains a contact patch with Coulomb-friction capacity.

### 3.5 Mathematical domain

The normal law admits a patch on the geometric domain

```math
A>0,\qquad W>0,\qquad L>0,
```

with all three quantities finite. If any condition fails the result is empty: the patch is not in contact and every output is zero. The equivalent penetration must also be positive, which requires $`f>0`$: construction requires only that $`f`$ be finite, and with $`f\le0`$ the result is empty for every patch; the material domain is $`E`$ positive and finite and $`0\leq\nu<1/2`$; the damping scales require $`c_{\mathrm{ref}}>0`$ and $`k_{\mathrm{ref}}>0`$.

On the admissible domain, $`a,b,\delta_{\mathrm{eq}},K(m),p_0^{\mathrm H},F_e`$ are positive.

## 4. Numerical algorithms

### 4.1 Closed form of the equivalent height

The cross-section relation is the cubic equation $`h^3+\tfrac43W^2h-2WA=0`$ in $`h`$; its linear coefficient is positive, so it has exactly one real root. Substituting $`h=\tfrac43W\sinh t`$ and using $`\sinh3t=3\sinh t+4\sinh^3t`$ gives

```math
\sinh3t=\frac{27A}{8W^2},
\qquad
h=\frac43W\sinh\!\left(\frac13\mathop{\mathrm{arsinh}}\frac{27A}{8W^2}\right).
```

`EquivalentHeight` evaluates this expression directly, with no iteration and no tolerance.

### 4.2 Complete elliptic integral of the first kind

The implementation first restricts $`m`$ to a finite closed subinterval of $`[0,1)`$, avoiding the logarithmic divergence as $`m\to1`$. It then uses the arithmetic-geometric mean ([DLMF Eq. 19.8.5](https://dlmf.nist.gov/19.8.E5)):

```math
a_0=1,\qquad g_0=\sqrt{1-m},
```

```math
a_{j+1}=\frac{a_j+g_j}{2},
\qquad
g_{j+1}=\sqrt{a_jg_j},
```

```math
K(m)=
\frac{\pi}
{2\,\mathop{\mathrm{AGM}}(1,\sqrt{1-m})}.
```

The arithmetic-geometric mean converges quadratically. The difference between its arithmetic and geometric iterates is the stopping measure, with a finite iteration cap.

### 4.3 Per-patch evaluation order

The theoretical order of `NormalContactLaw::Solve` is:

1. Determine whether the geometry lies in the admissible domain.
2. Form $`b`$ and $`a`$ from the width and the longitudinal chord length.
3. Evaluate the equivalent height in closed form and form $`\delta_{\mathrm{eq}}`$.
4. Locally sort the axes and compute $`m`$ and $`K(m)`$.
5. Compute $`p_0^{\mathrm H}`$, $`F_e`$ and the secant stiffness.
6. Add damping in its active region and impose the no-tension clipping.
7. Continue to creepage and tangential force only when the complete contact model sees $`N>0`$.

The work per patch consists of one closed-form root evaluation, one bounded arithmetic-geometric-mean iteration and a constant number of scalar operations.

## 5. Non-smoothness and theoretical applicability

- When $`A`$, $`W`$ or $`L`$ crosses the boundary of the admissible geometric domain, the normal-contact state changes branch.
- When an interpenetration interval appears, disappears, splits or merges as the pose changes, the per-patch $`A`$, $`W`$ and $`L`$ jump; the normal law evaluates each patch on its own and applies no smoothing between patches.
- Damping is piecewise-defined at $`\delta_{\mathrm{eq}}=\delta_{\mathrm{act}}`$. The secant stiffness does not vanish as the penetration approaches that threshold, so for $`v_n\neq0`$ both $`F_d`$ and $`N`$ jump discontinuously there rather than merely losing differentiability.
- No-tension clipping is continuous but nondifferentiable at $`F_e+F_d=0`$; the assembly layer also changes the number of retained patches at that boundary.
- Local major/minor-axis sorting changes branch at $`a=b`$, but the symmetric elliptic integral and force remain continuous.
- The model assumes that each interpenetration interval can be represented by an equivalent ellipse with axes $`(a,b)`$ and that the equivalent height of the cross-section can stand in for elastic approach. Strongly conformal contact, coupled multiple patches, plasticity, roughness and material nonlinearity are outside this theory.
- Damping is a linear velocity term scaled by current secant stiffness. It is a low-order closure for contact dissipation and should not be interpreted as the unique law derived from material viscoelasticity.

## 6. Implementation mapping

| Theoretical object | Main implementation |
|---|---|
| Closed-form inversion of the cross-section relation | `EquivalentHeight` in [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) |
| Complete elliptic integral of the first kind | `CompleteEllipticIntegralFirstKind` in the same file |
| Effective modulus, Hertz force and damping | The `NormalContactLaw` constructor and `NormalContactLaw::Solve` in [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) |
| Source of geometric quantities | `ContactGeometrySolver::Solve` in [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |
| Approach speed, positive-load gate and tangential handoff | `WheelRailContactModel::Evaluate` in [wheel_rail_contact_model.cc](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
