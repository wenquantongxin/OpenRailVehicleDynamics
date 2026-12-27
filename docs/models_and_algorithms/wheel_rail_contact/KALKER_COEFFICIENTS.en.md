[中文](KALKER_COEFFICIENTS.md)

# Kalker linear creepage coefficients

This chapter describes the three Kalker coefficients used by ORVD's tangential contact model and how they are obtained from Poisson's ratio and the contact-ellipse semi-axis ratio. The finite table, interpolation and slender-ellipse asymptotic expressions are implemented in [`kalker_coefficient_table.cc`](../../../libs/wheel_rail_contact/src/kalker_coefficient_table.cc); the coefficients then enter [FASTSIM tangential contact](TANGENTIAL_CONTACT_FASTSIM.en.md).

## 1. Notation and role

Let $`a`$ and $`b`$ be the contact ellipse's semi-axes in the rolling and lateral directions, respectively, and define

```math
\kappa=\frac{a}{b},\qquad \kappa>0,
```

Only positive finite semi-axis ratios are considered below; whether the coefficient functions are defined for positive finite values outside the table depends on the outside-table rule of Section 3. This document locally uses $`\kappa`$ for the contact-ellipse semi-axis ratio; it is unrelated to the identically shaped symbol for planar curvature in the track-geometry documents. With Young's modulus $`E`$ and Poisson's ratio $`\nu`$, the shear modulus is

```math
G=\frac{E}{2(1+\nu)}.
```

The implementation supplies three dimensionless coefficients: longitudinal $`C_{11}`$, lateral $`C_{22}`$ and lateral-spin coupling $`C_{23}`$. The tangential solver converts them into three flexibility scales:

```math
L_x=\frac{8a}{3C_{11}G},\qquad
L_y=\frac{8a}{3C_{22}G},\qquad
L_{sp}=\frac{\pi a\sqrt{\kappa}}{4C_{23}G}.
```

$`C_{11}`$ and $`C_{22}`$ control longitudinal and lateral stress build-up due to translational creepage; $`C_{23}`$ controls the coupling between spin and stress build-up in both directions. This implementation does not use $`C_{33}`$: spin is handled by the within-patch strip march, and the result contains no direct spin moment about the patch normal.

Let $`\xi_x`$, $`\xi_y`$ and $`\xi_{sp}`$ be the longitudinal, lateral and spin creepages, the spin creepage having units of $`\mathrm{m}^{-1}`$; all three are defined in [Creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md). Let $`V`$ be the signed creepage reference speed after flooring. Following the direction convention of Section 2.1 of [FASTSIM strip marching](TANGENTIAL_CONTACT_FASTSIM.en.md), the solver uses $`\widetilde{\xi}_{sp}=\mathop{\mathrm{sgn}}(V)\,\xi_{sp}`$. In the continuous, fully adhering small-creepage limit, the corresponding linear resultants are

```math
F_x=-G\,a\,b\,C_{11}\xi_x,
\qquad
F_y=-G\,a\,b\,C_{22}\xi_y
-G\,(ab)^{3/2}C_{23}\widetilde{\xi}_{sp},
```

The spin contribution to the longitudinal stress build-up rate is odd in the in-patch lateral coordinate $`y`$, and the patch is mirror-symmetric about the rolling (longitudinal) axis, so that term integrates to zero in the longitudinal resultant; the lateral resultant retains the $`C_{23}`$ spin coupling. Finite-resolution `FASTSIM` strip quadrature introduces its own quadrature factor; the no-spin discrete expression is given in [Section 4.3 of the FASTSIM strip-marching chapter](TANGENTIAL_CONTACT_FASTSIM.en.md#43-small-creepage-limit).

## 2. Finite table and interpolation along two axes

### 2.1 Table structure

`kLongitudinal`, `kLateral` and `kLateralSpin` in the source are three constant $`3\times20`$ tables. Their Poisson-ratio nodes are

```math
(\nu_0,\nu_1,\nu_2)=(0,\,0.25,\,0.5),
```

and their semi-axis-ratio nodes are

```math
\begin{aligned}
\{\kappa_i\}_{i=0}^{19}={}&\{0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.9,1.0,
\\ &1/0.9,1/0.8,1/0.7,1/0.6,1/0.5,1/0.4,1/0.3,1/0.2,1/0.1,11\}.
\end{aligned}
```

The first 19 nodes and their coefficients come from Table E3 in Appendix E of Kalker's [Three-Dimensional Elastic Bodies in Rolling Contact](https://doi.org/10.1007/978-94-015-7889-9). The nodes in $`[0.1,10]`$ occur in reciprocal pairs under $`\kappa\mapsto1/\kappa`$. The coefficients and their piecewise-linear interpolants generally lack this symmetry.

The model extends the finite table to $`\kappa=11`$. Table E3 does not contain this column. Its nodal values are

| $`\nu`$ | $`C_{11}(11;\nu)`$ | $`C_{22}(11;\nu)`$ | $`C_{23}(11;\nu)`$ |
|---:|---:|---:|---:|
| 0 | 11.08 | 11.08 | 13.72 |
| 0.25 | 12.01 | 13.38 | 16.34 |
| 0.5 | 13.1 | 16.9 | 20.2 |

### 2.2 Collapse along Poisson's-ratio axis

Poisson's ratio remains fixed after model construction, so the implementation first removes that dimension by quadratic Lagrange interpolation through the three nodes. The weights are

```math
\ell_j(\nu)=\prod_{k\ne j}\frac{\nu-\nu_k}{\nu_j-\nu_k},
\qquad j,k\in\{0,1,2\},
```

and the collapsed value at each semi-axis-ratio node is

```math
\bar C(\kappa_i;\nu)=\sum_{j=0}^{2}\ell_j(\nu)C(\kappa_i;\nu_j),
\qquad i=0,\ldots,19.
```

The same three weights are shared by all columns of $`C_{11}`$, $`C_{22}`$ and $`C_{23}`$. At a Poisson-ratio node the weights reduce to a Kronecker delta and select the original row exactly. The implementation uses this interpolation only over the material range $`0\le\nu\le0.5`$.

### 2.3 Interpolation along the semi-axis-ratio axis

For $`\kappa_i\le\kappa<\kappa_{i+1}`$, lookup is piecewise linear in $`\kappa`$ itself:

```math
\bar C(\kappa;\nu)=\bar C(\kappa_i;\nu)
+\left[\bar C(\kappa_{i+1};\nu)-\bar C(\kappa_i;\nu)\right]
\frac{\kappa-\kappa_i}{\kappa_{i+1}-\kappa_i}.
```

The same interpolation applies on the last interval $`10\le\kappa<11`$. At $`\kappa=11`$ the result is the collapsed value of the last column. The interpolation variable is $`\kappa`$ itself. Neither $`\ln\kappa`$ nor $`\min(\kappa,1/\kappa)`$ enters the interpolation. The reciprocal pairing of the first 19 nodes does not allow a query at $`\kappa>1`$ to be replaced by one at $`1/\kappa`$.

## 3. Slender-ellipse asymptotic expressions

The finite table covers the closed interval $`0.1\le\kappa\le11`$. The table selects one outside-table rule when it is constructed, and every subsequent patch lookup follows that same choice: one rule continues positive finite semi-axis ratios into the slender-ellipse asymptotic expressions below, while the other restricts the domain of the coefficient functions to the finite table itself. The expressions that follow are those of the asymptotic continuation. Define

```math
\sigma=\min\left(\kappa,\frac{1}{\kappa}\right),
\qquad
\Lambda=\ln\frac{16}{\sigma^2}.
```

### 3.1 $`0<\kappa<0.1`$

When the contact ellipse is short in the rolling direction, the source uses

```math
\begin{aligned}
C_{11}&=\frac{\pi^2}{4(1-\nu)},
\\ C_{22}&=\frac{\pi^2}{4},
\\ C_{23}&=\frac{\pi\sqrt{\sigma}}{3(1-\nu)}
\left[1+\nu\left(\frac{\Lambda}{2}+\ln4-5\right)\right].
\end{aligned}
```

The first two coefficients lose their shape dependence in this asymptotic expression, while the coupling coefficient retains a dependence on slenderness.

### 3.2 $`\kappa>11`$

When the contact ellipse is long in the rolling direction, let

```math
S=\Lambda-2\nu,
\qquad
W=(1-\nu)\Lambda+2\nu.
```

The source then uses

```math
\begin{aligned}
C_{11}&=\frac{2\pi}{S\sigma}\left(1+\frac{3-\ln4}{S}\right),
\\ C_{22}&=\frac{2\pi}{\sigma W}\left(1+\frac{(1-\nu)(3-\ln4)}{W}\right),
\\ C_{23}&=\frac{2\pi}{3\sigma^{3/2}\left[(1-\nu)\Lambda-2+4\nu\right]}.
\end{aligned}
```

The two asymptotic regions are not simple mirror images obtained by swapping the longitudinal and lateral directions.

### 3.3 Junctions and applicability

With asymptotic continuation, the finite table supplies the values at both $`\kappa=0.1`$ and $`\kappa=11`$. The asymptotic expressions apply immediately outside the table. The interpolant is continuous at interior nodes, where its slope may change. The function itself may jump at either endpoint.

At the upper endpoint the left limit and the value both equal $`\bar C(11;\nu)`$. Setting $`\sigma=1/11`$ in Section 3.2 gives the right limit. For each coefficient $`C`$, define the jump from left to right by

```math
\Delta C(\nu)=\lim_{\kappa\to11^+} C(\kappa;\nu)-\bar C(11;\nu).
```

The jumps at the three Poisson-ratio nodes are given below to six decimal places.

| $`\nu`$ | $`\Delta C_{11}`$ | $`\Delta C_{22}`$ | $`\Delta C_{23}`$ |
|---:|---:|---:|---:|
| 0 | −0.000808 | −0.000808 | +0.002045 |
| 0.25 | +0.000384 | +0.003214 | −0.000201 |
| 0.5 | +0.007507 | −0.017041 | −0.008213 |

The nine entries of the last column are independently specified interpolation data. Their values lie close to the asymptotic expressions evaluated at the endpoint. For an intermediate Poisson ratio, the left limit follows by quadratic interpolation of the last column as in Section 2.2. The right limit follows by direct evaluation at that Poisson ratio. The jump arises from joining the two approximations and has no implication of a physical discontinuity in rolling contact.

The asymptotic expressions cover slender ellipses beyond the finite table. As $`\sigma\to0`$, their logarithmic and power terms display the singular scales of the slender limit; they should not be extrapolated into a model of degenerate line contact or zero-area contact.

## 4. Numerical algorithm

At construction, the implementation first evaluates the three $`\ell_j(\nu)`$ and then collapses each column into three one-dimensional tables. Each patch computes $`\kappa=a/b`$ once. Lookup locates adjacent columns and shares a single interpolation fraction inside the table; outside it, the table's selected rule either continues into the expressions of Section 3 or leaves the coefficient functions undefined beyond the finite table.

The two endpoints $`\kappa=0.1`$ and $`\kappa=11`$ return the first and last node values directly. For a strict interior point $`0.1<\kappa<11`$, the algorithm is

```text
high = first index with kappa_node[high] > kappa
low = high - 1
t = (kappa - kappa_node[low]) / (kappa_node[high] - kappa_node[low])
C = C_collapsed[low] + (C_collapsed[high] - C_collapsed[low]) * t
```

All three coefficients share `high`, `low` and $`t`$. This structure preserves the original node values and makes the derivative with respect to $`\kappa`$ discontinuous at general nodes. The downstream tangential force may inherit those corners and the jumps at table-asymptotic junctions; degenerate states such as zero creepage can mask coefficient changes completely.

## 5. Source mapping

| Theoretical object | Primary implementation |
|---|---|
| Coefficient triple, table object and outside-table rule | `KalkerCoefficients`, `KalkerCoefficientTable`, `OutsideTableRule`; see [`kalker_coefficient_table.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/kalker_coefficient_table.h) |
| Finite tables and nodes | `kLongitudinal`, `kLateral`, `kLateralSpin`, `kPoissonNodes`, `kSemiAxisRatioNodes`, `kC11AtEleven`, `kC22AtEleven`, `kC23AtEleven`; see [`kalker_coefficient_table.cc`](../../../libs/wheel_rail_contact/src/kalker_coefficient_table.cc) |
| Poisson-ratio collapse | `KalkerCoefficientTable::ForPoissonRatio`, internally `PoissonInterpolationWeights` and `CollapsePoissonAxis` |
| Semi-axis-ratio lookup | `KalkerCoefficientTable::At` |
| Slender-ellipse expressions | `AsymptoticCoefficients`, called by `KalkerCoefficientTable::At` under the asymptotic-continuation rule |
| Flexibility consumer | `TangentialContactSolver::Solve`; see [`tangential_contact_force.cc`](../../../libs/wheel_rail_contact/src/tangential_contact_force.cc) |
