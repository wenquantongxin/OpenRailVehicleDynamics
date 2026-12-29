[中文](CLOSED_CHAIN_CONSTRAINTS.md)

# Closed-chain constraints

Joints connect rigid bodies into trees. The choice of coordinates already accounts for the relative motions that the joints allow, and the generalized velocities of a tree are mutually independent, so [Multibody equations of motion](MULTIBODY_EQUATIONS_OF_MOTION.en.md), the multibody chapter below, contains no constraint equations. A mechanism with loops is cut at some of its connections so that the remaining ones form a tree, and algebraic equations close the cuts. As long as the equations of a cut are equivalent to the connection they replace, the place of the cut does not change the motion of the mechanism, only the coordinates and equations that describe it. Transmissions between joints are expressed by equations of the same kind. This chapter describes how these equations are written, how the forces that uphold them are found, what becomes of the solution when equations repeat one another or lose their independence at particular positions, and how a numerical solution is kept on the constraints.

Section 2 sets up three kinds of constraint together with their velocity and acceleration forms. Section 3 derives the constrained equations of motion from the assumption of ideal constraints and shows that they are Gauss's principle of least constraint. Section 4 treats independence: what redundancy and singular positions are, how they are measured and told apart, and which solution is taken under redundancy. Section 5 gives the constraint reactions and states which of them remain unique under redundancy. Sections 6 and 7 describe how the state is made to satisfy the constraints at the end of every step and at the start.

## 1. Scope and notation

### 1.1 Objects

The object is the rigid-body tree of the multibody chapter together with a set of algebraic equations in the generalized positions,

```math
g(q)=0,
\qquad
g(q)\in\mathbb R^{m}.
```

With constraints, the generalized positions, generalized velocities and mass matrix of the tree are still used; the constraints only restrict the values that positions and velocities may take. Four premises are made about a constraint: it involves positions only, not velocities; it does not contain time explicitly; it is bilateral, acting in both directions; and it is ideal, its forces doing no work in the motions it allows. Prescribed motions in time, unilateral contact, friction and nonholonomic constraints are outside the scope of this chapter.

A position that satisfies $`g(q)=0`$ is called a closed position.

### 1.2 Notation

| Symbol | Meaning | Source |
|---|---|---|
| $`q`$, $`v`$, $`N(q)`$, $`n_v`$ | Generalized positions, generalized velocities, position-derivative map, dimension of $`v`$ | Conventions §4.2, §4.5 |
| $`m`$, $`g`$ | Number of scalar constraint equations; the constraint equations, whose value at a position is called the error | §1.1 of this chapter |
| $`J`$, $`\gamma`$ | Constraint Jacobian; acceleration bias $`\gamma=\dot Jv`$ | §2.5 of this chapter |
| Subscripts 1, 2 | First and second end of a constraint | §2.1 of this chapter |
| $`\mathbf p_k`$; $`\mathbf x_k`$, $`\mathbf y_k`$, $`\mathbf z_k`$ | Origin and unit axes of the frame at end $`k`$, expressed in the world frame | §2.1 of this chapter |
| $`\mathbf d`$, $`l`$, $`\mathbf e`$ | $`\mathbf p_2-\mathbf p_1`$, its length and its direction | §2.1, §2.3 of this chapter |
| $`\mathbf u`$, $`\boldsymbol\omega_{\mathrm r}`$ | Velocity of the second origin relative to the body of the first end; angular velocity of the second end relative to the first | §2.1 of this chapter |
| $`(\mathbf n_i;\mathbf f_i)`$ | Unit wrench of equation $`i`$ | §2.1 of this chapter |
| $`\lambda`$ | Vector of the multipliers | §3.1 of this chapter |
| $`M`$, $`L`$ | Mass matrix and its Cholesky factor, $`M=LL^{\mathsf T}`$ | Multibody chapter §5; §3.4 of this chapter |
| $`a_0`$ | Generalized acceleration in the absence of constraint forces | §3.1 of this chapter |
| $`\Pi`$ | Projection onto the compatible velocities, orthogonal with respect to $`M`$ | §3.3 of this chapter |
| $`\bar q`$, $`r`$ | The closed position under consideration; the rank of $`J`$ there, the number of independent equations | §4.1 of this chapter |
| $`\mathcal Z`$ | Common zeros of $`r`$ independent combinations near $`\bar q`$ | §4.1 of this chapter |
| $`G`$, $`U`$ | Geometric metric of the velocities, $`G=U^{\mathsf T}U`$ | §4.2 of this chapter |
| $`w_i`$, $`D`$, $`\widehat J`$ | Scale of an equation; $`D=\mathop{\mathrm{diag}}(1/w_i)`$; the scaled Jacobian | §4.3 of this chapter |
| $`\sigma_k`$, $`K`$, $`Y`$ | Singular values of $`\widehat J`$ in descending order; the first $`r`$ left singular vectors; the remaining left singular vectors | §4.3 of this chapter |
| $`\varepsilon_\sigma`$ | Limit below which a computed singular value counts as zero | §4.3 of this chapter |

### 1.3 Relation to the notation of other chapters

The chapter follows the notation of [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md) and of the multibody chapter; wrenches are written in the order moment, force. The following symbols have a meaning of their own here: $`J`$ is the Jacobian of the constraints, different from the body Jacobians $`J_B`$, $`J_Q`$ of the multibody chapter and from the $`\partial f/\partial y`$ of [time-integration methods](../numerical_methods/TIME_INTEGRATION_METHODS.en.md); $`\lambda`$ is a multiplier, not a quaternion component; $`g(q)`$ denotes the constraint equations, not the magnitude of gravitational acceleration; $`G`$ is a velocity metric, not a unit inertia; $`K`$ holds left singular vectors, not a composite-body inertia.

## 2. Constraint equations

### 2.1 General form of an equation

A frame-pair constraint and a distance constraint each relate two frames, called the ends of the constraint. The frames are fixed to different bodies, or one of them to the world. This section gives the form common to the equations of these two kinds; equations that relate joint coordinates directly are left to Section 2.4.

Let $`\mathbf d=\mathbf p_2-\mathbf p_1`$. The relative motion of the two ends is described by two vectors,

```math
\mathbf u=\mathbf v^{(2)}(\mathbf p_2)-\mathbf v^{(1)}(\mathbf p_2),
\qquad
\boldsymbol\omega_{\mathrm r}=\boldsymbol\omega_2-\boldsymbol\omega_1,
```

where $`\mathbf v^{(k)}(\mathbf p_2)`$ is the material velocity, at the point $`\mathbf p_2`$ of space, of the body at end $`k`$, and $`\boldsymbol\omega_k`$ its angular velocity; for an end on the world both are zero. $`\mathbf u`$ is the velocity of the second origin relative to the body of the first end, with the transport velocity of that body at this point subtracted, see Section 2.3 of [Force-element kinematics and spatial wrenches](../force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md).

When the two ends move together as one rigid body, the constraint between them is not affected. The rate of an equation therefore depends on the relative motion only, and it is a linear function of it:

```math
\dot g_i=\mathbf f_i\cdot\mathbf u+\mathbf n_i\cdot\boldsymbol\omega_{\mathrm r},
```

with $`\mathbf f_i`$ and $`\mathbf n_i`$ depending on the positions alone. Since $`\mathbf u`$ and $`\boldsymbol\omega_{\mathrm r}`$ are in turn linear functions of $`v`$, substitution gives row $`i`$ of the Jacobian.

The same pair of vectors gives the constraint force. By the power conjugacy of Section 4.4 of the multibody chapter, the multiplier $`\lambda_i`$ is conjugate to $`\dot g_i`$ and corresponds to a pair of equal and opposite wrenches: $`\lambda_i(\mathbf n_i;\mathbf f_i)`$ about $`\mathbf p_2`$ acts on the second end, and its opposite about the same point acts on the first. $`(\mathbf n_i;\mathbf f_i)`$ is therefore called the **unit wrench** of equation $`i`$; writing it down settles both the rate of the equation and the mechanical meaning of the multiplier.

### 2.2 Frame-pair constraint

An **origin equation** keeps the two origins together along one axis $`\mathbf e_1\in\{\mathbf x_1,\mathbf y_1,\mathbf z_1\}`$ of the first frame, $`g=\mathbf e_1\cdot\mathbf d`$. With $`\dot{\mathbf e}_1=\boldsymbol\omega_1\times\mathbf e_1`$,

```math
\dot g
=\mathbf e_1\cdot\left(\dot{\mathbf d}-\boldsymbol\omega_1\times\mathbf d\right)
=\mathbf e_1\cdot\mathbf u,
```

so the unit wrench is $`(\mathbf 0;\mathbf e_1)`$ and the multiplier is the force on the second end along that axis.

A **rotation equation** is formed from scalar products of one axis of each frame. For an axis $`\mathbf a`$ of the first frame and an axis $`\mathbf b`$ of the second,

```math
\frac{d}{dt}(\mathbf a\cdot\mathbf b)
=(\boldsymbol\omega_1\times\mathbf a)\cdot\mathbf b+\mathbf a\cdot(\boldsymbol\omega_2\times\mathbf b)
=\boldsymbol\omega_{\mathrm r}\cdot(\mathbf b\times\mathbf a),
```

and the unit wrench is $`(\mathbf b\times\mathbf a;\mathbf 0)`$. Rotation can be restricted at three levels:

| Restriction | Equations | $`\mathbf n_i`$ |
|---|---|---|
| First x axis perpendicular to second y axis | $`-\mathbf x_1\cdot\mathbf y_2=0`$ | $`\mathbf x_1\times\mathbf y_2`$ |
| The two z axes parallel | $`-\mathbf y_1\cdot\mathbf z_2=0`$, $`\mathbf x_1\cdot\mathbf z_2=0`$ | $`\mathbf y_1\times\mathbf z_2`$, $`\mathbf z_2\times\mathbf x_1`$ |
| All relative rotation | $`\tfrac12(\mathbf z_1\cdot\mathbf y_2-\mathbf y_1\cdot\mathbf z_2)=0`$ and its cyclic permutations | $`\tfrac12(\mathbf y_2\times\mathbf z_1-\mathbf z_2\times\mathbf y_1)`$ and its cyclic permutations |

The signs are chosen so that, where the two frames coincide, $`\mathbf n_i`$ is $`\mathbf z_1`$ at the first level, $`\mathbf x_1`$ and $`\mathbf y_1`$ at the second, and $`\mathbf x_1`$, $`\mathbf y_1`$ and $`\mathbf z_1`$ at the third; for small angles the error is the relative rotation about that axis.

The three equations of the third level have a definite geometric meaning. Let $`R_{12}`$ be the attitude of the second frame relative to the first, with rotation angle $`\theta`$ about the unit vector $`\mathbf k`$; the three errors are exactly the vector $`\mathbf s=\sin\theta\,\mathbf k`$ belonging to $`\tfrac12(R_{12}-R_{12}^{\mathsf T})`$. In components of the first frame, $`\dot R_{12}=[\boldsymbol\omega_{\mathrm r}]_\times R_{12}`$ and the identity $`[\boldsymbol\omega]_\times A+A^{\mathsf T}[\boldsymbol\omega]_\times=\left[(\mathop{\mathrm{tr}}(A)\mathbf 1-A)\boldsymbol\omega\right]_\times`$ give

```math
\dot{\mathbf s}=\tfrac12\left(\mathop{\mathrm{tr}}(R_{12})\,\mathbf 1-R_{12}\right)\boldsymbol\omega_{\mathrm r}.
```

At $`\theta=0`$ the matrix on the right is the identity and all three components of the relative angular velocity are restricted. $`\theta=\pi`$ also gives $`\mathbf s=\mathbf 0`$; there $`R_{12}=2\mathbf k\mathbf k^{\mathsf T}-\mathbf 1`$, and the matrix degenerates to $`-\mathbf k\mathbf k^{\mathsf T}`$, which restricts only the component about $`\mathbf k`$. A position half a turn away thus satisfies the equations without being the closed position that is wanted, and it has to be excluded at the start, see Section 7.1. The second level likewise does not distinguish parallel from antiparallel z axes; both are possible assemblies, and the starting position decides between them.

Different combinations of the two groups of equations give the usual kinematic pairs. The three origin equations form a ball joint; adding the rotation equations of the first, second and third level gives in turn a universal joint, a revolute joint and a rigid connection; and dropping from the last two the origin equation along the common z axis turns them into a cylindrical and a prismatic joint.

### 2.3 Distance constraint

The two origins keep a given distance $`l_0>0`$. With $`l=\lVert\mathbf d\rVert`$ and $`\mathbf e=\mathbf d/l`$,

```math
g=l-l_0,
\qquad
\dot g=\mathbf e\cdot\dot{\mathbf d}=\mathbf e\cdot\mathbf u,
```

the last equality following from $`\mathbf d\cdot(\boldsymbol\omega_1\times\mathbf d)=0`$. The unit wrench is $`(\mathbf 0;\mathbf e)`$, with its line of action through both origins. This is the equivalent of a massless rigid rod with a ball joint at either end; for $`\lambda>0`$ the rod pushes the two ends apart, that is, it is in compression. The equation is written with the length and not with its square, so that the error is measured in m and the multiplier is the force in the rod. At $`l=0`$ the direction $`\mathbf e`$ is undefined.

### 2.4 Coordinate coupling

A coordinate coupling is a linear equation between the coordinates of single-axis joints; the angles of a pair of gears, for example, vary in a fixed ratio. The whole equation is first divided by its coefficient of largest magnitude, including the sign, and by the one declared first if there are several. With $`c_j`$ and $`c_0`$ the normalized coefficients and constant,

```math
g=\sum_jc_j\,q_j-c_0,
\qquad
\dot g=\sum_jc_j\,v_j .
```

No coefficient exceeds 1 in magnitude, and the error is measured in the unit of the joint so chosen. The equation belongs to no particular pair of bodies. Its multiplier puts the generalized force $`c_j\lambda`$ on each joint coordinate, a moment on an angle and a force on a displacement; these generalized forces do not depend on how the equation is normalized. With a single term the equation fixes that coordinate.

### 2.5 Velocity and acceleration forms

Collecting the rates of all equations,

```math
\dot g=Jv,
\qquad
J=\frac{\partial g}{\partial q}\,N(q),
\qquad
\ddot g=J\dot v+\gamma,
\qquad
\gamma=\dot Jv .
```

A velocity with $`Jv=0`$ is called **compatible** with the constraints. A motion that starts from a closed position with a compatible velocity, and whose acceleration always satisfies $`J\dot v+\gamma=0`$, stays closed.

$`\gamma`$ is the value of $`\ddot g`$ at $`\dot v=0`$. Let $`\mathbf a^{(k)}`$ and $`\boldsymbol\alpha_k`$ be, for $`\dot v=0`$, the material acceleration at $`\mathbf p_2`$ and the angular acceleration of the body at end $`k`$. For an origin equation the rate of $`\mathbf u`$ is $`\mathbf a^{(2)}-\mathbf a^{(1)}-\boldsymbol\omega_1\times\mathbf u`$, the last term arising because $`\mathbf p_2`$ moves relative to the body of the first end; adding the rotation of the axis $`\mathbf e_1`$ itself gives

```math
\gamma=\mathbf e_1\cdot\left(\mathbf a^{(2)}-\mathbf a^{(1)}-2\,\boldsymbol\omega_1\times\mathbf u\right).
```

For a scalar product $`\mathbf a\cdot\mathbf b`$,

```math
\gamma=(\boldsymbol\alpha_2-\boldsymbol\alpha_1)\cdot(\mathbf b\times\mathbf a)
+\boldsymbol\omega_{\mathrm r}\cdot\left[(\boldsymbol\omega_2\times\mathbf b)\times\mathbf a+\mathbf b\times(\boldsymbol\omega_1\times\mathbf a)\right].
```

For a distance constraint, let $`\ddot{\mathbf d}_0`$ be the difference of the accelerations of the two origins at $`\dot v=0`$ and $`\dot{\mathbf d}_\perp`$ the component of $`\dot{\mathbf d}`$ perpendicular to the line between them; then

```math
\gamma=\mathbf e\cdot\ddot{\mathbf d}_0+\frac{\lVert\dot{\mathbf d}_\perp\rVert^2}{l},
```

where the last term comes from the change of direction of that line: a motion that keeps the distance satisfies $`\mathbf e\cdot\ddot{\mathbf d}=-\lVert\dot{\mathbf d}_\perp\rVert^2/l`$, whose right-hand side is the centripetal acceleration of the turning line. The $`J`$ of a coordinate coupling is constant and its $`\gamma`$ is zero.

## 3. Constrained equations of motion

### 3.1 Ideal constraints and multipliers

Let $`\tau_{\mathrm c}`$ be the generalized force of the constraint forces. Ideal constraints do no work at any compatible velocity: whenever $`Jv=0`$, also $`\tau_{\mathrm c}^{\mathsf T}v=0`$. $`\tau_{\mathrm c}`$ is thus orthogonal to the null space of $`J`$, hence lies in the range of $`J^{\mathsf T}`$ and can be written $`\tau_{\mathrm c}=J^{\mathsf T}\lambda`$. Adding it to the equations of motion of Section 5 of the multibody chapter and requiring the acceleration to satisfy the constraints gives

```math
M\dot v+C(q,v)v=\tau_{\mathrm g}+\tau_{\mathrm d}+\tau_{\mathrm{app}}+J^{\mathsf T}\lambda,
\qquad
J\dot v+\gamma=0 .
```

Let $`a_0`$ be the generalized acceleration in the absence of constraint forces, the one that the forward dynamics of Section 6 of the multibody chapter gives under the same loads. The first equation becomes

```math
\dot v=a_0+M^{-1}J^{\mathsf T}\lambda ,
```

and substitution into the second gives the equation for the multipliers,

```math
JM^{-1}J^{\mathsf T}\lambda=-(Ja_0+\gamma).
```

The multipliers follow at any instant from the state and the loads. They are not part of the state, and the constraints add no component to $`[q;v;z]`$.

### 3.2 Existence, uniqueness and minimality of the solution

Let $`M`$ be positive definite. If $`J^{\mathsf T}\mu\ne0`$, then $`\mu^{\mathsf T}JM^{-1}J^{\mathsf T}\mu>0`$; the symmetric matrix $`JM^{-1}J^{\mathsf T}`$ therefore has the null space of $`J^{\mathsf T}`$ and the range of $`J`$. Three statements follow:

- **Existence.** The equation for the multipliers has a solution if and only if $`\gamma`$ lies in the range of $`J`$, that is, if and only if some acceleration satisfies all constraints. This is always so when the rows of $`J`$ are independent.
- **Uniqueness.** The difference $`\mu`$ of two solutions satisfies $`J^{\mathsf T}\mu=0`$, so both give the same $`J^{\mathsf T}\lambda`$. Whenever a solution exists, the acceleration $`\dot v`$ is unique; the multipliers are unique only when the rows of $`J`$ are independent.
- **Minimality.** For any acceleration $`a`$ with $`Ja+\gamma=0`$, the difference $`a-\dot v`$ lies in the null space of $`J`$ and $`(\dot v-a_0)^{\mathsf T}M(a-\dot v)=\lambda^{\mathsf T}J(a-\dot v)=0`$, so that

```math
(a-a_0)^{\mathsf T}M(a-a_0)
=(\dot v-a_0)^{\mathsf T}M(\dot v-a_0)
+(a-\dot v)^{\mathsf T}M(a-\dot v).
```

Of all accelerations that the constraints admit, $`\dot v`$ is the one nearest to $`a_0`$ in the mass metric. The constraints change the motion no more than is needed to uphold the equations: this is [Gauss's principle of least constraint](https://doi.org/10.1515/crll.1829.4.232), for which [Udwadia and Kalaba](https://doi.org/10.1098/rspa.1992.0158) gave an explicit form with generalized inverses.

### 3.3 Projection form

With $`(\cdot)^{+}`$ denoting the Moore–Penrose inverse, let

```math
\Pi=\mathbf 1-M^{-1}J^{\mathsf T}\left(JM^{-1}J^{\mathsf T}\right)^{+}J .
```

It projects any velocity onto the compatible velocities, that is, $`J\Pi=0`$, and $`\Pi v=v`$ whenever $`Jv=0`$; the projection is orthogonal with respect to $`M`$, that is, $`M\Pi=\Pi^{\mathsf T}M`$. When the acceleration equations have a solution, the constrained acceleration reads

```math
\dot v=\Pi\,a_0-M^{-1}J^{\mathsf T}\left(JM^{-1}J^{\mathsf T}\right)^{+}\gamma .
```

At given positions and velocities $`a_0`$ is an affine function of the loads. A change $`\Delta\tau`$ of their generalized force changes the acceleration by $`\Pi M^{-1}\Delta\tau`$, so the effects of the individual loads may be found separately and added. The biases due to the motion, the part $`-M^{-1}C(q,v)v`$ of $`a_0`$ and the second term above, depend only on the positions and velocities and vanish at rest. Both facts are used in finding a preload, see [Solving for the preload and the start-up state](PRELOAD_AND_RUNNING_START.en.md).

### 3.4 Numerical solution

$`a_0`$ comes from the articulated-body algorithm of the multibody chapter, which needs no mass matrix; the response of the constraints does need $`M`$. Let $`J`$ have full row rank for the moment. Factorize $`M=LL^{\mathsf T}`$, let $`W=L^{-1}J^{\mathsf T}`$ and take its orthogonal-triangular factorization $`W=QR`$, where the columns of $`Q`$ are orthonormal and $`R`$ is a nonsingular upper triangular matrix; then $`JM^{-1}J^{\mathsf T}=W^{\mathsf T}W=R^{\mathsf T}R`$ and, with $`\rho=-(Ja_0+\gamma)`$,

```math
\lambda=R^{-1}R^{-\mathsf T}\rho,
\qquad
\dot v-a_0=L^{-\mathsf T}Q\,R^{-\mathsf T}\rho .
```

The solution uses $`L`$, $`Q`$ and $`R`$ only and never forms the product $`W^{\mathsf T}W`$. In the spectral norm the condition number of that product is the square of that of $`W`$; when the inertias of the parts differ greatly, as with a very light part between two heavy ones, forming it may seriously impair the accuracy. Under redundancy the independent combinations are taken out first, as in Section 4.5, and then factorized in the same way.

The mass matrix does not couple different kinematic trees and is block diagonal by trees. In a tree that no constraint touches, the corresponding columns of $`J`$ are zero; its acceleration is not changed by the constraints and it takes no part in the factorization.

Equations that are independent geometrically may still not be solvable reliably when the inertias differ extremely. In the factorization it is therefore also verified that the magnitude of every diagonal element of $`R`$ exceeds $`10^{-12}`$ times the norm of the corresponding column of $`W`$; without redundancy the norm of every row of $`J`$ must also exceed $`10^{-12}`$ times the divisor by which Section 7.3 scales that equation. The number of independent equations, discussed in the next section, is decided by the geometry alone.

## 4. Independence, redundancy and singular positions

### 4.1 Geometry near a closed position

The discussion takes place in configuration space, whose dimension is $`n_v`$; where an attitude is represented by a quaternion, its norm is held fixed. Let $`\bar q`$ be a closed position at which $`J`$ has the rank $`r`$, called the number of independent equations. Take $`r`$ linear combinations of the $`m`$ equations whose Jacobian has full rank at $`\bar q`$, and complete them to a basis with $`m-r`$ others. By the implicit function theorem the common zeros of the first $`r`$ combinations form, near $`\bar q`$, a smooth manifold $`\mathcal Z`$ of dimension $`n_v-r`$, whose tangent space at $`\bar q`$ is exactly the set of compatible velocities. All closed positions lie on $`\mathcal Z`$. The rates of the other $`m-r`$ combinations along $`\mathcal Z`$ are zero at $`\bar q`$; whether those combinations vanish identically on $`\mathcal Z`$ depends on how the mechanism is built:

- **They vanish identically.** The closed positions nearby are $`\mathcal Z`$ itself, the mechanism has $`n_v-r`$ degrees of freedom there, and every compatible velocity is the initial velocity of a motion that satisfies all constraints. For $`r=m`$ the equations are independent; for $`r<m`$ the surplus equations are consequences of the others, which is called **redundancy**.
- **They do not.** The constraint equations of this chapter are analytic functions of the configuration, for a distance constraint as long as its two origins do not coincide. The expansion at $`\bar q`$ of a combination that does not vanish identically on $`\mathcal Z`$ therefore has a nonzero homogeneous term of lowest degree, and that degree is at least two; a motion that starts along a compatible velocity for which this term is not zero cannot stay closed. Some compatible velocities can thus not be continued, and $`\bar q`$ is called a **singular position**. In the four-bar linkage considered below, two branches of motion cross at $`\bar q`$, and the number of independent equations increases along either branch away from the crossing; but there are also singular positions near which it is the same at all closed positions.

Some of the remaining combinations may vanish identically while others do not, so redundancy and a singular position can occur together.

Redundancy is a property of closed positions. In the plane, let three parallel cranks of equal length, not in line with the coupler, carry one coupler: the mechanism has one degree of freedom and its tree four; the two cuts give four equations, of which only three are independent at a closed position, but as soon as the position departs slightly from closure all four may become independent. Redundancy must therefore be judged at closed positions, not from a trial position alone.

An example of a singular position is the parallelogram four-bar linkage with all its bars in line. Let the frame and the coupler have the length $`a`$ and the two cranks the length $`b`$, $`a\ne b`$; let $`\alpha`$ and $`\beta`$ be the angles of the two cranks and $`\theta`$ that of the coupler, all measured from the collinear position. The two closure equations of the cut are

```math
b\sin\alpha+a\sin\theta-b\sin\beta=0,
\qquad
b\cos\alpha+a\cos\theta-b\cos\beta-a=0 .
```

At the collinear position the rate of the second equation is identically zero, the rank drops from 2 to 1, and the compatible velocities need only satisfy $`b\dot\alpha+a\dot\theta-b\dot\beta=0`$; they form a two-dimensional space. Eliminating $`\theta`$ between the two equations, the closure condition factorizes exactly:

```math
\sin\frac{\alpha-\beta}2\left[a\sin\frac{\alpha+\beta}2+b\sin\frac{\alpha-\beta}2\right]=0 .
```

Near the collinear position the closed positions are therefore two curves that cross there. Where the first factor vanishes, $`\beta=\alpha`$, the parallelogram; where the second vanishes, $`(a-b)\tan\frac\beta2=-(a+b)\tan\frac\alpha2`$, the antiparallelogram. Their directions at the crossing are $`\dot\beta=\dot\alpha`$ and $`\dot\beta=-\dot\alpha\,(a+b)/(a-b)`$, and no other compatible velocity can be continued. The constraint equations by themselves cannot decide which branch the mechanism takes.

### 4.2 Metric of the velocities

Rank is a notion of exact arithmetic; numerically it has to be judged from singular values, and since the rows and the columns of $`J`$ carry different units they must first be scaled. Whether a motion is restricted is a matter of geometry alone, in which the masses should have no part: measured with $`M`$, a very light body would make the equations concerning it appear abnormally strong.

For every body $`b`$ choose $`n_b`$ representative points: a constraint between frames takes the second origin on the bodies of both ends, a distance constraint takes the origin of the respective end, and a body without constraints takes its body origin. With $`\mathbf v_{b,p}`$ the velocities of the representative points, let

```math
v^{\mathsf T}Gv=\sum_b\left(\lVert\boldsymbol\omega_b\rVert^2+\frac1{n_b}\sum_p\lVert\mathbf v_{b,p}\rVert^2\right),
\qquad
G=U^{\mathsf T}U,
```

where 1 rad counts as 1 m. The sum vanishes only when all bodies are at rest, so $`G`$ is positive definite. It is defined by the velocities of the bodies and does not depend on the choice of generalized velocities: under $`v'=Tv`$ one has $`J'=JT^{-1}`$ and $`G'=T^{-\mathsf T}GT^{-1}`$, and $`J'G'^{-1}J'^{\mathsf T}=JG^{-1}J^{\mathsf T}`$ is unchanged.

### 4.3 Scales of the equations and the number of independent equations

The scale $`w_i`$ of equation $`i`$ is the greatest rate, at $`v^{\mathsf T}Gv=1`$, of the relative motion that it restricts: for an origin or a distance equation the magnitude of the velocity difference of the representative points of the two ends, for a rotation equation $`\lVert\boldsymbol\omega_{\mathrm r}\rVert`$, for a coordinate coupling the rate of the normalized equation. For frame-pair and distance constraints the scale is taken as 1 when this rate does not exceed $`10^{-8}`$, so that a relative motion that hardly exists is not magnified. The scaled Jacobian is

```math
\widehat J=D\,J\,U^{-1},
\qquad
D=\mathop{\mathrm{diag}}(1/w_i).
```

At the position where the scales are taken, none of its rows has a norm above 1. The scale is the rate of the relative motion and not the norm of the row itself, because the latter would magnify an equation that has hardly any effect until it appears as strong as the others.

$`\widehat J`$ has the rank of $`J`$. Its singular values $`\sigma_1\ge\sigma_2\ge\cdots`$ have two meanings: $`\sigma_k`$ is the greatest rate, at unit speed, of the combination of the scaled equations with the $`k`$-th left singular vector as coefficients; and $`\sigma_k`$ is also the smallest change of $`\widehat J`$, in the spectral norm, that reduces its rank to $`k-1`$ or less. $`\sigma_r`$ thus measures the weakest of $`r`$ independent combinations.

Let $`K`$ be the matrix of the first $`r`$ left singular vectors and $`Y`$ that of the others. $`K^{\mathsf T}DJ`$ has full row rank and gives $`r`$ independent combinations; $`Y^{\mathsf T}DJ=0`$, so the equations combined according to $`Y`$ have no rate at this position and are the remaining combinations of Section 4.1.

These relations belong to exact arithmetic. In a calculation, singular values that should be zero usually appear as small numbers. The number of independent equations is counted from the front; $`\sigma_k`$ and all that follow are left out as soon as one of these conditions holds:

- $`\sigma_k\le10^{-8}`$;
- $`\sigma_k<10^{-3}`$ and $`\sigma_k<10^{-2}\sigma_{k-1}`$, with $`\sigma_0`$ taken as 1.

In very long mechanisms effective restrictions may also have fairly small singular values. Judged by magnitude alone they would be left out, which is why the second condition also requires a sudden drop from the preceding value. When the $`r`$ so counted is less than $`m`$, it remains to be verified that what was left out is indeed negligible. With the limit $`\varepsilon_\sigma`$ of a numerical zero, which is 64 times the machine precision multiplied by the number of singular values that the decomposition returns and by $`\sigma_1`$ and is kept between $`10^{-12}`$ and $`10^{-8}`$, it is required that

```math
\sigma_r>\varepsilon_\sigma,
\qquad
\sigma_{r+1}\le\varepsilon_\sigma,
\qquad
\sigma_{r+1}<0.1\,\sigma_r .
```

When there are more equations than velocity components, singular values that the decomposition does not return count as zero. If these conditions are not met, the number of independent equations cannot be decided. For $`r=0`$ only $`\sigma_1\le\varepsilon_\sigma`$ is required.

### 4.4 Telling redundancy from a singular position

$`r<m`$ may mean redundancy or a singular position. The position $`\bar q`$ alone cannot tell them apart; the difference is whether the remaining combinations vanish identically on $`\mathcal Z`$. If all surplus equations are redundant, two properties necessarily hold, both of which can be tested by calculation.

**Compatible acceleration.** Every compatible velocity $`v`$ can be continued, so for each of them there is an acceleration with $`J\dot v+\gamma(v)=0`$. Since the columns of $`Y`$ span the left null space of $`DJ`$, this is equivalent to

```math
Y^{\mathsf T}D\,\gamma(v)=0 .
```

Take a curve on $`\mathcal Z`$ with the initial velocity $`v`$. The left-hand side holds the second derivatives of the remaining combinations along this curve; they are determined by the quadratic terms of the expansions of these combinations on $`\mathcal Z`$, and every component is a quadratic form in $`v`$. A quadratic form can vanish on each of two basis vectors and yet not on their sum, and the four-bar linkage of Section 4.1 is precisely such a case: the directions of the two branches satisfy the condition, all others fail it. It is therefore not enough to check a basis of the compatible velocities; their combinations have to be checked as well.

**Constant number of independent equations.** At neighbouring closed positions the redundant equations are still consequences of the others, so the number of independent equations is $`r`$ there too. This property cannot take the place of the first, because near some singular positions the number is the same everywhere as well.

The test takes at most three compatible basis vectors and their opposites and, when the compatible velocities have more than one dimension, two combinations of all basis vectors. For each direction the compatibility of the acceleration is checked first; the mechanism is then moved a short way along it, $`0.05`$ in the metric of Section 4.2, and closed again. With new scales the count must give $`r`$ once more, and the requirements of Section 4.3 must be met again. If so large a move cannot be closed, or if the closure brings it almost back to where it started, $`0.005`$ is taken instead; if no neighbouring closed position can be reached even then, the repetition is not accepted as redundancy. A finite number of directions and a finite distance provide local evidence only; they cannot prove redundancy in a whole neighbourhood.

In two cases this test is unnecessary: when all constraints are coordinate couplings, their equations are linear and the dependencies among them do not vary with position; when $`r=n_v`$, zero is the only compatible velocity and the closed position is isolated.

Redundancy may also be an oversight. Every constraint that takes part in a repetition must therefore have been declared as allowed to be redundant. Equation $`i`$ takes part if and only if row $`i`$ of $`Y`$ is not zero; in the calculation, if the norm of that row exceeds $`10^{-10}`$.

### 4.5 The solution under redundancy

Consider first the exact equations at a closed position. When $`r<m`$ and the acceleration equations have a solution, there are infinitely many sets of multipliers. Only the $`r`$ independent combinations are taken:

```math
\lambda=DK\mu,
\qquad
\left(K^{\mathsf T}DJ\right)M^{-1}\left(K^{\mathsf T}DJ\right)^{\mathsf T}\mu=-K^{\mathsf T}D(Ja_0+\gamma).
```

$`K^{\mathsf T}DJ`$ has full row rank, $`\mu`$ is unique, and the solution proceeds as in Section 3.4. The $`\lambda`$ so obtained satisfies all $`m`$ equations, because $`Y^{\mathsf T}DJ=0`$ and the existence of a solution makes $`Y^{\mathsf T}D\gamma=0`$.

Among all solutions this one minimizes

```math
\sum_i(w_i\lambda_i)^2=\lVert D^{-1}\lambda\rVert^2 .
```

Any change $`\mu'`$ of the multipliers must satisfy $`J^{\mathsf T}\mu'=0`$, that is, $`\widehat J^{\mathsf T}D^{-1}\mu'=0`$; $`D^{-1}\mu'`$ therefore lies in the column space of $`Y`$, to which $`D^{-1}\lambda=K\mu`$ is orthogonal.

How a load is shared among repeated constraints is a question that rigid-body mechanics cannot answer: it depends on the elasticity of the connections. The choice made here amounts to giving equation $`i`$ a compliance proportional to $`w_i^2`$ and minimizing the complementary energy. As long as the rank does not change, it varies continuously with the positions, velocities and loads, but it is not a prediction of the actual sharing.

The trial states of an integrator usually depart slightly from the constraints. Equations that repeated one another then appear independent, and the complete set of acceleration equations may have no common solution. In that case the $`r`$ of the closed position is retained and the first $`r`$ combinations are taken anew at the current position, so that the right-hand side remains defined. As long as $`\sigma_r>\sigma_{r+1}`$, the space spanned by these combinations is unique; for it to be reliable in the calculation, $`\sigma_r>\varepsilon_\sigma`$ and $`\sigma_{r+1}<0.1\,\sigma_r`$ are required, otherwise the state cannot be evaluated. Once the position is closed again, what was left out is verified as in Section 4.3. When all constraints are coordinate couplings the combinations never change. For $`r=0`$ there is no combination to use and the constraint forces are taken as zero; $`\sigma_1\le\varepsilon_\sigma`$ is then required at trial states as well.

## 5. Constraint reactions

### 5.1 Constraint reactions and joint reactions

The reaction of a frame-pair or a distance constraint is the wrench that the first end exerts on the second, with the moment taken about the second origin, composed of its individual equations:

```math
\mathcal R=\sum_i\lambda_i\,(\mathbf n_i;\mathbf f_i),
```

while the first end receives $`-\mathcal R`$ about the same point. This is the convention of the joint reactions of Section 5.4 of the multibody chapter, the parent end corresponding to the first end and the child end to the second. A coordinate coupling has no spatial wrench; it puts the generalized force $`c_j\lambda`$ on each joint coordinate.

With constraints present, the joints transmit constraint forces too. To find the joint reactions, the multipliers are obtained first; the wrenches of the constraints and the generalized forces of the couplings are then taken as known applied loads and, together with the other loads, enter the forward and inverse dynamics of Section 5.4 of the multibody chapter. The forward dynamics then gives the constrained acceleration itself, because the loads already contain the constraint force $`J^{\mathsf T}\lambda`$.

### 5.2 Uniqueness of reaction components under redundancy

Under redundancy the multipliers are not unique, but some components of the reactions may still be. The changes that the multipliers may undergo are exactly the column space of $`DY`$. At a given state and with the other loads given, the constraint reactions and the generalized forces of the couplings are linear functions of the multipliers, and the joint reactions contain in addition a part that does not depend on them. A component is therefore unique if and only if it does not change when the multipliers change along any column of $`DY`$.

## 6. Keeping the numerical solution on the constraints

### 6.1 Drift

Let the mass matrix be positive definite and $`r>0`$. Away from singular positions, fix $`r`$ mutually independent equations $`g(q)=0`$ whose common zeros are all the closed positions nearby. The equations of motion together with them form a system of differential-algebraic equations of differentiation index 3: differentiated once, the position constraints give the velocity constraints; differentiated again, they give equations that contain the acceleration and so determine the multipliers; to obtain the derivatives of the multipliers they must be differentiated a third time.

Section 3 eliminates the multipliers with the acceleration equations, which leaves an ordinary differential equation for $`[q;v;z]`$. The position and velocity constraints are no longer part of it: all that its right-hand side upholds is $`J\dot v+\gamma=0`$, that is, $`\frac{d}{dt}(Jv)=0`$. Since $`\dot g=Jv`$, its exact solutions satisfy

```math
\dot g(t)=\dot g(t_0),
\qquad
g(t)=g(t_0)+(t-t_0)\,\dot g(t_0).
```

From a closed position with a compatible velocity both right-hand sides are zero; the motion satisfies the constraints at all times and is the solution of the differential-algebraic equations. The closed positions and compatible velocities form an invariant manifold of the ordinary differential equation. Once a state has left this manifold, however, the equation does not bring it back: the error of the velocity constraints stays as it is, and the error of the position constraints varies linearly with time, with that velocity error as its slope. Every step of a numerical integration may add new errors, and their accumulation is the drift from the constraints.

Under redundancy all that the right-hand side upholds is $`K^{\mathsf T}D(J\dot v+\gamma)=0`$, with the independent combinations chosen anew at every trial state (Section 4.5). At a state off the constraints the second derivative of each original equation need not be zero, and the formulas above no longer hold for every one of them; but here, too, nothing makes the errors disappear. When all constraints are coordinate couplings the combinations do not change, and the formulas still hold for each original equation. For $`r=0`$ there are no independent position equations, and the equations of motion themselves are ordinary differential equations.

[Baumgarte's stabilization](https://doi.org/10.1016/0045-7825(72)90018-7) adds feedback of $`\dot g`$ and $`g`$ to the acceleration equation so that the errors decay, at the price of parameters that the user has to choose and that give the equations new time scales. The library leaves the equations of motion as they are and corrects the positions and velocities onto the constraints at the end of every step.

### 6.2 Closing the positions

Let the constraint equations be independent for the moment, and let $`\delta`$ be a displacement in the components of the generalized velocities. Each correction linearizes the equations at the current position and takes, among the displacements that satisfy them, the smallest in the mass metric:

```math
\min_\delta\ \tfrac12\,\delta^{\mathsf T}M\delta
\quad\text{subject to}\quad
J\delta=-g(q)
\qquad\Longrightarrow\qquad
\delta=-M^{-1}J^{\mathsf T}\left(JM^{-1}J^{\mathsf T}\right)^{-1}g,
```

followed by $`q\leftarrow q+N(q)\delta`$, with the quaternions restored to the norm they had before. The linear algebra is that of Section 3.4. This is Newton's iteration: away from singular positions the linearization removes the first-order part of the error, and what remains is quadratic in the previous error. Under redundancy each correction uses the independent combinations only, while closure is judged on all equations. The iteration goes on until the errors of all equations are within rounding and the largest of them is either negligible or no longer decreases appreciably. If a component of a correction exceeds 0.5 m or rad, or if the position is still open after 20 corrections, the closure has failed.

The end point need not be the closed position nearest to the starting point, because each correction is smallest only at the position where it is made. Away from singular positions, however, the two differ very little. Let $`\bar q`$ be a closed position nearby and $`\xi`$ the displacement of the starting point from it, in the components of the generalized velocities, with distances measured by $`M(\bar q)`$. Repeated correction and the choice of the nearest point both lead to a displacement $`\Pi(\bar q)\,\xi+O(\lVert\xi\rVert^2)`$, the projection of $`\xi`$ onto the tangent space of the constraint surface up to terms of second order; the two therefore differ by second-order terms only.

### 6.3 Projecting the velocities

Once the positions are closed, the velocity becomes $`\Pi v`$, the compatible velocity nearest to $`v`$ in the mass metric. The projection takes place at one and the same position and has two properties. It is orthogonal with respect to $`M`$, so the kinetic energy does not increase:

```math
\tfrac12(\Pi v)^{\mathsf T}M(\Pi v)
=\tfrac12v^{\mathsf T}Mv-\tfrac12\bigl(v-\Pi v\bigr)^{\mathsf T}M\bigl(v-\Pi v\bigr).
```

For any compatible velocity $`w`$, moreover, $`w^{\mathsf T}M\Pi v=w^{\mathsf T}Mv`$: the momentum along every direction of motion that the constraints allow is unchanged.

Under redundancy it is also verified that the projected velocity satisfies all equations and that the acceleration condition of Section 4.4 holds.

All this concerns the ends of steps only. States read off by interpolation within a step do not in general satisfy the constraints; where they are needed on the constraints, the same closure and projection are applied to them separately, see Section 7.4 of the time-integration chapter.

### 6.4 Effect on the accuracy of the integration

Let the starting state and all history values used in one step be taken from the exact solution, and let the local error of the integration method be $`O(h^{p+1})`$. The exact solution satisfies the constraints, so $`g(q)`$ and $`J(q)v`$ at the end of the step are $`O(h^{p+1})`$ as well. Away from singular positions the correction of the positions does not exceed the order of $`g`$, and the correction of the velocities that follows does not exceed the order of $`g`$ and $`Jv`$. After both corrections the local error is therefore still $`O(h^{p+1})`$.

From the local error to the error over a whole motion, it also matters how errors are passed on from step to step. In a multistep method the later steps use the solution at several earlier times, so the answer does not follow from the local error directly. For BDF, [Eich](https://doi.org/10.1137/0730076) proved the following: if in every step the solution is projected orthogonally, in the Euclidean norm, onto the constraint manifold and the integration continues with the projected values, the methods of orders 1 to 6 retain their order of convergence. The conditions are that the equations are sufficiently smooth, that the constraints are regular in a neighbourhood of the solution, and that the starting errors of a method of order $`k`$ are $`O(h^k)`$ and lie in the tangent space of the constraint manifold. The proof makes no use of a constant step size or order, so the result extends to variable steps and orders provided the method without projection is stable. For linear systems with constant coefficients it is shown in addition that only the error components along the constraint manifold are propagated.

The library corrects the positions and the velocities one after the other in the mass metric, which is not the projection of this theorem. The order of the corrections is still as stated in the first paragraph; how they enter the history of BDF, and at which moment the other methods make them, is described in Section 7 of the time-integration chapter.

### 6.5 Checks at the end of a step and along the way

The corrections close the end of a step but do not tell whether the step can be trusted: its end may be next to a singular position, or the step may have passed one, which the end alone does not reveal. Two further checks are therefore made on every step. Let $`q_0`$ be the starting position; $`G`$, $`w_i`$ and $`r`$ are all taken at $`q_0`$ and stay the same throughout the motion, so that the $`\sigma_r`$ of different positions can be compared. In what follows $`r>0`$, and not all constraints are coordinate couplings.

**Independence at the end of the step.** Once the positions are closed, the weakest independent combination must not have become too weak compared with the start:

```math
\sigma_r(q)>10^{-3}\,\sigma_r(q_0).
```

**A condition for independence along the way.** Interpolate the generalized positions linearly from the beginning to the end of the step, the parameter values $`s=-1`$, $`0`$, $`1`$ corresponding to the beginning, the midpoint and the end, and let $`A(s)`$ be the matrix $`\widehat J`$ at these positions. Under redundancy the independent combinations $`K_{\mathrm m}`$ are first fixed at the midpoint as in Section 4.5, and $`A(s)`$ then stands for $`K_{\mathrm m}^{\mathsf T}\widehat J`$, with the same combinations everywhere. Let $`A_{\mathrm m}=A(0)`$, which must have full row rank, so that $`A_{\mathrm m}A_{\mathrm m}^{+}=\mathbf 1`$. If $`y^{\mathsf T}A(s)=0`$ for some $`y\ne0`$, then $`y^{\mathsf T}\left(\mathbf 1-A(s)A_{\mathrm m}^{+}\right)=y^{\mathsf T}`$; hence $`A(s)`$ has full row rank as soon as, in some operator norm,

```math
\left\lVert A(s)A_{\mathrm m}^{+}-\mathbf 1\right\rVert<1 .
```

Let $`A_{\mathrm I}(s)`$ be the quadratic interpolation through the beginning, the midpoint and the end of the step. The matrix inside the norm is the sum of two parts:

```math
A(s)A_{\mathrm m}^{+}-\mathbf 1
=\left(A_{\mathrm I}(s)A_{\mathrm m}^{+}-\mathbf 1\right)
+\left(A(s)-A_{\mathrm I}(s)\right)A_{\mathrm m}^{+}.
```

**The interpolation** can be judged exactly. With $`E_\pm=\left(A(\pm1)-A_{\mathrm m}\right)A_{\mathrm m}^{+}`$, its part equals

```math
\frac{s(s-1)}2E_-+\frac{s(s+1)}2E_+ ,
```

and the absolute values of the two coefficients add up to $`\lvert s\rvert\le1`$. If $`E_-`$ and $`E_+`$ are both below $`\tfrac12`$ in one and the same operator norm, this part is below $`\tfrac12`$ throughout the step. Without redundancy the norm is a weighted maximum row sum. Let $`\overline E`$ be the nonnegative matrix formed from the elementwise larger of $`\lvert E_-\rvert`$ and $`\lvert E_+\rvert`$. If there is a vector $`\zeta`$ with positive components such that $`\overline E\,\zeta<\tfrac12\zeta`$, both ends are below $`\tfrac12`$ in the one norm weighted by $`\zeta`$; such a $`\zeta`$ exists if and only if the spectral radius of $`\overline E`$ is below $`\tfrac12`$. Under redundancy $`K_{\mathrm m}`$ may be rotated arbitrarily within repeated singular values, and since the judgment should not depend on that choice, the spectral norm, which orthogonal transformations leave unchanged, is taken.

**The remainder** can only be estimated. The remainder of the quadratic interpolation contains the factor $`(s+1)s(s-1)/3!`$, whose magnitude on $`[-1,1]`$ is at most $`1/(9\sqrt3)`$; the rest depends on the third derivative of $`A`$ along the whole way. $`A`$ changes for two reasons, and a simplified model is taken for each:

- **Rotation of the bodies.** A row of $`\widehat J`$ of size about 1 is regarded as a product of up to three uniformly rotating unit directions. If each direction turns through an angle of at most $`\vartheta`$ in the whole step, the third derivative does not exceed $`(3\vartheta/2)^3`$ and the remainder does not exceed $`\tfrac{\sqrt3}8\vartheta^3`$. In the calculation the difference of positions between the beginning and the end is converted, by the kinematics at the end of the step, into angular displacements of the bodies; the largest of their norms is taken for $`\vartheta`$ and $`0.22\,\vartheta^3`$ for the estimate of the rotation.
- **Lines of action of distance constraints.** Let the difference of the two origins follow the chord $`\mathbf c+s\,\mathbf h`$ while the Jacobian of their relative velocity with respect to $`v`$ keeps its value at the start. The third derivative of the direction of the line does not exceed $`3\eta^3`$, so the remainder of the row does not exceed $`\eta^3/(3\sqrt3)`$, $`\eta`$ being the ratio of half the chord length, $`\lVert\mathbf h\rVert`$, to the smallest distance of the chord from the origin; if the chord passes through the origin the direction is undefined and the step cannot pass. The estimates of several distance constraints are combined into the square root of the sum of their squares. Since the actual path may depart from a straight chord, the difference between all distance rows of $`\widehat J`$ and their interpolation is also evaluated at $`s=\pm1/\sqrt3`$, where the coefficient of the remainder is largest, and measured in the Frobenius norm. The largest of the three numbers is the estimate for the distance constraints.

Neither estimate may exceed $`0.4\,\sigma_{\min}(A_{\mathrm m})`$. This limit has the following origin. Suppose that the remainder did satisfy

```math
\left\lVert A(s)-A_{\mathrm I}(s)\right\rVert_2\le0.4\,\sigma_{\min}(A_{\mathrm m})
```

along the whole way. Since $`\lVert A_{\mathrm m}^{+}\rVert_2=1/\sigma_{\min}(A_{\mathrm m})`$, the remainder referred to the midpoint would then be at most $`0.4`$ in the spectral norm. If the part of the interpolation were below $`\tfrac12`$ in the same norm, the two together would still be less than 1, and $`A(s)`$ would have full row rank along the whole way.

**The actual check falls short of this proof.** The estimate of the rotation considers a simplified model of one row and that of the distance constraints concerns the distance equations only; the two are compared separately and are not combined into a bound on the whole remainder; and without redundancy the norm used for the interpolation is not the spectral norm. The part of the interpolation is thus strictly bounded, while the remainder is only estimated. Moreover, the linear interpolation of the generalized positions need not be the path that the motion actually takes. The check along the way can recognize steps that may pass a singular position; it cannot rule out every such passage.

For $`r=0`$ there is no weakest combination to compare, and along the way it is only verified that the largest singular value at the midpoint still does not exceed $`\varepsilon_\sigma`$. When all constraints are coordinate couplings, $`J`$ is constant and neither check is needed.

If either check fails, the step is rejected. A shorter step reduces the change within it, but it cannot make a position pass that is already beyond the limit at the end of the step. When the integration cannot go on because the constraints cannot be satisfied and $`\sigma_r(q)\le10^{-2}\sigma_r(q_0)`$ at the last accepted position, the mechanism is taken to have come near a singular position; the advance ends there and the motion completed so far is retained. This wider limit only serves to identify why the integration cannot go on. Both limits tell how much the weakest combination has weakened since the start; they are not distances to the singular position.

## 7. Startup

A motion must begin at a closed position with a compatible velocity. The given initial quantities usually miss the constraints by a little: the difference may be mere rounding in what was written down, or a part of the mechanism may not yet have been placed precisely. The former can be corrected on behalf of the user; for the latter the user must state which parts may move. Coordinates that may move are called follower coordinates below, the others held coordinates.

### 7.1 Closing the starting position

First only the follower coordinates are moved. With $`J_F`$ and $`M_{FF}`$ the blocks of $`J`$ and $`M`$ that belong to them, each step takes, among the least-squares solutions of $`J_F\delta_F=-g`$, the one with the smallest $`\delta_F^{\mathsf T}M_{FF}\delta_F`$; it is scaled down when a component exceeds $`0.1`$ m or rad and halved when the error does not decrease. If the follower coordinates cannot close the constraints, the remaining error is removed by all coordinates together as in Section 6.2. This last step counts as rounding: when there are held coordinates, neither the remaining error nor the change of the held coordinates may exceed $`10^{-4}`$ m or rad, otherwise the start is refused. A change of the attitude of a free body is measured by the norm of the angular displacement, and so is, in Section 7.3, a change of its angular velocity.

The equations that restrict all relative rotation here measure their error by the rotation vector $`\theta\,\mathbf k`$ instead. It does not vanish at $`\theta=\pi`$, so a position half a turn away is not mistaken for a closed one. Its rate is approximated by the relative angular velocity in the first frame, with which it agrees at $`\theta=0`$.

When some constraint is allowed to be redundant, the correction by all coordinates must also avoid needless motion. Away from closed positions repeated equations may appear independent too, and corrections based on all equations would move the mechanism along its free directions. The position reached by the follower coordinates is therefore noted, a trial closure is made with all equations, and the number of independent equations is counted at the position it reaches, or at the noted position if the trial does not close. If the count is less than $`m`$, the closure is repeated from the noted position with the independent combinations only.

One set of dimensions may admit several assembly configurations. The iteration starts from the given position and does not necessarily reach the nearest of them.

### 7.2 Reference taken at the start

$`G`$, $`w_i`$ and $`r`$, and for $`r>0`$ also $`\sigma_r(q_0)`$, are determined at the closed starting position $`q_0`$ and kept from then on. For $`r<m`$ all constraints that take part in the repetition must be allowed to be redundant and the test of Section 4.4 must be passed. If it is not, or if the number of independent equations cannot be decided, the motion cannot start from this position.

### 7.3 Compatible starting velocity

The given velocities are first brought to the basis at the closed pose, see Section 4.5 of [Startup state assembly](STARTUP_STATE_ASSEMBLY.en.md); even then they are in general not compatible. Before they are corrected it has to be settled which combinations of the equations the follower coordinates can change effectively.

To make the equations comparable they are scaled. When they are independent, each equation is divided by the Frobenius norm of the Jacobian, with respect to $`v`$, of the relative motion that it restricts: the relative velocity for origin and distance equations, the relative angular velocity for rotation equations, and the norm of the coefficient vector for a coordinate coupling. Under redundancy an orthonormal basis of the row space of $`K^{\mathsf T}DJ`$ is taken instead, so that repeated declarations do not magnify what the follower coordinates can do. Let $`H`$ be the resulting matrix and $`H_F`$ its columns that belong to the follower coordinates.

In a singular value decomposition of $`H_F`$, the left singular vectors with singular values above $`10^{-6}`$ give the combinations that the follower coordinates can change effectively; on the remaining combinations their effect is weak or absent. The latter are corrected first, by the held coordinates, then the former by the follower coordinates, and finally all coordinates together remove the remaining error, each time with the smallest change in the mass metric of the coordinates chosen. When no follower coordinates are named, the held coordinates correct all equations. The change of the held coordinates is again limited to rounding and may not exceed $`10^{-3}`$ m/s or rad/s. Under redundancy the verification of Section 6.3 is made at the end.

## 8. Mathematical properties and conditions of applicability

- **Type of constraint.** Constraints involve positions only, do not contain time, are bilateral and ideal. The input angle of an angle-driven frame changes the attitude of the frame; if it thereby changed the relative pose of the two ends of a constraint, the equations would vary in time. A system with constraints therefore does not admit changes of the input angles during the motion.
- **Motion and loads.** When the mass matrix is positive definite and the acceleration equations have a solution, the generalized force of the constraints and the acceleration are unique. The multipliers are unique only when the equations are independent; under redundancy the sharing that is reported follows from the choice of Section 4.5 and is not a prediction of the actual sharing.
- **Energy.** Constraint forces do no work at compatible velocities, and the energy relations of Section 8 of the multibody chapter are unchanged. In the numerical solution the projection of the velocities at the end of a step does not change the positions and does not increase the kinetic energy; the reduction is quadratic in the change of the velocities.
- **Mass matrix.** The solution presupposes a positive definite mass matrix of the tree, under the conditions of Section 8 of the multibody chapter; constraints cannot supply inertia that the tree itself lacks. When the masses or inertias of the parts differ extremely, the factorization of $`M`$ and the solution for the response of the constraints may both lose the accuracy they need.
- **Convention of the metric.** The geometric metric counts 1 rad as 1 m; for mechanisms whose size differs greatly from 1 m the relative weight of rotation and translation changes accordingly. This affects the judgment of the number of independent equations, the sharing under redundancy and the checks of Section 6.5, but not the acceleration and the reactions when the equations are independent.
- **Singular positions.** Where several branches of motion cross, the constraint equations cannot decide which one a mechanism takes. When the independence has weakened so far that the integration cannot go on, this is recognized as described in Section 6.5; the motion up to that point is retained, and no choice is made on behalf of the mechanism.
- **Locality.** Closure, the distinction of redundancy and the check along the way all use neighbouring positions only. With steps of finite size they cannot strictly guarantee that the whole motion stays in one assembly configuration.

## 9. Source mapping

| Theoretical object | Main implementation |
|---|---|
| Declaration of the three kinds of constraint | `FramePairConstraint`, `DistanceConstraint`, `CoordinateCouplingConstraint`, in the headers included by [`constraint.h`](../../../libs/multibody_constraints/include/orvd/multibody_constraints/constraint.h) |
| Errors, $`J`$ and $`\gamma`$ | `MultibodyConstraints::CalcEquations`, in [`multibody_constraints.cc`](../../../libs/multibody_constraints/src/multibody_constraints.cc); the equations of each kind, in [`frame_pair_equations.cc`](../../../libs/multibody_constraints/src/frame_pair_equations.cc), [`distance_equations.cc`](../../../libs/multibody_constraints/src/distance_equations.cc) and [`coordinate_coupling_equation.cc`](../../../libs/multibody_constraints/src/coordinate_coupling_equation.cc) |
| Multipliers and constrained acceleration | `MultibodyConstraints::ApplyConstraintForces`, `FactorResponse`, `SolveResponse`, in [`multibody_constraints.cc`](../../../libs/multibody_constraints/src/multibody_constraints.cc) |
| $`G`$, $`w_i`$ and the number of independent equations | `MultibodyConstraints::MeasureStart`, in [`independence.cc`](../../../libs/multibody_constraints/src/independence.cc) |
| Independent combinations, the distinction between redundancy and singular positions, changes of the multipliers | `EquationDirections`, `RequireCompatibleMotion`, `CheckNearbyPositions`, `ExamineIndependence`, in [`redundancy.cc`](../../../libs/multibody_constraints/src/redundancy.cc) |
| Uniqueness of reaction components | `JudgeReactions`, in [`reaction_uniqueness.cc`](../../../libs/vehicle_simulation/src/reaction_uniqueness.cc) |
| Constraint reactions and coupling loads; joint reactions with constraints | `CalcReactions`, `CalcCouplingLoads`, `AppendAppliedLoads`, in [`multibody_constraints.h`](../../../libs/multibody_constraints/include/orvd/multibody_constraints/multibody_constraints.h); `CompiledSystemPlan::CalcJointReactions`, in [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
| Closing the positions and projecting the velocities | `ClosePositions`, `CloseVelocities`, in [`multibody_constraints.cc`](../../../libs/multibody_constraints/src/multibody_constraints.cc) |
| Checks at the end of a step and along the way, nearness of a singular position | `CloseStateReachedFrom`, `DescribeSingularPosition`, in [`independence.cc`](../../../libs/multibody_constraints/src/independence.cc); the remainder estimates `EstimateTurnRemainder`, in [`frame_pair_equations.cc`](../../../libs/multibody_constraints/src/frame_pair_equations.cc), and `EstimateDirectionRemainder`, in [`distance_equations.cc`](../../../libs/multibody_constraints/src/distance_equations.cc) |
| Closing the starting positions and velocities | `AssemblePositions`, `AssembleVelocities`, in [`assemble_start.cc`](../../../libs/multibody_constraints/src/assemble_start.cc) |
| Constraints in the complete right-hand side and the correction at the end of a step | `CompiledSystemPlan::CalcStateTimeDerivatives`, `CorrectStepEnd`, in [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
