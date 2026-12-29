[中文](PRELOAD_AND_RUNNING_START.md)

# Solving for the preload and the start-up state

[Startup state assembly](STARTUP_STATE_ASSEMBLY.en.md), the startup chapter below, takes poses, velocities, internal variables and nominal forces as given. This chapter describes how two groups of these quantities are found: the **preload**, the nominal forces and wheel support forces at a given pose that make the accelerations of the vehicle on release from rest as small as possible; and the **start-up state**, the velocities of the parts and the internal variables of a vehicle running at a given speed and, on a road, also its pose.

Section 2 gives the quantity by which balance is measured: how much the actual loads fall short of giving the system a certain acceleration. Section 3 finds the preload, which can be understood as the reactions that arise when the directions of the springs and supports are restricted rigidly. Section 4 describes how the other parts move along when the wheels roll, the common basis of starting on rails and on a road. Section 5 applies it to rails, where the given pose is kept and only the velocities of the parts and the steady internal variables are found; Section 6 applies it to a road, where pose and velocities are found together from equilibrium.

## 1. Scope and notation

### 1.1 Objects

The object is the system of [Multibody equations of motion](MULTIBODY_EQUATIONS_OF_MOTION.en.md), the multibody chapter below, with all its load sources and possibly with [closed-chain constraints](CLOSED_CHAIN_CONSTRAINTS.en.md), the constraint chapter below. The preload is found for systems without tyres; the start-up state is found for rail vehicles on straight track and for vehicles on tyres on a level road. The results of both are initial quantities, which enter the state and the parameters in the way described in the startup chapter.

### 1.2 Notation

| Symbol | Meaning | Source |
|---|---|---|
| $`q`$, $`v`$, $`z`$, $`n_v`$ | Generalized positions, generalized velocities, internal variables, dimension of $`v`$ | Conventions §5.1; multibody chapter §2.1 |
| $`M`$, $`J`$, $`\Pi`$ | Mass matrix; constraint Jacobian; projection onto the compatible velocities | Multibody chapter §5; constraint chapter §2.5, §3.3 |
| $`\dot v`$ | Actual generalized acceleration of the system, including the response of the constraints | Constraint chapter §3.1 |
| $`a`$, $`r`$ | Required generalized acceleration; residual of the generalized forces | §2 of this chapter |
| $`p`$, $`B`$ | Unknown nominal forces and support forces; the generalized forces of one unit of each, one column per unknown | §3.1 of this chapter |
| $`V`$, $`P`$, $`g`$ | Running speed; total weight of the vehicle; magnitude of gravitational acceleration | §4.1, §6.2 of this chapter; Conventions §2.1 |
| $`\Phi`$, $`s`$, $`v_{\mathrm o}`$ | Basis of the running motion, the speeds along it, other motion that is retained | §4.1 of this chapter |
| $`\Psi`$, $`\Omega`$ | Rolling admitted by the joints, one column per axle; rotation speeds of the axles | §4.2 of this chapter |
| $`W`$, $`E`$ | Jacobians with respect to $`v`$ of the velocities of all wheels and of the deformation rates of the springs | §4.3 of this chapter; shared force-element chapter §2.6 |
| $`Z`$ | Basis of the velocity changes that leave the motion of the wheels unchanged | §4.3 of this chapter |
| $`\beta`$, $`\dot\psi`$ | Common relative rate of change of all velocities; rate of turning of the whole vehicle about the vertical | §6.1 of this chapter |
| $`k`$, $`n_{\mathrm c}`$ | Number of columns of $`\Phi`$; number of independent constraint equations | §6.2 of this chapter |
| $`x`$, $`K`$, $`h`$ | A step towards equilibrium; the derivative of the residual with respect to it; an added stiffness | §6.2, §6.3 of this chapter |

### 1.3 Relation to the notation of other chapters

The chapter follows the notation of [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md) and of the constraint chapter. The shared force-element chapter, the force-plan chapter and the tyre chapter are [Force-element kinematics and spatial wrenches](../force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md), [Contact force plan kinematics](../wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.en.md) and [Tyre-road contact: the Pacejka similarity model](../tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.en.md). Here $`r`$ is the residual of the generalized forces, not the number of independent equations of the constraint chapter, and $`h`$ is an added stiffness, not an integration step. $`(\cdot)^{+}`$ denotes the Moore–Penrose inverse.

## 2. Residual of the generalized forces

Let the system be in the state $`(q,v,z)`$. Let $`\tau`$ be the generalized force of all load sources together with gravity and joint damping, and let $`\lambda`$ be the multipliers of the actual motion, which are determined by these loads and the current velocities and do not depend on the acceleration specified below. The generalized force needed to produce a generalized acceleration $`a`$ exceeds the generalized force actually present by

```math
r(a)=M(q)\,a+C(q,v)\,v-\tau-J^{\mathsf T}\lambda .
```

The actual acceleration $`\dot v`$ makes this expression zero; subtracting the two gives

```math
r(a)=M\left(a-\dot v\right).
```

$`r(a)`$ is called the **residual** of the generalized forces. It vanishes if and only if the system does move with $`a`$. If $`a`$ also satisfies the acceleration equation of the constraints, then $`JM^{-1}r=J(a-\dot v)=0`$: when $`r(a)`$ is applied in addition and the other loads stay the same, the constraint forces do not change and the system moves with $`a`$ at this instant. The residual is thus exactly the generalized force still missing for $`a`$. For the preload $`a`$ is zero; for the start-up state on a road it is the acceleration of steady running described in Section 6.1.

## 3. Preload

### 3.1 The problem

The pose is given, and all generalized velocities and the internal forces of the series elements are set to zero. Every component of the unknown $`p`$ is a force, of one of two kinds:

- the nominal force of a spring in a direction in which it has stiffness: one for each such axis of a three-axis translational element, one for a point-to-point hysteretic spring. Components marked as retained and directions without stiffness are not unknowns; they keep their given values and take part in the balance as known loads.
- one support force for every wheel-rail interface, acting on the wheel at the origin of the profile on that side of the axle, along the $`-z`$ direction of the track frame at the given station of the carrier. It stands in for the wheel-rail contact, which is itself not evaluated.

At rest the biases due to the motion are zero (Section 3.3 of the constraint chapter), and so are the forces of dampers and of hysteresis. The acceleration is therefore an affine function of the unknown forces:

```math
\dot v=\Pi M^{-1}\left(\tau_\varnothing+Bp\right),
```

where $`\tau_\varnothing`$ is the generalized force at $`p=0`$, containing gravity, the forces that the springs already carry at the given pose through their deformation, and the nominal forces that keep their given values. A $`p`$ that makes $`\dot v=0`$ need not exist, because some motions are not affected by any unknown force. The preload is therefore defined by

```math
\min_p\ \dot v^{\mathsf T}M\,\dot v .
```

Some components of $`\dot v`$ are linear and others angular accelerations, so a plain sum of squares would have no meaning. The metric $`M`$ is independent of the choice of generalized coordinates and gives the solution a definite mechanical meaning.

### 3.2 Mechanical meaning of the solution

A change of $`p`$ gives $`\delta\dot v=\Pi M^{-1}B\,\delta p`$. The projection $`\Pi`$ is orthogonal with respect to $`M`$, and $`\dot v`$ itself is compatible with the constraints, $`\Pi\dot v=\dot v`$, so

```math
\tfrac12\,\delta\left(\dot v^{\mathsf T}M\dot v\right)
=\dot v^{\mathsf T}M\Pi M^{-1}B\,\delta p
=\dot v^{\mathsf T}B\,\delta p .
```

The objective is a convex quadratic function of $`p`$; the necessary and sufficient condition for its minimum is therefore

```math
B^{\mathsf T}\dot v=0 .
```

Every component of $`B^{\mathsf T}v`$ is the velocity conjugate in power to the respective unknown force. For a support force it is the velocity of the supported point of the wheel along the direction of support. For a nominal force it is the negative of the deformation rate of the spring in that direction: the nominal force of a three-axis translational element is stated as the force on its reference end, positive along the positive axes of the reference-end frame, and with the additional moment at that end included its conjugate velocity is $`-u_{A,i}`$; that of a point-to-point spring is positive in tension, with the conjugate velocity $`-\dot l`$. For the deformation rates and the corresponding power relations see Sections 2.6 and 4.5 of [Force-element kinematics and spatial wrenches](../force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md). At the instant of release from rest the rates of change of these velocities are $`B^{\mathsf T}\dot v`$. The condition states that there is no acceleration in any direction in which an unknown force acts.

Suppose now that, at the given pose, ideal rigid restrictions are imposed in all these directions. The result is a **rigidified system** with the constraints $`Jv=0`$ and $`B^{\mathsf T}v=0`$. On release from rest its acceleration and constraint reactions satisfy

```math
M\dot v=\tau_\varnothing+J^{\mathsf T}\lambda+Bp,
\qquad
J\dot v=0,
\qquad
B^{\mathsf T}\dot v=0,
```

which is exactly the condition for the minimum above, and the acceleration under constraints is unique (Section 3.2 of the constraint chapter). Two conclusions follow.

- The remaining acceleration $`\dot v`$ is that of the rigidified system. Leaving aside the sign of the support forces, whether a preload can keep the vehicle at rest depends only on whether the rigidified system can stay at rest; if it cannot, the vehicle starts to move in some direction in which no unknown force acts.
- $`p`$ is the set of reactions of these rigid restrictions while the forces that the springs carry through their deformation continue to act. If these forces are taken away in the same directions as well, the corresponding reactions are their sums with the nominal forces, that is, the forces of the springs at the given pose. Both views give the same acceleration.

### 3.3 Uniqueness of the solution

$`\dot v`$ is unique, but $`p`$ need not be. Two sets of unknown forces give the same acceleration if and only if their difference satisfies $`\Pi^{\mathsf T}B\,\delta p=0`$. Thus $`p`$ is not unique if and only if the columns of $`\Pi^{\mathsf T}B`$ are linearly dependent, that is, if the unit loads are not independent once the response of the constraints is included. This is often so with more wheels or springs than support requires, and static equilibrium then does not determine how the load is shared. In this case the set with the smallest sum of squares $`\sum_ip_i^2`$ is taken; since all components of $`p`$ are forces, the sum has a meaning, and the multipliers of the original constraints of the mechanism are not counted in it. As in Section 4.5 of the constraint chapter, this is a definite choice and not a prediction of the actual sharing.

A wheel can only be pressed, so the support forces must be positive. If the set with the smallest sum of squares does not make every support positive, no other combination is sought and the problem is considered to have no result.

### 3.4 Numerical solution

A system with constraints is first closed at the given pose, within the rounding allowed by Section 7.1 of the constraint chapter, and all quantities are evaluated at the closed pose. Let $`r_0`$ be the residual at $`p=0`$ and let the columns of $`\bar B=\Pi^{\mathsf T}B`$ be the unit loads together with the response of the constraints to them; then $`r=r_0-\bar Bp`$ and

```math
\dot v^{\mathsf T}M\dot v=r^{\mathsf T}M^{-1}r=\left\lVert L^{-1}\left(r_0-\bar Bp\right)\right\rVert^2,
\qquad
M=LL^{\mathsf T}.
```

This is a linear least-squares problem with the coefficient matrix $`L^{-1}\bar B`$, whose solution of smallest norm is found by a complete orthogonal decomposition. In units of m and rad, a column of $`\bar B`$ with a norm below $`10^{-10}`$ counts as having no effect and is set to zero beforehand; in the decomposition, pivots not larger than $`10^{-10}`$ times the largest count as zero. A support counts as pressed if its force exceeds $`10^{-12}`$ times the total weight of the vehicle.

## 4. Velocities of the parts in rolling

### 4.1 Conditions on the running motion

When a vehicle runs steadily, its wheels roll, its springs do not deform any further, and the constraints of the mechanism hold at all times. The starting velocities are constructed according to these two requirements:

```math
Jv=0,
\qquad
E(q)\,v=0,
```

where $`E(q)v`$ holds the deformation rates of the springs. Dampers are not among the conditions: a constant relative velocity produces a constant force in a damper, so such a motion can persist, and the internal forces of series elements settle accordingly, see Section 2.6 of the shared force-element chapter. The two conditions cannot always be met together; the constraints then have priority, see Section 4.4.

The velocity sought is written

```math
v=\Phi\,s+v_{\mathrm o} .
```

Every column of $`\Phi`$ is one basic motion of running, $`s`$ holds their speeds, and $`v_{\mathrm o}`$ is other motion retained from the input. The first column is an advance at 1 m/s, with $`s_1=V`$: on rails, the free bodies placed on the track translate along it; on a road, all free bodies translate along the horizontal direction of the x axis of the first free body. A road does not guide a vehicle, so two further columns are present there: a translation to the left at 1 m/s, and a rotation of the whole vehicle at 1 rad/s about the vertical axis through the origin of the first free body. The rolling of the wheels follows, with one column at 1 rad/s for every independent rotation speed. These columns are obtained below by finding the rolling that the joints admit and then making it satisfy the above conditions as far as possible.

### 4.2 Rolling admitted by the joints

A wheel may be turned by several joints or by a free body. Its axle is taken to be the one among them that turns the fewest bodies, the first in the order of the model if there are several; wheels turned by the same joint or free body share one axle. The axle turns at 1 rad/s in the direction in which the wheel rolls forward: a free body about the spin axis of the wheel, a revolute joint about its own axis, which must coincide with the spin axis of the wheel. The other joints that can turn this wheel and all other free bodies stay still. The remaining joints keep the bodies from turning as far as possible: their rates are those that minimize $`\sum_b\lVert\boldsymbol\omega_b\rVert^2`$. In this way a part suspended from a spinning axle keeps its attitude, because its joint turns in the opposite direction. The velocities so obtained for each axle form one column of $`\Psi`$.

### 4.3 Making the rolling satisfy both conditions

In general $`\Psi\Omega`$ does not yet satisfy the conditions of Section 4.1. The correction leaves the angular velocity and the centre velocity of every wheel unchanged; changes are taken only from the solution space of $`W\,\delta v=0`$. With a basis $`Z`$ of that space, orthonormal in the mass metric,

```math
WZ=0,
\qquad
Z^{\mathsf T}MZ=\mathbf 1,
\qquad
\delta v=Zc,
\qquad
\delta v^{\mathsf T}M\,\delta v=\lVert c\rVert^2 ,
```

the $`c`$ of smallest norm gives the change of least kinetic energy. Both corrections below take the least-squares solution. Where the conditions can be satisfied, it is the change of least kinetic energy; where they cannot, the error that remains serves to determine relations among the rotation speeds, see Section 4.4. The constraints are satisfied first:

```math
v_1=\Psi\Omega-Z\,(JZ)^{+}J\,\Psi\Omega .
```

The condition of the springs comes second and uses only changes that do not affect the constraints. Let the columns of $`N_J`$ be an orthonormal basis of the null space of $`JZ`$ and let $`Z_1=ZN_J`$; then

```math
v_2=v_1-Z_1\,(EZ_1)^{+}E\,v_1 .
```

The coefficients of the first change lie in the range of $`(JZ)^{\mathsf T}`$ and those of the second in the null space of $`JZ`$. They are orthogonal, so the kinetic energy of the total change is the sum of the kinetic energies of the two. The first takes the smallest change that the constraints require, the second the smallest change in the directions that are left. When both conditions can be satisfied, the two together are therefore still the change of least kinetic energy that satisfies them.

### 4.4 Independent rotation speeds

Whether the corrections can make the conditions hold also depends on how the rotation speeds of the axles go together. The constraint error that the first correction cannot remove is a linear function of the rotation speeds $`\Omega`$, and it vanishes when

```math
\left[\mathbf 1-(JZ)(JZ)^{+}\right]J\,\Psi\,\Omega=0 .
```

Every solution of these equations is a rolling motion that can be closed. A basis of the solution space is chosen such that every basis vector has an axle of its own, with the speed 1 there and 0 in all other basis vectors; the speed of this axle is called an **independent rotation speed**, and the other axles taking part turn in proportion to it. An axle that the equations do not restrict is by itself a rolling motion that can be closed. Axles that can only turn together, for instance because gears connect them, share one independent speed. Which of them is taken as independent is arbitrary; on rails it is the axle of the wheel-rail interface declared last, so that this interface determines the speed of the group.

There may also be axles that do not turn in any solution: not even together with others can their rolling be closed. Since their wheels must roll nevertheless, the rolling of Section 4.2 is retained for them and they take no part in the following correction; whether such rolling is possible is decided by the subsequent equilibrium or assembly.

The independent rolling motions obtained first must be combined once more to meet the condition of the springs. Let them be the columns of a matrix $`V_1`$ and let $`t`$ hold their rotation speeds. The second correction can make the deformation rates of all springs zero if and only if

```math
\left[\mathbf 1-(EZ_1)(EZ_1)^{+}\right]E\,V_1\,t=0 .
```

Independent speeds are chosen from these equations in the same way, so rolling motions that were independent of one another may now have to take place together in fixed proportions. Where the speed of a rolling motion is zero in every solution, the motion is retained in the form it has after the first correction, together with the axles that turn with it, and the springs then deform as it rolls.

The columns of $`\Phi`$ for rolling thus have three origins: the independent motions obtained second, which satisfy both conditions; motions that had to be retained at the second correction, which satisfy the constraints only; and motions that had to be retained at the first, which do not satisfy even the constraints. Every one of these motions has a column of its own, and its speed takes a value of its own in $`\Phi s`$. In what follows all these speeds are called independent rotation speeds, including those of the motions that had to be retained.

Numerically, the rank of a matrix is decided at $`10^{-9}`$ times its largest pivot; whether the error of an equation is mere rounding is decided at $`10^{-9}`$ times the size of the equation and of the motions being combined; and in finding the relations among the rotation speeds an absolute limit of $`10^{-9}`$ is applied to the coefficients of the equations and to the ratios of the speeds.

### 4.5 Motion already present in the input

The input velocities may contain independent motion besides running and rolling, such as the spin of a rotor that no spring connects. The rotation speeds of the independent axles are first taken from the input. With $`\mathbf a`$ the unit vector of the spin axis of a wheel and $`\boldsymbol\omega`$ its angular velocity, the speed is $`\mathbf a\cdot\boldsymbol\omega`$ on rails; on a road the turning of the whole vehicle also turns the wheel about the vertical, so the horizontal projection $`\mathbf a_{\mathrm h}`$ of $`\mathbf a`$ is used instead and the speed is $`(\mathbf a_{\mathrm h}\cdot\boldsymbol\omega)/(\mathbf a_{\mathrm h}\cdot\mathbf a)`$. These speeds are subtracted together with the parts that turn with them; if a dependent axle has rotation left beyond that, it is subtracted with the rolling of Section 4.2. Running is subtracted next: on rails the velocity along the track of the free bodies placed on it, on a road the horizontal velocity and the angular velocity about the vertical of all free bodies.

The motion that is left undergoes the two corrections of Section 4.3 in turn. Each is adopted only if the respective condition can be satisfied completely, and the second is omitted when the first does not succeed. The result is $`v_{\mathrm o}`$. The purpose of subtracting in this way is not to count running and rolling already present in the input a second time.

## 5. Start-up state on rails

Rails guide the vehicle, and the direction of running is given. The track under the vehicle must be straight: at the stations of the free bodies placed on it, the track frame has the same attitude and does not change along the line. The given pose is kept; only the velocities of the parts and the steady internal forces of the series elements are determined, and no balance of forces is sought:

1. In the given input state the nominal rail offsets are calibrated to the target wheel loads, and the effective rolling radius $`r_{\mathrm e}`$ of every interface is found at these offsets, see Section 8 of the force-plan chapter.
2. $`s_1=V`$, and every independent rotation speed is $`V/r_{\mathrm e}`$. When the wheels of several interfaces turn together, the radius of the interface declared last among them is used.
3. The velocities follow from $`v=\Phi s+v_{\mathrm o}`$, and the series elements take their steady internal forces.

The positions, the nominal forces and the target wheel loads keep their given values; the latter two may come from the preload of Section 3. If the pose is not in equilibrium, the vehicle moves accordingly once the run has begun; the solution does not centre it beforehand. With constraints, too, the pose is not moved here, and closure is left to the assembly.

## 6. Start-up state on a road

### 6.1 Acceleration of steady running

A road does not guide the vehicle, and the tyre forces depend on the slip, so the pose, the lateral drift, the turning of the whole vehicle and the rotation speeds of the wheels must all be found together from equilibrium. Without a drive, rolling resistance slows the vehicle down: the required acceleration $`a`$ is not zero, and it has to be stated first what it is.

The slip of a tyre is a ratio of velocities (Section 5 of the tyre chapter). At an unchanged pose and normal force, when the velocity of the wheel centre and the rotation speed of the wheel are multiplied by the same positive factor, the slip does not change and neither do the steady tangential forces, so the vehicle can keep running in the same form. The velocities of the running motion are therefore assumed to have one common relative rate of change $`\beta`$. Let $`u=\Phi s`$, with $`\mathbf u_{\omega,b}`$ and $`\mathbf u_{v,b}`$ the angular velocity and the origin velocity of free body $`b`$ in it, expressed in the world frame, and let

```math
a=\beta\,u+a_\psi .
```

The second term comes from the turning of the vehicle about the vertical, by which the directions of the angular velocities and velocities of the free bodies turn with the vehicle. With the upward unit vector $`\mathbf e_{\uparrow}`$ and $`\dot\psi=s_3`$, the two components of $`a_\psi`$ that belong to free body $`b`$ are

```math
\dot\psi\,\mathbf e_{\uparrow}\times\mathbf u_{\omega,b},
\qquad
\dot\psi\,\mathbf e_{\uparrow}\times\mathbf u_{v,b} .
```

The relative rates of the joints are not changed by the turning of the whole, and their components are zero. The loads are evaluated at the complete velocity $`u+v_{\mathrm o}`$, but changes of $`v_{\mathrm o}`$ itself are not counted in $`a`$. If the retained motion $`v_{\mathrm o}`$ also affects the slip of a wheel, the slip cannot stay strictly the same, and the expression above is only an assumption about the running motion.

### 6.2 Unknowns of pose and motion

The equilibrium condition $`r(a)=0`$ has $`n_v`$ equations. The pose has $`n_v`$ directions as well, but equilibrium cannot determine all of them. The road is level and uniform, so the relations among connections and loads are the same after the whole vehicle has moved forward or sideways or has turned; the same holds after a wheel has turned by some angle, as long as the motion and the loads of the mechanisms connected to it do not depend on its phase of rotation. These are exactly the displacements along the columns of $`\Phi`$. On the other hand, as many quantities of the running motion are still to be found. If the $`k`$ columns of $`\Phi`$ are linearly independent, these $`k`$ unknowns of the pose are exchanged for $`\beta`$, the drift velocity, the rate of turning of the whole vehicle and the independent rotation speeds, and the numbers of unknowns and equations remain equal.

With constraints, let there be $`n_{\mathrm c}`$ independent constraint equations, and let all of these $`k`$ directions be compatible with them. The pose can move only in the directions that keep it closed; without the $`k`$ there remain $`n_v-n_{\mathrm c}-k`$ of them, which together with the $`k`$ quantities of the motion makes $`n_v-n_{\mathrm c}`$ unknowns. When $`a`$ is compatible with the constraints as well, $`JM^{-1}r=0`$ and the residual belongs to a space of dimension $`n_v-n_{\mathrm c}`$. This count applies to compatible motion. In the solution all $`n_v`$ components are retained, and the constraints on the pose are met by closing the positions.

A step $`x\in\mathbb R^{n_v}`$ towards equilibrium is split accordingly into two parts,

```math
x=\Phi y+x',
\qquad
y=\Phi^{+}x ,
```

with the translational components of $`x`$ in m and the rotational ones in rad. $`x'`$ changes the pose, $`q\leftarrow q+N(q)x'`$; the quaternions are normalized and, with constraints, the pose is closed again. $`y`$ does not change the pose but the corresponding quantities of the motion, and the internal variables always take their steady values. Within a step neither $`\Phi`$ nor $`v_{\mathrm o}`$ is updated: as the pose changes, the angular velocities of the free bodies in them keep their components in the body frame, and the origin velocities theirs in the world frame. One unit of a component of $`y`$ stands for the following change:

| Component of $`y`$ | Quantity changed | Change per unit |
|---|---|---|
| Advance | $`\beta`$ | $`g/V`$ |
| Translation to the left | Drift velocity $`s_2`$ | $`V`$ |
| Rotation about the vertical | Rate of turning $`s_3`$ | $`g/V`$ |
| Rolling of axle $`i`$ | Rotation speed $`s_i`$ | $`V/R_i`$, multiplied by $`\max\{1,\lVert\phi_i\rVert_\infty\}`$ |

Here $`R_i`$ is the height above the road of the wheel centre on this axle, that of the wheel declared first if several wheels share the axle, and $`\phi_i`$ is the corresponding column of $`\Phi`$. The scales are determined at the beginning of the solution and are not updated with $`\Phi`$. The scales of the advance and of the turning measure changes of $`V\beta`$ and $`V\dot\psi`$ in units of $`g`$; that of the drift measures changes of $`s_2/V`$ in units of 1, and that of the rolling measures changes of $`R_is_i/V`$ in units of $`\max\{1,\lVert\phi_i\rVert_\infty\}`$. The actual changes of slip and load also depend on the pose, the effective rolling radii and the motion of the connected parts; all that is sought here is that the components of $`x`$ be roughly comparable, so that one limit can be applied to all of them.

The solution starts with $`\beta`$, the drift velocity and the rate of turning at zero, the independent rotation speeds at $`V/R_i`$, and $`v_{\mathrm o}`$ from Section 4.5.

### 6.3 Solution

With the residual regarded as a function of $`x`$, every step solves the linear equations

```math
\left(K+h\,\mathbf 1\right)x=-r,
\qquad
K=\frac{\partial r}{\partial x},
```

where $`K`$ is obtained by forward differences and $`h>0`$ is a stiffness added to every coordinate. The equations originate from an auxiliary equation $`c\,\dot x=-r(x)`$, whose steady solution is the equilibrium: one implicit Euler step of length $`c/h`$, linearized at its beginning, gives the form above. For large $`h`$, $`x\approx-r/h`$ is a very short step along the unbalanced load $`-r`$; if $`K`$ is nonsingular and $`h`$ small enough, the step approaches that of Newton's method.

Let $`r_{+}`$ be the trial residual after the step, evaluated with the same $`\Phi`$ and $`v_{\mathrm o}`$ as before. A step is accepted only if

```math
-r\cdot x>0,
\qquad
\lVert x\rVert_\infty\le0.02,
\qquad
\left\lvert\left(r_{+}+hx\right)\cdot x\right\rvert\le-r\cdot x .
```

The first condition requires the step to follow the unbalanced load. The third requires the remainder of the implicit equation along the step to be no larger than at its beginning. Where a force jumps, the third condition may never hold, so one exception to it is made: a step with $`\lVert x\rVert_\infty\le10^{-6}`$ and $`(r_{+}+hx)\cdot x<0`$, along which the load still drives the state on, is accepted as well.

$`h`$ starts from $`10^{-4}P`$ per m or rad. After an accepted step $`\Phi`$ is determined anew at the new pose, $`v_{\mathrm o}`$ is obtained by correcting anew the retained motion with which the solution started, and the residual is evaluated again; $`h`$ is divided by ten, but not below its initial value, and new differences are taken for the next step. When a step is not accepted and equilibrium has not been reached yet, $`h`$ is multiplied by 4 and the step is tried again with the same differences.

Equilibrium is reached when the residual satisfies $`\lVert r\rVert_\infty\le10^{-8}P`$, moments being converted with an arm of 1 m. One more step is then tried: only if it is accepted and the largest component of the trial residual is less than half the previous one does the solution go on; otherwise it ends. It also ends when the residual is exactly zero. At most a thousand trials are made, repeated ones included. What counts in the end is the residual after the motion has been determined anew; if it still exceeds the above limit, there is no result.

With constraints, part of a change of the pose is removed by the closure and $`K`$ may be rank deficient; without constraints, too, $`K`$ need not be positive definite. The added $`h`$ enters on the diagonal. If $`h>\lVert K\rVert`$ in any operator norm, the linear equations are certain to be solvable, and every repeated trial increases $`h`$.

### 6.4 Meaning of the state obtained

The auxiliary equation is not the motion of the vehicle, and its convergence does not tell whether the equilibrium found is stable; there may also be more than one equilibrium, or none. The acceleration of Section 6.1 assumes that the velocities change in proportion while the form of the motion stays the same. Mechanisms in which the velocities of the parts vary with the angle of the wheels, for example parts driven by connecting rods, have no such steady running, and the solution may then find no equilibrium.

## 7. Mathematical properties and conditions of applicability

- **Only the instant of starting is described.** The result is a state at the instant of starting, which still has to pass the checks of the startup assembly: motions that could not satisfy all conditions of Sections 4.4 and 4.5 may have been retained, the solution on rails does not close the pose, and a balance of forces on a road does not mean that the velocities are compatible. When the track changes ahead, a rotating part is out of balance, or running deforms a spring, the motion that follows does not preserve this state.
- **Premise of the preload.** All loads must be defined at rest and be affine functions of the unknown forces. Damping and hysteresis may be present; they vanish at rest. The force law of a tyre is undefined at zero speed, so the preload of a model with tyres cannot be found. The mass matrix must be positive definite.
- **Effect of the nominal forces.** The solution determines nominal forces only in directions that have stiffness. If a direction is not affected by any unknown force and is not in balance of itself, the remaining acceleration is not zero.
- **Direction of support.** The support forces of the preload act along the $`-z`$ direction of the track frame only and do not contain the lateral force of the contact. Actual contact forces also have lateral components; where those of the left and right sides do not cancel, a lateral imbalance remains after the preload.
- **Turning of the wheels.** Section 4.2 presupposes that a wheel is turned by a revolute joint or a free body, and that the axis of the revolute joint coincides with the spin axis of the wheel. The speed $`V`$ must be positive.
- **Rails.** The target wheel loads must be positive and must be attainable within the limits of the nominal rail offsets.
- **Road.** The road is level and uniform; the exchange of unknowns in Section 6.2 rests on the symmetry and the linear independence stated there. The x axis of the first free body and the spin axes of the wheels must have horizontal components and $`R_i`$ must not be zero, otherwise the direction of running and the rotation speeds are undefined. With constraints, it must be possible to close the given pose within rounding. The number of independent rotation speeds must not change during the solution, and the conditions of the tyre force law must hold at every state used in trials and differences, see Section 10 of the tyre chapter.
- **Metric.** For given loads and given directions of change, a minimum measured with the mass matrix does not depend on the choice of generalized coordinates. The choice of the axles, the sum of squares of the nominal forces, that of the angular velocities in Section 4.2 and the numerical limits are conventions made to obtain a definite result.

## 8. Source mapping

| Theoretical object | Main implementation |
|---|---|
| Residual of the generalized forces | `GeneralizedForceBalance`, `CompiledSystemPlan::CalcGeneralizedForceBalance`, in [`compiled_system_plan.h`](../../../libs/system_assembly/include/orvd/system_assembly/compiled_system_plan.h) |
| Steady internal variables | `CompiledSystemPlan::CalcSteadyInternalStates`, in [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
| Solution for the preload | `SolvePreload`, in [`solve_preload.cc`](../../../libs/equilibrium/src/solve_preload.cc) |
| Position and direction of the support forces, whether a support is in compression | `CollectWheelSupports`, `RecordWheelLoads`, in [`wheels.cc`](../../../libs/equilibrium/src/wheels.cc) |
| $`\Phi`$, $`s`$ and $`v_{\mathrm o}`$, independent rotation speeds | `CalcRollingMotion`, in [`rolling_motion.cc`](../../../libs/equilibrium/src/rolling_motion.cc) |
| Deformation rates $`E(q)`$ of the springs | `VehicleForcePlan::CalcElasticDeformationJacobian`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Start-up states on rails and on a road, the iteration of Section 6.3 | `SolveRunningStart`, in [`solve_running_start.cc`](../../../libs/equilibrium/src/solve_running_start.cc) |
| Calibration of the nominal rail offsets and effective rolling radii | `CalibrateNominalRailOffsets`, in [`assemble_mechanical_system.h`](../../../libs/configuration/include/orvd/configuration/assemble_mechanical_system.h); `WheelRailContactForcePlan::CalcEffectiveRollingRadii`, in [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) |
