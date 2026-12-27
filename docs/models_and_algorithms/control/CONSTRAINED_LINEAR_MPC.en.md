[中文](CONSTRAINED_LINEAR_MPC.md)

# Linear model predictive control with input constraints

Model predictive control (MPC) uses the current state to choose a sequence of inputs that brings future outputs close to their references. Only the first input becomes the current command. At the next sample the controller predicts again from the new state, so subsequent commands can respond to deviations from the previous prediction.

## Predicting outputs from inputs

Consider a horizon of $`N`$ steps and a discrete linear model $`x_{k+1}=Ax_k+Bu_k`$, $`y_k=Cx_k`$. Here $`x_0`$ is the current state, $`u_k`$ is an input to be chosen and $`y_k`$ contains the outputs of interest. The matrices are held fixed over this horizon. Expanding the recurrence gives

```math
y_k=CA^k x_0+\sum_{j=0}^{k-1}CA^{k-1-j}B\,u_j,\qquad k=1,\ldots,N.
```

The first term gives the output if all future inputs are zero. The second shows which later outputs each input can change. Stacking the steps gives $`Y=Y_0+GU`$, where the current state determines $`Y_0`$ and the prediction model determines $`G`$.

## Choosing a command

Let $`r_k`$ be the output reference. A quantity that should stay small can also be included as an output with a zero reference. Choose positive semidefinite weights $`Q,R`$ and write $`\lVert e\rVert_Q^2=e^\mathsf{T}Qe`$ for a weighted squared error. The optimization problem is

```math
\begin{aligned}
\min_{u_0,\ldots,u_{N-1}}\quad &
\sum_{k=1}^{N}\lVert y_k-r_k\rVert_Q^2+
\sum_{k=0}^{N-1}\lVert u_k\rVert_R^2
\\ \text{subject to}\quad &
u_{\min}\le u_k\le u_{\max},\qquad
\Delta u_{\min}\le u_k-u_{k-1}\le\Delta u_{\max},
\quad k=0,\ldots,N-1.
\end{aligned}
```

The bounds apply component by component. Amplitude bounds limit the command itself. Increment bounds limit the change from the preceding command, with a given $`u_{-1}`$ as the baseline for the first step. Substituting $`Y=Y_0+GU`$ leaves a weighted least-squares problem in the input sequence with linear constraints. See [Borrelli, Bemporad and Morari, *Predictive Control for Linear and Hybrid Systems*](https://doi.org/10.1017/9781139061759).

In the implementation, the [prediction matrix](../../../libs/control/src/vtt_ea_prediction.cc) stacks weighted output-error and input rows. The [solver](../../../libs/control/src/vtt_ea_solver.cc) uses the fact that an increment bound couples only consecutive moves of the same input. While such a bound stays active, those two moves can only be adjusted by the same amount.
