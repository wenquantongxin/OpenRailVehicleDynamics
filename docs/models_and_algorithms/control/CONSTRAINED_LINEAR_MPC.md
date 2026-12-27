[English](CONSTRAINED_LINEAR_MPC.en.md)

# 带输入约束的线性模型预测控制

模型预测控制（MPC）根据当前状态，选择未来若干步的输入，使预测输出接近参考值。每次只取序列的第一步作为本次指令。下次采样时，用新的状态重新预测，因此实际运动偏离上一次预测时，后续指令也能随之调整。

## 怎样从输入预测输出

设一次预测包含 $`N`$ 步。在线性离散模型 $`x_{k+1}=Ax_k+Bu_k`$、$`y_k=Cx_k`$ 中，$`x_0`$ 是当前状态，$`u_k`$ 是待选输入，$`y_k`$ 是关心的输出。矩阵在本次预测内固定。展开递推，得到

```math
y_k=CA^k x_0+\sum_{j=0}^{k-1}CA^{k-1-j}B\,u_j,\qquad k=1,\ldots,N.
```

第一项给出未来输入全为零时的输出。第二项说明每个输入能改变哪些后续输出。将各步叠放起来，可写成 $`Y=Y_0+GU`$，其中 $`Y_0`$ 由当前状态决定，$`G`$ 由预测模型决定。

## 怎样选择指令

记 $`r_k`$ 为输出参考值。希望某个量尽量小时，也可把它作为输出，并将相应参考值设为零。取半正定权重 $`Q,R`$，用 $`\lVert e\rVert_Q^2=e^\mathsf{T}Qe`$ 表示加权平方误差。优化问题为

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

约束逐分量施加。幅值界限定能给多大指令，增量界限定相邻两步能相差多少。首步的增量相对给定的输入基准 $`u_{-1}`$ 计算。代入 $`Y=Y_0+GU`$ 后，只需对输入序列求解带线性约束的加权最小二乘问题。参见 [Borrelli、Bemporad 与 Morari《线性与混合系统的预测控制》](https://doi.org/10.1017/9781139061759)。

实现中，[预测矩阵](../../../libs/control/src/vtt_ea_prediction.cc)把各步的加权输出误差和输入组成最小二乘的行。[求解器](../../../libs/control/src/vtt_ea_solver.cc)利用增量约束只连接同一输入的相邻两步这一结构：若某个增量已达界，在保持该约束的求解步中，相邻两个输入只能作相同的调整。
