# multibody_model

本模块是程序化建立多体模型并对它求值的接口：刚体树的描述、广义坐标、运动学、动力学与铰反力。
安装目标为 `ORVD::multibody_model`。公共头只出现本模块自己的类型，底层刚性树的类型、索引与内部关节不对外。
方程与算法见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)。

## 模型的元素

| 元素 | 入口 | 说明 |
|---|---|---|
| 刚体 | `AddRigidBody` | 名称与质量属性 |
| 世界系与体系 | `world_frame`、`body_frame` | 始终存在，不需要加入 |
| 固定坐标系 | `AddFixedFrame` | 固定在一个刚体或世界上，位姿在所属系中给出 |
| 输入转角坐标系 | `AddAngleDrivenFrame` | 姿态随一个具名转角参数变化，原点不动 |
| 回转副、移动副 | `AddRevoluteJoint`、`AddPrismaticJoint` | 单轴，带黏性阻尼系数 |
| Ball-RPY 球铰 | `AddBallRpyJoint` | 三个角坐标，三个角速度分量 |
| 焊接副 | `AddWeldJoint` | 没有坐标 |
| 自由体 | `DeclareFreeBody` | 声明刚体在世界中自由运动 |
| 重力 | `SetGravityVector` | 在世界系中表达的常向量 |

**世界上的坐标系。** `AddFixedFrame` 的所属者可以是 `WorldFrameOwner`。这样的坐标系有位姿，没有承载刚体：`CalcFrameOriginAsBodyFixedPoint` 对它返回空值，以它为端点的载荷不产生体扳手。

**输入转角坐标系。** 转角为 `u` 时，姿态是 `Rot(axis_in_parent, u) * R_PF(0)`，原点保持在声明的位置。转角是上下文参数，不是广义坐标；多个坐标系可以共用一个转角参数。
`angle_parameter_names` 按首次使用的顺序列出参数，`SetFrameAngles` 按同一顺序一次写入全部转角。

**关节与世界。** 关节连接两个坐标系，任一端都可以是世界上的坐标系，刚体因此可以经关节直接挂到世界。
父端决定关节坐标及其正号，不决定树从哪一侧展开；树可以沿任一方向穿过回转副、移动副和焊接副。Ball-RPY 球铰要求声明的父端位于靠近世界的一侧。

**自由体。** 自由是声明出来的关系，不由模型推断。自由体之下仍可以挂关节；已经经关节连到世界的刚体不能再声明为自由体。

`RigidBodyHandle`、`FrameHandle` 与 `JointHandle` 只用来把已加入的元素交回同一个模型。句柄在模型的生命周期内稳定，调用方不能构造，也不能跨模型使用。

## 描述期与最终化

模型有两段生命：描述期接受元素，`Finalize` 之后不再接受，并回答关于最终拓扑的问题。

加入时能判定的错误当场拒绝：重名、来自别的模型的句柄、连到自身的关节、两个刚体之间的第二个关系、会闭合成环的关系、不能用作方向的轴。
关节与自由关系因此从不成环，最终化之后，全部刚体构成以世界为根的树。机构中的回路由[约束](../multibody_constraints/README.md)闭合：建模时在回路上选一处不设关节，改为声明约束。
只有一件事要等整个模型给全才能判定：每个刚体必须能到达世界。`Finalize` 先检查这一点，不可达的刚体一次全部点名；这一步失败后模型仍是原来描述的样子，补上缺少的关系可以再次最终化。
此后的提交阶段一旦失败，模型进入终止态，所有建模写入、拓扑查询与求值都被拒绝。

模型不替调用方修补任何东西。没有接上的刚体保持未接上，不会被补上一个自由关系。

最终化成功后，结构与重力向量冻结。计数、枚举、按名称查询、由句柄取名、是否自由、坐标区间与创建上下文都要求模型已最终化；`world_frame`、`body_frame`、`is_finalized` 与 `gravity_vector` 不要求。

查询范围按语义划分：刚体不含世界；坐标系含世界系、每个刚体的体系和加入的坐标系；关节只含调用方加入的关节，实现自由关系的内部关节不在其中。

## 广义坐标

每个广义坐标恰好属于一个加入的关节或一个声明的自由体，两者合起来恰好覆盖 `q` 与 `v`。

- 自由体有七个位置、六个速度。位置的前四项是四元数，按 w、x、y、z 排列，后三项是体原点在世界系中的位置；速度的前三项是角速度，后三项是体原点的平移速度，均在世界系表达。
- 回转副与移动副各有一个位置、一个速度。
- Ball-RPY 球铰的位置是 `[roll, pitch, yaw]`，`R_FM = Rz(yaw) * Ry(pitch) * Rx(roll)`；速度是子系相对父系的物理角速度，在父系表达，不是三个角的导数。
- 焊接副的区间为空。

`GeneralizedPositionRange` 与 `GeneralizedVelocityRange` 是两个互不可转换的类型，调用方不能构造。
`coordinate_blocks` 给出全部坐标块及其种类：自由体在前，每个先四元数后平移；关节在后；两者各按登记顺序，焊接副没有块。块在 `q`、`v` 中的位置以它自带的区间为准。`GetJointType` 返回关节声明时的类型。

**运动树。** 彼此经关节相连、途中不经过世界的全部刚体构成一棵运动树。它的速度分量在 `v` 中连续排列。质量矩阵不耦合不同的树：在给定的状态下，作用于一棵树的载荷不改变另一棵树的加速度，除非两者由约束相连。
`GetTreeVelocityRange` 给出一个刚体或关节所属运动树的速度区间；树没有任何自由度时，区间为空。

没有连续状态的模型是合法的：空模型，或全部刚体都焊接到世界的模型，可以最终化、创建上下文并求值，`q`、`v` 与各广义力向量的长度为零。

## 上下文与状态

`MultibodyEvaluationContext` 只能由已最终化的模型经 `CreateDefaultContext` 签发，不可复制，不可移动，模型必须比它存活得久。同一模型的两个上下文彼此独立。

上下文公开 `q` 与 `v` 的只读视图。写入经模型完成：`SetGeneralizedPositions`、`SetGeneralizedVelocities`，以及先检查两者再一并写入的 `SetGeneralizedState`。
四元数按写入的值原样存放，不归一化；不能化成旋转的四元数被拒绝。

上下文参数有关节阻尼系数与输入转角：`SetRevoluteJointDampingCoefficient`、`SetPrismaticJointDampingCoefficient`、`SetFrameAngles`。坐标系位姿取自上下文，位姿、速度、加速度与 Jacobian 读的是同一份值。
每个求值入口都先核对上下文确由本模型签发。

## 运动学

- **位姿。** `CalcPoseInWorld` 给出刚体或坐标系在世界系中的 `RigidPose`。
- **作用点。** `CalcFrameOriginAsBodyFixedPoint` 把坐标系原点解析为承载刚体与体固点；焊接后的子体仍是它自己坐标系的承载体。
- **空间速度。** 三个查询分别给出体系相对世界、任意坐标系相对世界，以及运动坐标系相对参考坐标系并在第三个坐标系表达的 `FrameSpatialVelocity`。平移分量取在运动坐标系的原点。
- **速率映射。** `MapGeneralizedVelocitiesToPositionDerivatives` 与 `MapGeneralizedPositionDerivativesToVelocities` 接收显式向量。前者按存储值使用四元数；后者丢弃沿四元数径向的分量，是左伪逆。`MapGeneralizedVelocityDerivativesToPositionSecondDerivatives` 给出 `qddot = N(q) vdot + Ndot(q,v) v`。
- **加速度。** 给定显式 `vdot` 的各刚体体系空间加速度。
- **Jacobian。** 刚体固定点的空间速度 Jacobian，相对世界并在世界系表达。一个入口给出全部列，点以体系中的位置给出；`CalcRigidBodyPointSpatialVelocityJacobianInTree` 只给出刚体所在[运动树](#广义坐标)的各列，其余各列恒为零，点改以当前在世界系中的位置给出，前三行是角速度，后三行是点的平移速度。

Ball-RPY 球铰由物理角速度一侧求角坐标的导数时要除以 `cos(pitch)`，在 `abs(cos(pitch)) < 1e-3` 时拒绝，不改用别的坐标；由角坐标导数求物理角速度处处有定义。

## 动力学

`CalcGeneralizedMassMatrix` 给出 `M(q)`。`CalcRequiredGeneralizedForces`、`CalcVelocityBiasGeneralizedForces`、`CalcGravityAppliedGeneralizedForces` 与 `CalcJointDampingAppliedGeneralizedForces` 分别给出四个广义力，符号约定为
`required = M * vdot + bias - gravity - damping`。

调用时的载荷有三种记录：

- `AppliedBodyWrench`：作用于刚体固定点，力矩关于该点，在指定坐标系表达；
- `AppliedRevoluteJointTorque`：回转副力矩；
- `AppliedPrismaticJointForce`：移动副力。

`CalcGeneralizedVelocityDerivatives` 在模型重力、关节阻尼与上述载荷之下求 `vdot`，`CalcStateTimeDerivatives` 给出 `[N(q) v; vdot]`。两者都不把结果存进上下文。

`CalcJointReactions` 先在上述三种载荷、重力与关节阻尼之下求实际加速度，再求每个已声明关节在同一组载荷下的反力，含焊接副，按关节登记顺序返回。反力是关节传递的全部扳手，包括沿关节自由方向的分量。
每个 `JointReaction` 是声明的父端作用于子端的扳手：力与力矩在世界系表达，力矩关于子端关节坐标系的原点。定义与求法见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 5.4 节。

前向动力学与铰反力使用 `CreateForwardDynamicsWorkspace` 给出的工作区。工作区与模型绑定，不可复制，不可移动，不保存上下文、输入或上次的结果。

## 输出与失败行为

输出写入调用方已定好尺寸的存储；入口不调整尺寸，以指针传入的输出不得为空指针。检查先于写出，被拒绝的调用不改动上下文。

- `std::invalid_argument`：重名或空名，无效或来自别的模型的句柄，别的模型签发的上下文，尺寸不符，非有限值，不合法的质量属性、位姿、轴或四元数，违反拓扑规则的关系。
- `std::logic_error`：对未最终化的模型求值，对已最终化或最终化失败的模型继续建模。
- `std::runtime_error`：Ball-RPY 球铰的速率映射奇异，或结果非有限。

公共头位于 `include/orvd/multibody_model/`，实现位于 `src/`。
