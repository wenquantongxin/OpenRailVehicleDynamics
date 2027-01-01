# 人形机器人 SIMPACK 参考模型

在 SIMPACK 2021x Pre 中打开 `main_model/` 下的模型，用普通时间积分运行。`Humanoid_Stand.spck`、`Humanoid_Push.spck`、`Humanoid_Squat.spck` 分别对应站立、受推和下蹲，各 6 s。`Humanoid_Walk.spck` 对应步行，16 s。共同输出间隔为 5 ms。四份模型各自独立，不需 STL 或外部控制器。

对应的 ORVD 工程位于 `mechanism_library/humanoid/`，共用 `Humanoid.json` 和 `visualization/visual_definition.json`。原对标时程来自带网格的 SIMPACK 模型。这里收录的基本图元版与它的动力学输入相同。库内的 ORVD 和 SIMPACK 模型都用长方体、圆柱和球表示机身，颜色略有不同。图元只供观察，质量和惯量由刚体参数给出，足底接触按每脚四个点计算。对照世界系分量时，两边 x 轴同向，y、z 轴反向。
