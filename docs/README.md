# ORVD 文档索引

## 构建与使用

| 入口 | 内容 |
|---|---|
| [构建与安装](build_and_install/README.md) | 依赖与安装包用法，以及 [Linux](build_and_install/LINUX.md)、[Windows](build_and_install/WINDOWS.md)、[macOS](build_and_install/MACOS.md) 的构建命令 |
| [多体建模网页](../apps/vehicle_modeling_web/README.md) | 创建、检查和运行工程，查看结果曲线与三维回放 |
| [机构工程](../mechanism_library/README.md) | 可以直接运行的小机构，展示运动对初值的敏感、自由刚体的翻转与闭链约束的用法 |
| [场景查看器](../apps/scene_viewer_web/README.md) | 打开场景记录或观察实时状态流 |
| [VTT 闭环控制](../apps/vtt_control/README.md) | 运行避障任务，回放车辆运动并查看铰反力 |
| [车辆运行工具](../tools/dynamics_qualification/README.md) | 从源码树运行轨道车辆的被动与受控工况 |
| [非 Hertz 接触仿真](../apps/non_hertzian_contact_simulation/README.md) | 以可选的 [CONTACT-rs 求解器](../tools/contact_rs/README.md)运行轨道车辆工程 |

## 模型与接口

| 入口 | 内容 |
|---|---|
| [模型与算法（中文）](models_and_algorithms/README.md) · [English](models_and_algorithms/README.en.md) | 理论与推导，各篇共用[坐标与记号约定](models_and_algorithms/CONVENTIONS_AND_NOTATION.md) |
| [车辆与编组资产](../vehicle_library/README.md) | 随包模型、部件参数与源码树中的参考模型 |
| [工程文件](../libs/vehicle_project/README.md) · [工程编辑](../libs/vehicle_project_editing/README.md) | 打开与保存工程、编辑模型、检查与预览 |
| [配置与装配](../libs/configuration/README.md) · [系统装配](../libs/system_assembly/README.md) · [平衡与起动](../libs/equilibrium/README.md) | 从配置建立模型与初态，将多体模型和载荷组装为可推进的系统，求预载与起动状态 |
| [多体模型](../libs/multibody_model/README.md) · [多体约束](../libs/multibody_constraints/README.md) · [多体运行时](../libs/multibody_runtime/README.md) | 刚体与关节的运动学和动力学，闭合回路的约束，以及状态、参数与缓存的管理 |
| [线路几何](../libs/track_geometry/README.md) · [轨道不平顺](../libs/track_irregularity/README.md) | 线路坐标与站位投影、由谱生成空间不平顺 |
| [轮轨接触](../libs/wheel_rail_contact/README.md) · [轮胎与路面接触](../libs/tyre_road_contact/README.md) · [力元与载荷](../libs/forces/README.md) | 接触力计算、元件本构与载荷施加 |
| [控制器](../libs/control/README.md) · [执行器](../libs/actuation/README.md) | 从观测求指令，再由请求求出实际施加值 |
| [时间积分](../libs/integrators/README.md) · [仿真与结果](../libs/vehicle_simulation/README.md) | 状态推进与采样、结果写出与读取 |
| [场景观测](../libs/scene_observation/README.md) · [场景记录](../libs/scene_record/README.md) · [状态流](../libs/scene_stream/README.md) | 场景采样、记录文件与传输协议 |

## 工程与验证

- [测试目录](../tests/README.md)与[SIMPACK 模型对照](engineering/SIMPACK_MODEL_COMPARISON.md)分别给出测试入口和 GZ18 专项对照的条件与结果。
- [计算性能](performance/README.md)给出计时口径与平台实测结果。
- [架构决策](adr/README.md)、[第一方工程约束](engineering/FIRST_PARTY_ENGINEERING_RULES.md)和[按目标推进的开发方法](engineering/GOAL_DRIVEN_DEVELOPMENT.md)记录设计取舍与开发约定。
