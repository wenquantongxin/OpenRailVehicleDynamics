# 机构工程

本目录收有七个小机构。每个子目录是一份完整的[工程文件](../libs/vehicle_project/README.md) `<名称>.vehicle_project.json`，写有机械模型、初态、显示外形与运行设置，不带线路与接触，打开即可运行。它们各说明一种力学现象或一种约束的用法，也可以作为搭建新机构的起点。

## 机构

| 机构 | 模型 | 看什么 |
|---|---|---|
| [双摆](double_pendulum/double_pendulum.vehicle_project.json) | 两台相同的双摆，每台有两根杆、两个回转副，起始角只差 0.001 rad | 两台起初同步，约 4 s 后分开：运动对初值十分敏感 |
| [抛起的蝶形螺母](thrown_wing_nut/thrown_wing_nut.vehicle_project.json) | 一个自由体，绕杆身自转着抛出，另带很小的横向角速度 | 绕中间惯量主轴的自转不稳定，螺母在空中自己翻转 |
| [弹簧四连杆](spring_four_bar/spring_four_bar.vehicle_project.json) | 三根杆与机架由三个回转副连成开链，末端由一个坐标系对约束作销，把链闭合；另有一个带阻尼的弹簧 | 摆动怎样衰减，销上的力怎样随之变化 |
| [受电弓](pantograph/pantograph.vehicle_project.json) | 五个刚体、五个回转副，两个坐标系对约束闭合两个回路，剩下一个自由度；弹簧托起下臂 | 弓头最高升起约 1.8 m，路径近乎竖直，姿态近乎水平 |
| [正交双滑块](orthogonal_sliders/orthogonal_sliders.vehicle_project.json) | 两个滑块各沿一条导轨移动，两轨互相垂直；定距约束相当于连接两者的无质量杆 | 杆何时受拉，何时受压 |
| [齿轮摆](geared_pendulum/geared_pendulum.vehicle_project.json) | 摆与轮各有一个回转副，坐标耦合使轮反向转过摆角的三倍 | 齿轮传给两根轴的力矩 |
| [矩形 Bricard 六杆环](rectangular_bricard/rectangular_bricard.vehicle_project.json) | 六根杆首尾相连，其中一根固定；五处连接是回转副，一处是坐标系对约束。各处的限制有重复，约束因此声明容许冗余 | 杆件在空间中折叠与展开，以及哪些反力分量不唯一 |

三种约束各能表示哪些连接，见[多体约束](../libs/multibody_constraints/README.md#三种约束)；它们怎样进入运动方程，见[闭链约束](../docs/models_and_algorithms/multibody_dynamics/CLOSED_CHAIN_CONSTRAINTS.md)。

## 打开与运行

在[建模网页](../apps/vehicle_modeling_web/README.md#起点)的新建页上，这些机构列在“机构”一类。从机构新建得到的是一份副本，修改它不影响本目录的文件。

也可以用安装包里的命令直接运行。例如在仓库根目录下运行受电弓，把结果写入用户主目录下的一个新目录：

```bash
orvd_simulate_project \
  "$PWD/mechanism_library/pantograph/pantograph.vehicle_project.json" \
  --data-root "$PWD" --output "$HOME/pantograph-result"
```

使用安装包中的机构工程时，把两处 `$PWD` 换成安装前缀下的 `share/OpenRailVehicleDynamics`。结果目录须尚不存在，它的上级目录须已存在。积分失败时，程序会尝试在结果目录旁写入失败记录，例如 `pantograph-result.failure_result.json`；有这份记录时，再次运行须换一个名称，或先移走它。工程检查不通过时不留记录。

结果中 `observations.tsv` 是各刚体的运动。除蝶形螺母外，各机构还有 `joint_reactions.tsv`，是关节、坐标系对约束与定距约束的反力。齿轮摆的耦合力矩在 `coupling_torques.tsv`，六杆环的各反力分量是否唯一在 `joint_reaction_uniqueness.tsv`。各表的列与约定见[结果目录](../libs/vehicle_simulation/README.md#结果目录)。

## 核对

[机构库测试](../tests/vehicle_simulation/verify_mechanism_library.py)逐个新建并运行这些工程。核对所用的运动方程在测试中另行列出，参数取自工程文件：双摆与蝶形螺母核对运动，弹簧四连杆、受电弓、正交双滑块与齿轮摆还核对选定的力或力矩。六杆环把 1 s 时一根杆的位置同一次独立积分的结果比较，并逐个样本检查回路是否闭合、核对若干反力分量是否唯一。

增加机构时，须在[起点目录](../apps/vehicle_modeling_web/project_starting_point_catalogue.json)中登记，并在测试中加上它的核对，三处用同一个名称。
