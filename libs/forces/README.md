# forces

本模块提供四种载荷计划：车辆力元、轮轨接触、主动转矩力偶与轮胎—路面接触。
每个计划在构造时绑定到一个[已最终化](../multibody_model/README.md#描述期与最终化)的多体模型，在给定的状态下计算作用于各刚体的扳手，以及有关内变量的导数。
安装目标为 `ORVD::forces`。

扳手（wrench）指作用于一个刚体的合力，连同关于某一取矩点的合力矩。
本模块的一条扳手由受力刚体、固定在该刚体上的作用点、表达坐标系、关于作用点的力矩和力组成，下文称为体扳手。
重力与关节阻尼不在本模块之内，由多体模型计算。

## 车辆力元

力元作用于两个坐标系之间，按二者的相对运动产生载荷。这两个坐标系称为参考端坐标系与对端坐标系，各自固定在刚体或世界上，原点为两端的安装点。两端所受的力与力偶大小相等、方向相反。两端须是不同的坐标系，它们可以同在一个刚体上。模型中的一个具体力元称为元件。

侧滚弹簧—阻尼力偶只施加力偶。其余力元都施加力，力的作用方向有两种：

- **沿参考端坐标系的轴。** 各分力的作用轴随参考端坐标系转动，合力一般不在两安装点的连线上。参考端因此另受一个附加力矩，使两端的合力矩为零，对端没有这一力矩。交换两端一般得到不同的力元。
- **沿两安装点的连线。** 两端的力共线，没有附加力矩。交换两端不改变作用于各刚体的力。

| 力元 | 载荷 | 内变量 |
|---|---|---|
| [三向平动弹簧—阻尼](../../docs/models_and_algorithms/force_elements/TRANSLATIONAL_SPRING_DAMPER.md) | 沿参考端坐标系三个轴的力，每个轴上由相对位移、相对速度与名义力线性确定 | 无 |
| [侧滚弹簧—阻尼力偶](../../docs/models_and_algorithms/force_elements/ROLL_SPRING_DAMPER_COUPLE.md) | 绕参考端坐标系 x 轴的力偶，由两端的相对侧滚与相对角速度确定 | 无 |
| [串联弹簧—黏性阻尼](../../docs/models_and_algorithms/force_elements/SERIES_SPRING_VISCOUS_DAMPER.md) | 沿参考端坐标系一根轴的力，由串联的弹簧与阻尼器共同传递 | 所传递的力 |
| [点对点串联弹簧—双斜率阻尼](../../docs/models_and_algorithms/force_elements/POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.md) | 沿两安装点连线的力，由串联的弹簧与双斜率阻尼器共同传递 | 所传递的力 |
| 点对点线性弹簧—阻尼 | 沿两安装点连线的力，由伸缩量与伸缩速度线性确定 | 无 |
| [点对点迟滞弹簧](../../docs/models_and_algorithms/force_elements/POINT_TO_POINT_HYSTERETIC_SPRING.md) | 沿两安装点连线的力，由伸缩量、伸缩速度与名义力确定，加载与卸载时的力可以不同 | 无 |
| [奇对称饱和分段线性阻尼](../../docs/models_and_algorithms/force_elements/SATURATED_PIECEWISE_LINEAR_DAMPER.md) | 沿参考端坐标系一根轴的力，是相对速度的分段线性奇函数，超出给定的速度范围后保持常值 | 无 |
| [参考坐标系线性衬套](../../docs/models_and_algorithms/force_elements/REFERENCE_FRAME_LINEAR_BUSHING.md) | 沿参考端坐标系三个轴的弹性力与阻尼力，以及绕这三个轴的阻尼力偶 | 无 |

两端的相对运动、扳手与功率关系见[力元连接运动学与空间扳手](../../docs/models_and_algorithms/force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)，各种力元的本构律与性质见表中所列各篇。点对点线性弹簧—阻尼没有单独成篇，它的轴力 $`F=k(l-l_0)+c\,\dot l`$ 以受拉为正，其中 $`l`$ 为两安装点的距离，$`l_0`$ 为名义长度，$`k`$、$`c`$ 为刚度与阻尼系数。

### 参数与排列次序

每种力元的本构参数存放在一个结构体中，例如 `TranslationalSpringDamperParameters`，下文称为参数类型。其中的常量 `kFamily` 给出这种力元的种类标识、诊断信息所用的英文名称、每个元件的名义力分量数与内变量数。模型文件与[建模服务](../../apps/vehicle_modeling_web/README.md)的命令都以种类标识指明力元的种类。

名义力是弹簧在变形为零时的力。三向平动弹簧—阻尼的名义力有三个分量，是两安装点重合时弹簧的力；点对点迟滞弹簧的名义力有一个分量，是两安装点的距离等于名义长度时弹簧的力。其余力元没有名义力。名义力不属于力元的参数，而与[初始状态](../configuration/README.md#初始状态)一同对每个元件分别给出，在运动中保持不变。

[机械定义](../configuration/README.md#力元的声明)与力元计划 `VehicleForcePlan` 使用相同的参数类型，区别在于两端的表示。机械定义给出两端坐标系的名称；装配时名称解析为 `FrameHandle`，与元件名和参数一起存入 `BoundForceElement`。串联弹簧—黏性阻尼与奇对称饱和分段线性阻尼只沿参考端坐标系的一根轴作用，还须记录作用轴，存入 `BoundSingleAxisForceElement`。参数的取值条件由计划在构造时检查。

`ForceElementFamilies` 为每种力元保存一个数组，机械定义与力元计划各以自己的元件类型使用它，力元计划所用的即 `VehicleForceElementCollection`。`VisitForceElementFamilies` 按上表的次序依次访问这些数组。名义力与内变量存放在[运行上下文](../system_assembly/README.md)中，其分量按同样的次序排列，同种力元之间保持输入的次序。模型由子系统实例组成时，每种力元先依次取各实例自身声明的元件，再取装配输入的 [`connections`](../configuration/README.md#机械装配) 中的元件，后者至少有一端引用内层实例的坐标系。

### 载荷的计算

`VehicleForcePlan::CalcAppliedForces` 逐个元件计算载荷：

1. 由两端的位姿与速度求出相对运动。
2. 由该种力元的 `CalcForce` 按本构律求出参考端所受的力与力偶；串联力元同时给出内力的导数。
3. 把沿参考端坐标系各轴给出的力变换到惯性系，并求参考端的附加力矩。
4. 为每个位于刚体上的一端给出一条体扳手。参考端的体扳手含力、力偶与附加力矩，对端的体扳手含大小相等、方向相反的力与力偶。位于世界上的一端由世界承受载荷，不产生体扳手。

仿真可以从车辆以给定速度行进的状态开始，这一状态称为[起动状态](../equilibrium/README.md#起动状态)。求解起动状态时，各部分的速度应尽可能不使弹簧继续变形，串联力元的内力应取它在这一运动中的稳态值。计划为此另提供两个量。

`CalcElasticDeformationJacobian` 给出当前位形下从广义速度到下列弹簧变形率的线性映射，其中每个为正的刚度对应一行。各行按下列次序排列，与上表的次序不同：

1. 三向平动弹簧—阻尼，然后是参考坐标系线性衬套。变形是相对位移沿参考端坐标系各轴的分量，变形率以 m/s 计。
2. 点对点线性弹簧—阻尼，然后是点对点迟滞弹簧。变形是两安装点的距离与名义长度之差，变形率以 m/s 计。两点重合时连线方向没有定义，抛 `std::runtime_error`。
3. 侧滚弹簧—阻尼力偶。变形是对端 y 轴在参考端 z 轴上的投影，变形率以 s⁻¹ 计。它一般不等于阻尼所用的相对角速度分量，只有两端 y 轴同向时两者才恒相等。

`CalcSteadySeriesForces` 给出串联力元的内力在给定运动下的稳态值。这些内力是内变量，不由两端的位置决定，因此不在上述映射之中。

### 增加一种力元

下表列出增加一种力元时需要编写的内容。若新的力元只用沿参考端坐标系各轴的力、力偶或沿两安装点连线的力，参数是标量、三维向量或分段线性曲线，又不带名义力与内变量，则只须补上表中各项。文件读写、声明检查、装配、载荷计算与建模界面的图形显示由公共的代码完成，不必改动，已有的模型文件也不受影响。

| 模块 | 文件 | 内容 |
|---|---|---|
| `forces` | [vehicle_force_elements.h](include/orvd/forces/vehicle_force_elements.h) | 参数类型及其 `kFamily`；在 `ForceElementFamilies` 中增加这种力元的数组，在 `VisitForceElementFamilies` 中增加对该数组的访问 |
| `forces` | [vehicle_force_plan.cc](src/vehicle_force_plan.cc) | 参数的取值条件 `RequireValidParameters` 与本构律 `CalcForce`。弹性力或力矩由两端的相对位置或姿态直接决定时，在 `CalcElasticDeformationJacobian` 中加入相应的变形率 |
| `configuration` | [vehicle_definition_json_reading_and_writing.cc](../configuration/src/vehicle_definition_json_reading_and_writing.cc) | `VisitParameterFields` 中各参数在文件里的键 |
| `vehicle_project` | [vehicle_project.h](../vehicle_project/include/orvd/vehicle_project/vehicle_project.h)、[vehicle_project_element_kind_records.h](../vehicle_project/include/orvd/vehicle_project/vehicle_project_element_kind_records.h) | [车辆工程](../vehicle_project/README.md)中对象的种类 `ElementKind`，以及它与上述数组的对应关系：`kElementKinds`、`ElementKindRecords` 与 `VisitElementKind` |
| `vehicle_project_editing` | [vehicle_project_element_property_tables.h](../vehicle_project_editing/src/vehicle_project_element_property_tables.h)、[vehicle_project_model_tree_by_domains.cc](../vehicle_project_editing/src/vehicle_project_model_tree_by_domains.cc) | 界面上各参数的中英文名称 `PropertiesOfRecord` 与该种力元的中英文名称 `ElementKindTitle` |

带名义力或内变量的力元还需要相应的[初始量记录](../configuration/README.md#初始状态)，在[力元计划](include/orvd/forces/vehicle_force_plan.h)中计入其分量，并在[系统实例](../system_assembly/include/orvd/system_assembly/system_instance.h)中提供按名称查找分量的方法。若新力元与两种串联力元一样，以一个标量内力为内变量，另须在 `vehicle_force_plan.cc` 中以 `SteadyForce` 给出稳态内力，并在 [`DescribeIntegrationStates`](../configuration/src/assemble_vehicle_multibody_model.cc) 中计入这一分量；BDF 与 Radau5 据此要求给出串联内力的绝对容差，Newmark 要求给出相应的尺度。其他种类的内变量须另行确定其状态表示与积分设置。

## 轮轨接触

`WheelRailContactForcePlan` 把多体状态变成每个轮轨接口的接触输入，把接触结果写成作用于车轮刚体的一条体扳手，见[轮轨接触力计划的运动学装配](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.md)。
接触力学由计划持有的接触求解器给出：计划对任何实现 `WheelRailContactSolver` 的求解器相同，缺省是 [`wheel_rail_contact`](../wheel_rail_contact/README.md) 的 `EecFastsimSolver`。

每个接口另有一个名义钢轨偏移，随投影站位提示一并由调用方给入。`CalcNominalRailOffsets` 在给定状态下求出使每个接口承受目标竖向支承力的偏移，偏移限制在 ±2 mm 之内；`CalcEffectiveRollingRadii` 给出每个接口的有效滚动半径。

求值的暂存放在 `WheelRailContactForceWorkspace` 里，每个运行上下文一份。工作区有两种：`CreateWorkspace` 给出的用于一般求值；`CreateFiniteDifferenceWorkspace` 给出的用于有限差分，其中的接触按求解器的差分方法求解。求解器没有另一种差分方法时，两种工作区没有区别；`uses_distinct_finite_difference_method` 给出求解器的声明。
工作区建立时按求解器对这种工作区的声明定下分法：全部接口交给一次求解调用，或者每个接口一次调用。每次调用有自己的求解器工作区，各次调用可以并行，至多使用 8 个线程。

每个接口保存上一次求解的输入与载荷。接触输入共 36 个数：4 个位姿标量、钢轨型面系的 12 个数与轮型面刚体运动的 20 个数；只求载荷时，它们逐位相同就沿用已有载荷，不再提交求解器。一次调用只提交输入有变化的接口，以及已保存的解缺少所要求观测量的接口；没有这样的接口时不调用求解器。

`CalcAppliedForcesAndObservations` 另给出逐接口与逐接触斑的观测量：接触点、力、法向力、纵横向力与无量纲蠕滑率，均来自产生该斑力的同次求值；向求解器提出要求时，还有每个斑关于接触点的力矩与求解器自有的逐斑量。求解器的观测量随这次求解一并保存；保存的解缺少所要求的内容时，该接口重新求解。
逐斑磨耗数可按 `|Tx * gamma_x| + |Ty * gamma_y|` 计算后求和。

## 主动转矩力偶

`ActiveTorqueCouplePlan` 的每个通道由三个不同的刚体定义：定轴体、受驱体与反作用体。
通道的保持转矩为 `tau` 时，计划沿定轴体的体系 +Y 轴，向受驱体施加 `+tau`、向反作用体施加 `-tau` 的纯力偶；定轴体不受这对力偶作用。
计划不做限幅，也不更新控制量：转矩是运行上下文里已经调理好的保持输入。每个通道写出两条体扳手。
计划至少含一个通道，一个刚体只能作为一个通道的受驱体。

## 轮胎—路面接触

`TyreRoadContactForcePlan` 把每个轮胎绑定到一个车轮刚体，体原点即轮心。路面是世界系中过原点的水平面，每个轮胎带自己的纵向与横向摩擦系数。
求值时计划取车轮的位姿与空间速度，调用 [`tyre_road_contact`](../tyre_road_contact/README.md) 的计算核，为每个轮胎写出一条作用于轮心的体扳手和一个横向力导数；横向力状态由运行上下文持有。
`CalcObservations` 给出每个轮胎的法向力、纵向力、纵向滑移、侧偏角正切、行进角与自转角速度。
模型见[轮胎—路面接触：Pacejka 相似模型](../../docs/models_and_algorithms/tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)。

## 失败行为

- **模型绑定。** 构造时若发现模型尚未最终化，抛 `std::logic_error`。轮胎计划在按名查找车轮刚体时才做这项检查。
- **车辆力元。** 构造时若元件名为空或重复、两端指向同一坐标系、端点无效或本构参数越界，抛出带元件名的 `ForceElementValidationError`，它派生自 `std::invalid_argument`。
- **其余计划的构造。** 轮轨计划检查载体、接口及其关联。转矩计划检查通道名和三个刚体的绑定关系。轮胎计划要求胎名非空且唯一、车轮刚体存在、纵横向摩擦系数均为正，并检查[轮胎参数的适用条件](../tyre_road_contact/README.md#参数)。检查失败时抛 `std::invalid_argument`。
- **求值时的输入。** 四个计划都先核对输入与输出的长度，不符即抛 `std::invalid_argument`，此时没有写出。主动转矩力偶另拒绝非有限的转矩，轮轨接触另拒绝非有限的站位提示，并核对名义钢轨偏移的个数。力元与轮胎的状态输入不查有限性。
- **求值失败时的输出。** 主动转矩力偶与轮轨接触不改写输出。力元与轮胎逐项求值、逐项写出，失败之前的各项已经写出。
- **求值中的几何与数值。** 点对点元件的两安装点重合，轮轨接触的站位速率或截面站位分母不可用、钢轨截面的站位在限定的修正次数内定不下来、运动学量非有限，抛 `std::runtime_error`。
- **名义钢轨偏移的标定。** 目标支承力不在偏移 ±2 mm 两端的支承力之间，或最接近目标的支承力仍偏离目标超过其 1e-5，抛 `std::runtime_error`，消息指明接口。
- **轮胎求值。** 计算核抛出 `std::invalid_argument` 时，计划在原诊断中补上轮胎名称。

公共头位于 `include/orvd/forces/`，实现位于 `src/`。
