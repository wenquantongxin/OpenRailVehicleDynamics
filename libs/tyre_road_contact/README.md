# tyre_road_contact

本模块是单个轮胎与路面接触的计算核：由车轮的运动、路面法向与摩擦系数，以及轮胎的横向力状态，求出作用于轮心的力和力矩与横向力的变化率。
安装目标为 `ORVD::tyre_road_contact`，只依赖 Eigen。
模型与公式见[轮胎—路面接触：Pacejka 相似模型](../../docs/models_and_algorithms/tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)，下文的符号与该篇一致。

## 职责与所有权

两个求值函数只使用本次传入的参数和状态，不依赖多体模型。

- 横向力状态由调用方持有：核读入当前值，返回它的导数。
- 路面由调用方给出：核接受任意单位法向与平面上一点，水平路面的选择在 [`forces`](../forces/README.md) 的轮胎—路面接触力计划里。
- 轮胎与车轮刚体的绑定、状态在系统中的位置、初值，分别属于 `forces`、[`system_assembly`](../system_assembly/README.md) 与 [`configuration`](../configuration/README.md)。

## 接口

| 入口 | 输入 | 输出 |
|---|---|---|
| `RequireValidFe253Parameters` | `Fe253Parameters` | 参数不满足力律的适用条件时抛出 `std::invalid_argument` |
| `CalcFe253Contact` | `Fe253Parameters`、两个摩擦系数、`Fe253WheelMotion`、路面的上法向、当前横向力 | `Fe253ContactResult` |
| `CalcFe253Steady` | `Fe253Parameters`、两个摩擦系数、法向力、纵向速度、轮缘速度与纵向速度之差、横向速度 | `Fe253SteadyResult` |

`Fe253WheelMotion` 的四个量都在世界系表达：路面上一点到轮心的向量、轮心速度、车轮角速度，以及指向车轮右侧的体系 +Y 单位向量。

`Fe253ContactResult` 给出一次求值的全部结果：

- 作用于车轮的力，以及关于轮心的力矩，均在世界系表达；
- 从轮心指向合力等效作用点的向量；
- 横向力的变化率；
- 法向力、外倾角、轮心高度、压缩量及其变化率、有效滚动半径；
- 自转角速度、轮心的纵向与横向速度、行进角；
- 稳态结果 `Fe253SteadyResult`：稳态纵向力与横向力、拖距、纵向滑移、侧偏角正切。

力沿接触轴系的前、左、上为正，都是路面作用于车轮的力。

## 参数

`Fe253Parameters` 包含下列十七个参数。

| 字段 | 符号 | 单位 | 含义 |
|---|---|---|---|
| `free_radius_meters` | $`r_0`$ | m | 自由半径 |
| `effective_radius_coefficient` | $`k_r`$ | — | 有效滚动半径随压缩量减小的比例，$`r_e=r_0-k_r\delta`$ |
| `vertical_stiffness_newtons_per_meter` | $`c_z`$ | N/m | 竖向刚度 |
| `vertical_damping_newton_seconds_per_meter` | $`d_z`$ | N·s/m | 竖向阻尼 |
| `nominal_load_newtons` | $`F_{z0}`$ | N | 参考曲线所对应的法向载荷 |
| `nominal_friction` | $`\mu_0`$ | — | 参考曲线所对应的摩擦系数；名义摩擦力为 $`F_0=\mu_0F_{z0}`$ |
| `longitudinal_slip_stiffness_newtons` | $`C_x`$ | N | 名义载荷下的纵向滑移刚度参数 |
| `lateral_slip_stiffness_newtons` | $`C_y`$ | N | 名义载荷下的横向滑移刚度参数 |
| `lateral_stiffness_load_slope` | $`C_y'`$ | — | 横向滑移刚度对法向力的斜率；纵向刚度按同一比例变化 |
| `sliding_slip` | $`\sigma_s`$ | — | 参考曲线的滑动滑移 |
| `sliding_force_newtons` | $`F_s`$ | N | 滑动力参数，见下 |
| `asymptotic_force_newtons` | $`F_\infty`$ | N | 渐近力参数，见下 |
| `inflation_pressure_kilopascals` | $`p`$ | kPa | 胎压，用于估计接地半长 |
| `nominal_width_meters` | $`w`$ | m | 名义宽度，用于估计接地半长 |
| `relaxation_length_meters` | $`\ell`$ | m | 横向松弛长度 |
| `rolling_resistance_coefficient` | $`f_r`$ | — | 滚动阻力系数 |
| `lateral_stiffness_newtons_per_meter` | $`c_y`$ | N/m | 胎体横向刚度，取零时不计胎体横移 |

三处需要按公式理解：

- **滑移刚度。** 两个滑移刚度参数均以 $`3F_0/\sigma_s`$ 为上限。参考曲线的零点斜率还取决于摩擦因子在原点的值。
- **滑动力与渐近力两个参数经摩擦因子起作用。** 一般情形下参考曲线在 $`\sigma_s`$ 处取 $`F_s`$，大滑移处趋于 $`F_0F_\infty/F_s`$，渐近力参数不是渐近力本身；其余情形见[理论篇](../../docs/models_and_algorithms/tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)第 6.1 节。
- **路面摩擦系数直接给出。** 调用时给的两个摩擦系数就是路面的纵向与横向摩擦系数，力的幅值以 $`\mu F_z`$ 为尺度；它们不是对 $`\mu_0`$ 的倍率。

装配时，轮胎接触力计划对每条接触调用一次 `RequireValidFe253Parameters`。直接使用计算核时，在确定参数后调用一次即可。

- 名义摩擦力 $`F_0`$、横向滑移刚度参数 $`C_y`$、$`\sigma_s`$、$`F_s`$、$`p`$、$`w`$ 与 $`\ell`$ 须为有限正数。纵向滑移刚度 $`C_x`$ 不作分母，可以为零。
- 摩擦因子在所有非负滑移幅值上须无极点。令 $`f=F_s/F_0`$、$`R=F_\infty/F_s`$。当 $`f=1`$ 或 $`R=1`$ 时因子恒为 1。其余情形要求 $`P=(f-R)/(1-f)`$ 有限且非负，$`P=0`$ 时取常数 $`\lvert R\rvert`$。

## 参数文件

车辆定义可以内嵌这组参数，也可以引用独立的 JSON 文件。两种写法在加载时都要求键集与上表完全一致，且各值均为有限数。
独立文件由 `configuration` 的 `LoadFe253ParametersFromJsonFile` 读取，示例见 [`vtt_reference_tyre.json`](../../vehicle_library/vtt/tyre_properties/vtt_reference_tyre.json)。
由 TYDEX 参数文件转换成这种 JSON，见 [`tools/tyre_conversion`](../../tools/tyre_conversion/README.md)。

## 失败行为

`CalcFe253Steady` 在下列情形抛 `std::invalid_argument`，`CalcFe253Contact` 原样传出：

- 法向力不为正。法向力是弹簧力与阻尼力之和，压缩量为负时也可以为正，核不另判几何接触；
- 纵向速度为零；
- 纵向滑移等于 −1，此时轮缘速度 $`\Omega r_e`$ 为零。

核不做截断或修补：法向力不会被置零，滑移也不会被限幅。

公共头位于 `include/orvd/tyre_road_contact/`，实现位于 `src/`。
