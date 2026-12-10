# tyre_road_contact

本模块是单个轮胎与路面接触的计算核：由车轮的运动、路面法向与摩擦系数，以及轮胎的横向力状态，求出作用于轮心的力和力矩与横向力的变化率。
安装目标为 `ORVD::tyre_road_contact`，只依赖 Eigen。
模型与公式见[轮胎—路面接触：Pacejka 相似模型](../../docs/models_and_algorithms/tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)，下文的符号与该篇一致。

## 职责与所有权

核是两个无状态的函数。它不认识多体模型，不持有任何状态，也不保存上次的结果。

- 横向力状态由调用方持有：核读入当前值，返回它的导数。
- 路面由调用方给出：核接受任意单位法向与平面上一点，水平路面的选择在 [`forces`](../forces/README.md) 的轮胎—路面接触力计划里。
- 轮胎与车轮刚体的绑定、状态在系统中的位置、初值，分别属于 `forces`、[`system_assembly`](../system_assembly/README.md) 与 [`configuration`](../configuration/README.md)。

## 接口

| 入口 | 输入 | 输出 |
|---|---|---|
| `CalcFe253Contact` | `Fe253Parameters`、两个摩擦系数、`Fe253WheelMotion`、路面的上法向、当前横向力 | `Fe253ContactResult` |
| `CalcFe253Steady` | `Fe253Parameters`、两个摩擦系数、法向力、纵向速度、轮缘速度与纵向速度之差、横向速度 | `Fe253SteadyResult` |

`Fe253WheelMotion` 的四个量都在世界系表达：路面上一点到轮心的向量、轮心速度、车轮角速度，以及指向车轮右侧的体系 +Y 单位向量。

`Fe253ContactResult` 给出一次求值的全部结果：

- 作用于车轮的力，以及关于轮心的力矩，均在世界系表达；
- 轮心到接地点的向量；
- 横向力的变化率；
- 法向力、外倾角、轮心高度、压缩量及其变化率、有效滚动半径；
- 自转角速度、轮心的纵向与横向速度、行进角；
- 稳态结果 `Fe253SteadyResult`：稳态纵向力与横向力、拖距、纵向滑移、侧偏角正切。

力沿接触轴系的前、左、上为正，都是路面作用于车轮的力。

## 参数

`Fe253Parameters` 的十七个量都是必填的有限数。

| 字段 | 符号 | 单位 | 含义 |
|---|---|---|---|
| `free_radius_meters` | $r_0$ | m | 自由半径 |
| `effective_radius_coefficient` | $k_r$ | — | 有效滚动半径随压缩量减小的比例，$r_e=r_0-k_r\delta$ |
| `vertical_stiffness_newtons_per_meter` | $c_z$ | N/m | 竖向刚度 |
| `vertical_damping_newton_seconds_per_meter` | $d_z$ | N·s/m | 竖向阻尼 |
| `nominal_load_newtons` | $F_{z0}$ | N | 参考曲线所对应的法向载荷 |
| `nominal_friction` | $\mu_0$ | — | 参考曲线所对应的摩擦系数；名义摩擦力为 $F_0=\mu_0F_{z0}$ |
| `longitudinal_slip_stiffness_newtons` | $C_x$ | N | 名义载荷下纵向力在零滑移处的斜率 |
| `lateral_slip_stiffness_newtons` | $C_y$ | N | 名义载荷下横向力在零滑移处的斜率 |
| `lateral_stiffness_load_slope` | $C_y'$ | — | 横向滑移刚度对法向力的斜率；纵向刚度按同一比例变化 |
| `sliding_slip` | $\sigma_s$ | — | 参考曲线的滑动滑移 |
| `sliding_force_newtons` | $F_s$ | N | 滑动力参数，见下 |
| `asymptotic_force_newtons` | $F_\infty$ | N | 渐近力参数，见下 |
| `inflation_pressure_kilopascals` | $p$ | kPa | 胎压，用于估计接地半长 |
| `nominal_width_meters` | $w$ | m | 名义宽度，用于估计接地半长 |
| `relaxation_length_meters` | $\ell$ | m | 横向松弛长度 |
| `rolling_resistance_coefficient` | $f_r$ | — | 滚动阻力系数 |
| `lateral_stiffness_newtons_per_meter` | $c_y$ | N/m | 胎体横向刚度；取零表示不计接地点的胎体横移 |

三处需要按公式理解：

- **零滑移斜率有上限。** 两个滑移刚度都以 $3F_0/\sigma_s$ 为上限，填入的值超过上限时取上限。
- **滑动力与渐近力两个参数经摩擦因子起作用。** 一般情形下参考曲线在 $\sigma_s$ 处取 $F_s$，大滑移处趋于 $F_0F_\infty/F_s$，渐近力参数不是渐近力本身；其余情形见[理论篇](../../docs/models_and_algorithms/tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)第 6.1 节。
- **路面摩擦系数直接给出。** 调用时给的两个摩擦系数就是路面的纵向与横向摩擦系数，力的幅值以 $\mu F_z$ 为尺度；它们不是对 $\mu_0$ 的倍率。

摩擦因子没有极点的条件是 $F_s/F_0$ 介于 $F_\infty/F_s$ 与 $1$ 之间（含两端），或 $F_\infty=F_s$；两个滑移刚度、$\sigma_s$、$p$、$w$ 与 $\ell$ 须为正。核不检查这些条件。

## 参数文件与转换

参数文件是只含上表十七个键的 JSON，由 `configuration` 的 `LoadFe253ParametersFromJsonFile` 读取；车辆定义里的轮胎可以内联这组参数，也可以引用这样一个文件。库中的例子是 [`vtt_reference_tyre.json`](../../vehicle_library/vtt/tyre_properties/vtt_reference_tyre.json)。

[`tools/tyre_conversion`](../../tools/tyre_conversion/convert_tdx.cc) 的 `convert_tdx` 把 TYDEX 参数文件转成这种 JSON：

```text
convert_tdx <input.tdx> <relaxation_length_meters> <output.json>
```

它读取 `**MODELPARAMETERS` 段，每行取键、单位与末尾的数值。松弛长度不在参数文件里，由命令行给出。

| JSON 字段 | 参数文件的键 | 要求的单位 | 换算 |
|---|---|---|---|
| `free_radius_meters` | `ovalldia` | m | 直径取半 |
| `effective_radius_coefficient` | `fkrr` | - | |
| `vertical_stiffness_newtons_per_meter` | `cz` | N/m | |
| `vertical_damping_newton_seconds_per_meter` | `dz` | Ns/m | |
| `nominal_load_newtons` | `F_z0` | N | |
| `nominal_friction` | `mu_0` | - | |
| `longitudinal_slip_stiffness_newtons` | `C_sigx0` | N | |
| `lateral_slip_stiffness_newtons` | `C_sigy0` | N | |
| `lateral_stiffness_load_slope` | `dC_sigy0` | - | |
| `sliding_slip` | `sig_sly` | - | |
| `sliding_force_newtons` | `F_sly` | N | |
| `asymptotic_force_newtons` | `F_infy` | N | |
| `inflation_pressure_kilopascals` | `inflpres` | kPa | |
| `nominal_width_meters` | `nomwidth` | m | |
| `rolling_resistance_coefficient` | `crr` | - | |
| `lateral_stiffness_newtons_per_meter` | `cy` | N/m | |

缺键、重复的键、单位与上表不符或数值不是有限数时，转换失败并以状态 1 退出；参数个数不对时打印用法并以状态 2 退出。

## 失败行为

`CalcFe253Steady` 在下列情形抛 `std::invalid_argument`，`CalcFe253Contact` 原样传出：

- 法向力不为正。法向力是弹簧力与阻尼力之和，压缩量为负时也可以为正，核不另判几何接触；
- 纵向速度为零；
- 纵向滑移等于 −1，即车轮不转。

核不做截断或修补：法向力不会被置零，滑移也不会被限幅。

公共头位于 `include/orvd/tyre_road_contact/`，实现位于 `src/`。
