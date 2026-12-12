[English](README.en.md)

# 理论模型与计算算法

给定当前状态和输入，力元与接触模型算出载荷，多体动力学方程给出加速度，时间积分按完整的状态方程推进运动。控制篇讨论如何根据当前状态和参考目标选择下一步输入。

各篇共用[坐标与记号约定](CONVENTIONS_AND_NOTATION.md)，可在其中查阅坐标轴的正方向、位姿与状态的记法，以及力矩的取矩点和表达坐标系。

## 已发布主题

| 主题 | 可以回答的问题 |
|---|---|
| [多体动力学](#多体动力学) | 怎样给定系统初态？已知当前状态和载荷，怎样求加速度与关节反力？ |
| [数值方法](#数值方法) | 怎样从初态出发，求出动力学方程在后续时刻的解？ |
| [控制](#控制) | 输入受限时，怎样根据当前状态和预测模型跟踪参考输出？ |
| [力元](#力元) | 两个安装端之间的相对运动怎样产生力和力矩？ |
| [轮胎—路面接触](#轮胎路面接触) | 轮胎在平直路面上滚动和滑移时，轮心承受什么载荷？ |
| [线路几何](#线路几何) | 怎样从沿线站位求线路的位置和方向，又怎样把空间点投影到线路上？ |
| [轨道不平顺](#轨道不平顺) | 怎样描述左右钢轨偏离名义几何的变化，并由空间谱生成这些偏差的样本？ |
| [轮轨接触](#轮轨接触) | 怎样确定轮轨接触的位置与范围，并求出各接触斑对车轮的载荷？ |

## 文档索引

### 多体动力学

- [多体动力学方程](multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)从刚体树的广义坐标出发，将施加于刚体的力和力矩换算为广义力，用铰接体算法求加速度。关节反力与完整状态导数的计算也在本篇。
- [起动状态装配](multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)说明如何用自由体的位姿与速度、关节坐标与速率、力律内变量构造初态，并区分连续状态与重力、名义力、保持输入等配套量。

### 数值方法

- [BDF、Radau5、Newmark 与 Zhai 时间积分方法](numerical_methods/TIME_INTEGRATION_METHODS.md)给出四种方法的离散格式，讨论其精度、稳定性与步内采样。BDF 和 Radau5 推进一阶状态方程，Newmark 和 Zhai 采用坐标的二阶运动方程。

### 控制

- [带输入约束的线性模型预测控制](control/CONSTRAINED_LINEAR_MPC.md)由当前状态预测未来输出，在输入幅值和相邻步增量的约束下求解一段输入序列。每次施加首步指令，在下一次采样时重新求解。

### 力元

- [力元连接运动学与空间扳手](force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)给出各类力元共用的两端相对运动、力矩换点和功率关系。
- [三向平动弹簧—阻尼力元](force_elements/TRANSLATIONAL_SPRING_DAMPER.md)在参考端的三个轴上由相对位移与速度求力，并说明名义力与参考端支承力矩的作用。
- [侧滚弹簧—阻尼力偶](force_elements/ROLL_SPRING_DAMPER_COUPLE.md)从两端的相对姿态提取侧滚量，与绕该轴的相对角速度一起确定一对反向力矩。
- [串联弹簧—黏性阻尼力元](force_elements/SERIES_SPRING_VISCOUS_DAMPER.md)从定轴弹簧与黏性阻尼器串联时内力相等的条件导出 Maxwell 元件的内力方程，给出松弛时间与解析响应。
- [奇对称饱和分段线性阻尼力元](force_elements/SATURATED_PIECEWISE_LINEAR_DAMPER.md)由正向速度的力曲线构造反向响应，说明末节点以外的饱和力与阻尼耗散。
- [参考架线性衬套](force_elements/REFERENCE_FRAME_LINEAR_BUSHING.md)在参考安装架中定义平动弹性、平动阻尼和转动阻尼，求出两端的力与力矩。
- [点对点串联弹簧—双斜率阻尼力元](force_elements/POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.md)沿两端连线传递轴向力，由两段阻尼特性和伸缩运动求内力的变化率。
- [点对点迟滞弹簧](force_elements/POINT_TO_POINT_HYSTERETIC_SPRING.md)用伸缩量确定力的上下包络，用伸缩速度描述加载与卸载之间的过渡，并分析往复运动中的耗能。

### 轮胎—路面接触

- [轮胎—路面接触：Pacejka 相似模型](tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)从车轮运动求法向载荷与纵横向滑移，用参考曲线的相似缩放求稳态力，再计入横向力松弛、拖距和滚动阻力，得到轮心处的合力与力矩。

### 线路几何

- [线路几何与轨道坐标系](track_geometry/TRACK_GEOMETRY_AND_FRAMES.md)由平纵断面和超高建立三维中心线与随动坐标系，说明怎样把空间点投影到线路、求投影站位的变化率，以及用线路坐标表示刚体运动。
- [轨道竖向剖面建模及其三维耦合](track_geometry/TRACK_VERTICAL_PROFILE_MODELLING.md)说明恒坡段与抛物线、圆弧竖曲线如何衔接，以及怎样由竖向剖面、平面曲率和超高建立三维中心线与轨道坐标系。

### 轨道不平顺

- [轨道不平顺谱及其空间随机实现](track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)给出 AAR 与 ERRI 谱及其有限频带采样方法，再说明横向、竖向、轨距和滚转四个分量如何共同确定左右钢轨的位置与朝向。

### 轮轨接触

#### 从型面到接触斑

- [型面点列与插值](wheel_rail_contact/PROFILES_AND_INTERPOLANTS.md)从测量点构造可插值的型面，说明车轮如何按弧长重采样、钢轨如何确定轨距基准。
- [轮轨位姿归约与不平顺输入](wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.md)把三维位姿化为接触几何所需的滚转、摇头、横移和抬升，说明不平顺如何进入这四个量。
- [接触几何](wheel_rail_contact/CONTACT_GEOMETRY.md)由型面和相对位姿确定接触斑，给出各斑的位置、尺寸、穿透量和局部方向。

#### 接触斑上的法向力与切向力

- [法向接触力](wheel_rail_contact/NORMAL_CONTACT_FORCE.md)把型面重叠换算为等效穿透量，通过 Hertz 关系求弹性力，再由法向接近速度计入阻尼。
- [蠕滑率与接触坐标系](wheel_rail_contact/CREEPAGE_AND_CONTACT_FRAME.md)将接触处的相对运动表达在接触系中，求纵向、横向和自旋蠕滑率以及法向接近速度。
- [Kalker 线性蠕滑系数](wheel_rail_contact/KALKER_COEFFICIENTS.md)说明怎样从材料泊松比和接触椭圆半轴比得到切向模型所用的系数，包括细长椭圆的情形。
- [切向接触力：FASTSIM 条带推进](wheel_rail_contact/TANGENTIAL_CONTACT_FASTSIM.md)沿接触斑内的条带计算切向应力，区分黏着与滑动，由应力积分得到纵横向力。

#### 车轮与钢轨各自的载荷

- [单轮接触模型组装与成对扳手](wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)在每个接触斑上合成法向力与切向力，区分钢轨材料参考点和车轮受力点，给出轮轨两侧的力和力矩。
- [轮轨接触力计划的运动学装配](wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.md)从多体状态求各轮轨接口的运动与不平顺输入，再将各接触斑的载荷换算到车轮刚体原点并求和。

## 与技术文档的边界

理论篇解释方程如何从假设得出、在什么条件下成立，以及 ORVD 怎样把方程化为可计算的步骤。代数等价变换、算法复杂度和近似误差随相应推导说明。需要调用程序、查验证结果或了解设计决定时，可按下表查阅。

| 要查的内容 | 去处 |
|---|---|
| 模块职责、接口、配置、状态归属与失败行为 | [模块文档索引](../README.md#模型与接口) |
| 具体任务采用的参数与通道、怎样运行和查看结果 | [应用使用说明](../README.md#构建与使用) |
| 测试依据、模型对照、实验结果与工程约束 | [测试目录](../../tests/README.md)、[工程文档](../engineering/)、[实验目录](../../experiments/) |
| 缓存、并行调度、内存使用与计时 | [性能文档](../performance/README.md) |
| 架构决策、实施顺序与迁移记录 | [架构决策](../adr/README.md)、[规划文档](../planning/) |

## 理论文档形式

- 先定义物理量、坐标系与记号，再展开推导。一般动力学、时间积分与控制按方法本身的适用范围论述。轮胎滑移、轮轨型面等专门假设归相应的接触模型。
- 已实现的模型写明实际采用的公式、离散方式和计算顺序，并指出对应的数据结构或函数。参与模型或算法定义的常数须说明其物理或数学意义。尚未实现的理论标为 **仅理论**。
- 理论依据随推导就地链接原始论文、专著或权威综述。源码链接用来核对 ORVD 如何实现该方法。
- 中文与英文稿内容等价，相邻存放，在首行互链。英文文件名在扩展名前加 `.en`。公式使用 GitHub Markdown 的行内 `$...$` 或独立的 `$$` 块。
