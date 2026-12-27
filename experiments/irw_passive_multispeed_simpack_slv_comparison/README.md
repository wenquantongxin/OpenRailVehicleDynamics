# IRW 被动运行与 SIMPACK 的多速度对照

同一辆 IRW 车辆以不同的初速度驶入线路，八个独立车轮的驱动转矩全程为零，车辆自然减速。本示例在同样的线路几何与轨道不平顺下，分别用 SIMPACK 的离线求解器和 ORVD 计算这段运动，并比较两侧的响应；下文的“两侧”都指这两个程序。

比较的结论取决于工况。在曲线上，两侧四根轴桥横移的均方根差不到 0.1 mm，响应可以逐时刻对照。在 80 km/h 及以上的直线上，车辆进入轮缘与钢轨的往复碰撞，两侧振荡的强弱相近，相位却会分离，应当分别比较起振的时刻、振荡的强弱与接触的情况。
得到这些结果时，AAR5 与 AAR6 只含横向与垂向激励；现有的库另含轨距与侧滚，表中的数值因此不能当作这些输入下的结果，见[结果](#结果)。

SIMPACK 一侧由 `simpack-slv` 直接积分整车模型，不经过实时接口；需要外部控制事件的受控工况见[动力学运行工具](../../tools/dynamics_qualification/README.md)。首页的整车对照有自己的工况、时长与统计时钟，两处的数值不能互相引用。

## 工况

| 线路 | 不平顺 | 初速度 / (km/h) | 时长 / s |
|---|---|---:|---:|
| R300 | AAR5 | 60 | 30 |
| 直线 | AAR5 | 80 | 30 |
| R600 | AAR5 | 80 | 30 |
| R800 | AAR5 | 100 | 30 |
| 直线 | AAR6 | 120 | 8 |
| R1000 | AAR6 | 120 | 8 |
| 直线 | AAR6 | 160 | 6 |
| 直线 | ERRI low | 200 | 8 |

80 km/h 与 120 km/h 各有一条直线和一条曲线，用来把线路几何的作用同速度的作用分开。各工况的场景名称、所用的线路文件与 SIMPACK 的活动线路列在[场景表](irw_passive_multispeed_simpack_direct_slv_scenario_catalog.py)里。

### 轨道不平顺

| 场 | 通道 | 点列的定义域 | SIMPACK 的作用区间与两端过渡 | 满幅区间 |
|---|---|---:|---:|---:|
| AAR5 | 横向、垂向、轨距、侧滚 | `160–1100 m` | `160–1100 m`，两端各 `40 m` | `200–1060 m` |
| AAR6 | 横向、垂向、轨距、侧滚 | `50–300 m` | `50–300 m`，两端各 `50 m` | `100–250 m` |
| ERRI low | 横向、垂向 | `50–500 m` | `50–500 m`，两端各 `50 m` | `100–450 m` |

点列已经包含两端的渐入与渐出，ORVD 不再叠加，见[轨道不平顺谱及其空间随机实现](../../docs/models_and_algorithms/track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)。

两侧的通道与作用区间须一致。ORVD 按名称读取库中的不平顺；运行脚本在启动 SIMPACK 求解器之前，核对所选线路各通道的激励、起止站位与过渡长度，不符时停止。

点列的终点也是比较的站位上限，使用 AAR6 与 ERRI low 的工况因此只有几秒；进入作用区之前没有激励的一段计入比较。车辆有初始站位，行进中又在减速，是否越出上限要看两侧输出中各轴桥的实际站位，不能用 $v_0t$ 估计。

两侧使用同一份点列，这是逐时刻比较的前提。谱、频带与幅值相同，仍不足以确定各频率分量的相位；不同软件采用相同数值的随机种子，也不保证生成同一个样本。由谱另行生成的点列因此只适合比较统计量。

### 起动

两侧都以给定的初速度和与它相容的车轮转速开始，不启用巡航或导向控制。

**ORVD** 以 [60 km/h 的起动状态](../../vehicle_library/irw/startup_states/moving_startup_60kmh.json)为底，对目标速度 $v$ 按 $v/(60\ \mathrm{km/h})$ 缩放每个自由体在线路坐标系里的纵向速度，以及八个独立车轮的关节转速。位姿、横向与竖向速度、串联内力与目标轮载保持不变，名义钢轨偏移在装配时由目标轮载标定。转矩输入以零为初值，被动运行从不改写它。

**SIMPACK** 的初速度由 `vehicle.startvel` 给出，`vehicle.applystartvel=1` 使初始化据此建立相容的速度状态；运行不续算，也不沿用模型里保存的轮速。转矩来自外部输入，因此在提取结果时逐点核对八路转矩，出现非零值即停止。

上述缩放不等于在新的速度下重新求平衡，两侧又各自初始化。解释响应的差别之前，因此先核对两侧的初速度、首个样本中各轴桥的站位，以及八个轮速。

## 两侧的计算

### SIMPACK

每次运行由 [`irw_vehicle.spck`](../../vehicle_library/irw/reference_models/simpack/main_model/irw_vehicle.spck) 生成一份临时模型，改写下列各项：

```text
track.active = <场景指定线路>
vehicle.startvel = { <场景速度>/3.6 }
vehicle.applystartvel = 1
slv.integ.tend.time = { <场景时长> s }
slv.integ.tout.freq = { <输出频率> Hz }
slv.integ.meetop = <0 或 1>
slv.meas.prec.dbl = 1
```

`slv.integ.tout.freq` 是写出结果的频率，不是积分步长；模型里的实时步长字段也与离线求解无关，实际所用的积分方法以求解日志为准。频率取 100 Hz，用于比较车体、构架与轴桥的宏观运动；200 km/h 时，0.333 cycles/m 的不平顺对应约 18.5 Hz。

`slv.integ.meetop` 在 R800、R1000、160 km/h 与 200 km/h 的工况中打开，因为缺省的 SODASRT2 在 R1000、120 km/h 的工况中，关闭它时约在 1.13 s 终止，打开后可以走完。打开时，求解器在每个输出时刻求一次运动方程，内部的步进与计算时间随之改变，但输出间隔并不成为固定步长。关闭时，输出时刻的状态由所在积分步的多项式插值得到；描述状态（descriptive states）不作这种插值，两类通道的采样含义因此不同。

### ORVD

[被动场景的入口](../../tools/dynamics_qualification/irw_passive_scenario_recipe_dispatch.cc)核对各工况的线路文件、不平顺标识，以及缩放得到的整份起动状态，不符时在推进之前拒绝。八个工况都用 BDF5，绝对容差依次用于广义位置 $q$、广义速度 $v$ 与串联内力：

| 工况 | 相对容差 | $q$ | $v$ | 串联内力 |
|---|---:|---:|---:|---:|
| R300，60 km/h | `1e-8` | `1e-8` | `1e-7` | `1e-6 N` |
| 其余七个 | `1e-9` | `1e-9` | `1e-8` | `1e-7 N` |

$q$ 与 $v$ 的平移分量以 m 与 m/s 计，转动分量以 rad 与 rad/s 计，四元数分量没有量纲。容差取得较严，是为了减小积分误差对比较的影响，不是兼顾计算速度的设置。

## 比较方法

对每个量，在两侧共同的输出时刻先作差，再取差值的均方根与最大绝对值。ORVD 每 0.5 ms 输出一次，SIMPACK 每 10 ms 输出一次，共同的时刻就是 SIMPACK 的输出时刻，不作插值。时间轴不平移：平移使曲线重合，会掩盖相位上的差别；需要考察滞后时应单独报告。

比较的量有三类：

1. 四根轴桥的横移与摇头，以及各轮汇总接触斑之后的法向力与两向切向力；
2. 四根轴桥的站位，用来确认没有越出上限，并反映纵向运动的差别；
3. 初速度、首个样本的站位与八个轮速。ORVD 的轮速取起动状态中的关节转速，SIMPACK 的取首个样本。

两侧摇头与轮速的正方向相反，SIMPACK 的值先取反；法向力在提取时已经取反，使压力为正。三向力只作参考：接触切换可以产生频率很高的响应，每 10 ms 一个样本不足以表示它的峰值。

## 结果

下表是四根轴桥横移与摇头的均方根差，给出四轴中的最小与最大值。数值属于得到它们的那一版程序、模型与输入，原始数据不随仓库分发。轮轨计算、车辆参数、线路或不平顺改变之后，须重新运行才能引用。使用 AAR5 与 AAR6 的七个工况，计算时只施加了横向与垂向不平顺；按现有的库重算时，轨距与侧滚也参与激励。

| 工况 | 比较时长 / s | 横移 / mm | 摇头 / mrad |
|---|---:|---:|---:|
| R300，AAR5，60 km/h | 30 | `0.0103–0.0231` | `0.0151–0.0226` |
| R600，AAR5，80 km/h | 30 | `0.0241–0.0292` | `0.0306–0.1159` |
| R800，AAR5，100 km/h | 30 | `0.0263–0.0393` | `0.0487–0.1316` |
| R1000，AAR6，120 km/h | 8.71（另作的运行） | `0.051–0.075` | `0.062–0.300` |
| 直线，AAR5，80 km/h | 30 | `4.306–6.822` | `1.397–5.481` |
| 直线，AAR6，120 km/h | 8 | `10.073–14.623` | `2.112–11.629` |
| 直线，AAR6，160 km/h | 6 | `3.674–8.323` | `1.563–5.982` |
| 直线，ERRI low，200 km/h | 8 | `6.114–10.494` | `1.681–7.608` |

### 曲线工况

差别在整个比较时段内都很小。R600 工况的输出中，两侧都没有车轮失去接触的样本；R800 工况中，两侧都只在 1.73 s 附近观测到同一个车轮短时失去接触。R600 工况中，SIMPACK 对八个一系固定拉杆给出转角超过 10° 的小角近似告警，这是参考模型自身的限度。

R1000 工况的数值取自另作的四组 30 s 计算：ORVD 一组，SIMPACK 分别以 SODASRT2、FixBDF2（定步长 62.5 µs）与 DOPRI5 计算三组。表中是 ORVD 对这三者的总范围，统计到 8.71 s，此后前轴越过 AAR6 的终点。FixBDF2 的输出时刻与名义的 100 Hz 时刻相差至多 0.916 µs，按样本序号对应。
三种参考解彼此接近：在前 8 s 内，横移的均方根差不超过 0.0113 mm，摇头不超过 0.0539 mrad。它们的统计时段与表中不同，要定量说明参考积分方法对差值的影响，须取相同的时段。

### 直线工况

轮缘与左右钢轨往复碰撞，横移的幅度由轮轨间隙限定；80 km/h 时，两侧的计算都在到达 AAR5 的起点之前就已起振。起振的时刻与碰撞的先后稍有不同，就会逐渐表现为明显的相位差：以横移达到 1 mm 计，120、160 与 200 km/h 时 ORVD 各轴比 SIMPACK 早 0.03–0.52 s。
这种敏感性不只出现在两个软件之间。80 km/h 时进一步收紧 ORVD 自身的容差，起振的时刻与相位仍会改变，振荡的强弱则大体不变。表中直线工况的差值因此主要反映相位，不能用来判断哪一侧更准确。

振荡的强弱可以比较。160 km/h 时，四轴横移自身的均方根在 SIMPACK 中为 5.80–8.23 mm，在 ORVD 中为 5.57–8.15 mm；200 km/h 时分别为 7.00–9.17 mm 与 7.01–8.89 mm。120 km/h 及以上时，两侧的车轮都会间歇失去接触；两侧的输出间隔不同，持续时间与力的峰值不能直接相比。

## 运行

| 脚本 | 作用 |
|---|---|
| [irw_passive_multispeed_simpack_direct_slv_scenario_catalog.py](irw_passive_multispeed_simpack_direct_slv_scenario_catalog.py) | 八个工况的定义 |
| [run_irw_passive_simpack_direct_slv_and_orvd_scenario.py](run_irw_passive_simpack_direct_slv_and_orvd_scenario.py) | 依次运行 SIMPACK 与 ORVD |
| [extract_irw_passive_simpack_direct_slv_sbr_channels.py](extract_irw_passive_simpack_direct_slv_sbr_channels.py) | 用 SIMPACK 自带的 `libsbr` 读取结果文件，提取四轴响应、八轮转速、三向接触力与电机转矩 |
| [plot_irw_passive_simpack_direct_slv_and_orvd_dynamics_response.py](plot_irw_passive_simpack_direct_slv_and_orvd_dynamics_response.py) | 比较两侧，绘出四轴的横移与摇头，以及各轮的三向力 |

脚本面向装有 SIMPACK 2021x 的 Linux 主机，缺省路径为 `/opt/Simpack-2021x`。`--simpack-slv`、`--libsbr` 与 `--qualification-binary` 分别指定求解程序、结果读取库与 ORVD 的运行程序；`--worker-count` 是 ORVD 使用的线程数，缺省为 `16`。

下面以 ERRI low 的工况为例，其他工况换用[场景表](irw_passive_multispeed_simpack_direct_slv_scenario_catalog.py)中的名称。运行目录须是仓库之外、尚不存在的目录，由脚本新建。

```bash
python experiments/irw_passive_multispeed_simpack_slv_comparison/\
run_irw_passive_simpack_direct_slv_and_orvd_scenario.py \
  --scenario irw_straight_erri_low_v200_passive \
  --run-root <运行目录>

python experiments/irw_passive_multispeed_simpack_slv_comparison/\
plot_irw_passive_simpack_direct_slv_and_orvd_dynamics_response.py \
  --scenario irw_straight_erri_low_v200_passive \
  --run-root <运行目录>
```

使用时注意：

- **修改 SIMPACK 主模型后须先提交。** 临时模型取自 Git 最近一次提交的内容，工作区里尚未提交的修改不进入运行。它引用的子结构、参数与型面，以及 ORVD 一侧的车辆、线路和不平顺，则从磁盘读取。
- **只有完整的运行才算有效。** 两侧都完成之后才写 `RUN_COMPLETE`，绘图脚本只接受带有它的目录。目录里另记下两侧的命令、线程数与场景，以及临时模型同原模型的差别。
- **一次只有一个 SIMPACK 求解。** 脚本为同一份仓库持有一把进程锁，锁已被占用时退出。临时模型以相对路径引用旁边的文件，因此与原模型放在同一目录，结束时按脚本自己的记录删除；原模型不改动。

遇到下列情形时脚本停止，不留下看似有效的结果：要改写的字段在模型中缺失或重复，只有结果精度一项在缺少时由脚本补上；线路不存在，或它的激励与[轨道不平顺](#轨道不平顺)所列不符；SIMPACK 进程没有正常退出，或日志没有写明结束；所需的通道缺失或重复，数据非有限，时间不严格递增或与输出时钟不符。
