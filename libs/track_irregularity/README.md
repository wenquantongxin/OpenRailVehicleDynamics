# track_irregularity

本模块由轨道不平顺的功率谱生成有限长的站位序列：给定谱、频带、站位网格、作用区间与实现种子，得到横向与竖向两个通道的位移样本和一份可供复算的元数据。
它不依赖其他模块，不读文件，也不认识车辆。安装目标为 `ORVD::track_irregularity`。

谱的定义、单位换算、随机相位实现与空间包络见[轨道不平顺谱](../../docs/models_and_algorithms/track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)。
样本怎样成为随站位变化的场、怎样作用到左右钢轨，属于 [`wheel_rail_contact`](../wheel_rail_contact/README.md) 的 `TrackIrregularityField` 与 [`configuration`](../configuration/README.md) 的不平顺解析。

## 接口

| 头文件 | 内容 |
|---|---|
| `track_irregularity_generation.h` | 共用的类型：谱的种类、频率网格、站位网格、作用区间、通道种子、样本统计；五次包络 `Smoothstep5` 与 `TrackIrregularityPlacementWeight` |
| `aar_track_irregularity_generator.h` | AAR5、AAR6 谱的参数与求值；`GenerateAarTrackIrregularity` |
| `erri_b176_track_irregularity_generator.h` | ERRI B176 低、高两级谱的参数与求值；`GenerateErriB176TrackIrregularity` |
| `composite_track_irregularity_generator.h` | 沿线路分段使用不同谱的合成：`GenerateCompositeTrackIrregularity`、`CollectSpectrumWarnings` |

一次生成的输入是一份规格：

- **谱**：AAR 的轨道等级，或 ERRI B176 的不平顺水平。“高”指谱值更大，不是轨道更好。
- **频率网格** `SpatialFrequencyGridSpec`：循环空间频率的下限、上限与频点数，等间隔，两端都取。
- **站位网格** `TrackStationGridSpec`：起点、终点与间距，两个端点都是样本。
- **作用区间** `TrackIrregularityPlacementSpec`：起点、终点与两端的渐入、渐出长度。
- **实现种子**：一个 64 位整数。

输出是站位、横向位移与竖向位移三列等长的样本，位移以 m 计，在轨型系表达：横向向右为正，竖向向下为正。
元数据记下规格本身、各通道的种子与谱参数、频带内的连续方差与离散谐波方差、样本统计，以及所用各算法的标识。

合成生成让若干分量共用种子、相位原点、站位网格与作用区间，相邻分量之间按给定的过渡区间以五次包络混合位移。

## 所有权

各入口都是无状态的函数。规格由调用方持有；返回的样本与元数据归调用方所有。
同一份规格在任何时候给出同一组样本：两个通道的种子由实现种子确定地导出，彼此不同。

## 失败行为

- 规格不合规则时抛 `GenerationParameterError`。它是 `std::invalid_argument`，指出出错的参数组（共用参数、某个分量或某个过渡），适用时附字段名和序号。
  规格须满足：
  - 各数有限；频率下限为正，上限大于下限，频点不少于两个；
  - 站位网格的终点大于起点，间距为正且整除区间；
  - 间距与最高频率之积小于 1/2；
  - 作用区间在站位网格之内，渐入与渐出为正且不相重叠，起点、渐入终点、渐出起点与终点都落在网格节点上；
  - 合成时相邻分量之间恰有一个过渡，各过渡依次排列、互不重叠并在站位网格之内。
- 其余拒绝是普通的 `std::invalid_argument`，例如不受支持的谱种类。
- 警告不是失败：`HarmonicPhaseRecurrenceWarning` 与 `CollectSpectrumWarnings` 报告谐波相对相位在作用区间内重现的规格，生成照常进行。

公共头位于 `include/orvd/track_irregularity/`，实现位于 `src/`。
