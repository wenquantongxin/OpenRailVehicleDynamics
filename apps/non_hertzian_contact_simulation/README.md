# non_hertzian_contact_simulation

`orvd_simulate_non_hertzian_contact` 以 [CONTACT-rs 求解器](../../tools/contact_rs/README.md)取代缺省的轮轨接触求解器，运行一份轨道车辆工程。它随可选的 CONTACT-rs 组件构建，不安装。

## 运行

```sh
orvd_simulate_non_hertzian_contact PROJECT DATA_ROOT CONTACT_RS_SETTINGS SPEED_METERS_PER_SECOND OUTPUT_DIR [FIELD_SAMPLES]
```

| 参数 | 含义 |
|---|---|
| `PROJECT` | 工程文件 `<名称>.vehicle_project.json` |
| `DATA_ROOT` | 数据根目录 |
| `CONTACT_RS_SETTINGS` | 求解器的设置文件，各成员见[求解器的设置](../../tools/contact_rs/README.md#设置) |
| `SPEED_METERS_PER_SECOND` | 起动速度（m/s） |
| `OUTPUT_DIR` | 结果目录 |
| `FIELD_SAMPLES` | 可选。一个文本文件，列出要导出压力与面力分布的样本序号 |

[`contact_rs_settings/`](contact_rs_settings/) 下有四份设置文件，网格步长与求解方式各两种：

| 文件 | 网格步长 | 载荷的求解 |
|---|---|---|
| `grid_0.5mm.json` | 0.5 mm | 主机 |
| `grid_0.5mm_cuda.json` | 0.5 mm | CUDA 设备 |
| `grid_0.1mm.json` | 0.1 mm | 主机 |
| `grid_0.1mm_cuda.json` | 0.1 mm | CUDA 设备 |

后缀为 `_cuda` 的两份要求 CONTACT-rs 的安装带 CUDA 设备，两种求解方式的区别见[求解器说明](../../tools/contact_rs/README.md#两种求解方式)。

工程给出车辆、它陈述的状态、带不平顺的线路与仿真设置；工程须带线路，并在钢轨上声明了车轮。
车辆以给定的速度起动：在工程陈述的状态下，每个车轮下的钢轨按该车轮的目标轮载移动，各车轮按有效滚动半径转动，见 [`equilibrium`](../../libs/equilibrium/README.md#起动状态) 的起动状态。起动与随后的运行使用同一个求解器。

`FIELD_SAMPLES` 里的样本序号以空白分隔，次序不限，重复的只算一次。样本序号按输出时钟计，从 0 到最后一个样本；超出这个范围或不是整数的项使程序在运行开始前失败。

运行中，程序每隔约 10 s 在标准错误上报告推进到的时刻。参数个数不对时以 2 退出并打印用法；运行失败时打印原因并以 1 退出。

## 结果

结果目录与[工程运行的结果目录](../../libs/vehicle_simulation/README.md#结果目录)相同，另有：

- `contact_rs_settings.json`：所用设置文件的副本，运行读的就是这一份。
- `metadata.json` 中的接触策略标识为 `contact_rs`，接触点定义为该斑力与力矩的参考点。
- `contact_solver_patches.tsv`：与 `contact_patches.tsv` 逐行对应，给出每个斑关于接触点的力矩和求解器自有的逐斑量，各列见[求解器说明](../../tools/contact_rs/README.md#观测量与分布)。
- `performance.json` 的 `numerical_timings` 中有轮轨接触的计时；差分雅可比矩阵经列提供者形成时，另有各列的计时。各字段及其出现条件见[性能文档](../../docs/performance/README.md#计时定义)。
- 给了 `FIELD_SAMPLES` 时，有 `contact_rs_patch_field_grids.tsv` 与 `contact_rs_patch_fields.tsv` 两张表，是所列样本上每个承载接触斑的压力与切向面力分布。两张表以 `sample_index`、`interface_name`、`patch_ordinal` 与 `contact_patches.tsv` 的行相连，各列与坐标约定见[求解器说明](../../tools/contact_rs/README.md#观测量与分布)。所列样本上没有承载接触斑的接口不占行。

推进失败时不产生结果目录，而在它旁边留下失败记录。
