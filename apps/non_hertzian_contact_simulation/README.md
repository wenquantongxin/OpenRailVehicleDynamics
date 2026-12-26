# non_hertzian_contact_simulation

`orvd_simulate_non_hertzian_contact` 以 [CONTACT-rs 求解器](../../tools/contact_rs/README.md)取代缺省的轮轨接触求解器，运行一份轨道车辆工程。它随可选的 CONTACT-rs 组件构建，不安装。

## 运行

```sh
orvd_simulate_non_hertzian_contact PROJECT DATA_ROOT CONTACT_RS_SETTINGS SPEED_METERS_PER_SECOND OUTPUT_DIR [FIELD_SAMPLES]
```

| 参数 | 含义 |
|---|---|
| `PROJECT` | 工程文件 `<名称>.vehicle_project.json`，须带线路并在钢轨上声明了车轮 |
| `DATA_ROOT` | 数据根目录 |
| `CONTACT_RS_SETTINGS` | 求解器的设置文件，各成员见[求解器的设置](../../tools/contact_rs/README.md#设置) |
| `SPEED_METERS_PER_SECOND` | 起动速度（m/s） |
| `OUTPUT_DIR` | 结果目录 |
| `FIELD_SAMPLES` | 可选。文本文件，以空白分隔列出要导出压力与面力分布的输出样本序号，从 0 开始 |

[`contact_rs_settings/`](contact_rs_settings/) 下有四份设置文件：网格步长 0.5 mm 与 0.1 mm 各两份，文件名带 `_cuda` 的在 CUDA 设备上求解载荷，其余在 CPU 上求解。四份都取常数摩擦；要让摩擦系数随滑动速度下降，在设置文件中加入 `"friction_law": "patch_exponential"`，见[摩擦律](../../tools/contact_rs/README.md#摩擦律)。

车辆从工程给定的初始状态以给定速度起动，见 [`equilibrium`](../../libs/equilibrium/README.md#起动状态) 的起动状态。

## 结果

结果目录与[工程运行的结果目录](../../libs/vehicle_simulation/README.md#结果目录)相同，另有所用设置的副本 `contact_rs_settings.json` 和求解器自有的逐斑量 `contact_solver_patches.tsv`；给了 `FIELD_SAMPLES` 时还有两张压力与切向面力分布表，见[求解器说明](../../tools/contact_rs/README.md#观测量与分布)。设置里的 `recorded_calls` 取 `"advance"` 或 `"field_samples"` 时另有求解记录 `contact_rs_problems.txt`，见[求解器的设置](../../tools/contact_rs/README.md#设置)；取后者时须用 `FIELD_SAMPLES` 指定至少一个样本。推进失败时不产生结果目录，而在它旁边留下失败记录。
