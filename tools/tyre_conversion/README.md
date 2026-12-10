# tools/tyre_conversion

开发期工具，不随安装分发。`convert_tdx` 把一份 TYDEX 轮胎参数文件转成 ORVD 的轮胎参数 JSON。
各参数的含义见 [`tyre_road_contact`](../../libs/tyre_road_contact/README.md)。

## 运行

程序随主工程构建，位于构建目录的 `tools/tyre_conversion/` 下。

```text
convert_tdx <input.tdx> <relaxation_length_meters> <output.json>
```

三个参数都按给出的原样使用：不搜索路径，不读环境变量。

## 输入

- **TYDEX 文件。** 只读 `**MODELPARAMETERS` 段，到下一个 `**` 段为止；`!` 之后是注释。每行取第一个词作键，最后两个词作单位与数值。
- **松弛长度**，以 m 计。它不在参数文件里，由命令行给出。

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
| `relaxation_length_meters` | 命令行 | m | |

只取表内参数的值，段内键名须唯一。数值只要求有限，不作物理范围的检查。

## 输出

一份只含上表十七个键的 JSON，可由车辆定义引用，或在建模网页里载入。

## 退出状态

| 状态 | 情形 |
|---|---|
| 0 | 已写出 |
| 1 | 输入打不开；缺键或键重复；单位与上表不符；数值不是有限数；输出写不出。原因写到标准错误 |
| 2 | 参数个数不对，打印用法 |
