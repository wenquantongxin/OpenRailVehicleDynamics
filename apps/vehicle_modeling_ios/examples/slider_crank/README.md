# 飞轮曲柄滑块

[SliderCrank.vehicle_project.json](SliderCrank.vehicle_project.json) 是从 iPad 复核过的完整可编辑工程，使用掌上动力学 0.3 的嵌入式工程格式。可将文件复制到 App 的 Documents/Projects 目录，从「我的工程」打开。

机架与世界焊接。飞轮与连杆用两个回转副连接，滑块受水平移动副约束，连杆小头与滑块通过 X、Z 两个方向的销轴约束闭合。飞轮初始角速度为 −6 rad/s，无电机持续驱动。曲柄半径 0.42 m，连杆长 1.32 m，滑块的理论行程为 0.84 m。

仿真 6 s，每 5 ms 采样一次。运行 `python3 verify.py <结果目录>` 检查完整采样时钟、滑块行程、销轴闭合和飞轮方向。回放可选 `slider` 的 `Position X`。

## 日后纳入主库

保留本文件的旧格式，另行按目标分支的 `mechanism_library/orthogonal_sliders` 模板转换。本机构没有力元，迁移时可将空的分类力元数组换成空的 `force_elements`，并沿用目标版本的求解设置字段。保持 6 s 时长和 5 ms 采样间隔。用目标分支的读写器和求解器复核后，再一并登记机构起点、库说明和机构测试。
