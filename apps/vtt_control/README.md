# VTT 闭环控制与回放

用 EA MPC 控制三模块虚拟轨道列车（VTT）沿参考路径避障。回放可查看车身轨迹、障碍净距和铰反力。

## 运行

在安装目录的 `share/OpenRailVehicleDynamics/vtt_control/` 中运行以下命令，`--output` 指定一个新的结果目录：

```sh
python3 vtt_control.py run --output ~/vtt-run
```

命令使用随包的[控制器参数](../../controller_library/vtt/ea_mpc.json)和[连续避障任务](scenarios/04_continuous_obstacles.json)。要研究铰力权重的影响，可用 `--hinge-weight` 覆盖该权重，取零时去掉预测代价中的铰力项。也可用 `--controller` 指定完整的参数文件。

默认用 CVODE BDF5 推进车辆动力学。要换用其他积分方法，可通过 `--integration-config` 选用随包的 [BDF2](integration_configurations/cvode_bdf2.json)、[Radau5](integration_configurations/radau5.json)、[Newmark](integration_configurations/newmark.json) 或 [Zhai](integration_configurations/zhai.json) 配置。例如，使用 Newmark 运行同一任务：

```sh
python3 vtt_control.py run --integration-config integration_configurations/newmark.json --output ~/vtt-newmark
```

结果目录保存本次使用的控制器参数、任务和积分配置。要调整容差或步长，可复制其中的 `integration.json`，修改后交给 `--integration-config`。文件内容与建模工程的 `run.simulation.integration` 对象相同。改变积分步长不改变控制器与执行器的更新时刻。

## 回放与结果

运行结束后，用浏览器打开命令打印的 `replay.html`，即可离线查看车身轨迹和两个铰的反力曲线。要用已有记录重新生成回放和汇总，在安装目录或本源码目录运行：

```sh
python3 vtt_control.py replay ~/vtt-run
```

- `summary.json` 给出全车过障时刻、各障碍与道路边界的最小净距，以及相邻采样之间按位姿插值估算的净距下界。铰力指标包括水平合力峰值和按时间计算的分量均方根。
- `observations.csv` 记录各模块的位置、航向、实际指令和铰反力。表中记录后方模块所受的铰力，回放曲线显示前方模块所受的反作用力。曲线的纵向从前方模块中心指向后方模块中心，横向取其左法向。
