# VTT 闭环控制与回放

用 EA MPC 控制三节铰接式虚拟轨道列车（VTT）沿参考路径避障。回放可查看车身轨迹、障碍净距和铰反力。

## 运行与回放

在安装目录的 `share/OpenRailVehicleDynamics/vtt_control/` 中运行以下命令，`--output` 指定一个新的结果目录：

```sh
python3 vtt_control.py run --output ~/vtt-run
```

命令使用随包的[控制器参数](../../controller_library/vtt/ea_mpc.json)和[连续避障任务](scenarios/04_continuous_obstacles.json)。要研究铰力权重的影响，可用 `--hinge-weight` 覆盖该权重，取零时去掉预测代价中的铰力项。也可用 `--controller` 指定完整的参数文件。生效参数和任务都随结果保存。

运行结束后，用浏览器打开命令打印的 `replay.html`，即可离线查看车身轨迹和两个铰的反力曲线。要用已有记录重新生成回放和汇总，在安装目录或本源码目录运行：

```sh
python3 vtt_control.py replay ~/vtt-run
```

## 读结果

- `summary.json` 给出全车过障时刻、各障碍与道路边界的最小净距，以及相邻采样之间按位姿插值估算的净距下界。铰力指标包括水平合力峰值和按时间计算的分量均方根。
- `observations.csv` 记录三节车的位置、航向、实际指令和铰反力。表中的铰力作用于后一节车；回放曲线取其反作用力，作用于前一节车。曲线的纵向沿前节中心指向后节中心的连线，横向沿这条有向线的左法向。
