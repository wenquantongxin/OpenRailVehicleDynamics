# 车辆与编组资产

每种车辆以 `subsystem.json` 为入口。它引用同目录的机械定义与显示几何，并给出初态。使用该车的工程提供运行设置。文件格式见[工程模型与运行设置](../libs/vehicle_project/README.md#模型与运行设置)。

## 车辆

| 车辆入口 | 配套数据 | 参考模型 |
|---|---|---|
| [GZ18 刚性轮对车辆](gz18/subsystem.json) | [轮轨接触记录](gz18/contact_record.json)、[起动状态](gz18/startup_states/moving_startup_60kmh.json) | [GZ18 参考模型说明](gz18/reference_models/simpack/README.md) |
| [IRW 独立旋转车轮车辆](irw/subsystem.json) | [轮轨接触记录](irw/contact_record.json)、[起动状态](irw/startup_states/moving_startup_60kmh.json)，另附[车轮转矩调理器参数](irw/drive_torque_conditioners/irw_reference_wheel_drive_torque_conditioner.json) | [IRW 参考模型说明](irw/reference_models/simpack/README.md) |
| [VTT 三节铰接胶轮车](vtt/subsystem.json) | 初态内嵌于入口文件，各轮共用一份[轮胎参数](vtt/tyre_properties/vtt_reference_tyre.json) | [VTT 列车参考模型](vtt/reference_models/simpack/main_model/vtt_train.spck) |

安装后，车辆 JSON 位于数据目录的 `OpenRailVehicleDynamics/vehicle_library/` 下。参考模型保存在源码树中。

## 编组

[GZ18 三节编组](gz18/consists/three_car.json)引用同一车辆子系统三次，分别设置各车自由体的初始纵向位置，并用车钩连接相邻车辆。VTT 的三节车体及连接它们的两个球铰见[同一份机械定义](vtt/vehicle_definition.json)。
