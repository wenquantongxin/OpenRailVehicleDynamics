# actuation

执行器根据控制器的请求、车轮当前的运动或载荷，以及上一次施加的指令，求出本次可施加的转角或转矩。[控制会话](../configuration/README.md#控制)负责提供观测并将计算结果写入系统的保持输入。

## 车轮驱动转矩

独立车轮的转矩调理器在驱动侧限幅。调用 `WheelDriveTorqueCommandConditioner::Step` 时，传入车轮转矩请求（N·m）、车轮相对车轴的角速度（rad/s，按调理器的正向约定），以及上次返回的驱动侧转矩记忆。结果中的实际转矩已换算到车轮侧，下一次调用仍使用驱动侧记忆。[接口定义](include/orvd/actuation/wheel_drive_torque_command_conditioner.h)

调理器依次作三步：

1. **定方向。** 请求与轮速同向为牵引，反向为再生。轮速的绝对值不超过配置的门槛时，实际转向不能可靠判别，改用配置的前进方向。请求的绝对值不超过配置的死区时，目标转矩取零；死区可以为零。
2. **限大小。** 按驱动侧转速从相应的特性表查出转矩上限和变化率，把目标裁剪到上限之内。[随包特性表](../../vehicle_library/irw/drive_torque_conditioners/irw_reference_wheel_drive_torque_conditioner.json)
3. **限变化。** 转矩从上次的值向目标变化，变化量受变化率限制。牵引与再生之间切换时，先减至零，再按新方向增大。

结果中的 `limit_flags` 标明限幅和查表情况。

## VTT 车轮执行器

`LimitVttSteering` 限制轴转角相对上次施加值的变化量。`LimitVttTorque` 先按当前轮载裁剪目标转矩，得到 `capacity_limited`，再相对上次施加值限制变化量，得到实际施加的 `applied`。轮载骤降时，两者可以不同。两个函数均由调用方传入上次施加值。[接口定义](include/orvd/actuation/vtt_wheel_actuator.h)
