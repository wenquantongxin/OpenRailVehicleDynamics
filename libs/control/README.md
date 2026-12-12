# control

`ORVD::control` 提供离散时间控制器。每次调用 `Step`，调用方传入本次观测和上次保存的控制状态，得到本次指令和 `next_state`。积分、滤波等跨采样的状态由调用方保存，下一次调用时再传回。

| 控制器 | 由观测求什么 |
|---|---|
| [纵向巡航](include/orvd/control/sampled_longitudinal_cruise_controller.h) | 由目标车速与实测车速之差，求各轮共用的转矩请求。 |
| [独立旋转车轮导向](include/orvd/control/irw_full_state_wheel_speed_guidance_controller.h) | 由车轴的横移、摇头角、线路站位和各轮转速，求各轮的转矩请求。 |
| [VTT 直线控制](include/orvd/control/vtt_straight_line_controller.h) | 根据车速误差调节牵引，根据横向与航向偏差修正首节前轴转角。 |
| [VTT 路径跟踪（EA MPC）](include/orvd/control/vtt_ea_mpc.h) | 用[模型预测控制](../../docs/models_and_algorithms/control/CONSTRAINED_LINEAR_MPC.md)权衡路径跟踪误差与预测横向铰力，将各节的力和力矩需求分配为转角与转矩目标。 |

巡航控制和独立轮导向共用[带滤波的比例–积分（PI）环节](include/orvd/control/sampled_filtered_pi.h)。它对误差积分限幅，再对比例与积分之和限幅，最后对输出作一阶滤波。

仿真中的[控制事件会话](../configuration/README.md#控制)负责取样和提交。控制器发出请求；需要限制执行能力时，会话将请求交给[执行器](../actuation/README.md)，再把实际施加值写入系统的保持输入。
