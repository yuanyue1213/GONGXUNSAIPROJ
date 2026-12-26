# 底座直接使用PWM脉宽

v1调试版和v2全流程的底座通道B统一使用 **500～2500µs**，20ms周期（50Hz）。夹爪G、转盘T仍使用0～270°。此处PWM指高电平持续时间，不是0～100%的占空比。

## 链路及单位

- v1：App输入µs → ESP原样转发 → `debug_protocol.h`校验500～2500 → `debug_control.c` → 运动接口 → 舵机轨迹 → TIM3_CH1 CCR。
- v2：`robot_config.h`的脉宽参数/区域姿态表 → `arm_flow.h`动作 → `ArmFlow_Run`/运动接口 → 舵机轨迹 → TIM3_CH1 CCR。v2 App仍只负责启动。
- 底座接口字段为 `base_us`；`ServoControl_SetTarget/GetTarget('B',...)`、`Motion_Servo('B',...)` 的目标值为µs。定时器1MHz计数，底座目标原样写CCR，不再做角度换算。
- 底座轨迹速度使用µs/s，默认 `MOTION_BASE_ALIGN_US_PER_S`、`MOTION_BASE_TRANSFER_US_PER_S` 为2000；夹爪/转盘速度仍为度/s。

## 原有位置迁移

迁移依据原软件的360°对应500～2500µs关系，公式为 `500 + round(旧角度 × 2000 / 360)`。这只用于保留旧参数对应的PWM输出，不代表厂家实际机械角度标定。

| 原配置 | 新脉宽 |
|---|---:|
| 0° | 500µs |
| 槽位60° | 833µs |
| 初始化90° | 1000µs |
| 134° | 1244µs |
| 170° | 1444µs |
| 原料中位/校准/收臂180° | 1500µs |
| 209° | 1661µs |
| 360° | 2500µs |

v1 App会将旧手机设置中的底座角度自动换算到新输入框，包括零点设置、各区工位及三个车载槽位；新数据使用独立的`*_us`键保存，之后不会重复换算。R/Z、转盘槽位角度不参与迁移。

## 编写动作

v2的区域姿态表仍填写 `{抓取R,放置R,Z,底座脉宽us}`，例如 `{1100,1100,-40,1500}`。初始化、校准、槽位和收臂参数使用 `ARM_INITIAL_BASE_US`、`ARM_ALIGN_BASE_US`、`ARM_SLOT_BASE_US`、`ARM_RAW_RETURN_BASE_US`、`ARM_STOW_BASE_US`。

```c
ARM_MOVE(1100, -40, 1500),       // R=110mm，Z=-40mm，底座1500us
ARM_SERVO('B', 1550),           // 只调底座脉宽
ARM_SERVO_AT('B', 1550, 1000),  // 峰值脉宽变化速度1000us/s
ARM_SET('B', 1000),             // 直接输出，初始化使用
ARM_SERVO('G', 30),             // 夹爪仍为30度
ARM_SERVO('T', 120),            // 转盘仍为120度
```

v1指令形状保持不变，但所有底座字段均为µs，例如：

```text
DBG,1,INIT,1000
DBG,2,POSE,1100,-40,1500,2000
DBG,3,SERVO,B,1550
DBG,4,ARM,1,G,1100,-40,1500,2000,120,150,-10,833
```

最后一条的120是转盘角度，1500为工位底座脉宽，833为车载槽位底座脉宽。`POS`回包中第4项底座值也改为µs。旧角度指令因小于500被拒绝，不会被当作脉宽执行。

## 更新

同时安装新版v1 App并烧录v1 STM32；v2烧录所使用的全流程或独立固件。ESP是透明桥接、相机不参与底座控制，本次无需更新这两端。

v1产物：`yundong_part/application/app/build/outputs/apk/debug/app-debug.apk`、`yundong_part/stm32h743/zhukong/build/Debug/zhukong.hex`。

v2产物：`yundong_partv2/stm32/yundongv2/build/Debug/yundongv2.hex`；固定任务码为`build/FixedQr/yundongv2.hex`，堆叠测试为`build/StackTest/yundongv2.hex`。底座独立上电测试使用`BASE_TEST_US=500`，VS Code名称为“底座500µs测试”。
