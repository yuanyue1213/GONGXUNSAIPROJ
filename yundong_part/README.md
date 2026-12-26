# v1 机器人调试版

底座已改为直接填写 **500～2500µs PWM脉宽**，全链路单位、旧设置迁移及示例见[底座PWM说明](../yundong_partv2/docs/BASE_PWM.md)。

本目录的活动程序改为单次调试。App选择动作，ESP只转发，STM32执行；不运行比赛路线，不需要PC或雷达规划。比赛程序继续位于 `../yundong_partv2`，本次未修改v2。

## 部署

App、ESP、STM32需要一起更新，旧ESP比赛固件不转发这里的 `DBG` 指令。

| 端 | 编译产物 | 使用方式 |
|---|---|---|
| Android | `application/app/build/outputs/apk/debug/app-debug.apk` | 安装后名称为“机器人调试 v1”，可与v2 App共存 |
| STM32H743 | `stm32h743/zhukong/build/Debug/zhukong.hex` | ST-Link下载；HEX自带Flash地址 |
| ESP32-S3 | `esp32s3/hello_world/build/debug-merged.bin` | 合并BIN，从 `0x0` 烧录；DIO、80MHz、2MB |
| MaixCAM | `vision_debug/main.py` | 单文件调试视觉，显示坐标、偏差、倾角及收发状态 |

手机连接 `RobotCar-ESP32S3`，密码 `robotcar123`；App连接 `192.168.4.1:3333`。

相机调试版使用方法见[视觉调试说明](vision_debug/README.md)，与下述调试固件协议一致。

## 使用顺序

1. 上电后STM32不自动移动电机或输出舵机角度。手动把R/Z放到约定的物理零点，填写“零点设置时底座PWM脉宽”（500～2500µs，默认1000µs），再点“确认R/Z零点并设置底座”。这一步建立R/Z软件零点，同时把底座PWM设为填写脉宽、夹爪设15°、转盘设0°，不执行R/Z机械回零。底座PWM脉宽会保存在手机，下次打开沿用；它是舵机输出脉宽，不是额外角度偏移。
2. 需要视觉校准时，先把车放到该区附近，在“视觉校准”选择原料、粗加工、暂存空环或堆叠物块。点击完整校准，或分开执行中心、平行校准。
3. 在“三区机械臂”选择区域、任务、左/中/右工位和车载槽位0/120/240°，编辑R、Z、底座PWM脉宽及RPM。
4. “保存参数”按**区域＋任务＋工位**分别保存在手机，退出再打开仍可使用；不同槽位共用当前工位姿态。参数不会自动修改v2代码。“v2默认值”只载入默认姿态，保存后才持久保存。
5. “只到此姿态”执行R/Z/底座到位，不开合夹爪；“执行一次”完成一次抓回车载槽位或从车载槽位放到工位，不按二维码循环三件，也不等待颜色或靠近判断。
6. 做完机械臂动作后，点“收臂并去校准”：先抬升收臂，再恢复平行校准前的航向，最后撤销左右、前后位移。校准记录存在时不接受普通底盘移动，避免破坏返回坐标。

选择车载槽位后，点击“展开车载槽位××°设置”，可分别编辑该槽位的R、Z、底座PWM脉宽，点击“保存槽位参数”持久保存。三个槽位各自独立保存，跨区域共用；默认R=15mm、Z=-10mm、底座833µs。抓取回槽时放入该姿态，从槽位取料放到工位时也使用同一姿态；速度沿用当前工位动作的RPM。槽位姿态与左/中/右工位姿态分开保存，修改后下次单次动作即采用编辑值。

R界面单位为mm，支持0.1mm；Z为mm；底座为µs，夹爪/转盘为度。R/Z是相对软件零点的绝对目标。**堆叠Z填写最终放置高度**：默认值已比普通放置高60mm，STM32不会再加一次。

“停止全部”可以中断运动、IMU或视觉等待；主动断开或ESP确认连接丢失也会发停止。停止或动作失败后逻辑位置不再可信，需要重新放回物理零点并确认。界面的姿态是软件记录/PWM指令角度，不是读取机械实际位置。

## 三区动作与校准

| 区域 | 可调试任务 | 校准 |
|---|---|---|
| 原料区 | 抓取回槽；各工位姿态可分别编辑 | 单物块粗调/搜索，然后中心精调 |
| 粗加工区 | 放置、抓取回槽 | 中心精调，然后平行校准 |
| 暂存区 | 暂存放置、抓取回槽、堆叠放置 | 空环用RING，堆叠下层物块用OCCUPIED；先中心后平行 |

校准算法采用当前v2：图像中心 `(256,160)`，不加额外中心偏移；中心精调最多修正3次，平行最多修正3次。原料粗调识别成功后固定前后100mm、左右5mm；明确NONE后按起点相对前100、后100、左50、右50mm搜索。其他区不粗调。无视觉回复时继续等待，停止按钮可退出。

原料任务填写三色编号；堆叠填写**下层左→中→右**的颜色编号，便于只看到两个颜色时推算第三个工位。粗加工和暂存空环以中环定位。平行校准需要先完成同一区域中心校准。

单次抓取：选择转盘槽位 → 张爪 → R=11mm/Z=0/工位底座脉宽 → 目标R/Z → 闭爪 → 保持R先升至Z=0 → 沿原方向收至R=11mm → 转向车载槽位上方 → 按该槽位设置的R/Z/底座PWM脉宽放下 → 升至Z=0。原料任务最后底座归1500µs，其他区保持该槽位底座PWM脉宽。

单次放置：选择转盘槽位 → 到车载槽上方 → 张爪下降 → 闭爪并抬升 → 到目标上方 → 下降至目标Z → 张爪 → 升至Z=0 → 沿工位方向收至R=11mm。

## 代码入口

- `application/.../DebugPanel.kt`：调试界面、按工位保存参数。
- `application/.../DebugSettings.kt`：v2姿态默认值及单位换算。
- `esp32s3/hello_world/main/robot_remote_main.c`：TCP与UART透明转发。
- `stm32h743/zhukong/App/Src/debug_control.c`：单次动作和停止入口。
- `stm32h743/zhukong/App/Src/debug_alignment.c`：v2校准及逆序去校准。
- `stm32h743/zhukong/App/Src/motion_control.c`：v2运动方式，加可取消等待。
- `stm32h743/zhukong/App/Inc/robot_config.h`：调试固件校准、速度、传动和旧命令使用的默认槽位参数；新版App逐次发送自定义槽位姿态。
- `shared/debug_protocol.h`：调试命令格式。

STM32的CMake直接引用v2电机、IMU、舵机硬件驱动和视觉协议头，编译时需保留同级 `yundong_partv2`。旧v1的Core业务文件、ESP自动任务和历史协议文档保留用于追溯，不在当前STM32/ESP活动构建中；旧App流程页面也不再有入口。

## 接线与编译

| 设备 | STM32 | 对端 | 波特率 |
|---|---|---|---|
| ESP | UART5 PB13 TX / PB12 RX | ESP GPIO18 RX / GPIO17 TX，共地 | 115200 |
| MaixCAM | UART4 PA0 TX / PA1 RX | UART2 B1 RX / B0 TX，共地 | 115200 |
| 底盘驱动 | USART1 PB14 TX / PB15 RX | 现有底盘总线，ID1左前、2右前、3右后、4左后 | 115200 |
| 伸缩/升降 | USART2 PA2 TX / PA3 RX | 现有机械臂总线，伸缩ID2、升降ID1 | 115200 |
| IMU | USART3 PB10 TX / PB11 RX | JY901S RX / TX | 9600 |

舵机：夹爪PC8/TIM3_CH3，底座PC6/TIM3_CH1，转盘PA8/TIM1_CH1。TIM1/TIM3均为1µs计数、20ms周期，已同步更新IOC。

STM32：在VS Code打开 `stm32h743/zhukong`，运行“STM32: Build Debug”；F5选择“STM32 · v1单次调试（App控制）”。也可在该目录执行 `cmake --preset Debug`、`cmake --build --preset Debug`。

Android：打开 `application`，构建 `app`；或执行 `./gradlew.bat :app:assembleDebug`。

ESP：ESP-IDF环境进入 `esp32s3/hello_world`，执行 `idf.py build`、`idf.py -p COM实际端口 flash`。不要使用旧 `build_autonomous` 产物。

本地逻辑验证：根目录执行 `python -B yundong_part/tests/run_debug_tests.py`；App执行 `:app:testDebugUnitTest`。构建与模拟验证不替代实车位置参数确认。
