# new_dart_rack · RoboMaster 飞镖架下位机

本工程由 JASONZZ 基于达妙 H7 开发板和 `Code_Framework_DM-MC02` 框架开发，使用 **STM32H723VGTx、STM32 HAL 和 FreeRTOS**。主控接收遥控器与视觉上位机数据，通过 CAN、串口和 PWM 管理镖架机构。

> [!WARNING]
> **上电或复位后，即使没有遥控帧，执行机构也可能动作。** [LOAD_Init()](code_framework%20v1.1/User/APP/load_task.c) 会给三只总线舵机依次提交位置 0、时长 1000 ms 的请求，并尝试使能两台 J4310。[SHOOT_task()](code_framework%20v1.1/User/APP/shoot_task.c) 也会在检查遥控器前设置扳机舵机初始位置。
>
> 首次调试时请卸下飞镖、释放机构储能并断开执行机构动力，只给主控和必要的通信模块供电。右拨杆下档、遥控超时和调试器暂停都不能作为整机急停。

## 快速开始

1. 用 Keil MDK 打开 [CtrlBoard-H7_IMU.uvprojx](code_framework%20v1.1/MDK-ARM/CtrlBoard-H7_IMU.uvprojx)，选择目标 `CtrlBoard-H7_IMU`。工程记录的工具链是 Arm Compiler **6.16**，器件包为 `Keil.STM32H7xx_DFP 4.1.3`。
2. 执行 **Rebuild all target files**，检查编译和链接结果。本次构建的 `.axf`、`.hex` 应位于 `code_framework v1.1/MDK-ARM/CtrlBoard-H7_IMU/`。仓库里已有历史产物，使用前核对生成时间。
3. 在隔离执行机构动力的条件下，先确认程序能走到 `osKernelStart()`，再用 Keil Watch 检查遥控、视觉和电机反馈。下方的[排查表](#常见问题)列出了可直接观察的变量。

**其他开发环境**

- VS Code / EIDE 可打开 [工作区](code_framework%20v1.1/CtrlBoard-H7_IMU.code-workspace)。当前 [EIDE 工程](code_framework%20v1.1/.eide/eide.yml) 的 APP 文件列表缺少 `User/APP/load_task.c`，Keil 工程已包含该文件。用 EIDE 构建前先补入该源文件，避免链接时找不到 `LOAD_task` 等符号。
- [flash.bat](code_framework%20v1.1/flash.bat) 写死了本机的 J-Link 路径。[flash.jlink](code_framework%20v1.1/flash.jlink) 读取 `build/CtrlBoard-H7_IMU/CtrlBoard-H7_IMU.hex`，与 Keil 输出目录不同。脚本会复位并运行固件，使用前务必核对文件路径和硬件状态。

## 从哪里读代码

下图按当前任务和回调的实际调用关系绘制。箭头表示数据流向。

```mermaid
flowchart LR
    RC["遥控器 · UART5"] --> R["remote_ctrl"]
    R --> S["SHOOT_task"]
    R --> L["LOAD_task"]
    S <-->|CAN1| M["四台 M3508"]
    S -->|PWM| T["扳机舵机"]
    L <-->|USART10| U["三只总线舵机"]
    L <-->|CAN2 使能与反馈| D["两台 J4310"]
    PC["上位机 · USART1"] --> P["PC_Comm 校验与解析"]
    P --> V["rm_vision · 当前仅接收"]
    IMU["BMI088 · SPI2"] --> I["INS_task"]
```

[main.c](code_framework%20v1.1/Core/Src/main.c) 初始化外设、PWM 和串口，等待 [SYS_DELAY_START_TIME](code_framework%20v1.1/User/Config/user_sys_config.h)（默认 5000 ms），随后反复尝试初始化 BMI088。成功后开启两路可控电源，配置电机和 FDCAN，最后创建任务并启动调度器。

[freertos.c](code_framework%20v1.1/Core/Src/freertos.c) 实际创建以下四个线程。表中的延时取自各自循环中的 `osDelay()`，实际周期还包含执行和调度时间。

| 线程 | 循环延时 | 职责与源码 |
| --- | ---: | --- |
| `defaultTask` | 1 ms | 启动 USB Device，接收回调负责[调试回显](code_framework%20v1.1/User/Bsp/bsp_usb.c) |
| `INS_TASK` | 1 ms | [INS_task.c](code_framework%20v1.1/User/APP/INS_task.c) 读取 BMI088 加速度和角速度，更新姿态 |
| `SHOOT_TASK` | 10 ms | [shoot_task.c](code_framework%20v1.1/User/APP/shoot_task.c) 管理双传送带、丝杆、Yaw 和扳机 PWM，统一发送四路 M3508 电流 |
| `LOAD_TASK` | 1 ms | [load_task.c](code_framework%20v1.1/User/APP/load_task.c) 处理三只总线舵机的请求与反馈，并初始化两台 J4310 |

**视觉接收与 Yaw 控制分开运行。** [aim_task.c](code_framework%20v1.1/User/APP/aim_task.c) 保留了读取视觉方向的旧逻辑，当前没有创建 `AIM_TASK`。实际运行的 `SHOOT_Yaw_Update()` 从遥控器 `ch[2]` 取目标值。看到视觉收帧计数增加，只能确认接收链路工作。

## 硬件接口

引脚按 MCU 端标注。串口和 CAN 的配置分别见 [usart.c](code_framework%20v1.1/Core/Src/usart.c)、[bsp_uart.c](code_framework%20v1.1/User/Bsp/bsp_uart.c) 和 [fdcan.c](code_framework%20v1.1/Core/Src/fdcan.c)。

| 接口 | MCU 引脚 | 当前用途 |
| --- | --- | --- |
| UART5 | PD2 RX | 遥控接收，100000、8E2，工程按 18 字节一帧解析 |
| USART1 | PA9 TX、PA10 RX | 视觉下行，3.3 V TTL，115200、8N1，由 BSP 单独初始化 |
| USART10 | PE3 TX、PE2 RX | 三只总线舵机，115200、8N1，ID 1～3 |
| USART2 | PD5 TX、PD6 RX、PD4 DE | 宇树 RS485 接口，4000000、8N1，保留反馈解析 |
| FDCAN1 | PD1 TX、PD0 RX | 四台 M3508，共用控制帧 `0x200`，反馈 `0x201`～`0x204` |
| FDCAN2 | PB6 TX、PB5 RX | 两台 DM-J4310，MIT 模式，配置的发送 ID 为 `0x01/0x02`，反馈 ID 为 `0x11/0x12` |
| FDCAN3 | PD13 TX、PD12 RX | 已初始化，当前镖架主控制流程未使用 |
| TIM1 CH1 | PE9 | [扳机舵机 PWM](code_framework%20v1.1/Core/Src/tim.c) |
| USB CDC | PA11、PA12 | 调试回显，视觉数据走 USART1 |

原作者曾遇到板上 CAN 接口与预期编号不一致的情况。接线前请结合板卡版本、原理图和实际收到的反馈 ID 确认总线。表中 TX/RX 是 MCU 到收发器的信号，不能据此推断外部 CAN_H/CAN_L 需要对调。

## 从输入到执行

### 遥控器与 CAN1

UART5 通过 DMA 双缓冲接收。空闲中断回调检查长度后，[SBUS_TO_RC()](code_framework%20v1.1/User/Devices/Remote_Control/Remote_Control.c) 解包到 `remote_ctrl`，记录接收时间。任务读取这些字段，再由 [DJI_Motor_ctrl()](code_framework%20v1.1/User/Devices/DJI_Motor/DJI_Motor.c) 将四路电流打包发送。[bsp_can.c](code_framework%20v1.1/User/Bsp/bsp_can.c) 根据反馈 ID 更新对应的电机状态。

| 输入 | 当前逻辑 |
| --- | --- |
| 左拨杆 `s[0]` | `trigger()` 更新扳机 PWM。下档设置初始位置，中档设置动作后位置，上档保持上次设置 |
| 右拨杆 `s[1]` | 控制 ID 1、2 的传送带。中档运行 `fire()` 状态机，上档将目标速度清零，下档将这两路电流清零 |
| `ch[1]` | 控制 ID 3 丝杆。仅在 `launch_step` 为空闲、遥控与电机反馈均有效时允许手动控制 |
| `ch[2]` | 控制 ID 4 的 Yaw。独立于传送带的拨杆分支更新 |
| 右拨杆上档与拨轮 `ch[4]` | 拨轮进入 `ch[4] < -330` 区间时，按 ID 1 → 2 → 3 循环提交单只总线舵机请求。持续停留在区间内不会重复触发 |

**超时的作用范围**　遥控帧超过 100 ms 未更新时，`SHOOT_task()` 复位传送带流程并发送四路零电流。丝杆和 Yaw 各自还检查 50 ms 的反馈时限。遥控超时分支会跳过 `trigger()`，不会主动复位扳机 PWM。`LOAD_task()` 的拨轮判断也没有调用 `Remote_Has_Fresh_Frame()`。

### 装填与舵机

- **USART10**　`LOAD_Servo_Process()` 依次处理同步请求、单只舵机请求和空闲时的位置轮询。首次单只运动前会配置模式和扭矩。空闲时每隔约 40 ms 轮询下一只，`LOAD_Servo_GetStatus()` 按 300 ms 的反馈时限判断在线状态。
- **CAN2**　已实现 J4310 初始化、使能和反馈分发。当前主循环没有调用 `LOAD_Apply_Output()`、`LOAD_At_Target()` 或 `LOAD_All_Online()`，也没有完成从使能到运动、到位和故障的状态切换。
- **联动进度**　[load_task.h](code_framework%20v1.1/User/APP/load_task.h) 记录了计划中的 `LOAD_Request()`、`LOAD_Is_Done()` 和 `LOAD_Abort()` 握手。当前 `shoot_task.c` 尚未调用这些接口。头文件中关于上电不动作的描述与 `LOAD_Init()` 有出入。

### 视觉协议与身份认证

上位机通过 USART1 单向发送数据。串口中断将字节交给 `RM_Comm_Feed()`，解析器按帧头、长度、CRC8 和 CRC16 校验，再按命令 ID 与负载长度分发。详见[协议定义](code_framework%20v1.1/User/Devices/PC_Comm/PC_Comm.h)和[解析实现](code_framework%20v1.1/User/Devices/PC_Comm/PC_Comm.c)。

| 字段顺序 | 长度 | 说明 |
| --- | ---: | --- |
| `sof / data_length / seq / crc8` | 5 字节 | 帧头 `0xA0`，长度只计算负载，CRC8 覆盖前 4 字节 |
| `cmd_id` | 2 字节 | 当前只分发 `0x00A1` |
| `flag / yaw` | 5 字节 | 只保存方向标记，忽略后面的浮点角度 |
| `crc16` | 2 字节 | 覆盖此前全部字节。长度、命令 ID 和 CRC16 均按小端序解析 |

解析成功后更新内存中的 `rm_vision`。读取函数 `RM_Vision_GetFlag()` 在未收到有效帧、超过 100 ms 或方向值未知时返回居中。CRC 校验失败或负载超长会增加 `err_cnt` 并重新寻找帧头。CRC 通过但命令 ID 不匹配或视觉负载长度不等于 5 时，解析器直接忽略该帧，两个计数都不会增加。

在当前下位机应用中，未发现账号登录、密码或 API 密钥存储，也没有访问令牌的签发、刷新、撤销流程。固件根据接口、帧格式、校验值和接收时间处理数据。CRC 用于检测传输错误，CAN ID 用于分发消息，两者都无法证明发送方身份。视觉解析器没有检查 `seq` 是否重复或递增。遥控器与接收机之间的无线配对机制不在这份固件中。

## 常见问题

| 现象 | 建议检查 |
| --- | --- |
| 上电后任务没有运行 | 先等默认 5 秒延时结束。若仍未进入调度器，检查 `main.c` 是否一直停在 `BMI088_init()` 重试循环，核对 SPI2 和 IMU 供电 |
| 遥控器没有数据 | 观察 `SBUS_MultiRx_Buf`、`remote_rx_seen`、`remote_last_rx_ms` 和 `remote_ctrl.rc`。核对 UART5、DMA、空闲中断与 18 字节长度。原作者曾在调整 PWM、PS2 配置后遇到此问题，可在隔离动力后重新上电复查 |
| 视觉有字节却没有有效帧 | 查看 `Vision_Uart_Ready`、`Vision_Rx_Isr_Cnt`、`rm_vision.rx_cnt` 和 `rm_vision.err_cnt`。字节计数不动先查串口，有字节再查帧头、长度、CRC 和命令 ID |
| 舵机无反馈 | 查看 `LOAD_Servo_RxStartFailures` 和 `LOAD_Servo_Debug`。比较 `tx_started`、`tx_done`、`rx_bytes`、`rx_frames`、`rx_rejected_frames`，区分发送、接收与协议问题 |
| 丝杆手动控制无响应 | 检查 `launch_step`、`shoot_screw_rx_seen` 及反馈时间。回位完成时可能仍停留在 `LAUNCH_BACK`，故障时停留在 `LAUNCH_STEP_FAULT`，两者都会让 `FIRE_Is_Busy()` 返回真 |

## CubeMX 再生成与维护

1. 先保存工作区改动，再打开 [CtrlBoard-H7_IMU.ioc](code_framework%20v1.1/CtrlBoard-H7_IMU.ioc)。该文件记录的 CubeMX 版本为 6.10.0。
2. 生成后对比 `main.c`、`freertos.c`、串口中断和工程源文件列表。`.ioc` 仍列有 `AIM_TASK`，请核对是否意外恢复旧任务。USART1 已由 BSP 管理，避免重复定义中断函数。
3. 若 CubeMX 覆盖了 FreeRTOS 移植层，在仓库根目录运行 [fix_freertos_port.bat](fix_freertos_port.bat)。脚本先备份原文件，再用 [rtos](rtos/) 中的 `port.c`、`portmacro.h` 覆盖 `portable/RVDS/ARM_CM4F` 下的同名文件，并检查 AC6 浮点宏。
4. 在 Keil 中全量重编译，重新检查任务创建、UART5 接收和 USB 枚举。不要直接沿用旧的 HEX 文件。

### 历史记录

- 2026-09-02，初代 H7 工程完成扳机控制。2026-09-12，开始调试 CAN 通信。
- 原 README 提到行程变量可能溢出。当前 `fire_distance` 和 `SHOOT_Motor[].Data.Angle` 均为 `float`，后续长时间运行测试应关注累计角度精度与回位基准。
- [CAN 改造规划](code_framework%20v1.1/Docs/CAN1_4x3508_Refactor_Plan.md) 保留了历史架构与设计目标。确认现有功能时，先看 `freertos.c` 创建了哪些线程，再沿任务循环和中断回调追踪实际调用。
