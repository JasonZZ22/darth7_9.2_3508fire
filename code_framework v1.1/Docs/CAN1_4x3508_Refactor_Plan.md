# CAN1 四路 3508 + CAN2 两路 4310 控制链路改造规划

| 项目 | 内容 |
|---|---|
| 版本 | v1.0 |
| 日期 | 2026-11-14 |
| 适用工程 | CtrlBoard-H7_IMU / new_dart_rack |
| 状态 | 待评审、待实施 |
| 目标读者 | 飞镖下位机维护者 |

---

## 1. 背景与目标

### 1.1 现状

| 总线 | 电机 | 控制帧 | 反馈帧 | 控制任务 |
|---|---|---|---|---|
| CAN1 | 3508 ×3：拉簧 ×2 + 丝杆/扳机 ×1 | `0x200` | `0x201~0x203` | `shoot_task` |
| CAN2 | GM6020 ×1：yaw（拨码 ID=2） | `0x1FE` | `0x206` | `aim_task` |

`0x200` 控制帧的 8 字节按电调 ID 1~4 依次分成 4 个 int16（`DJI_Motor.c:41-48`），天然支持一帧控制 4 台 3508。当前 `SHOOT_MOTOR_NUM=3`，第 4 个槽位闲置；yaw 仍是 CAN2 上的 6020，独立收发。

### 1.2 目标

1. 4 台 3508 全部挂 CAN1，共用一条 `0x200` 控制帧：

   | 槽位 | 电机 | 电调 ID | 反馈 ID | 帧内字节 |
   |---|---|---|---|---|
   | 0 | 拉簧左 | 1 | `0x201` | 0-1 |
   | 1 | 拉簧右 | 2 | `0x202` | 2-3 |
   | 2 | 丝杆/扳机 | 3 | `0x203` | 4-5 |
   | 3 | yaw（6020 → 3508） | 4 | `0x204` | 6-7 |

2. CAN2 留给两台 4310 做装填。本次只预留接收分发、状态和故障入口，**具体 ID、模式、使能、动作由使用者后续接入**。

3. 把电机控制链路改造成：
   - 一个共享的 CAN1 电机表；
   - 一个唯一的 `0x200` 发送者；
   - 控制模块只负责算电流，不负责发帧；
   - 每台电机有反馈新鲜度和输出使能门。

### 1.3 非目标

- 不改 PID 算法本身；
- 不改归位/拉簧/回位状态机的总体流程；
- 不改 DM_Motor 驱动的协议实现；
- 不实现装填动作的控制策略。

---

## 2. 现状问题清单

严重度：P0 = 会造成实机异常/失控；P1 = 隐患；P2 = 可维护性。

| # | 严重度 | 问题 | 位置 |
|---|---|---|---|
| 1 | P0 | `cut_power()` 清完目标后，同一轮速度环仍会重写电流，实际是刹车不是断电 | `shoot_task.c:225-239`、`296` |
| 2 | P0 | 发射侧没有反馈新鲜度保护，断帧后会拿冻结的速度继续闭环 | `shoot_task.c:296`、`bsp_can.c:230` |
| 3 | P0 | 电机类型在任务里初始化，而 CAN 已在任务启动前开始接收；先到的反馈会按默认 `DJI_GM6020` 类型累加角度 | `main.c:134`、`shoot_task.c:189/246` |
| 4 | P0 | yaw 换到 CAN1 后，`cut_power()` 里的 `SHOOT_Motor[3]` 会清掉 aim 写的 yaw 电流 | `shoot_task.c:238` |
| 5 | P0 | `HAL_FDCAN_GetRxMessage` 返回值未检查，失败时全 0 缓冲会被当成有效帧解析 | `bsp_can.c:221/249/277` |
| 6 | P1 | CAN1 RX FIFO 只有 4 个元素，4 台 3508 × 1kHz 只够 1ms，容易溢出丢反馈 | `fdcan.c:59` |
| 7 | P1 | 归位只判低转速，无最大持续时间；一台停、一台转时可能永远停在归位态 | `shoot_task.c:520-567` |
| 8 | P1 | 拉簧距离、驻留、回位终点只看 `SHOOT_Motor[1].Angle`，单侧打滑/反馈异常无法发现 | `shoot_task.c:415/578/666` |
| 9 | P1 | `fire_distance` 在 `LAUNCH_STEP_DONE` 才记录，距堵转判定已过一个周期，弹簧可能已把皮带拉回 | `shoot_task.c:556/578` |
| 10 | P2 | `canx_send_data()` 无论 HAL 是否成功都返回 0，发送失败无法诊断 | `bsp_can.c:170-201` |
| 11 | P2 | 实际控制周期是 11ms（`DJI_Motor_ctrl` 内 delay 1 + 外层 delay 10），注释与状态机按 10ms 设计 | `shoot_task.c:305-306` |
| 12 | P2 | PID 清零代码重复 4 处 | `shoot_task.c:232/379/445/598` |
| 13 | P2 | `SHOOT_TEST_SPEED`、`SHOOT_MOTOR_NUM` 命名与实际语义不符 | `shoot_task.c:13/16` |
| 14 | P2 | `FIRE_Is_Homing()` 已实现但无人调用，正好可用于装填互锁 | `shoot_task.c:475` |
| 15 | P2 | `AutoRetransmission = DISABLE`，发送失败/无 ACK 的帧直接丢，未统计 | `fdcan.c:45` |

---

## 3. 目标架构

```
                    ┌─────────────────────────────┐
                    │        CAN1_Motor            │
                    │  CAN1_Motor[4] 唯一数据源     │
                    │  rx_tick[] / cmd_tick[]      │
                    │  SetCurrent / Tx / IsOnline  │
                    └──────────▲──────────┬────────┘
                               │写电流     │发 0x200
             ┌─────────────────┴──┐   ┌───▼──────────────┐
             │  shoot_task        │   │  CAN1_Tx_Task    │
             │  状态机 + PID      │   │  固定周期唯一发送  │
             │  slot 0/1/2        │   └──────────────────┘
             └────────────────────┘
             ┌────────────────────┐
             │  aim_task          │
             │  yaw 命令仲裁 + PID │
             │  slot 3            │
             └────────────────────┘

             ┌────────────────────┐
             │  load_task         │
             │  CAN2 两路 4310    │
             └────────────────────┘
```

### 3.1 设计决策

| 编号 | 决策 | 理由 |
|---|---|---|
| D1 | CAN1 四台电机放在一个共享数组 `CAN1_Motor[4]` | 一条帧、一个数据源，避免两个模块各自持有数组 |
| D2 | 只有 `CAN1_Tx_Task` 调用发送函数 | 避免双发、周期不一致、组帧快照撕裂 |
| D3 | 电机结构在 `FDCAN1_Config()` 之前初始化 | 第一帧反馈进来时 `Motor_Type` 已经是 `DJI_M3508` |
| D4 | 停止分三态：COAST / BRAKE / RUN | “目标为 0”和“禁止输出”是两件事 |
| D5 | 每槽位记录 RX 时间戳，超时零电流 | 断帧不能继续拿冻结速度闭环 |
| D6 | 双侧位置用“方向归一化 + 归位基准”比较 | 镜像电机 Angle 反号，且各自从 0 开始 |
| D7 | 发送失败、RX FIFO 溢出、bus-off 计入故障诊断 | 总线问题要能看见 |

---

## 4. 模块设计

### 4.1 新增 `User/Devices/DJI_Motor/CAN1_Motor.c/.h`

该目录已在 Keil/EIDE 的 include path 中，头文件不需要改工程配置；`.c` 需要加入工程。

```c
/* CAN1_Motor.h */
#ifndef __CAN1_MOTOR_H
#define __CAN1_MOTOR_H

#include "DJI_Motor.h"

/* 槽位 = 反馈ID - 0x201 = 电调ID - 1 */
#define MOTOR_BELT_L      0u
#define MOTOR_BELT_R      1u
#define MOTOR_TRIGGER     2u
#define MOTOR_YAW         3u
#define MOTOR_NUM_CAN1    4u

#define CAN1_RX_TIMEOUT_MS   50u   /* 反馈超时 */
#define CAN1_CMD_TIMEOUT_MS  30u   /* 命令超时：控制任务挂死时自动归零 */

/* 初始化：必须在 FDCAN1_Config() 之前调用 */
void    CAN1_Motor_Init(void);

/* 控制模块写电流（会刷新该槽位的命令时间戳） */
void    CAN1_Motor_SetCurrent(uint8_t slot, int16_t current);

/* 状态机/控制模块读反馈 */
DJI_Motor_Info_Typedef *CAN1_Motor_Get(uint8_t slot);
uint8_t CAN1_Motor_IsOnline(uint8_t slot);   /* Initlized 且反馈未超时 */

/* CAN 中断里调用：更新反馈 + 刷新 RX 时间戳 */
void    CAN1_Motor_RxUpdate(uint8_t slot, uint8_t *data, uint32_t len);

/* 唯一发送入口：组 0x200 帧并发送，返回 HAL 状态 */
HAL_StatusTypeDef CAN1_Motor_Tx(void);

#endif
```

实现要点：

```c
DJI_Motor_Info_Typedef CAN1_Motor[MOTOR_NUM_CAN1];

static volatile uint32_t can1_rx_tick[MOTOR_NUM_CAN1];
static uint32_t          can1_cmd_tick[MOTOR_NUM_CAN1];

void CAN1_Motor_Init(void)
{
    uint8_t i;
    for (i = 0; i < MOTOR_NUM_CAN1; i++)
    {
        CAN1_Motor[i].Motor_Type          = DJI_M3508;
        CAN1_Motor[i].ID_Set.TxIdentifier = 0x200;
        CAN1_Motor[i].ID_Set.RxIdentifier = 0x201 + i;
        CAN1_Motor[i].Data.SET_Current    = 0;
        can1_rx_tick[i]  = 0;
        can1_cmd_tick[i] = 0;
    }
}

void CAN1_Motor_SetCurrent(uint8_t slot, int16_t current)
{
    if (slot >= MOTOR_NUM_CAN1) return;
    CAN1_Motor[slot].Data.SET_Current = current;
    can1_cmd_tick[slot] = osKernelSysTick();
}

void CAN1_Motor_RxUpdate(uint8_t slot, uint8_t *data, uint32_t len)
{
    if (slot >= MOTOR_NUM_CAN1) return;
    DJI_Motor_Info_Update(&CAN1_Motor[slot], data, len);
    can1_rx_tick[slot] = osKernelSysTick();
}

uint8_t CAN1_Motor_IsOnline(uint8_t slot)
{
    if (slot >= MOTOR_NUM_CAN1) return 0;
    if (!CAN1_Motor[slot].Data.Initlized) return 0;
    return ((osKernelSysTick() - can1_rx_tick[slot]) < CAN1_RX_TIMEOUT_MS) ? 1 : 0;
}

HAL_StatusTypeDef CAN1_Motor_Tx(void)
{
    uint8_t  data[8];
    uint8_t  i;
    uint32_t now = osKernelSysTick();
    int16_t  cur;

    for (i = 0; i < MOTOR_NUM_CAN1; i++)
    {
        cur = CAN1_Motor[i].Data.SET_Current;
        /* 控制任务超过 30ms 没刷新该槽位 -> 归零，防止挂死后一直出电流 */
        if ((uint32_t)(now - can1_cmd_tick[i]) > CAN1_CMD_TIMEOUT_MS)
            cur = 0;
        data[2 * i]     = (uint8_t)((cur >> 8) & 0xFF);
        data[2 * i + 1] = (uint8_t)(cur & 0xFF);
    }
    return canx_send_data(&hfdcan1, 0x200, data, 8);
}
```

注意：`DJI_Motor_Info_Update` 目前只接受 `FDCAN_DLC_BYTES_8`，长度不符会直接返回，不会破坏数据。

### 4.2 `bsp_can.c` 的接收分发

CAN1 部分（替换 `SHOOT_Motor` 相关）：

```c
case 0x201: CAN1_Motor_RxUpdate(MOTOR_BELT_L,  g_Can1RxData, RxHeader1.DataLength); break;
case 0x202: CAN1_Motor_RxUpdate(MOTOR_BELT_R,  g_Can1RxData, RxHeader1.DataLength); break;
case 0x203: CAN1_Motor_RxUpdate(MOTOR_TRIGGER, g_Can1RxData, RxHeader1.DataLength); break;
case 0x204: CAN1_Motor_RxUpdate(MOTOR_YAW,     g_Can1RxData, RxHeader1.DataLength); break;
```

同时：

1. 每次 `HAL_FDCAN_GetRxMessage` 检查返回值，失败直接 `return`，不要把 memset 后的全 0 当有效帧。
2. 删除 `extern DJI_Motor_Info_Typedef SHOOT_Motor[4];`。
3. CAN2 的 `0x206`（6020）在 Phase 2 删除。

### 4.3 `shoot_task.c` 调整

1. 删除 `SHOOT_Motor[4]` 定义和 `SHOOT_Fire_Init()`；初始化统一由 `CAN1_Motor_Init()` 负责。
2. `SHOOT_MOTOR_NUM` → `SHOOT_CTRL_MOTOR_NUM = 3`（只表示 shoot 控制的三台，不是帧槽位数）。
3. 所有 `SHOOT_Motor[i]` → `CAN1_Motor[...]`，用 `MOTOR_BELT_L/R`、`MOTOR_TRIGGER` 命名。
4. 删除 `cut_power()` 里的 `SHOOT_Motor[3].Data.SET_Current = 0;`。
5. 速度环输出改为 `CAN1_Motor_SetCurrent(slot, cur)`，不再调用 `DJI_Motor_ctrl`。
6. 增加 COAST/BRAKE/RUN 三态（见 4.6）。
7. 增加 `FIRE_Pid_Reset(PidTypedef *)` 统一清零。
8. 归位、拉簧、回位增加超时和双侧位置差检查。

### 4.4 `aim_task.c` 调整（Phase 2）

1. 删除 `AIM_Motor[4]`、`AIM_Init()`、`AIM_CAN_TX_ID`、`AIM_CAN_RX_ID`、`AIM_MOTOR_SLOT`。
2. 统一用：

```c
#define YAW_MOTOR   (&CAN1_Motor[MOTOR_YAW])
```

3. 删除 `DJI_Motor_ctrl(AIM_Motor, &hfdcan2, 0);`，yaw 电流改为 `CAN1_Motor_SetCurrent(MOTOR_YAW, ...)`。
4. 反馈看门狗改用 `CAN1_Motor_IsOnline(MOTOR_YAW)`。
5. 按 3508 量纲重设速度/电流参数（见第 6 节）。
6. 保留遥控/视觉仲裁、堵转闭锁、使能门逻辑。

### 4.5 `load_task.c/.h` 预留（Phase 4）

```c
/* load_task.h */
void    LOAD_Init(void);
void    LOAD_task(void);
uint8_t LOAD_Is_Busy(void);
void    LOAD_Request(uint8_t shots);
void    LOAD_Rx_Notify(uint8_t idx);
```

`bsp_can.c` 的 FIFO1 回调为两台 4310 加反馈分发；`freertos.c` 创建任务；Keil/EIDE 加源文件。具体 ID、模式、使能、动作由使用者确定。

若为达妙 DM-J4310：

- 反馈 ID 是 **Master ID**，不是电机 ID，`case` 要按实际 Master ID 填；
- 需要先发使能帧；
- MIT 模式通常要求较高指令频率，100Hz 是否触发通讯超时要实测；
- `DM_Motor_Ctrl` 的 MIT 分支目前固定使用 J4310 量程，接 4310 正好，但以后接别的型号要注意。

### 4.6 三态停止语义

| 模式 | 电流输出 | PID | 用途 |
|---|---|---|---|
| COAST | 恒 0 | 不跑，清状态 | 下档急停、故障、真断电 |
| BRAKE | 目标 0，跑 PID | 跑 | 回位完成、需要主动刹停 |
| RUN | 目标由状态机给 | 跑 | 正常动作 |

实现建议：在速度环里先判模式，COAST 直接 `CAN1_Motor_SetCurrent(slot, 0)` 并跳过 `PID_Calc`，避免下个周期又被 PID 写回电流。注意 DJI 电调 0 电流 = 滑行，yaw 轴若需要保持位置，应使用位置环或保持电流，而不是 0。

### 4.7 双侧位置校验

镜像安装的两台电机方向系数相反，`Data.Angle` 也是反号的，必须先归一化：

```c
float belt_pos(uint8_t i)
{
    return (float)shoot_motor_dir[i] * CAN1_Motor[MOTOR_BELT_L + i].Data.Angle;
}
```

- 归位撞停时记录 `belt_offset = belt_pos(0) - belt_pos(1)`；
- 之后检查 `fabsf(belt_pos(0) - belt_pos(1) - belt_offset)`；
- 超过阈值并持续 N 个周期 → FAULT。

这个量同时能发现皮带打滑和单侧反馈冻结，比只看一台有效。

### 4.8 初始化顺序

```c
/* main.c USER CODE BEGIN 2 */
CAN1_Motor_Init();       /* 必须在 FDCAN1_Config() 之前 */
FDCAN1_Config();
FDCAN2_Config();
FDCAN3_Config();
```

`FDCAN1_Config()` 内部会 `HAL_FDCAN_Start`，之后中断就可能进来。初始化提前后，第一帧反馈就会按 `DJI_M3508` 的 19:1 减速比累加角度。

---

## 5. 分阶段实施

每个阶段单独提交，便于回滚和台架验证。

### Phase 0｜CAN1 共享数据源与接收链路加固

**改动文件**

- 新增 `User/Devices/DJI_Motor/CAN1_Motor.c/.h`
- `User/Bsp/bsp_can.c`：CAN1 分发改用 `CAN1_Motor_RxUpdate`；检查 `HAL_FDCAN_GetRxMessage` 返回值；删除 `SHOOT_Motor` extern
- `Core/Src/main.c`：`CAN1_Motor_Init()` 前移
- `Core/Src/fdcan.c`（或 `.ioc`）：`RxFifo0ElmtsNbr` 4 → 16，开 FIFO 溢出中断计数
- `User/APP/shoot_task.c`：删除数组定义和 `SHOOT_Fire_Init`；改名/改引用；删除 `cut_power()` 的 `[3]`
- 工程文件：Keil APP/DJI_Motor 组、`.eide/eide.yml` 加 `CAN1_Motor.c`

**验证**

- 四路反馈计数都以约 1kHz 增长；`CAN1_Motor_IsOnline()` 四路都为 1
- `CAN1_Motor[].Motor_Type == DJI_M3508`，上电第一帧后角度增量符合 19:1
- 原有拉簧/丝杆动作不变；yaw 仍走旧 CAN2 6020
- 拔任意一路反馈，对应槽位 `IsOnline` 在 50ms 内变 0

**回滚点**：单独 revert 本阶段即可恢复原 CAN1 行为。

### Phase 1｜CAN1 单一发送入口

**改动文件**

- `freertos.c`：新增 `CAN1_Tx_Task`（建议 `osPriorityAboveNormal`，512 字，10ms）
- `shoot_task.c`：删除 `DJI_Motor_ctrl` 调用，改 `CAN1_Motor_SetCurrent`
- `bsp_can.c`：`canx_send_data()` 返回 HAL 状态
- `CAN1_Motor.c`：`CAN1_Motor_Tx()` 返回状态并累计发送失败

**验证**

- CAN 分析仪/示波器确认 `0x200` 只有一处发送，周期稳定 10ms
- 四路电流与各控制模块的输出一致
- 注释掉 shoot 的写电流后，30ms 内四个槽位自动归零（命令超时保护）
- yaw 仍走旧 CAN2（Phase 2 再迁）

### Phase 2｜yaw 6020 → CAN1 3508

**改动文件**

- 按 4.4 改 `aim_task.c`
- `bsp_can.c`：删除 `0x206` 分发和 `AIM_Motor` extern
- `shoot_task.c`：确认所有 shoot 循环不碰 `MOTOR_YAW`
- `aim_task.c`：按 3508 量纲重设参数、方向和限位

**验证**

- yaw 3508 空载：摇杆方向正确，速度与指令对应，低速不抖
- 断反馈：50ms 内电流归零，恢复后能重新使能（或按定义闭锁）
- 撞机械限位：电流不超过设定，闭锁，反向可解
- 视觉 flag 与手动仲裁仍生效

### Phase 3｜发射侧安全项

**改动文件**：`shoot_task.c`

- 三态停止门（COAST/BRAKE/RUN）
- 归位总超时（建议 5s）
- 拉簧/回位总超时
- 双侧位置差 + `belt_offset`
- `fire_distance` 改在堵转判定瞬间记录
- 反馈丢失 → 零电流 + FAULT 闭锁
- `FIRE_Pid_Reset()` 统一清零

**验证**

- 单侧皮带打滑：N 个周期内进 FAULT
- 单侧反馈冻结：`IsOnline` 先失效；位置差也能兜底
- 超行程：`FIRE_No_Progress` 进 FAULT，电流归零
- 下档：按定义 COAST 或 BRAKE，不再被速度环重写
- 拉簧距离与回位终点与改前一致或更稳

### Phase 4｜CAN2 两路 4310

**改动文件**

- 新增 `User/APP/load_task.c/.h`
- `bsp_can.c`：FIFO1 增加两路 4310 反馈分发
- `freertos.c`：创建 `LOAD_TASK`
- 工程文件：加 `load_task.c`
- 互锁：`fire()` 启动前检查 `LOAD_Is_Busy()`；装填前检查 `FIRE_Is_Homing()`

**验证**

- 两路反馈正常，使能/失能生效
- 指令超时保护符合 DM 手册
- 装填与发射互锁生效

### Phase 5｜总线健康

- `HAL_FDCAN_ErrorStatusCallback`：记录 bus-off / error-passive
- `HAL_FDCAN_GetErrorCounters` 周期采样
- FAQ：`AutoRetransmission` 是否开启（默认 DISABLE，失帧直接丢）
- TX FIFO 满、RX FIFO 溢出计数
- 上位机/调试器可读出这些计数

---

## 6. yaw 3508 参数换算

3508 的反馈速度是**转子 RPM**，输出轴经过 19:1 减速；角度是输出轴角度。6020 是 1:1。原参数不能直接照搬。

| 参数 | 原 6020 值 | 3508 建议 | 说明 |
|---|---|---|---|
| `AIM_SPEED_MAX` | 200 | 200 × 19 ≈ 3800 | 如需同样的输出轴转速 |
| `AIM_VISION_SPEED` | 50 | 50 × 19 ≈ 950 | 按实际视觉速度需求取 |
| `AIM_STALL_RPM` | 8 | 100~200 | 8 转子 RPM 太小，会误判 |
| `AIM_SPD_MAX_OUT` | 12000 | 3000~5000 起步 | 3508 的 16384 约 20A，12000 约 14.6A |
| `AIM_FF_CURR` | 3000 | 500~1000 起步 | 3508 上 3000 约 3.7A |
| `AIM_POS_MAX_OUT` | 120 | ×19 | 若以后接位置环 |
| `AIM_POS_KP` | 2.0 | ×19（量纲变化时） | 目前位置环未接，仅记录 |

`AIM_POS_*` 目前没有接入控制链，暂不影响。方向如果反了，优先改目标符号或加 `AIM_DIR`，不要改速度反馈符号。

---

## 7. 验收标准

1. 空闲时四路 3508 反馈计数都约 1kHz，RX FIFO 溢出计数为 0。
2. 拔任意一台反馈线：对应槽位 50ms 内 `IsOnline=0` 且电流归零，相关动作进 FAULT。
3. `0x200` 帧只有一个发送点，周期 10ms，抖动 < 1ms。
4. 下档后 shoot 三路按定义进入 COAST/BRAKE，yaw 继续由 aim 控制。
5. 归位单侧打滑、单侧反馈冻结，能在设定时间内进 FAULT。
6. yaw 撞限位：电流不超限、闭锁、反向可解。
7. 拉簧距离、驻留、回位终点与改造前一致或更稳。
8. CAN2 两路 4310 的反馈、使能、失能、断电行为符合预期。

---

## 8. 风险与注意事项

1. **不要简单把 `SHOOT_MOTOR_NUM` 从 3 改成 4**。那会让 yaw 进入拉簧任务的清零、限幅、PID 循环。用 `SHOOT_CTRL_MOTOR_NUM=3` + `MOTOR_NUM_CAN1=4` 两个概念分开。
2. **CAN1 的 `0x200` 帧会给总线上所有 ID 1~4 的 3508 发指令**。yaw 未初始化或未使能时，槽位 3 必须是显式 0，不能留随机值。
3. **yaw 3508 的 0 电流是滑行**，不是保持。若机构会被重力/线缆带走，需要位置环或保持电流。
4. **位置差比较必须先乘方向系数**，否则镜像电机的 Angle 天生反号。
5. **修改 `RxFifo0ElmtsNbr` 后让 CubeMX 重算 MessageRAMOffset**，手改容易和 FDCAN2/3 的偏移冲突。
6. **DM-J4310 与 DJI M4310 是两套协议**，接 CAN2 前先确认型号；本规划按达妙 DM 预留。
7. **每个阶段单独提交**，Phase 0/1 不动控制参数，风险最低；Phase 2 之后再动 yaw 参数。

---

## 9. 附录：改动文件索引

| 文件 | Phase | 改动 |
|---|---|---|
| `User/Devices/DJI_Motor/CAN1_Motor.c/.h` | 0 | 新增：共享数组、初始化、收发、在线检测 |
| `User/Bsp/bsp_can.c` | 0/1/2/4 | RX 分发、返回值检查、发送状态、4310 分发 |
| `User/Bsp/bsp_can.h` | 0/1 | 发送接口返回值 |
| `Core/Src/main.c` | 0 | `CAN1_Motor_Init()` 前移 |
| `Core/Src/fdcan.c` / `.ioc` | 0 | RX FIFO 深度、溢出中断 |
| `User/APP/shoot_task.c` | 0/1/3 | 共享数组、单一发送者、三态停止、安全项 |
| `User/APP/shoot_task.h` | 0/3 | 对外状态/互锁接口 |
| `User/APP/aim_task.c` | 2 | yaw 3508 迁移、量纲、看门狗 |
| `User/APP/load_task.c/.h` | 4 | 新增：CAN2 装填预留 |
| `Core/Src/freertos.c` | 1/4 | `CAN1_Tx_Task`、`LOAD_TASK` |
| `MDK-ARM/CtrlBoard-H7_IMU.uvprojx` | 0/4 | 新源文件 |
| `.eide/eide.yml` | 0/4 | 新源文件 |

---

## 10. 实施前检查表

- [ ] 4 台 3508 电调 ID 已设为 1/2/3/4
- [ ] yaw 电机机械安装、传动比、转向已确认
- [ ] CAN1/CAN2 终端电阻、线序、供电已确认
- [ ] 两台 4310 型号（DM / DJI）与 CAN ID、Master ID 已确认
- [ ] 台架可单独给每台电机断电
- [ ] 已保存当前可工作的固件作为回滚点
