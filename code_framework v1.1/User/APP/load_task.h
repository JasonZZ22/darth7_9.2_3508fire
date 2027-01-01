/**
 ******************************************************************************
 * @file    load_task.h
 * @version V1.0.0
 * @date    2026.11.14
 * @brief   装填任务(CAN2 两路 J4310 + UART10 三路总线舵机)
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 上电等待期结束后自动使能两路电机、回 0°，并初始化舵机;
 *   装填序列由 ch[4] 拨一下(< -500 上升沿)或 LOAD_Request() 触发一轮。所有请求和复位接口仅在任务中调用。
 * * 中止只取消待发送指令，不能撤销在途数据或保证机械机构停止。
 ******************************************************************************
 */

/* Define to prevent recursive inclusion ------------------------------------ */
#ifndef __LOAD_TASK_H
#define __LOAD_TASK_H

/* Includes ----------------------------------------------------------------- */
#include <stdint.h>

/* Functions ---------------------------------------------------------------- */
/**
 * @brief  装填任务主体(由 freertos.c 的 LOAD_Task 包装函数调用)
 * @note   内部自带 while(1) 和 osDelay, 周期见 LOAD_PERIOD_MS
 */
void    LOAD_task(void);

typedef enum {
    LOAD_STOP_NONE = 0,
    LOAD_STOP_ABORT,
    LOAD_STOP_REMOTE,
    LOAD_STOP_M1_OFFLINE,
    LOAD_STOP_M2_OFFLINE,
    LOAD_STOP_M1,
    LOAD_STOP_M2
} LOAD_StopReason;

/* 两路共用的只读视图。phase 是软件阶段，drive_state 是驱动反馈。 */
typedef enum {
    LOAD_PHASE_IDLE, LOAD_PHASE_ENABLING, LOAD_PHASE_MOVING,
    LOAD_PHASE_HOLDING, LOAD_PHASE_FAULT
} LOAD_MotorPhase;

typedef struct {
    float position_rad, velocity_rad_s;
    uint32_t last_rx_ms, rx_count;
    uint16_t drive_state;
    LOAD_MotorPhase phase;
    uint8_t online;  /* 100 ms 观察窗口 */
    uint8_t fresh;   /* 对应电机的控制反馈时限 */
    uint8_t fault;   /* 本路驱动或控制故障，掉线单独看 fresh */
} LOAD_MotorStatus;

/* 任务上下文调用。1 表示成功复制快照，离线时也可读取最后的反馈。 */
uint8_t LOAD_Motor_GetStatus(uint8_t id, LOAD_MotorStatus *out);

/* 供其他任务(如 shoot_task 的任务标志位)请求装填，等价于拨一次 ch[4]。
 * 只登记请求，由 LOAD_task 在空闲且未锁定时开始一轮装填并把发号 +1(1..3 循环)。
 * 每次调用只装一发，shots 仅作非零判断。1 已登记，0 被拒绝(锁定/正在装填/参数非法)。 */
uint8_t LOAD_Request(uint8_t shots);
/* 锁存软件中止，任务异步请求两路失能。 */
void LOAD_Abort(void);
LOAD_StopReason LOAD_GetStopReason(void);
/* 仅人工确认后调用一次，1 已解除锁定，0 条件不足。不会主动使能。 */
uint8_t LOAD_ResetStop(void);

/* 唯一运动请求入口。ID 为 1 或 2，deg 为反馈零点的绝对角度。
 * 任务上下文调用，1 已提交，0 被拒绝。 */
uint8_t LOAD_Motor_RequestStep(uint8_t motor_id, float deg);

/* Busy 表示电机处于使能过程或运动中，或者还有待发送请求。不能用它判断物理到位。 */
uint8_t LOAD_Is_Busy(void);
/* 整机动作未实现，始终返回 0。 */
uint8_t LOAD_Is_Done(void);
/* 包含人工中止，具体原因看 LOAD_GetStopReason()。 */
uint8_t LOAD_Is_Fault(void);

/**
 * @brief  喂入一帧 CAN2 反馈, 由 bsp_can.c 的中断调用
 * @param  id:   CAN 标准帧 ID
 * @param  data: 数据指针
 * @param  len:  DLC
 * @note   内部按 ID_Set.RxIdentifier 匹配两路 4310, 不匹配的直接忽略;
 *         函数很轻, 不调用任何 RTOS API, 可以在中断里跑
 */
void    LOAD_RxUpdate(uint32_t id, uint8_t *data, uint32_t len);

/* UART10 bus servos use IDs 1, 2, 3. Positions are protocol units 0..4095;
 * duration is in ms (0 means fastest). Requests are issued from task context. */
typedef struct {
    uint16_t position;
    uint8_t  position_valid;
    uint8_t  error_status;
    uint8_t  online;
    uint32_t last_rx_ms;
} LOAD_ServoStatus_t;

/* 需对应舵机位置反馈有效，1 表示已提交，0 表示被拒绝。 */
uint8_t LOAD_Servo_RequestMove(uint8_t id, uint16_t position, uint16_t duration_ms);
uint8_t LOAD_Servo_RequestSyncMove(const uint16_t positions[3], uint16_t duration_ms);
uint8_t LOAD_Servo_GetStatus(uint8_t id, LOAD_ServoStatus_t *status);

/* UART10 ISR hooks, called only by bsp_uart.c. */
void LOAD_Servo_RxByte(uint8_t byte);
void LOAD_Servo_TxDone(void);
void LOAD_Servo_UartError(void);

/* -------------------------------------------------------------------------- */
#endif /* __LOAD_TASK_H */
