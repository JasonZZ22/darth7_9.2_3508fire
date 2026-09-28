/**
 ******************************************************************************
 * @file    load_task.h
 * @version V1.0.0
 * @date    2026.11.14
 * @brief   装填任务(CAN2 两路 J4310 + UART10 三路总线舵机)
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 与 shoot_task 的握手:
 *     - LAUNCH_STEP_DONE 里调 LOAD_Request(1), 装填和拉簧并行开始
 *     - LAUNCH_HOLD 里等 LOAD_Is_Done() 才允许进 LAUNCH_REVERSE
 *     - 拨杆离开中档 / 拉簧故障时调 LOAD_Abort()
 * * CAN2 反馈: bsp_can.c 的 HAL_FDCAN_RxFifo1Callback 里调 LOAD_RxUpdate()
 * * 4310 的装填动作仍在 load_task.c 配置；三只 UART10 舵机由
 *   LOAD_Servo_RequestMove/RequestSyncMove 请求，不会在上电时自动运动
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

/**
 * @brief  请求装填一次
 * @param  shots: 本周期要装的弹数(当前模板未使用, 留给多弹装填扩展)
 * @note   可在 SHOOT_task 里调用; 只置标志, 状态转换全部在 LOAD_task 里做
 */
void    LOAD_Request(uint8_t shots);

/**
 * @brief  中止装填、失能 4310，并取消尚未发出的总线舵机指令
 * @note   拨杆离开中档、拉簧故障、急停时调用
 */
void    LOAD_Abort(void);

/**
 * @brief  装填是否正在进行(使能/移动阶段)
 */
uint8_t LOAD_Is_Busy(void);

/**
 * @brief  装填是否已完成(位置到点并稳定 LOAD_SETTLE_MS)
 */
uint8_t LOAD_Is_Done(void);

/**
 * @brief  装填是否故障(反馈掉线 / 到位超时)
 */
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

uint8_t LOAD_Servo_RequestMove(uint8_t id, uint16_t position, uint16_t duration_ms);
uint8_t LOAD_Servo_RequestSyncMove(const uint16_t positions[3], uint16_t duration_ms);
uint8_t LOAD_Servo_GetStatus(uint8_t id, LOAD_ServoStatus_t *status);

/* UART10 ISR hooks, called only by bsp_uart.c. */
void LOAD_Servo_RxByte(uint8_t byte);
void LOAD_Servo_TxDone(void);
void LOAD_Servo_UartError(void);

/* -------------------------------------------------------------------------- */
#endif /* __LOAD_TASK_H */
