/**
 ******************************************************************************
 * @file    PC_Comm.h
 * @version V2.0.0
 * @date    2026.10.10
 * @brief   上位机(视觉)通信 —— RoboMaster 官方帧协议解析
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 物理层走 USART1(PA9=TX / PA10=RX, 3.3V TTL, 115200 8N1), 是板上
 *   三针串口座之一, 接 USB-TTL 模块到上位机。数据由 bsp_uart.c 的
 *   HAL_UART_RxCpltCallback() 在串口中断里逐字节喂进来。
 * * USB CDC 虚拟串口(PA11/PA12)不再走视觉帧, 改做回显调试口(见 bsp_usb.c)。
 *   两个通道互不相干: 解析状态机全局只有一份, 只能由一个物理口喂
 * * 本模块只实现"下行"帧: 上位机 -> 板子。本阶段视觉只给 flag 三态,
 *   不给角度, 所以 payload 里的 yaw 字段收到就丢, 不往外暴露。
 * * 上行帧(cmd_id = 0x0018)本阶段不实现。
 * * 帧格式(整帧长 = data_length + 9):
 *       偏移  长度  字段
 *        0     1    sof          = 0xA0 (0xA5 是裁判系统, 不认)
 *        1-2   2    data_length  小端, 只算 payload 字节数
 *        3     1    seq
 *        4     1    crc8         覆盖 [0..3], 多项式 0x31, 初值 0xFF
 *        5-6   2    cmd_id       小端
 *        7     N    payload
 *        7+N   2    crc16        覆盖 [0..6+N], 多项式 0x8408, 初值 0xFFFF, 小端存
 * * 下行 payload (cmd_id = 0x00A1, N = 5):
 *       偏移  长度  字段
 *        0     1    flag  0=居中(停) / 1=偏左 / 2=偏右
 *        1-4   4    yaw   float 目标偏航角[度] —— 本阶段不消费
 ******************************************************************************
 */

/* Define to prevent recursive inclusion ------------------------------------ */
#ifndef __PC_COMM_H
#define __PC_COMM_H

/* Includes ----------------------------------------------------------------- */
#include "stdint.h"

/* Defines ------------------------------------------------------------------ */
/* --- 帧结构常量 --- */
#define RM_SOF                  0xA0u   /* 帧起始标识 */
#define RM_HEADER_LEN           5u      /* sof(1) + data_length(2) + seq(1) + crc8(1) */
#define RM_FRAME_FIXED          9u      /* 帧头5 + cmd_id(2) + crc16(2); 整帧 = payload + 9 */
#define RM_MAX_PAYLOAD          128u    /* 能接受的 payload 上限; 本阶段只需 5, 留余量兼防御异常帧 */
#define RM_MAX_FRAME            (RM_FRAME_FIXED + RM_MAX_PAYLOAD)   /* 解析缓冲大小 */

/* --- cmd_id --- */
#define RM_CMD_VISION           0x00A1u /* 下行: 自瞄指令 */
#define RM_VISION_PAYLOAD       5u      /* {int8 flag; float yaw;} 紧排 = 5 字节 */

/* --- flag 取值 --- */
#define RM_FLAG_CENTER          0       /* 居中 -> 停 */
#define RM_FLAG_LEFT            1       /* 偏左 */
#define RM_FLAG_RIGHT           2       /* 偏右 */

/* --- CRC16 初值 --- */
/* ★ 必须是 0xFFFF(RM 协议规定)。工程全局 CRC16_INIT 是 0x0000, 那是宇树电机
   专用的(Unitree_Motor.c:175 显式传 0x0000)。所以这里显式传值, 既不改全局量
   (改了会搞坏宇树驱动), 也不能用 Verify_CRC16_Check_Sum() —— 它内部写死用
   那个全局初值, 用它每一帧都会校验失败 */
#define RM_CRC16_INIT           0xFFFFu

/* --- 超时 --- */
/* 上位机是事件驱动的(tracker 出结果才发), 持续给目标时一般 >= 10Hz。
   超过这个时间没收到帧 -> 视为"没目标" -> 停。值太小会"走一下就停",
   太大则目标丢了还继续走。台架上按实际上位机发送频率调 */
#define RM_VISION_TIMEOUT_MS    100u

/* Enums -------------------------------------------------------------------- */

/* Structs ------------------------------------------------------------------ */
/**
 * @brief 视觉数据(下行 0x00A1 解析结果)
 * @note  所有字段 volatile: 由 USB 中断里的状态机写, 由 aim_task 读。
 * @note  ★ 写读顺序约定(防撕裂):
 *          ISR 写: 先 flag, 后 last_rx_tick
 *          任务读: 先 last_rx_tick, 后 flag
 *        这样"读到新 tick"必然蕴含"flag 也是新的"; 反向只是多停一个周期,
 *        是安全方向。改顺序会表现为偶发的一次反向猛冲
 */
typedef struct {
	volatile int8_t   flag;          /*!< 最近一帧的 flag(原样存放, 取值合法性在 GetFlag 里判) */
	volatile uint8_t  valid;         /*!< 收到过至少一帧通过校验的自瞄帧 */
	volatile uint32_t last_rx_tick;  /*!< 最近一帧的 HAL_GetTick() 时间戳 */
	volatile uint32_t rx_cnt;        /*!< 累计有效帧数(调试/验证用) */
	volatile uint32_t err_cnt;       /*!< 累计 CRC/长度错误帧数(调试/验证用) */
} RM_Vision_Typedef;

/* Externs ------------------------------------------------------------------ */
extern RM_Vision_Typedef rm_vision;

/* Functions ---------------------------------------------------------------- */
/**
 * @brief  喂入一段刚收到的字节, 推进解析状态机
 * @param  buf: 字节缓冲指针(USB 端点实际写入的那块)
 * @param  len: 本包字节数
 * @note   在 USB 中断上下文调用。全程只做纯计算, 不调用任何阻塞或 RTOS API
 */
void RM_Comm_Feed(uint8_t *buf, uint16_t len);

/**
 * @brief  复位解析状态机与视觉数据
 * @note   USB 掉线/重新枚举后调用, 避免半截帧残留在缓冲里导致后续解析错位。
 *         任务上下文使用(掉线时本来就没有数据流, 不存在并发解析问题)
 */
void RM_Comm_Reset(void);

/**
 * @brief  任务侧取当前视觉 flag
 * @param  now_ms: 当前时间戳(HAL_GetTick() 的值), 由调用者传入以免重复读
 * @return RM_FLAG_CENTER / RM_FLAG_LEFT / RM_FLAG_RIGHT
 * @note   从未收到帧、超时、或收到未知值 一律返回 RM_FLAG_CENTER (=停)
 */
int8_t RM_Vision_GetFlag(uint32_t now_ms);

/* -------------------------------------------------------------------------- */
#endif /* __PC_COMM_H */
