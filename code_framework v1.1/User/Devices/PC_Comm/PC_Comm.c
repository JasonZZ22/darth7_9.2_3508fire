/**
 ******************************************************************************
 * @file    PC_Comm.c
 * @version V2.0.0
 * @date    2026.10.10
 * @brief   上位机(视觉)通信 —— RoboMaster 官方帧协议解析
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 解析在 USB 接收中断里同步完成。14 字节的小帧, 查表 CRC 开销可忽略,
 *   比走 FIFO 队列再交给任务解析更简单, 也没有额外延迟。
 * * 时间戳统一用 HAL_GetTick(): 绝不能用 DWT_GetTimeline_ms() —— 它会写全局
 *   SysTime 和静态计数器(bsp_dwt.c:93), 而 INS_task 也在读, 会数据竞争,
 *   且 64 位量在 32 位 MCU 上读写非原子, 中断里读会撕裂
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "PC_Comm.h"
#include "CRC.h"
#include "main.h"       /* HAL_GetTick() */
#include <string.h>

/* Defines ----------------------------------------------------------------- */

/* Global variable --------------------------------------------------------- */
/* 放 BSS, 上电自动清零: flag=0(居中)、valid=0(未收到) —— 也就是"停机"初始态 */
RM_Vision_Typedef rm_vision;

/* Static Fun -------------------------------------------------------------- */
/**
 * @brief 解析状态
 */
typedef enum {
	RM_ST_WAIT_SOF = 0,   /*!< 正在找帧头 0xA0 */
	RM_ST_HEADER,         /*!< 正在攒帧头 5 字节 */
	RM_ST_BODY            /*!< 正在攒剩余字节到整帧 */
} RM_State_e;

static RM_State_e s_state     = RM_ST_WAIT_SOF;
static uint8_t    s_buf[RM_MAX_FRAME];
static uint16_t   s_idx       = 0;   /*!< s_buf 里已收字节数 */
static uint16_t   s_frame_len = 0;   /*!< 本帧整帧长 = payload + 9 */

static void RM_Dispatch(uint16_t data_len);
static void RM_Resync(uint16_t from, uint16_t to);
static void RM_StepByte(uint8_t b);

/* Functions --------------------------------------------------------------- */
/**
 * @brief  喂入一段刚收到的字节, 推进解析状态机
 * @param  buf: 字节缓冲指针
 * @param  len: 长度
 * @return 无
 * @note   中断上下文, 只做纯计算
 */
void RM_Comm_Feed(uint8_t *buf, uint16_t len)
{
	uint16_t i;

	if (buf == NULL) return;

	for (i = 0; i < len; i++)
	{
		RM_StepByte(buf[i]);
	}
}

/**
 * @brief  复位解析状态机与视觉数据
 * @param  无
 * @return 无
 * @note   见头文件说明。这里是"丢数据"而不是"保持", 所以复位后立即停机
 */
void RM_Comm_Reset(void)
{
	s_state     = RM_ST_WAIT_SOF;
	s_idx       = 0;
	s_frame_len = 0;

	rm_vision.flag         = RM_FLAG_CENTER;
	rm_vision.valid        = 0;
	rm_vision.rx_cnt       = 0;
	rm_vision.err_cnt      = 0;
	rm_vision.last_rx_tick = 0;
}

/**
 * @brief  任务侧取当前视觉 flag
 * @param  now_ms: 当前 HAL_GetTick() 值
 * @return flag(0/1/2)
 * @note   ★ 读顺序: 先 last_rx_tick 后 flag, 与 ISR 的写顺序严格相反
 * @note   未知 flag(例如上位机以后加的 4/5)一律返回 0(停), 而不是保持上次值。
 *         保持上次值会让滑块朝一个方向一直走, 是已知隐患
 */
int8_t RM_Vision_GetFlag(uint32_t now_ms)
{
	uint32_t last;
	int8_t   f;

	if (!rm_vision.valid) return RM_FLAG_CENTER;

	last = rm_vision.last_rx_tick;   /* 先读时间戳 */
	f    = rm_vision.flag;           /* 后读 flag */

	/* 环绕安全: 不能写成 (now_ms - last > TIMEOUT) 之类的有符号比较 */
	if ((uint32_t)(now_ms - last) > RM_VISION_TIMEOUT_MS) return RM_FLAG_CENTER;

	if (f != RM_FLAG_LEFT && f != RM_FLAG_RIGHT) return RM_FLAG_CENTER;

	return f;
}

/* Private functions ------------------------------------------------------- */
/**
 * @brief  单字节状态推进
 * @param  b: 本次字节
 * @return 无
 * @note   中断上下文。所有分支都不得阻塞
 */
static void RM_StepByte(uint8_t b)
{
	uint16_t n;
	uint16_t c16;
	uint16_t stored;

	switch (s_state)
	{
		case RM_ST_WAIT_SOF:
			/* 逐字节找帧头; 不是 0xA0 就丢, 留在本状态 */
			if (b == RM_SOF)
			{
				s_buf[0] = b;
				s_idx    = 1;
				s_state  = RM_ST_HEADER;
			}
			break;

		case RM_ST_HEADER:
			s_buf[s_idx++] = b;
			if (s_idx < RM_HEADER_LEN) break;

			/* 帧头收满, 验 CRC8(覆盖 sof~seq 共 4 字节, 与第 5 字节比较) */
			if (!Verify_CRC8_Check_Sum(s_buf, RM_HEADER_LEN))
			{
				rm_vision.err_cnt++;
				RM_Resync(1, RM_HEADER_LEN);
				break;
			}

			/* 取 payload 长度并防御异常值:
			   没有这道门, 一个被 CRC8 意外命中的假帧头会把 s_frame_len 撑到
			   65544, 之后要等 6 万多个字节才校验一次 → 长时间收不到目标 */
			n = (uint16_t)s_buf[1] | ((uint16_t)s_buf[2] << 8);
			if (n > RM_MAX_PAYLOAD)
			{
				rm_vision.err_cnt++;
				RM_Resync(1, RM_HEADER_LEN);
				break;
			}

			s_frame_len = (uint16_t)(n + RM_FRAME_FIXED);
			s_state     = RM_ST_BODY;
			/* 这里必然还要继续收字节: 最小整帧 = 9 字节 > 帧头 5 字节,
			   所以 s_idx(=5) 一定 < s_frame_len, 不存在"已经收满却没人处理" */
			break;

		case RM_ST_BODY:
			s_buf[s_idx++] = b;
			if (s_idx < s_frame_len) break;

			/* 整帧收满, 验 CRC16(覆盖 sof~payload 末字节, 初值必须 0xFFFF) */
			c16    = Get_CRC16_Check_Sum(s_buf, (uint32_t)(s_frame_len - 2), RM_CRC16_INIT);
			stored = (uint16_t)s_buf[s_frame_len - 2]
			       | ((uint16_t)s_buf[s_frame_len - 1] << 8);
			if (c16 != stored)
			{
				rm_vision.err_cnt++;
				RM_Resync(1, s_frame_len);
				break;
			}

			RM_Dispatch((uint16_t)(s_frame_len - RM_FRAME_FIXED));  /* 传 payload 长度 */

			/* 一帧收完, 复位等下一帧 */
			s_idx   = 0;
			s_state = RM_ST_WAIT_SOF;
			break;

		default:
			/* 防御: 状态变量被意外破坏时拉回起点, 不至于死锁 */
			s_state = RM_ST_WAIT_SOF;
			s_idx   = 0;
			break;
	}
}

/**
 * @brief  一帧 CRC 通过后按 cmd_id 分发
 * @param  data_len: 本帧 payload 长度
 * @return 无
 * @note   只认下行自瞄指令 0x00A1。其他合法 cmd 静默忽略(不记 err) ——
 *         它们可能是裁判系统或后续扩展的帧, 不是错误
 */
static void RM_Dispatch(uint16_t data_len)
{
	uint16_t cmd;

	cmd = (uint16_t)s_buf[5] | ((uint16_t)s_buf[6] << 8);

	if (cmd != RM_CMD_VISION) return;          /* 不是自瞄指令 */
	if (data_len != RM_VISION_PAYLOAD) return; /* 长度不符: 宁可不用也不越界读 */

	/* ★ ISR 写顺序: 先 flag, 后 last_rx_tick。任务侧按相反顺序读, 保证
	   "读到新 tick"蕴含"flag 也是新的"。这两行不能调换 */
	rm_vision.flag         = (int8_t)s_buf[7];
	rm_vision.valid        = 1;
	rm_vision.rx_cnt++;
	rm_vision.last_rx_tick = HAL_GetTick();
}

/**
 * @brief  校验失败后在当前缓冲 [from, to) 里重新搜索帧头
 * @param  from: 搜索起点(含)
 * @param  to:   搜索终点(不含); 同时也是缓冲里现有的有效字节数
 * @return 无
 * @note   ★ 必须用 while 循环实现, 不能递归 —— 本函数跑在 USB 中断里,
 *         ISR 栈很小, 连续几个假帧头的递归会吃穿栈
 * @note   尾部找到 0xA0 后, 把其后的字节搬到缓冲开头再判一次; 若搬过来的
 *         已经够一个帧头, 就就地继续校验, 还失败就再从下一个字节找
 */
static void RM_Resync(uint16_t from, uint16_t to)
{
	uint16_t k;
	uint16_t n;

	for (;;)
	{
		/* 在 [from, to) 内找下一个 0xA0 */
		for (k = from; k < to; k++)
		{
			if (s_buf[k] == RM_SOF) break;
		}

		if (k >= to)
		{
			/* 一个都没找到: 彻底复位, 等下一帧 */
			s_idx   = 0;
			s_state = RM_ST_WAIT_SOF;
			return;
		}

		/* 把 0xA0 及其之后的字节搬到缓冲开头。
		   from 恒 >= 1 且 k >= from, 所以 s_idx = to - k <= to - 1 —— 搬过来的
		   字节数必定小于 to, 不会出现"搬完就已经是完整帧"的越界情形 */
		s_idx = (uint16_t)(to - k);
		memmove(s_buf, &s_buf[k], s_idx);

		if (s_idx < RM_HEADER_LEN)
		{
			/* 帧头还不够, 继续收 */
			s_state = RM_ST_HEADER;
			return;
		}

		/* 够一个帧头了, 就地校验 */
		if (!Verify_CRC8_Check_Sum(s_buf, RM_HEADER_LEN))
		{
			from = 1;        /* 这个 0xA0 是假的, 跳过它从下一个字节再找 */
			to   = s_idx;
			continue;
		}

		n = (uint16_t)s_buf[1] | ((uint16_t)s_buf[2] << 8);
		if (n > RM_MAX_PAYLOAD)
		{
			from = 1;
			to   = s_idx;
			continue;
		}

		s_frame_len = (uint16_t)(n + RM_FRAME_FIXED);
		s_state     = RM_ST_BODY;
		return;
	}
}

/* Interrupt functions ----------------------------------------------------- */

/* ------------------------------------------------------------------------- */
