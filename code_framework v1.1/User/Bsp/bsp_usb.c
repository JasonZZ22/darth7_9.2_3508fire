/**
 ******************************************************************************
 * @file    bsp_usb.c
 * @version V2.0.0
 * @date    2026.10.10
 * @brief   USB 通信功能函数
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 已删除原来的"双缓冲"实现。原来的病根: CDC_Receive_HS 收到的数据落在
 *   hcdc->RxBuffer(上电由 CDC_Init_HS 设为 UserRxBufferHS), 而回调却去读
 *   自己那块 USB_Curruct_Buf(初值 NULL) —— 两块缓冲不是同一块, 所以
 *   开机第一个包必丢, 之后的包也只是"碰巧"能工作。
 * * 现在直接用 CDC 传进来的 Buf 指针, 同时省下 2KB AXI SRAM
 * * ★ 角色变更: 视觉/上位机链路已经搬到 USART1 (见 bsp_uart.c 的
 *   BSP_USART1_Vision_Init), USB 这个虚拟串口不再解析视觉帧, 只做
 *   "回显调试口" —— 上位机发什么就原样发回来, 用来单独验 USB 链路
 *   (枚举、驱动、线缆)是否正常, 和视觉数据流互不干扰
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "bsp_usb.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include <string.h>

/* Defines ----------------------------------------------------------------- */
/* 回显缓冲大小。CDC 全速批量端点单包最大 64 字节, 超过就丢 —— 回显只是
   调试手段, 不需要支持大块数据 */
#define USB_ECHO_BUF_LEN    64u

/* Global variable --------------------------------------------------------- */
extern USBD_HandleTypeDef hUsbDeviceHS;

/* Static variable --------------------------------------------------------- */
/**
 * @brief  回显发送缓冲
 * @note   ★ 必须自己留一块: CDC 发送是异步的, 端点拿的是指针而不是拷贝。
 *         直接回传 Buf 是不行的 —— 那是 CDC 的接收缓冲 UserRxBufferHS,
 *         下一包会写进同一块, 把还没发完的数据改掉
 */
static uint8_t s_echo_buf[USB_ECHO_BUF_LEN];

/* Static Fun -------------------------------------------------------------- */

/* Functions --------------------------------------------------------------- */
/**
 * @brief  USB发送数据
 * @param  Data: 数据指针
 * @param  Len: 数据长度
 * @return 无
 * @note   无
 */
void USB_Transmit_Data(uint8_t* Data, uint16_t Len)
{
    /* 发送数据 */
    CDC_Transmit_HS(Data,Len);
}

/* Interrupt functions ----------------------------------------------------- */
/**
 * @brief  USB接收回调函数(由 CDC_Receive_HS 在 USB 中断里调用)
 * @param  Buf: 本次收到的数据所在缓冲(CDC 端点实际写入的那块)
 * @param  Len: 接收数据长度
 * @return 无
 * @note   ★ 顺序不能反: 必须先处理完再重新武装端点。未武装时端点一直 NAK,
 *         新数据进不来, 所以"先处理"不会丢包; 反过来则会让正在读的缓冲
 *         被下一包覆盖
 * @note   视觉帧不再从这里进 —— 视觉已经搬到 USART1, 这里只做回显
 */
void USB_ReceiveCallback(uint8_t *Buf, uint16_t Len)
{
	USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;

	/* ① 回显: 上位机发什么就原样发回什么。
	   TxState != 0 表示上一包还没发完, 这时直接丢本包 —— 回显只是用来判断
	   "链路通不通", 丢一包不影响结论, 而在中断里等只会拖住整个 USB 服务 */
	if ((hcdc != NULL) && (hcdc->TxState == 0u) &&
	    (Len > 0u) && (Len <= USB_ECHO_BUF_LEN))
	{
		memcpy(s_echo_buf, Buf, Len);
		(void)CDC_Transmit_HS(s_echo_buf, Len);
	}

	/* ② 重新武装, 准备收下一包。
	   不再调 USBD_CDC_SetRxBuffer(): CDC 类内部一直记着 CDC_Init_HS 里设的
	   UserRxBufferHS, 复用同一块即可 */
	USBD_CDC_ReceivePacket(&hUsbDeviceHS);
}

/* ------------------------------------------------------------------------- */
