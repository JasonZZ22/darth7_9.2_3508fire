/**
 ******************************************************************************
 * @file    bsp_uart.c
 * @version V1.0.0
 * @date    2026.03.04
 * @brief   UART通信功能函数
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 注意初始化BSP_USART_Init函数
 * * 四路串口分工: UART5=SBUS遥控(收) / USART2=宇树RS485(收+发) /
 *   USART10=三路总线舵机(收+发) / USART1=视觉上位机(收)
 * * 视觉串口(USART1)自己配外设, 不依赖 CubeMX 生成代码, 见
 *   BSP_USART1_Vision_Init()
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "bsp_uart.h"
#include "Remote_Control.h"
#include "Unitree_Motor.h"
#include "load_task.h"
#include "PC_Comm.h"    /* 视觉帧解析: RM_Comm_Feed() */
/* Defines ----------------------------------------------------------------- */
/* 视觉/上位机串口波特率。PC 端是 USB-TTL 模块, 真正速率不重要, 但两边必须
   一致; 改这里要同步改上位机脚本 */
#define VISION_UART_BAUD    115200u

/* Global variable --------------------------------------------------------- */
/**
 * @brief  视觉串口句柄
 * @note   ★ 名字不叫 huart1: CubeMX 的 usart.c 里目前没有这一路, 用独立名字,
 *         以后在 CubeMX 里打开 USART1 时不会和生成的 huart1 撞名
 */
static UART_HandleTypeDef huart1_vision;
/**
 * @brief  视觉串口逐字节接收缓冲
 * @note   1 字节中断接收 + 逐字节喂状态机。帧只有 14 字节、上位机一般
 *         <= 100Hz, 逐字节中断的开销可以忽略, 换来的是"不需要知道帧长":
 *         变长帧交给 PC_Comm 的状态机自己去找 0xA0
 */
static uint8_t vision_rx_byte;
static uint8_t load_servo_rx_byte;
/**
 * @brief  视觉串口收到的字节总数(中断里自增)
 * @note   ★ 故意做成全局(非 static): Keil 的 watch 窗口里可以直接写名字,
 *         不用带文件名。作用是分开判断两种"rx_cnt 为 0":
 *         - 这个数在涨、rm_vision.rx_cnt 不涨 -> 字节到了 MCU, 是帧内容/
 *           CRC/HEX 发送方式的问题
 *         - 这个数不涨 -> 字节根本没到串口: 接线、COM 口、波特率
 */
volatile uint32_t Vision_Rx_Isr_Cnt = 0;
/**
 * @brief  USART1 初始化是否成功(1 = 成功)
 * @note   HAL_UART_Init 失败会进 Error_Handler 死循环, 那时整个系统都不跑,
 *         所有变量都是 0, 极难和"没收到数据"区分。留个标志一眼就能看出来
 */
volatile uint8_t Vision_Uart_Ready = 0;

/* UART10 接收启动诊断：0=HAL_OK，1=HAL_ERROR，2=HAL_BUSY，3=HAL_TIMEOUT。
 * 0xFFFFFFFF 表示尚未调用；Watch 中配合 huart10.RxState 观察。 */
volatile uint32_t LOAD_Servo_RxStartStatus = 0xFFFFFFFFu;
volatile uint32_t LOAD_Servo_RxStartFailures = 0u;

/* Static Fun -------------------------------------------------------------- */
static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength);
static void USER_USART5_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);
static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);
static void BSP_USART1_Vision_Init(void);
static void LOAD_Servo_StartReceive(void);

/* Functions --------------------------------------------------------------- */
/**
 * @brief  BSP层USART初始化
 * @param  无
 * @return 无
 * @note   无
 */
void BSP_USART_Init(void){
	USART_RxDMA_MultiBuffer_Init(&huart5,  (uint32_t *)SBUS_MultiRx_Buf[0], (uint32_t *)SBUS_MultiRx_Buf[1], SBUS_RX_BUF_LEN);
	USART_RxDMA_MultiBuffer_Init(&huart2,  (uint32_t *)Unitree_MultiRx_Buf[0], (uint32_t *)Unitree_MultiRx_Buf[1], UNITREE_RX_BUF_LEN);
	LOAD_Servo_StartReceive();

	/* 视觉/上位机串口 (USART1: PA9=TX / PA10=RX), 与上面三路互不相干 */
	BSP_USART1_Vision_Init();
}

/* Private functions ------------------------------------------------------- */
/* 所有 UART10 单字节接收启动统一记录结果，避免启动失败被忽略。 */
static void LOAD_Servo_StartReceive(void)
{
	HAL_StatusTypeDef status = HAL_UART_Receive_IT(&huart10, &load_servo_rx_byte, 1u);
	LOAD_Servo_RxStartStatus = (uint32_t)status;
	if (status != HAL_OK) LOAD_Servo_RxStartFailures++;
}

/**
  * @brief  初始化多缓冲DMA传输并使能中断
  * @param  huart: UART句柄指针
  * @param  DstAddress: 目标内存缓冲区地址指针
  * @param  SecondMemAddress: 第二个内存缓冲区地址指针（用于多缓冲传输）
  * @param  DataLength: 要传输的数据长度
  * @return 无
  * @note   无
  */
static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength){
	huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
	huart->RxXferSize    = DataLength * 2;

	SET_BIT(huart->Instance->CR3,USART_CR3_DMAR); 	// 使能DMA接收
	__HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 		// 使能空闲中断
	/* 禁用DMA */
	do{
		__HAL_DMA_DISABLE(huart->hdmarx);
	}while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);
	/* 配置DMA */ 
	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;
	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)DstAddress;
	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)SecondMemAddress;
	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = DataLength;
	/* 使能双缓冲区模式 */ 
	SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);
	/* 使能DMA */ 
	__HAL_DMA_ENABLE(huart->hdmarx);	
}

/**
  * @brief  用户USART5接收事件回调 (SBUS遥控器)
  * @param  huart: UART句柄
  * @param  Size: 接收缓冲区中可用数据的数量
  * @return 无
  * @note   无
  */
static void USER_USART5_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){
    /* 当前使用的内存缓冲区是内存0 */
	if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET){
		/* 禁用DMA */
		__HAL_DMA_DISABLE(huart->hdmarx);
		/* 切换内存0到内存1 */
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
		/* 重置接收计数 */
		__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_LEN*2);
		/* 判断大小是否等于接收数据的长度 */
		if(Size == SBUS_RX_BUF_LEN)
		{
			/* 内存0数据更新到遥控器 */
			SBUS_TO_RC(SBUS_MultiRx_Buf[0],&remote_ctrl);
		}
	}
	/* 当前使用的内存缓冲区是内存1 */
	else{
		/* 禁用DMA */
		__HAL_DMA_DISABLE(huart->hdmarx);
		/* 切换内存1到内存0 */
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
		/* 重置接收计数 */
		__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_LEN*2);
		if(Size == SBUS_RX_BUF_LEN)
		{
			/* 内存1数据更新到遥控器 */
			SBUS_TO_RC(SBUS_MultiRx_Buf[1],&remote_ctrl);
		}
	}
	/* 使能DMA */
	__HAL_DMA_ENABLE(huart->hdmarx);
}

/**
  * @brief  用户USART2接收事件回调 (Unitree电机)
  * @param  huart: UART句柄
  * @param  Size: 接收缓冲区中可用数据的数量
  * @return 无
  * @note   无
  */
static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){
	/* 当前使用的内存缓冲区是内存0 */
	if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET){
		/* 禁用DMA */
		__HAL_DMA_DISABLE(huart->hdmarx);
		/* 切换内存0到内存1 */
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
		/* 重置接收计数 */
		__HAL_DMA_SET_COUNTER(huart->hdmarx,UNITREE_RX_BUF_LEN*2);
		/* 判断大小是否等于接收数据的长度 */
		if(Size == UNITREE_RX_BUF_LEN)
		{
			/* 内存0数据解包 */
			Uintree_RxInfo_Unpack(Unitree_MultiRx_Buf[0],&Unitree_Rx_Info);
		}
	}
	/* 当前使用的内存缓冲区是内存1 */
	else{
		/* 禁用DMA */
		__HAL_DMA_DISABLE(huart->hdmarx);
		/* 切换内存1到内存0 */
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
		/* 重置接收计数 */
		__HAL_DMA_SET_COUNTER(huart->hdmarx,UNITREE_RX_BUF_LEN*2);
		if(Size == UNITREE_RX_BUF_LEN)
		{
			/* 内存1数据解包 */
			Uintree_RxInfo_Unpack(Unitree_MultiRx_Buf[1],&Unitree_Rx_Info);
		}		
	}
	/* 使能DMA */
	__HAL_DMA_ENABLE(huart->hdmarx);
}

/**
 * @brief  视觉/上位机串口初始化 (USART1: PA9=TX / PA10=RX)
 * @param  无
 * @return 无
 * @note   ★ 这里自己配外设, 不用 CubeMX 生成的 MX_USART1_UART_Init() ——
 *         .ioc 里 USART1 目前是关着的。写在 USER 代码里, 不动 .ioc、不动
 *         生成代码, 重新生成工程时不会被覆盖
 * @note   ★ 若以后在 CubeMX 里打开 USART1 并重新生成, CubeMX 会另生成一份
 *         MX_USART1_UART_Init() 和 USART1_IRQHandler(), 与本段重复。那时请
 *         删掉本段, 改用生成的 huart1
 * @note   为什么用"1 字节中断"而不是本文件那套 DMA 双缓冲: 上位机可能把
 *         14 字节的帧拆成多次 write(USB-TTL 转发尤其常见), 按固定长度触发
 *         的双缓冲对不上帧边界; PC_Comm 的解析器本来就是字节流状态机,
 *         喂 1 字节最稳, 也不存在半帧交错
 */
static void BSP_USART1_Vision_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	__HAL_RCC_USART1_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();

	/* PA9 = USART1_TX, PA10 = USART1_RX, 复用 AF7 */
	GPIO_InitStruct.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
	GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull      = GPIO_PULLUP;   /* 上位机没接时 RX 不悬空, 少出假帧 */
	GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
	GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	huart1_vision.Instance                    = USART1;
	huart1_vision.Init.BaudRate               = VISION_UART_BAUD;
	huart1_vision.Init.WordLength             = UART_WORDLENGTH_8B;
	huart1_vision.Init.StopBits               = UART_STOPBITS_1;
	huart1_vision.Init.Parity                 = UART_PARITY_NONE;
	huart1_vision.Init.Mode                   = UART_MODE_TX_RX;
	huart1_vision.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
	huart1_vision.Init.OverSampling           = UART_OVERSAMPLING_16;
	huart1_vision.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
	huart1_vision.Init.ClockPrescaler         = UART_PRESCALER_DIV1;
	huart1_vision.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart1_vision) != HAL_OK)
	{
		Error_Handler();
	}

	HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(USART1_IRQn);

	/* 挂上第一字节的接收, 之后在 RxCplt 回调里一字节一字节地续 */
	(void)HAL_UART_Receive_IT(&huart1_vision, &vision_rx_byte, 1);

	/* 走到这里说明外设、引脚、NVIC 都配好了。调试时先看这个标志 */
	Vision_Uart_Ready = 1;
}

/* Interrupt functions ----------------------------------------------------- */
/**
  * @brief  接收事件回调
  * @param  huart: UART句柄
  * @param  Size: 接收缓冲区中可用数据的数量
  * @return 无
  * @note   在高级接收服务使用后调用的Rx事件通知
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{
	if(huart == &huart5)
	{
		USER_USART5_RxHandler(huart,Size);
	} 
	else if(huart == &huart2)
	{
		USER_USART2_RxHandler(huart,Size);
	}
}

/**
 * @brief  USART1 中断入口 (视觉/上位机串口)
 * @param  无
 * @return 无
 * @note   ★ 这一路没走 CubeMX, 所以 it.c 里没有它, 由本文件提供入口。
 *         若以后 CubeMX 生成了同名函数, 删掉这一个
 * @note   解析在中断里同步完成, 全程只做纯计算, 不调用任何 RTOS API
 */
void USART1_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart1_vision);
}

/**
 * @brief  视觉串口收满 1 字节
 * @param  huart: 触发回调的串口句柄
 * @return 无
 * @note   必须把句柄判断上: 本工程还有三路 DMA 串口, 以后若有人也用
 *         IT 单字节接收, 各家只处理自己的句柄
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart1_vision)
	{
		Vision_Rx_Isr_Cnt++;    /* ★ 字节真的进到 MCU 了才会自增 */
		RM_Comm_Feed(&vision_rx_byte, 1);
		(void)HAL_UART_Receive_IT(&huart1_vision, &vision_rx_byte, 1);
	}
	else if (huart == &huart10)
	{
		LOAD_Servo_RxByte(load_servo_rx_byte);
		LOAD_Servo_StartReceive();
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart10) LOAD_Servo_TxDone();
}

/**
 * @brief  串口错误回调
 * @param  huart: 触发回调的串口句柄
 * @return 无
 * @note   ★ 必须有: 出现 ORE(溢出)后 HAL 会结束本次接收, 不重新挂的话
 *         这一路就永久哑了, 现象是"刚上电好使, 跑一会儿突然收不到"
 * @note   非阻塞错误(PE/FE/NE)时 HAL 不会结束本次接收, RxState 仍是
 *         BUSY_RX, 这里就不再重复武装, 否则会把正在进行的接收打断
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart1_vision)
	{
		__HAL_UART_CLEAR_OREFLAG(huart);
		if (huart->RxState == HAL_UART_STATE_READY)
		{
			(void)HAL_UART_Receive_IT(huart, &vision_rx_byte, 1);
		}
	}
	else if (huart == &huart10)
	{
		__HAL_UART_CLEAR_OREFLAG(huart);
		LOAD_Servo_UartError();
		if (huart->RxState == HAL_UART_STATE_READY)
			LOAD_Servo_StartReceive();
	}
}

/* ------------------------------------------------------------------------- */
