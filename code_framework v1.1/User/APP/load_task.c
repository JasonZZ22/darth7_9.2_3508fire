/**
 ******************************************************************************
 * @file    load_task.c
 * @version V1.0.0
 * @date    2026.11.14
 * @brief   装填任务(CAN2 两路达妙 J4310 + UART10 三路总线舵机)
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 任务由 CubeMX 生成的 LOAD_Task 包装函数调用, 优先级 AboveNormal / 512 字
 *   (Core/Src/freertos.c)。本文件负责:
 *     1. 两路 4310 的 ID/类型/模式初始化
 *     2. 周期查询 4310 反馈，记录每路收帧数和在线状态
 *     3. 两路电机的绝对位置请求仅由 LOAD_Motor_RequestStep 提交。
 *     4. UART10 三只总线舵机的请求发送与位置反馈轮询
 * * 上电等待期结束后自动使能两路 4310(目标=当前位置)并初始化三只舵机;
 *   装填序列只在 ch[4] < -500 时推进。中止或故障锁存后必须人工复位。
 * * DM_Motor_Refresh 不调用 osDelay，不阻塞舵机处理。
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "load_task.h"
#include "Remote_Control.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "fdcan.h"
#include "DM_Motor.h"
#include "usart.h"

/* Defines ----------------------------------------------------------------- */
/* ========================= 用户配置区 ========================= */

/* 任务周期(ms): MIT 模式建议 1; POS/SPD 模式 10 就够。
   改这里要同步确认 freertos.c 里 LOAD_TASK 的优先级是否合适 */
#define LOAD_PERIOD_MS          1

/* 电机数量: 两路 4310 */
#define LOAD_MOTOR_NUM          2

/* 两个独立控制器均要求 MIT 模式。 */
#define LOAD_MODE               Mit_mode

/* 电机 ID: TxIdentifier = 控制帧 ID(电机 CAN ID),
            RxIdentifier = 主 ID(反馈帧 ID)。
   ★ 按你实际拨码改, 两路不能重复 */
#define LOAD_M1_TX_ID           0x01u
#define LOAD_M1_RX_ID           0x11u
#define LOAD_M2_TX_ID           0x02u
#define LOAD_M2_RX_ID           0x12u

/* MIT 模式的位置/阻尼增益。J4310 常用 kp 20~60, kd 1~3,
   先给一组保守值, 按实际刚度/抖动调 */
#define LOAD_KP                 20.0f
#define LOAD_KD                 1.0f

/* 下列通道阈值仅用于复位检查，不触发电机运动。 */
#define LOAD_M2_RELEASE         (-350)
#define LOAD_M2_MAX_SPEED       5.0f    /* rad/s，运动和保持均限速 */
#define LOAD_M2_POS_TOL         0.035f  /* 约 2° */
#define LOAD_M2_VEL_TOL         0.15f
#define LOAD_M2_RX_MS           30u     /* 3 个查询周期 */

#define LOAD_ABS_MAX_DEG        360.0f  /* 绝对目标角度允许范围: -360 ~ +360 度 */
#define LOAD_RESET_CH         3

#define LOAD_M1_RELEASE         (-350)
#define LOAD_DEG_TO_RAD      (0.0174532925f)     /* π / 180 */

#define LOAD_M1_MAX_SPEED       5.0f    /* rad/s，运动和保持均限速 */
#define LOAD_M1_POS_TOL         0.035f  /* 约 2° */
#define LOAD_M1_VEL_TOL         0.15f
#define LOAD_M1_RX_MS           30u     /* 3 个查询周期 */
/* ========================= M1 接口结束 ========================= */

/* 连续满足多久才算稳定(ms), 防抖 */
#define LOAD_SETTLE_MS          100u

/* 使能后等反馈的时间(ms)。DM 电机使能后通常很快就有反馈帧;
   等不到就在 ENABLE 阶段直接判 FAULT */
#define LOAD_ENABLE_WAIT_MS     100u

/* 从开始移动到 DONE 的最长时间(ms)。超过就 FAULT,
   避免机构卡住时一直顶着电流。装填实际耗时请按机构实测调整 */
#define LOAD_MOVE_TIMEOUT_MS    3000u

/* 反馈看门狗(ms): 超过这么久没收到某一路反馈就判掉线 */
#define LOAD_RX_TIMEOUT_MS      100u
#define LOAD_REFRESH_MS         10u     /* 每台 4310 的状态查询间隔 */

#define LOAD_SERVO_COUNT        3u
#define LOAD_SERVO_MAX_POS      4095u
#define LOAD_SERVO_POLL_MS      40u
#define LOAD_SERVO_TIMEOUT_MS   300u
#define LOAD_SERVO_REPLY_MS     10u
#define LOAD_SERVO_RX_MAX       24u

/* ========================= 配置区结束 ========================= */

/* 装填触发: 遥控器 ch[4] 拉低(< LOAD_CH4_TRIGGER)时才推进装填序列。
 * 上电后的电机使能、位置保持和舵机初始化始终进行, 不依赖 ch[4]。 */
#define LOAD_CH4_TRIGGER     (-500)
#define LOAD_REMOTE_MS       100u
/* 上电后只等这么久的反馈轮询就允许自动使能/初始化。启动期已不锁存, 使能和舵机
   初始化本身都会等对应设备真实反馈就绪, 所以不需要 500ms 的固定等待。 */
#define LOAD_STARTUP_MS      50u

/* Global variable --------------------------------------------------------- */
/**
 * @brief 两路 4310 的电机信息
 * @note  非 static: 方便在 Keil watch 窗口直接看 LOAD_Motor[0].Data.pos/vel
 */
DM_Motor_Info_Typedef LOAD_Motor[LOAD_MOTOR_NUM];

/* Keil Watch：入队成功不代表收到应答，只有有效反馈更新 RxCount。 */
volatile uint32_t LOAD_RefreshCount[LOAD_MOTOR_NUM];
volatile uint32_t LOAD_RefreshFailed[LOAD_MOTOR_NUM];
volatile uint32_t LOAD_RxCount[LOAD_MOTOR_NUM];
volatile uint8_t  LOAD_Online[LOAD_MOTOR_NUM];

/* Static variable --------------------------------------------------------- */
/* 锁存原因由任务维护。中止标志可由其他任务置位，只有人工复位能清除。 */
static volatile LOAD_StopReason s_stop = LOAD_STOP_NONE;
static volatile uint8_t s_abort, s_started, s_stop_sent;
/* 启动期不因输入未就绪锁存; 遥控、两路反馈和驱动状态健康过一次后才置 1。 */
static uint8_t s_armed;
static uint32_t s_stop_count[LOAD_MOTOR_NUM];
static uint32_t s_disable_ms;
static uint32_t s_m1_request_ms;
static uint32_t s_m2_request_ms;
static volatile uint32_t s_servo_pos_ms[LOAD_SERVO_COUNT];

/* 每路最近一次收到反馈的 HAL_GetTick(), 在 CAN2 中断里写 */
static volatile uint32_t s_last_rx_ms[LOAD_MOTOR_NUM] = {0u, 0u};

/* 两路使用相同的状态类型，分别保存当前目标和控制状态。 */
typedef struct {
    volatile LOAD_MotorPhase state;
    uint8_t settling;
    uint32_t started_ms, stable_ms, sample_ms, last_change_ms;
    float last_pos, error, target, error_bound;
} LOAD_MotorContext;
static LOAD_MotorContext s_m1, s_m2;

/* 只有 LOAD_Motor_RequestStep 写入新目标，单位 rad。 */
static volatile float   s_m1_req_rad  = 0.0f;
static volatile uint8_t s_m1_req      = 0u;


static volatile float   s_m2_req_rad  = 0.0f;
static volatile uint8_t s_m2_req      = 0u;

/* 配置表: 用数组避免两路电机写两遍, 加第三路时只改 LOAD_MOTOR_NUM 和这里 */
static const uint32_t load_tx_id[LOAD_MOTOR_NUM] = {LOAD_M1_TX_ID, LOAD_M2_TX_ID};
static const uint32_t load_rx_id[LOAD_MOTOR_NUM] = {LOAD_M1_RX_ID, LOAD_M2_RX_ID};
/* UART10 is owned by this task. Other tasks only post requests. */
typedef struct {
    uint16_t position;
    uint16_t duration_ms;
    uint8_t pending;
} LOAD_ServoRequest_t;

static LOAD_ServoRequest_t s_servo_request[LOAD_SERVO_COUNT];
/* 首次移动前依次选择舵机模式、打开扭矩，0/1/2 表示配置进度。 */
static uint8_t s_servo_setup_stage[LOAD_SERVO_COUNT];
static uint16_t s_servo_sync_pos[LOAD_SERVO_COUNT];
static uint16_t s_servo_sync_duration;
static uint8_t s_servo_sync_pending;
static uint8_t s_servo_next_request;
static uint8_t s_servo_next_init;
static uint8_t s_servo_next_poll;
static uint32_t s_servo_poll_ms;
static volatile uint8_t s_servo_tx_busy;
static volatile uint8_t s_servo_reply_pending;
static volatile uint8_t s_servo_reply_id;
static uint32_t s_servo_reply_ms;
static uint8_t s_servo_tx[24];
static uint8_t s_servo_rx[LOAD_SERVO_RX_MAX];
static uint8_t s_servo_rx_len;
/* 保留全局符号，方便在 Keil Watch 中观察三只舵机的反馈；请勿手动改写。 */
volatile LOAD_ServoStatus_t s_servo_status[LOAD_SERVO_COUNT];

/* Keil Watch 观察 LOAD_Servo_Debug，可区分发送、接收和协议解析问题。 */
typedef struct {
    uint32_t tx_started;          /* HAL 接受的发送次数，不代表舵机已收到 */
    uint32_t tx_done;             /* UART 发送完成回调次数 */
    uint32_t tx_failed;           /* HAL 拒绝发送的次数 */
    uint32_t rx_bytes;            /* UART 接收回调收到的字节数 */
    uint32_t rx_frames;           /* ID 1~3 的有效应答帧数 */
    uint32_t rx_rejected_frames;  /* 校验错误或 ID 不在 1~3 的完整帧数 */
    uint32_t uart_errors;
    uint32_t last_uart_error;    /* HAL UART ErrorCode 位标志 */
    uint32_t last_hal_status;    /* 最近发送结果：0=OK，1=ERROR，2=BUSY，3=TIMEOUT */
    uint8_t last_tx_len;
    uint8_t last_tx[24];          /* 最近尝试发送的完整指令帧 */
    uint8_t rx_write_index;       /* 下一个接收字节的环形写入位置 */
    uint8_t rx_recent[32];        /* 原始接收字节，未经过帧头或校验过滤 */
} LOAD_Servo_Debug_t;

volatile LOAD_Servo_Debug_t LOAD_Servo_Debug;

/* Static Fun -------------------------------------------------------------- */
static void    LOAD_Init(void);
static void    LOAD_Disable(void);
static void    LOAD_M1_Process(void);
static void    LOAD_M1_Control(void);
static void    LOAD_M1_Fault(uint32_t now);
static uint8_t LOAD_M1_Track(float pos, float vel, uint32_t sample_ms);
static void    LOAD_M2_Process(void);
static void    LOAD_M2_Control(void);
static void    LOAD_AutoEnable(void);
static void    LOAD_InitRequests(void);
static uint8_t LOAD_Init_MotorRequest(uint8_t idx, float deg);
static uint8_t LOAD_Init_ServoRequest(uint8_t idx);
static void    LOAD_Servo_Process(void);
static uint8_t LOAD_Servo_SetupOne(uint8_t idx);
static void    LOAD_RefreshFeedback(uint8_t idx);
static void    LOAD_Supervise(void);
static uint8_t LOAD_Blocked(void);
static LOAD_StopReason LOAD_CheckInputs(void);
static uint8_t LOAD_ServoReady(uint8_t idx, uint32_t now);

/* Keil Watch 观察电平；仅用于输入诊断，不作为运动授权。 */
volatile uint8_t LOAD_Ch4TestFlag = 0u;

static void LOAD_SampleCh4(void)
{
    taskENTER_CRITICAL();
    LOAD_Ch4TestFlag = Remote_Has_Fresh_Frame(HAL_GetTick(), LOAD_REMOTE_MS) &&
                       remote_ctrl.rc.ch[4] < LOAD_CH4_TRIGGER;
    taskEXIT_CRITICAL();
}

/* 上电初始化动作: 启动等待结束、对应设备反馈就绪后各提交一次。
   角度为绝对角度(度, 0° = 电机反馈零点), 舵机为目标位置/时长(ms)。 */
#define LOAD_INIT_MOTOR_DEG      0.0f
#define LOAD_INIT_SERVO_POS      0u
#define LOAD_INIT_SERVO_MS       500u

/* 装填序列参数: 角度为绝对角度(度, 0° = 电机反馈零点), 按机构实际改 */
#define LOAD_SEQ_M1_DOWN_DEG     90.0f
#define LOAD_SEQ_M1_BACK_DEG     (-90.0f)
#define LOAD_SEQ_SERVO_PUTDOWN   4000u
#define LOAD_SEQ_SERVO_HOME      0u     /* 每发结束舵机回位, 发号循环回来时才能再次动作 */
#define LOAD_SEQ_SERVO_MS        500u
#define LOAD_SEQ_SERVO_TOL       50u
/* 一轮装填的发号 1..3: 同时作为舵机 id 和 ID2 的目标角度 id*120° */
#define LOAD_SEQ_SHOT_NUM        3u

typedef enum {
    LOAD_SEQ_PUTDOWN_M1 = 0,    /* 请求 ID1 转到下压角度 */
    LOAD_SEQ_PUTDOWN_SERVO,     /* 等 ID1 到位后, 请求舵机放下 */
    LOAD_SEQ_M1_BACK,           /* 等舵机到位后, 请求 ID1 回位 */
    LOAD_SEQ_RETOTE_M2,         /* 等 ID1 到位后, 请求 ID2 转到 id*120° */
    LOAD_SEQ_FINISH             /* 等 ID2 到位, 交给发射逻辑 */
} LOAD_Seq_e;

/* 装填触发状态: ch[4] 上升沿与外部 LOAD_Request() 等价, 空闲时开始一轮并让发号 +1。 */
static volatile uint8_t s_cycle_req;     /* 外部任务(如 shoot_task)登记的装填请求 */
static uint8_t s_cycle_active;           /* 1 = 本轮装填进行中 */
static uint8_t s_shot_id;                /* 本轮发号 1..LOAD_SEQ_SHOT_NUM */
static uint8_t s_ch4_prev;               /* 上一周期 ch[4] 触发电平, 用于边沿检测 */
static LOAD_Seq_e s_seq_task = LOAD_SEQ_PUTDOWN_M1;

/* 每周期调用: 检测 ch[4] 0->1 上升沿或外部请求。锁存/故障时终止本轮并丢弃请求; */
static void LOAD_TriggerUpdate(void)
{
    uint8_t edge = (LOAD_Ch4TestFlag && !s_ch4_prev) ? 1u : 0u;
    s_ch4_prev = LOAD_Ch4TestFlag;

    if (LOAD_Blocked())
    {
        s_cycle_active = 0u;
        s_cycle_req = 0u;
        return;
    }
    if (!s_cycle_active && (edge || s_cycle_req))
    {
        s_cycle_req = 0u;
        s_shot_id = (uint8_t)((s_shot_id % LOAD_SEQ_SHOT_NUM) + 1u);
        s_seq_task = LOAD_SEQ_PUTDOWN_M1;
        s_cycle_active = 1u;
    }
}

/**
 * @brief  装填任务主体
 * @note   由 freertos.c 的 LOAD_Task 包装函数调用; 内部自带 while(1)
 *         每个状态只在请求返回 1(已提交)后才推进, 被拒(未启动/离线/忙碌)就下周期重试;
 *         发下一个动作前先等上一个到位, 故障锁存时停在当前状态不再发出请求。
 */
void LOAD_task(void)
{
    LOAD_ServoStatus_t servo;

    LOAD_Init();
    while (1)
    {
        LOAD_SampleCh4();
        LOAD_Supervise();
        LOAD_M1_Process();
        LOAD_M2_Process();
        LOAD_Supervise();  /* 本轮新出现的故障也要阻止舵机写指令 */
        LOAD_Servo_Process();

        /* 上电初始化动作先于装填序列提交: 等设备就绪后回 0°, 被拒就下周期重试。 */
        LOAD_InitRequests();

        /* ch[4] 拨一下(上升沿)或外部 LOAD_Request() 才开始一轮装填, 发号 +1(1..3 循环)。
         * 开始后由 s_cycle_active 推进到本轮结束, 不再依赖 ch[4] 电平;
         * 中途锁存/故障会终止本轮, 复位后需重新触发。 */
        LOAD_TriggerUpdate();

        if (s_cycle_active && !LOAD_Blocked())
            switch (s_seq_task)
            {
            case LOAD_SEQ_PUTDOWN_M1:
                /* 被拒(未在线/未就绪/掉线)就保持本状态重试 */
                if (LOAD_Motor_RequestStep(1u, LOAD_SEQ_M1_DOWN_DEG))
                    s_seq_task = LOAD_SEQ_PUTDOWN_SERVO;
                break;

            case LOAD_SEQ_PUTDOWN_SERVO:
                /* !LOAD_Is_Busy(): ID1 请求已消费且已回到 HOLDING 保持 */
                if (!LOAD_Is_Busy() &&
                    LOAD_Servo_RequestMove(s_shot_id, LOAD_SEQ_SERVO_PUTDOWN, LOAD_SEQ_SERVO_MS))
                    s_seq_task = LOAD_SEQ_M1_BACK;
                break;

            case LOAD_SEQ_M1_BACK:
                /* 等本发对应舵机的位置反馈到达目标附近 */
                if (LOAD_Servo_GetStatus(s_shot_id, &servo) && servo.position_valid &&
                    servo.position + LOAD_SEQ_SERVO_TOL >= LOAD_SEQ_SERVO_PUTDOWN &&
                    servo.position <= LOAD_SEQ_SERVO_PUTDOWN + LOAD_SEQ_SERVO_TOL)
                {
                    if (LOAD_Motor_RequestStep(1u, LOAD_SEQ_M1_BACK_DEG))
                        s_seq_task = LOAD_SEQ_RETOTE_M2;
                }
                break;

            case LOAD_SEQ_RETOTE_M2:
                /* 等 ID1 回位完成后, 让 ID2 转到发号*120°(绝对角度) */
                if (!LOAD_Is_Busy() &&
                    LOAD_Motor_RequestStep(2u, (float)s_shot_id * 120.0f))
                    s_seq_task = LOAD_SEQ_FINISH;
                break;

            case LOAD_SEQ_FINISH:
                /* 等 ID2 到位后让本发舵机回 0(发号循环回来才能再次动作),
                 * 请求被受理即本轮结束, 等下一次触发(下一次发号自动 +1)。 */
                if (!LOAD_Is_Busy() &&
                    LOAD_Servo_RequestMove(s_shot_id, LOAD_SEQ_SERVO_HOME, LOAD_SEQ_SERVO_MS))
                {
                    s_cycle_active = 0u;
                    /* TODO: 通知发射逻辑 */
                }
                break;

            default:
                s_seq_task = LOAD_SEQ_PUTDOWN_M1;
                break;
            }
        LOAD_AutoEnable();  /* 上电自动使能两路电机, 目标为当前位置 */
        osDelay(LOAD_PERIOD_MS);
    }
}


static uint8_t LOAD_ServoReady(uint8_t idx, uint32_t now)
{
    return s_servo_status[idx].online && !s_servo_status[idx].error_status &&
           s_servo_status[idx].position_valid &&
           (uint32_t)(now - s_servo_pos_ms[idx]) <= LOAD_SERVO_TIMEOUT_MS;
}

static uint8_t LOAD_Servo_Send(uint8_t *frame, uint8_t len)
{
    uint8_t i;
    uint8_t sum = 0u;
    HAL_StatusTypeDef status;

    if (s_servo_tx_busy) return 0u;
    /* 锁定时只允许读反馈，等待发送中的帧由 UART 自行结束。 */
    if (frame[4] != 0x02u && LOAD_Blocked()) return 0u;
    for (i = 2u; i < len - 1u; i++) sum = (uint8_t)(sum + frame[i]);
    frame[len - 1u] = (uint8_t)(~sum);

    LOAD_Servo_Debug.last_tx_len = len;
    for (i = 0u; i < len; i++) LOAD_Servo_Debug.last_tx[i] = frame[i];

    s_servo_tx_busy = 1u;
    status = HAL_UART_Transmit_IT(&huart10, frame, len);
    LOAD_Servo_Debug.last_hal_status = (uint32_t)status;
    if (status != HAL_OK)
    {
        LOAD_Servo_Debug.tx_failed++;
        s_servo_tx_busy = 0u;
        return 0u;
    }
    LOAD_Servo_Debug.tx_started++;
    return 1u;
}

/* 写单字节寄存器，并记录本次应答等待状态。 */
static uint8_t LOAD_Servo_SendWriteByte(uint8_t id, uint8_t address, uint8_t value)
{
    if (s_servo_tx_busy) return 0u;

    s_servo_tx[0] = 0xFFu; s_servo_tx[1] = 0xFFu;
    s_servo_tx[2] = id;    s_servo_tx[3] = 0x04u;
    s_servo_tx[4] = 0x03u; s_servo_tx[5] = address;
    s_servo_tx[6] = value;
    if (!LOAD_Servo_Send(s_servo_tx, 8u)) return 0u;
    s_servo_reply_id = id;
    s_servo_reply_ms = HAL_GetTick();
    s_servo_reply_pending = 1u;
    return 1u;
}

static uint8_t LOAD_Servo_SendMove(uint8_t id, uint16_t pos, uint16_t duration)
{
    /* 中断发送仍在读取缓冲区时，不能重新组帧。 */
    if (s_servo_tx_busy) return 0u;

    s_servo_tx[0] = 0xFFu; s_servo_tx[1] = 0xFFu;
    s_servo_tx[2] = id;    s_servo_tx[3] = 0x07u;
    s_servo_tx[4] = 0x03u; s_servo_tx[5] = 0x2Au;
    s_servo_tx[6] = (uint8_t)(pos >> 8);
    s_servo_tx[7] = (uint8_t)pos;
    s_servo_tx[8] = (uint8_t)(duration >> 8);
    s_servo_tx[9] = (uint8_t)duration;
    if (!LOAD_Servo_Send(s_servo_tx, 11u)) return 0u;
    s_servo_reply_id = id;
    s_servo_reply_ms = HAL_GetTick();
    s_servo_reply_pending = 1u;
    return 1u;
}

static uint8_t LOAD_Servo_SendSync(const uint16_t pos[LOAD_SERVO_COUNT], uint16_t duration)
{
    uint8_t i;
    if (s_servo_tx_busy) return 0u;

    s_servo_tx[0] = 0xFFu; s_servo_tx[1] = 0xFFu;
    s_servo_tx[2] = 0xFEu; s_servo_tx[3] = 0x13u;
    s_servo_tx[4] = 0x83u; s_servo_tx[5] = 0x2Au;
    s_servo_tx[6] = 0x04u;
    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
    {
        uint8_t off = (uint8_t)(7u + 5u * i);
        s_servo_tx[off]     = (uint8_t)(i + 1u);
        s_servo_tx[off + 1u] = (uint8_t)(pos[i] >> 8);
        s_servo_tx[off + 2u] = (uint8_t)pos[i];
        s_servo_tx[off + 3u] = (uint8_t)(duration >> 8);
        s_servo_tx[off + 4u] = (uint8_t)duration;
    }
    return LOAD_Servo_Send(s_servo_tx, 23u);
}

static uint8_t LOAD_Servo_SendRead(uint8_t id)
{
    if (s_servo_tx_busy) return 0u;

    s_servo_tx[0] = 0xFFu; s_servo_tx[1] = 0xFFu;
    s_servo_tx[2] = id;    s_servo_tx[3] = 0x04u;
    s_servo_tx[4] = 0x02u; s_servo_tx[5] = 0x38u;
    s_servo_tx[6] = 0x02u;
    if (!LOAD_Servo_Send(s_servo_tx, 8u)) return 0u;
    s_servo_reply_id = id;
    s_servo_reply_ms = HAL_GetTick();
    s_servo_reply_pending = 1u;
    return 1u;
}

/* 上电初始化一只总线舵机, 每轮只发一帧:
   0x1C=1 选舵机模式 -> 目标位置写为当前反馈位置(防止上扭矩时跳变) -> 0x28=1 打开扭矩。
   返回 1 表示本轮已经发了一帧。 */
static uint8_t LOAD_Servo_SetupOne(uint8_t idx)
{
    uint8_t id = (uint8_t)(idx + 1u);

    switch (s_servo_setup_stage[idx])
    {
    case 0u:
        if (!LOAD_Servo_SendWriteByte(id, 0x1Cu, 1u)) return 0u;
        s_servo_setup_stage[idx] = 1u;
        return 1u;
    case 1u:
        if (!LOAD_Servo_SendMove(id, s_servo_status[idx].position, 0u)) return 0u;
        s_servo_setup_stage[idx] = 2u;
        return 1u;
    case 2u:
        if (!LOAD_Servo_SendWriteByte(id, 0x28u, 1u)) return 0u;
        s_servo_setup_stage[idx] = 3u;
        return 1u;
    default:
        return 0u;
    }
}

static void LOAD_Servo_Process(void)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();
    uint16_t pos[LOAD_SERVO_COUNT];
    uint16_t duration;

    if (s_servo_tx_busy) return;
    if (s_servo_reply_pending)
    {
        if ((uint32_t)(now - s_servo_reply_ms) < LOAD_SERVO_REPLY_MS) return;
        s_servo_reply_pending = 0u;
    }

    taskENTER_CRITICAL();
    if (s_servo_sync_pending)
    {
        for (i = 0; i < LOAD_SERVO_COUNT; i++)
            if (LOAD_Blocked() || !LOAD_ServoReady(i, HAL_GetTick()))
            {
                s_servo_sync_pending = 0u;
                break;
            }
    }
    if (s_servo_sync_pending)
    {
        for (i = 0u; i < LOAD_SERVO_COUNT; i++) pos[i] = s_servo_sync_pos[i];
        duration = s_servo_sync_duration;
        s_servo_sync_pending = 0u;
        taskEXIT_CRITICAL();
        if (!LOAD_Servo_SendSync(pos, duration))
        {
            taskENTER_CRITICAL();
            if (!LOAD_Blocked() && !s_servo_sync_pending)
            {
                for (i = 0u; i < LOAD_SERVO_COUNT; i++) s_servo_sync_pos[i] = pos[i];
                s_servo_sync_duration = duration;
                s_servo_sync_pending = 1u;
            }
            taskEXIT_CRITICAL();
        }
        return;
    }
    taskEXIT_CRITICAL();

    /* 上电初始化不依赖任何运动请求: 反馈就绪的舵机依次推进配置阶段。 */
    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
    {
        uint8_t idx = (uint8_t)((s_servo_next_init + i) % LOAD_SERVO_COUNT);
        uint8_t ready = 0u;
        taskENTER_CRITICAL();
        if (!LOAD_Blocked() && LOAD_ServoReady(idx, HAL_GetTick()))
            ready = 1u;
        taskEXIT_CRITICAL();
        if (!ready || s_servo_setup_stage[idx] >= 3u) continue;
        if (LOAD_Servo_SetupOne(idx))
            s_servo_next_init = (uint8_t)((idx + 1u) % LOAD_SERVO_COUNT);
        return;     /* 本轮只发一帧, 发送失败也等下一轮重试 */
    }

    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
    {
        uint8_t idx = (uint8_t)((s_servo_next_request + i) % LOAD_SERVO_COUNT);
        uint8_t setup_stage;
        taskENTER_CRITICAL();
        if (LOAD_Blocked() || !LOAD_ServoReady(idx, HAL_GetTick()))
            s_servo_request[idx].pending = 0u;
        if (s_servo_request[idx].pending)
        {
            uint16_t target = s_servo_request[idx].position;
            uint16_t time = s_servo_request[idx].duration_ms;
            setup_stage = s_servo_setup_stage[idx];
            if (setup_stage >= 3u) s_servo_request[idx].pending = 0u;
            taskEXIT_CRITICAL();

            /* 舵机还没初始化完就先补配置, 位置请求保持待处理。 */
            if (setup_stage < 3u)
            {
                (void)LOAD_Servo_SetupOne(idx);
                return;
            }

            if (!LOAD_Servo_SendMove((uint8_t)(idx + 1u), target, time))
            {
                taskENTER_CRITICAL();
                if (!LOAD_Blocked() && !s_servo_request[idx].pending)
                {
                    s_servo_request[idx].position = target;
                    s_servo_request[idx].duration_ms = time;
                    s_servo_request[idx].pending = 1u;
                }
                taskEXIT_CRITICAL();
            }
            s_servo_next_request = (uint8_t)((idx + 1u) % LOAD_SERVO_COUNT);
            return;
        }
        taskEXIT_CRITICAL();
    }

    if ((uint32_t)(now - s_servo_poll_ms) >= LOAD_SERVO_POLL_MS)
    {
        if (LOAD_Servo_SendRead((uint8_t)(s_servo_next_poll + 1u)))
        {
            s_servo_next_poll = (uint8_t)((s_servo_next_poll + 1u) % LOAD_SERVO_COUNT);
            s_servo_poll_ms = now;
        }
    }
}

/* Functions --------------------------------------------------------------- */
/**
 * @brief  初始化两路 4310 的类型/模式/ID
 * @note   使能在启动等待期结束后由 LOAD_AutoEnable 自动发起;
 *         舵机初始化(选模式/写入当前位置/开扭矩)由 LOAD_Servo_Process 自动推进。
 */
static void LOAD_Init(void)
{
    uint8_t i;
    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        LOAD_Motor[i].Motor_Type          = DM_J4310;
        LOAD_Motor[i].Mode                = LOAD_MODE;
        LOAD_Motor[i].ID_Set.TxIdentifier = load_tx_id[i];
        LOAD_Motor[i].ID_Set.RxIdentifier = load_rx_id[i];
    }
    /* 初始化动作不在这里提交: 此时还没过启动等待、没有任何反馈, 请求必被拒绝。
       由 LOAD_InitRequests 在任务循环里等就绪后各提交一次。 */
}

/**
 * @brief  给两路 4310 发失能帧
 */
static void LOAD_Disable(void)
{
    uint8_t i;

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        (void)DM_Disable_Motor(&hfdcan2,
                               (uint16_t)LOAD_Motor[i].ID_Set.TxIdentifier,
                               (uint16_t)LOAD_Motor[i].Mode,
                               0u);
    }
}

/* 调用方在任务临界区内读取时间戳和反馈。 */
static LOAD_StopReason LOAD_CheckInputs(void)
{
    uint32_t now = HAL_GetTick();
    if (LOAD_Motor[0].Data.state > 1u) return LOAD_STOP_M1;
    if (LOAD_Motor[1].Data.state > 1u) return LOAD_STOP_M2;
    if (!Remote_Has_Fresh_Frame(now, LOAD_REMOTE_MS)) return LOAD_STOP_REMOTE;
    if (!LOAD_RxCount[0] || (uint32_t)(now - s_last_rx_ms[0]) > LOAD_M1_RX_MS)
        return LOAD_STOP_M1_OFFLINE;
    if (!LOAD_RxCount[1] || (uint32_t)(now - s_last_rx_ms[1]) > LOAD_M2_RX_MS)
        return LOAD_STOP_M2_OFFLINE;
    return LOAD_STOP_NONE;
}

static uint8_t LOAD_Blocked(void)
{
    return !s_started || s_abort || s_stop != LOAD_STOP_NONE ||
           s_m1.state == LOAD_PHASE_FAULT || s_m2.state == LOAD_PHASE_FAULT;
}

/* 调用方持有任务临界区。只取消尚未发送的请求。 */
static void LOAD_CancelPending(void)
{
    uint8_t i;
    s_m1_req = 0u;
    s_m2_req = 0u;
    s_servo_sync_pending = 0u;
    for (i = 0; i < LOAD_SERVO_COUNT; i++)
        s_servo_request[i].pending = 0u;
}

static void LOAD_Supervise(void)
{
    static uint8_t initialized;
    static uint32_t boot_ms;
    uint8_t disable = 0u;
    uint32_t now;
    LOAD_StopReason reason;
    taskENTER_CRITICAL();
    now = HAL_GetTick();
    if (!initialized) { boot_ms = now; initialized = 1u; }
    if (!s_started && (uint32_t)(now - boot_ms) >= LOAD_STARTUP_MS)
        s_started = 1u;
    reason = LOAD_CheckInputs();
    if (s_stop == LOAD_STOP_NONE)
    {
        if (s_abort) s_stop = LOAD_STOP_ABORT;
        else if (s_m1.state == LOAD_PHASE_FAULT) s_stop = LOAD_STOP_M1;
        else if (s_m2.state == LOAD_PHASE_FAULT) s_stop = LOAD_STOP_M2;
        else if (s_started)
        {
            /* 启动期(遥控器/电机尚未就绪)只等待, 不锁存; 全部健康过一次后
             * 再出现掉线、遥控超时或电机保护状态才锁存并失能。 */
            if (reason == LOAD_STOP_NONE) s_armed = 1u;
            else if (s_armed) s_stop = reason;
        }
    }
    if (s_stop != LOAD_STOP_NONE)
    {
        LOAD_CancelPending();

        if (!s_stop_sent || (uint32_t)(now - s_disable_ms) >= LOAD_RX_TIMEOUT_MS)
        {
            disable = !s_stop_sent || LOAD_Motor[0].Data.state != 0u ||
                      LOAD_Motor[1].Data.state != 0u || !LOAD_Online[0] || !LOAD_Online[1];
            s_disable_ms = now;
        }
    }
    taskEXIT_CRITICAL();
    if (disable)
    {
        LOAD_Disable();
        taskENTER_CRITICAL();
        if (!s_stop_sent)
        {
            s_stop_count[0] = LOAD_RxCount[0];
            s_stop_count[1] = LOAD_RxCount[1];
            s_stop_sent = 1u;
        }
        taskEXIT_CRITICAL();
    }
}

/* 周期查询与使能独立。离线时保留最后一次反馈，便于查看故障码。 */
static void LOAD_RefreshFeedback(uint8_t idx)
{
    static uint32_t last_refresh_ms[LOAD_MOTOR_NUM];
    uint32_t now = HAL_GetTick();
    uint32_t last_rx, count;

    if ((uint32_t)(now - last_refresh_ms[idx]) < LOAD_REFRESH_MS) return;
    last_refresh_ms[idx] = now;

    taskENTER_CRITICAL();
    last_rx = s_last_rx_ms[idx];
    count = LOAD_RxCount[idx];
    taskEXIT_CRITICAL();
    LOAD_Online[idx] = (count != 0u &&
                        (uint32_t)(HAL_GetTick() - last_rx) <= LOAD_RX_TIMEOUT_MS);

    if (DM_Motor_Refresh(&hfdcan2, (uint16_t)LOAD_Motor[idx].ID_Set.TxIdentifier) == HAL_OK)
        LOAD_RefreshCount[idx]++;
    else
        LOAD_RefreshFailed[idx]++;
}

/* 上电后自动使能两路 4310: 目标取当前反馈位置, 不产生运动。
   只处理空闲且没有待发请求的一路, 序列提交的请求优先。 */
static void LOAD_AutoEnable(void)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();

    for (i = 0u; i < LOAD_MOTOR_NUM; i++)
    {
        LOAD_MotorContext *motor = (i == 0u) ? &s_m1 : &s_m2;
        volatile uint8_t *pending = (i == 0u) ? &s_m1_req : &s_m2_req;
        volatile float *target = (i == 0u) ? &s_m1_req_rad : &s_m2_req_rad;
        uint32_t *stamp = (i == 0u) ? &s_m1_request_ms : &s_m2_request_ms;
        uint32_t rx_ms = (i == 0u) ? LOAD_M1_RX_MS : LOAD_M2_RX_MS;

        taskENTER_CRITICAL();
        if (!LOAD_Blocked() && motor->state == LOAD_PHASE_IDLE && !*pending &&
            LOAD_Motor[i].Data.state <= 1u &&
            LOAD_RxCount[i] != 0u && (uint32_t)(now - s_last_rx_ms[i]) <= rx_ms)
        {
            *stamp = now;
            *target = LOAD_Motor[i].Data.pos;
            *pending = 1u;
        }
        taskEXIT_CRITICAL();
    }
}

/* 初始化运动请求不走 LOAD_Motor_RequestStep / LOAD_Servo_RequestMove:
   那两个入口要求遥控新鲜且两路电机都在线(LOAD_CheckInputs), 而初始化动作
   只依赖对应设备就绪, 上电时遥控未开也应能执行。 */
static uint8_t LOAD_Init_MotorRequest(uint8_t idx, float deg)
{
    LOAD_MotorContext *motor = (idx == 0u) ? &s_m1 : &s_m2;
    volatile uint8_t *pending = (idx == 0u) ? &s_m1_req : &s_m2_req;
    volatile float *target = (idx == 0u) ? &s_m1_req_rad : &s_m2_req_rad;
    uint32_t *stamp = (idx == 0u) ? &s_m1_request_ms : &s_m2_request_ms;
    uint32_t rx_ms = (idx == 0u) ? LOAD_M1_RX_MS : LOAD_M2_RX_MS;
    uint8_t ok = 0u;
    uint32_t now = HAL_GetTick();

    taskENTER_CRITICAL();
    if (!LOAD_Blocked() && !*pending &&
        (motor->state == LOAD_PHASE_IDLE || motor->state == LOAD_PHASE_HOLDING) &&
        LOAD_Motor[idx].Data.state <= 1u &&
        LOAD_RxCount[idx] != 0u && (uint32_t)(now - s_last_rx_ms[idx]) <= rx_ms)
    {
        *stamp = now;
        *target = deg * LOAD_DEG_TO_RAD;
        *pending = 1u;
        ok = 1u;
    }
    taskEXIT_CRITICAL();
    return ok;
}

static uint8_t LOAD_Init_ServoRequest(uint8_t idx)
{
    uint8_t ok = 0u;

    taskENTER_CRITICAL();
    if (!LOAD_Blocked() && LOAD_ServoReady(idx, HAL_GetTick()) &&
        !s_servo_sync_pending && !s_servo_request[idx].pending)
    {
        s_servo_request[idx].position = LOAD_INIT_SERVO_POS;
        s_servo_request[idx].duration_ms = LOAD_INIT_SERVO_MS;
        s_servo_request[idx].pending = 1u;
        ok = 1u;
    }
    taskEXIT_CRITICAL();
    return ok;
}

/* 上电初始化动作: 启动等待结束后, 两路电机和各舵机就绪一个提交一个,
   返回 0 表示设备还没就绪或正忙, 下周期继续重试。 */
static void LOAD_InitRequests(void)
{
    static uint8_t motor_done[LOAD_MOTOR_NUM];
    static uint8_t servo_done;
    uint8_t i;

    if (LOAD_Blocked()) return;

    for (i = 0u; i < LOAD_MOTOR_NUM; i++)
    {
        if (!motor_done[i] && LOAD_Init_MotorRequest(i, LOAD_INIT_MOTOR_DEG))
            motor_done[i] = 1u;
    }
    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
    {
        if (!(servo_done & (1u << i)) && LOAD_Init_ServoRequest(i))
            servo_done |= (uint8_t)(1u << i);
    }
}

/* ID1 位置控制，控制函数提前返回时仍刷新反馈。 */
static void LOAD_M1_Process(void)
{
    if (!LOAD_Blocked()) LOAD_M1_Control();
    LOAD_RefreshFeedback(0u);
}

/* 故障锁存，需人工确认复位。掉线时仍尝试失能，不自动续转。 */
static void LOAD_M1_Fault(uint32_t now)
{
    s_m1.state = LOAD_PHASE_FAULT;
    s_m1.started_ms = now;
    s_m1_req = 0u;      /* 丢弃未执行的步进请求 */
    (void)DM_Disable_Motor(&hfdcan2, LOAD_M1_TX_ID, Mit_mode, 0u);
}

/* 只计算相邻两次反馈间的位移。支持整个 MIT 量程或单圈反馈回绕。
   只接受在本次采样间隔内物理上可能的变化，其他跳变交给故障处理。 */
static uint8_t LOAD_M1_Track(float pos, float vel, uint32_t sample_ms)
{
    const float span = J4310_P_MAX - J4310_P_MIN;
    const float turn = 6.2831853072f;
    uint32_t dt = sample_ms - s_m1.sample_ms;
    float delta = pos - s_m1.last_pos;
    float limit = J4310_V_MAX * 0.001f * (float)(dt + 1u) + 0.01f;

    if (dt > LOAD_M1_RX_MS) return 0u;
    if (delta > span * 0.5f) delta -= span;
    else if (delta < -span * 0.5f) delta += span;
    else if (delta > turn * 0.5f) delta -= turn;
    else if (delta < -turn * 0.5f) delta += turn;
    if (delta > limit || delta < -limit) return 0u;

    /* 某些固件超出量程后可能钳住位置，不能继续盲转。 */
    if (pos != s_m1.last_pos || (vel < 0.5f && vel > -0.5f))
        s_m1.last_change_ms = sample_ms;
    else if ((uint32_t)(sample_ms - s_m1.last_change_ms) >= LOAD_M1_RX_MS)
        return 0u;

    s_m1.last_pos = pos;
    s_m1.sample_ms = sample_ms;
    s_m1.error -= delta;
    return 1u;
}

static void LOAD_M1_Control(void)
{
    uint8_t requested = 0u;
    uint32_t now, sample_ms, count;
    uint16_t status;
    float pos, vel, speed, target = 0.0f;
    /* CAN2 中断同时更新位置、速度和时间戳，必须取自同一帧。 */
    taskENTER_CRITICAL();
    pos = LOAD_Motor[0].Data.pos;
    vel = LOAD_Motor[0].Data.vel;
    status = LOAD_Motor[0].Data.state;
    sample_ms = s_last_rx_ms[0];
    count = LOAD_RxCount[0];
    taskEXIT_CRITICAL();
    now = HAL_GetTick();

    /* 只消费统一入口提交的请求。 */
    taskENTER_CRITICAL();
    if (s_m1_req && (uint32_t)(HAL_GetTick() - s_m1_request_ms) > LOAD_M1_RX_MS)
        s_m1_req = 0u;
    if (s_m1_req &&
        (s_m1.state == LOAD_PHASE_HOLDING ||
         (s_m1.state == LOAD_PHASE_IDLE && count != 0u &&
          (uint32_t)(now - sample_ms) <= LOAD_M1_RX_MS)))
    {
        s_m1_req = 0u;
        requested = 1u;
        target = s_m1_req_rad;
    }
    taskEXIT_CRITICAL();

    if (s_m1.state == LOAD_PHASE_FAULT)
    {
        if (status == 1u && (uint32_t)(now - s_m1.started_ms) >= LOAD_REFRESH_MS)
            LOAD_M1_Fault(now);
        return;
    }
    if (s_m1.state == LOAD_PHASE_IDLE)
    {
        if (!requested || !count || (uint32_t)(now - sample_ms) > LOAD_M1_RX_MS) return;
        if (LOAD_Motor[0].Mode != Mit_mode || status > 1u)
        {
            LOAD_M1_Fault(now);
            return;
        }
        s_m1.started_ms = now;

        s_m1.target = target;
        s_m1.state = LOAD_PHASE_ENABLING;
        if (status == 0u)
        {
            if (LOAD_Blocked()) return;
            (void)DM_Enable_Motor(&hfdcan2, LOAD_M1_TX_ID, Mit_mode, 0u);
            return;
        }
    }
    if (s_m1.state == LOAD_PHASE_ENABLING)
    {
        if (status > 1u || (uint32_t)(now - s_m1.started_ms) >= LOAD_ENABLE_WAIT_MS)
        {
            LOAD_M1_Fault(now);
            return;
        }
        if (status != 1u || (uint32_t)(now - sample_ms) > LOAD_M1_RX_MS) return;
        s_m1.last_pos = pos;
        s_m1.sample_ms = s_m1.last_change_ms = sample_ms;
        s_m1.error = 0.0f;
        s_m1.state = LOAD_PHASE_HOLDING;
        requested = 1u;
        target = s_m1.target;
    }

    if (status != 1u || (uint32_t)(now - sample_ms) > LOAD_M1_RX_MS ||
        !LOAD_M1_Track(pos, vel, sample_ms))
    {
        LOAD_M1_Fault(now);
        return;
    }

    /* 偏离目标过多(走错方向/卡住)时停机，禁止持续追赶错误目标。 */
    if (s_m1.error > s_m1.error_bound || s_m1.error < -s_m1.error_bound ||
        (s_m1.state == LOAD_PHASE_HOLDING &&
         (s_m1.error > 0.5f || s_m1.error < -0.5f)))
    {
        LOAD_M1_Fault(now);
        return;
    }
    if (s_m1.state == LOAD_PHASE_HOLDING && requested)
    {
        s_m1.error = target - s_m1.last_pos;
        /* 本次最多允许偏离初始误差 0.5 rad(约 28°), 用于抓反向/卡死。 */
        s_m1.error_bound = (s_m1.error >= 0.0f ? s_m1.error : -s_m1.error) + 0.5f;
        s_m1.started_ms = now;
        s_m1.settling = 0u;
        s_m1.state = LOAD_PHASE_MOVING;
    }
    if (s_m1.state == LOAD_PHASE_MOVING)
    {
        if ((uint32_t)(now - s_m1.started_ms) >= LOAD_MOVE_TIMEOUT_MS)
        {
            LOAD_M1_Fault(now);
            return;
        }
        if (s_m1.error > -LOAD_M1_POS_TOL && s_m1.error < LOAD_M1_POS_TOL &&
            vel > -LOAD_M1_VEL_TOL && vel < LOAD_M1_VEL_TOL)
        {
            if (!s_m1.settling)
            {
                s_m1.stable_ms = now;
                s_m1.settling = 1u;
            }
            if ((uint32_t)(now - s_m1.stable_ms) >= LOAD_SETTLE_MS)
                s_m1.state = LOAD_PHASE_HOLDING;
        }
        else s_m1.settling = 0u;
    }

    /* MIT 内部 Kp=0，绝不发送累加位置。未限速时等效力矩为
       LOAD_KP * error - LOAD_KD * vel。到位后继续每周期纠偏。 */
    speed = (LOAD_KP / LOAD_KD) * s_m1.error;
    if (speed > LOAD_M1_MAX_SPEED) speed = LOAD_M1_MAX_SPEED;
    if (speed < -LOAD_M1_MAX_SPEED) speed = -LOAD_M1_MAX_SPEED;
    if (LOAD_Blocked()) return;
    DM_Motor_Ctrl(&hfdcan2, &LOAD_Motor[0], 0.0f, speed, 0.0f, LOAD_KD, 0.0f, 0u);
}


/* ID2 保留原控制逻辑，控制函数提前返回时仍刷新反馈。 */
static void LOAD_M2_Process(void)
{
    if (!LOAD_Blocked()) LOAD_M2_Control();
    LOAD_RefreshFeedback(1u);
}

/* 故障锁存，需人工确认复位。掉线时仍尝试失能，不自动续转。 */
static void LOAD_M2_Fault(uint32_t now)
{
    s_m2.state = LOAD_PHASE_FAULT;
    s_m2.started_ms = now;
    s_m2_req = 0u;      /* 丢弃未执行的步进请求 */
    (void)DM_Disable_Motor(&hfdcan2, LOAD_M2_TX_ID, Mit_mode, 0u);
}

/* 只计算相邻两次反馈间的位移。支持整个 MIT 量程或单圈反馈回绕。
   只接受在本次采样间隔内物理上可能的变化，其他跳变交给故障处理。 */
static uint8_t LOAD_M2_Track(float pos, float vel, uint32_t sample_ms)
{
    const float span = J4310_P_MAX - J4310_P_MIN;
    const float turn = 6.2831853072f;
    uint32_t dt = sample_ms - s_m2.sample_ms;
    float delta = pos - s_m2.last_pos;
    float limit = J4310_V_MAX * 0.001f * (float)(dt + 1u) + 0.01f;

    if (dt > LOAD_M2_RX_MS) return 0u;
    if (delta > span * 0.5f) delta -= span;
    else if (delta < -span * 0.5f) delta += span;
    else if (delta > turn * 0.5f) delta -= turn;
    else if (delta < -turn * 0.5f) delta += turn;
    if (delta > limit || delta < -limit) return 0u;

    /* 某些固件超出量程后可能钳住位置，不能继续盲转。 */
    if (pos != s_m2.last_pos || (vel < 0.5f && vel > -0.5f))
        s_m2.last_change_ms = sample_ms;
    else if ((uint32_t)(sample_ms - s_m2.last_change_ms) >= LOAD_M2_RX_MS)
        return 0u;

    s_m2.last_pos = pos;
    s_m2.sample_ms = sample_ms;
    s_m2.error -= delta;
    return 1u;
}

static void LOAD_M2_Control(void)
{
    uint8_t requested = 0u;
    uint32_t now, sample_ms, count;
    uint16_t status;
    float pos, vel, speed, target = 0.0f;
    /* CAN2 中断同时更新位置、速度和时间戳，必须取自同一帧。 */
    taskENTER_CRITICAL();
    pos = LOAD_Motor[1].Data.pos;
    vel = LOAD_Motor[1].Data.vel;
    status = LOAD_Motor[1].Data.state;
    sample_ms = s_last_rx_ms[1];
    count = LOAD_RxCount[1];
    taskEXIT_CRITICAL();
    now = HAL_GetTick();

    /* 只消费统一入口提交的请求。 */
    taskENTER_CRITICAL();
    if (s_m2_req && (uint32_t)(HAL_GetTick() - s_m2_request_ms) > LOAD_M2_RX_MS)
        s_m2_req = 0u;
    if (s_m2_req &&
        (s_m2.state == LOAD_PHASE_HOLDING ||
         (s_m2.state == LOAD_PHASE_IDLE && count != 0u &&
          (uint32_t)(now - sample_ms) <= LOAD_M2_RX_MS)))
    {
        s_m2_req = 0u;
        requested = 1u;
        target = s_m2_req_rad;
    }
    taskEXIT_CRITICAL();

    if (s_m2.state == LOAD_PHASE_FAULT)
    {
        if (status == 1u && (uint32_t)(now - s_m2.started_ms) >= LOAD_REFRESH_MS)
            LOAD_M2_Fault(now);
        return;
    }
    if (s_m2.state == LOAD_PHASE_IDLE)
    {
        if (!requested || !count || (uint32_t)(now - sample_ms) > LOAD_M2_RX_MS) return;
        if (LOAD_Motor[1].Mode != Mit_mode || status > 1u)
        {
            LOAD_M2_Fault(now);
            return;
        }
        s_m2.started_ms = now;

        s_m2.target = target;
        s_m2.state = LOAD_PHASE_ENABLING;
        if (status == 0u)
        {
            if (LOAD_Blocked()) return;
            (void)DM_Enable_Motor(&hfdcan2, LOAD_M2_TX_ID, Mit_mode, 0u);
            return;
        }
    }
    if (s_m2.state == LOAD_PHASE_ENABLING)
    {
        if (status > 1u || (uint32_t)(now - s_m2.started_ms) >= LOAD_ENABLE_WAIT_MS)
        {
            LOAD_M2_Fault(now);
            return;
        }
        if (status != 1u || (uint32_t)(now - sample_ms) > LOAD_M2_RX_MS) return;
        s_m2.last_pos = pos;
        s_m2.sample_ms = s_m2.last_change_ms = sample_ms;
        s_m2.error = 0.0f;
        s_m2.state = LOAD_PHASE_HOLDING;
        requested = 1u;
        target = s_m2.target;
    }

    if (status != 1u || (uint32_t)(now - sample_ms) > LOAD_M2_RX_MS ||
        !LOAD_M2_Track(pos, vel, sample_ms))
    {
        LOAD_M2_Fault(now);
        return;
    }

    /* 偏离目标过多(走错方向/卡住)时停机，禁止持续追赶错误目标。 */
    if (s_m2.error > s_m2.error_bound || s_m2.error < -s_m2.error_bound ||
        (s_m2.state == LOAD_PHASE_HOLDING &&
         (s_m2.error > 0.5f || s_m2.error < -0.5f)))
    {
        LOAD_M2_Fault(now);
        return;
    }
    if (s_m2.state == LOAD_PHASE_HOLDING && requested)
    {
        s_m2.error = target - s_m2.last_pos;
        /* 本次最多允许偏离初始误差 0.5 rad(约 28°), 用于抓反向/卡死。 */
        s_m2.error_bound = (s_m2.error >= 0.0f ? s_m2.error : -s_m2.error) + 0.5f;
        s_m2.started_ms = now;
        s_m2.settling = 0u;
        s_m2.state = LOAD_PHASE_MOVING;
    }
    if (s_m2.state == LOAD_PHASE_MOVING)
    {
        if ((uint32_t)(now - s_m2.started_ms) >= LOAD_MOVE_TIMEOUT_MS)
        {
            LOAD_M2_Fault(now);
            return;
        }
        if (s_m2.error > -LOAD_M2_POS_TOL && s_m2.error < LOAD_M2_POS_TOL &&
            vel > -LOAD_M2_VEL_TOL && vel < LOAD_M2_VEL_TOL)
        {
            if (!s_m2.settling)
            {
                s_m2.stable_ms = now;
                s_m2.settling = 1u;
            }
            if ((uint32_t)(now - s_m2.stable_ms) >= LOAD_SETTLE_MS)
                s_m2.state = LOAD_PHASE_HOLDING;
        }
        else s_m2.settling = 0u;
    }

    /* MIT 内部 Kp=0，绝不发送累加位置。未限速时等效力矩为
       LOAD_KP * error - LOAD_KD * vel。到位后继续每周期纠偏。 */
    speed = (LOAD_KP / LOAD_KD) * s_m2.error;
    if (speed > LOAD_M2_MAX_SPEED) speed = LOAD_M2_MAX_SPEED;
    if (speed < -LOAD_M2_MAX_SPEED) speed = -LOAD_M2_MAX_SPEED;
    if (LOAD_Blocked()) return;
    DM_Motor_Ctrl(&hfdcan2, &LOAD_Motor[1], 0.0f, speed, 0.0f, LOAD_KD, 0.0f, 0u);
}

/* 两路共用入口。返回 1 仅表示请求已提交。 */
uint8_t LOAD_Motor_RequestStep(uint8_t motor_id, float deg)
{
    if ((motor_id != 1u && motor_id != 2u) ||
        !(deg >= -LOAD_ABS_MAX_DEG && deg <= LOAD_ABS_MAX_DEG)) return 0u;

    LOAD_MotorContext *motor = motor_id == 1u ? &s_m1 : &s_m2;
    volatile uint8_t *pending = motor_id == 1u ? &s_m1_req : &s_m2_req;
    volatile float *target = motor_id == 1u ? &s_m1_req_rad : &s_m2_req_rad;
    uint32_t *stamp = motor_id == 1u ? &s_m1_request_ms : &s_m2_request_ms;

    taskENTER_CRITICAL();
    if (LOAD_Blocked() || *pending || LOAD_CheckInputs() != LOAD_STOP_NONE ||
        (motor->state != LOAD_PHASE_IDLE && motor->state != LOAD_PHASE_HOLDING))
    {
        taskEXIT_CRITICAL();
        return 0u;
    }
    *stamp = HAL_GetTick();
    *target = deg * LOAD_DEG_TO_RAD;
    *pending = 1u;
    taskEXIT_CRITICAL();
    return 1u;
}

uint8_t LOAD_Motor_GetStatus(uint8_t id, LOAD_MotorStatus *out)
{
    uint8_t idx;
    uint32_t age;
    if (id < 1u || id > LOAD_MOTOR_NUM || out == NULL) return 0u;
    idx = id - 1u;

    /* 反馈和采样时间必须来自同一帧。锁内不发送指令。 */
    taskENTER_CRITICAL();
    out->position_rad = LOAD_Motor[idx].Data.pos;
    out->velocity_rad_s = LOAD_Motor[idx].Data.vel;
    out->drive_state = LOAD_Motor[idx].Data.state;
    out->last_rx_ms = s_last_rx_ms[idx];
    out->rx_count = LOAD_RxCount[idx];
    out->phase = idx == 0u ? s_m1.state : s_m2.state;
    age = (uint32_t)(HAL_GetTick() - out->last_rx_ms);
    taskEXIT_CRITICAL();

    out->online = out->rx_count && age <= LOAD_RX_TIMEOUT_MS;
    out->fresh = out->rx_count && age <= (idx == 0u ? LOAD_M1_RX_MS : LOAD_M2_RX_MS);
    out->fault = out->phase == LOAD_PHASE_FAULT || out->drive_state > 1u;
    return 1u;
}


/* 供其他任务(如 shoot_task 的任务标志位)请求装填, 等价于拨一次 ch[4]:
   只登记请求, 由 LOAD_task 在空闲且未锁定时开始一轮并让发号 +1。
   每次调用只装一发, shots 仅作非零判断; 返回 1 已登记, 0 被拒绝。 */
uint8_t LOAD_Request(uint8_t shots)
{
    uint8_t ok = 0u;
    if (shots == 0u) return 0u;
    taskENTER_CRITICAL();
    if (!LOAD_Blocked() && !s_cycle_active && !s_cycle_req)
    {
        s_cycle_req = 1u;
        ok = 1u;
    }
    taskEXIT_CRITICAL();
    return ok;
}

void LOAD_Abort(void)
{
    taskENTER_CRITICAL();
    s_stop_sent = 0u;
    s_abort = 1u;
    LOAD_CancelPending();
    taskEXIT_CRITICAL();
}

LOAD_StopReason LOAD_GetStopReason(void)
{
    if (s_stop != LOAD_STOP_NONE) return s_stop;
    if (s_abort) return LOAD_STOP_ABORT;
    if (s_m1.state == LOAD_PHASE_FAULT) return LOAD_STOP_M1;
    if (s_m2.state == LOAD_PHASE_FAULT) return LOAD_STOP_M2;
    return LOAD_STOP_NONE;
}

/* 只允许现场人工确认后调用。要求两路均在失能请求之后回报禁用。 */
uint8_t LOAD_ResetStop(void)
{
    taskENTER_CRITICAL();
    if (!s_started || !s_stop_sent || s_stop == LOAD_STOP_NONE ||
        LOAD_CheckInputs() != LOAD_STOP_NONE ||
        LOAD_RxCount[0] == s_stop_count[0] || LOAD_RxCount[1] == s_stop_count[1] ||
        LOAD_Motor[0].Data.state != 0u || LOAD_Motor[1].Data.state != 0u ||
        remote_ctrl.rc.ch[LOAD_RESET_CH] < LOAD_M1_RELEASE ||
        remote_ctrl.rc.ch[4] < LOAD_M2_RELEASE || s_servo_tx_busy)
    {
        taskEXIT_CRITICAL();
        return 0u;
    }
    LOAD_CancelPending();
    s_m1.state = LOAD_PHASE_IDLE;
    s_m2.state = LOAD_PHASE_IDLE;

    s_stop_sent = s_abort = 0u;
    s_stop = LOAD_STOP_NONE;
    taskEXIT_CRITICAL();
    return 1u;
}

uint8_t LOAD_Is_Busy(void)
{
    uint8_t i, busy;
    taskENTER_CRITICAL();
    busy = s_m1_req || s_m2_req || s_servo_sync_pending ||
           s_m1.state == LOAD_PHASE_ENABLING || s_m1.state == LOAD_PHASE_MOVING ||
           s_m2.state == LOAD_PHASE_ENABLING || s_m2.state == LOAD_PHASE_MOVING;
    for (i = 0; i < LOAD_SERVO_COUNT; i++) busy |= s_servo_request[i].pending;
    if (LOAD_Blocked()) busy = 0u;
    taskEXIT_CRITICAL();
    return busy;
}

uint8_t LOAD_Is_Done(void)
{
    /* 没有整体完成凭据，单路 HOLDING 不得作为整机完成信号。 */
    return 0u;
}

uint8_t LOAD_Is_Fault(void)
{
    return LOAD_GetStopReason() != LOAD_STOP_NONE;
}

void LOAD_RxUpdate(uint32_t id, uint8_t *data, uint32_t len)
{
    uint8_t i;

    if (data == NULL || len != FDCAN_DLC_BYTES_8) return;

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        /* 同时核对 Master ID 和反馈首字节中的电机编号。 */
        if (id == LOAD_Motor[i].ID_Set.RxIdentifier &&
            (data[0] & 0x0Fu) == (LOAD_Motor[i].ID_Set.TxIdentifier & 0x0Fu))
        {
            DM_Motor_Info_Update(&LOAD_Motor[i], data, len);
            s_last_rx_ms[i] = HAL_GetTick();
            LOAD_RxCount[i]++;
            return;
        }
    }
}

uint8_t LOAD_Servo_RequestMove(uint8_t id, uint16_t position, uint16_t duration_ms)
{
    uint8_t idx;
    if (id < 1u || id > LOAD_SERVO_COUNT || position > LOAD_SERVO_MAX_POS) return 0u;
    idx = (uint8_t)(id - 1u);
    taskENTER_CRITICAL();
    if (LOAD_Blocked() || LOAD_CheckInputs() != LOAD_STOP_NONE ||
        !LOAD_ServoReady(idx, HAL_GetTick()) || s_servo_sync_pending ||
        s_servo_request[idx].pending)
    {
        taskEXIT_CRITICAL();
        return 0u;
    }
    s_servo_request[idx].position = position;
    s_servo_request[idx].duration_ms = duration_ms;
    s_servo_request[idx].pending = 1u;
    taskEXIT_CRITICAL();
    return 1u;
}

uint8_t LOAD_Servo_RequestSyncMove(const uint16_t positions[3], uint16_t duration_ms)
{
    uint8_t i;
    if (positions == NULL) return 0u;
    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
        if (positions[i] > LOAD_SERVO_MAX_POS) return 0u;
    taskENTER_CRITICAL();
    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
    {
        if (LOAD_Blocked() || LOAD_CheckInputs() != LOAD_STOP_NONE ||
            !LOAD_ServoReady(i, HAL_GetTick()) || s_servo_sync_pending ||
            s_servo_request[i].pending)
        {
            taskEXIT_CRITICAL();
            return 0u;
        }
    }
    for (i = 0u; i < LOAD_SERVO_COUNT; i++) s_servo_sync_pos[i] = positions[i];
    s_servo_sync_duration = duration_ms;
    s_servo_sync_pending = 1u;
    taskEXIT_CRITICAL();
    return 1u;
}

uint8_t LOAD_Servo_GetStatus(uint8_t id, LOAD_ServoStatus_t *status)
{
    uint8_t idx;
    if (id < 1u || id > LOAD_SERVO_COUNT || status == NULL) return 0u;
    idx = (uint8_t)(id - 1u);
    taskENTER_CRITICAL();
    status->position = s_servo_status[idx].position;
    status->position_valid = LOAD_ServoReady(idx, HAL_GetTick());
    status->error_status = s_servo_status[idx].error_status;
    status->last_rx_ms = s_servo_status[idx].last_rx_ms;
    status->online = s_servo_status[idx].online;
    taskEXIT_CRITICAL();
    status->online = status->online &&
        ((uint32_t)(HAL_GetTick() - status->last_rx_ms) <= LOAD_SERVO_TIMEOUT_MS);
    return 1u;
}

void LOAD_Servo_TxDone(void)
{
    LOAD_Servo_Debug.tx_done++;
    s_servo_tx_busy = 0u;
}

void LOAD_Servo_UartError(void)
{
    LOAD_Servo_Debug.uart_errors++;
    LOAD_Servo_Debug.last_uart_error = huart10.ErrorCode;
    s_servo_tx_busy = 0u;
    s_servo_reply_pending = 0u;
    s_servo_rx_len = 0u;
}

void LOAD_Servo_RxByte(uint8_t byte)
{
    uint8_t i;
    uint8_t sum = 0u;
    uint8_t id;
    uint8_t total;

    LOAD_Servo_Debug.rx_bytes++;
    LOAD_Servo_Debug.rx_recent[LOAD_Servo_Debug.rx_write_index] = byte;
    LOAD_Servo_Debug.rx_write_index =
        (uint8_t)((LOAD_Servo_Debug.rx_write_index + 1u) % 32u);

    if (s_servo_rx_len == 0u)
    {
        if (byte == 0xFFu) { s_servo_rx[0] = byte; s_servo_rx_len = 1u; }
        return;
    }
    if (s_servo_rx_len == 1u)
    {
        if (byte == 0xF5u) { s_servo_rx[1] = byte; s_servo_rx_len = 2u; }
        else if (byte != 0xFFu) s_servo_rx_len = 0u;
        return;
    }

    if (s_servo_rx_len >= LOAD_SERVO_RX_MAX) { s_servo_rx_len = 0u; return; }
    s_servo_rx[s_servo_rx_len++] = byte;
    if (s_servo_rx_len == 4u &&
        (s_servo_rx[3] < 2u || s_servo_rx[3] > LOAD_SERVO_RX_MAX - 4u))
    {
        s_servo_rx_len = 0u;
        return;
    }
    if (s_servo_rx_len < 4u) return;
    total = (uint8_t)(s_servo_rx[3] + 4u);
    if (s_servo_rx_len < total) return;

    for (i = 2u; i < total - 1u; i++) sum = (uint8_t)(sum + s_servo_rx[i]);
    id = s_servo_rx[2];
    if ((uint8_t)(~sum) == s_servo_rx[total - 1u] &&
        id >= 1u && id <= LOAD_SERVO_COUNT)
    {
        uint8_t idx = (uint8_t)(id - 1u);
        LOAD_Servo_Debug.rx_frames++;
        s_servo_status[idx].error_status = s_servo_rx[4];
        s_servo_status[idx].last_rx_ms = HAL_GetTick();
        s_servo_status[idx].online = 1u;
        if (s_servo_reply_pending && id == s_servo_reply_id)
            s_servo_reply_pending = 0u;
        if (s_servo_rx[3] == 4u)
        {
            s_servo_status[idx].position =
                (uint16_t)(((uint16_t)s_servo_rx[5] << 8) | s_servo_rx[6]);
            s_servo_pos_ms[idx] = HAL_GetTick();
            s_servo_status[idx].position_valid =
                !s_servo_status[idx].error_status &&
                s_servo_status[idx].position <= LOAD_SERVO_MAX_POS;
        }
    }
    else
    {
        LOAD_Servo_Debug.rx_rejected_frames++;
    }
    s_servo_rx_len = 0u;
}

/* -------------------------------------------------------------------------- */
