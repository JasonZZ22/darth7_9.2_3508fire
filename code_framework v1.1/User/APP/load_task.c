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
 *     2. 请求 -> 使能 -> 移动到目标 -> 到点稳定 -> DONE 的状态机
 *     3. 反馈掉线看门狗、移动超时、失能
 *     4. UART10 三只总线舵机的请求发送与位置反馈轮询
 * * 具体"怎么装填"由你决定:
 *     - 改顶部"用户配置区"的 ID / 目标位置 / 模式
 *     - 如果是多段动作(抬升->推弹->退回), 把 LOAD_MOVE 拆成多步即可,
 *       状态机骨架不用动
 * * ★ DM_Motor_Ctrl 末尾有 osDelay(delay_time), 这里必须传 0,
 *   否则 1ms 的控制周期会变成 2ms
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "load_task.h"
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

/* 控制模式: Mit_mode / Pos_mode / Spd_mode (定义见 DM_Motor.h)
   ★ 默认 MIT。POS 模式走位置+速度上限, 同样能用到点判据;
     SPD 模式没有位置闭环, LOAD_At_Target() 需要你按时间/速度重写 */
#define LOAD_MODE               Mit_mode

/* 电机 ID: TxIdentifier = 控制帧 ID(电机 CAN ID),
            RxIdentifier = 主 ID(反馈帧 ID)。
   ★ 按你实际拨码改, 两路不能重复 */
#define LOAD_M1_TX_ID           0x01u
#define LOAD_M1_RX_ID           0x11u
#define LOAD_M2_TX_ID           0x02u
#define LOAD_M2_RX_ID           0x12u

/* 目标位置(rad, J4310 范围 ±12.5)。装填完成时两个电机应到的位置。
   ★ 上电先手动把机构摆到"装填完成"位置, 从反馈里读 pos 填进来 */
#define LOAD_M1_TARGET_POS      0.0f
#define LOAD_M2_TARGET_POS      0.0f

/* MIT 模式的位置/阻尼增益。J4310 常用 kp 20~60, kd 1~3,
   先给一组保守值, 按实际刚度/抖动调 */
#define LOAD_KP                 20.0f
#define LOAD_KD                 1.0f

/* POS 模式的速度上限 / SPD 模式的目标速度(rad/s) */
#define LOAD_VEL_MAX            5.0f

/* 到点判据: 位置误差(rad)和速度(rad/s)同时低于阈值 */
#define LOAD_POS_TOL            0.08f
#define LOAD_VEL_TOL            1.0f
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

#define LOAD_SERVO_COUNT        3u
#define LOAD_SERVO_MAX_POS      4095u
#define LOAD_SERVO_POLL_MS      40u
#define LOAD_SERVO_TIMEOUT_MS   300u
#define LOAD_SERVO_REPLY_MS     10u
#define LOAD_SERVO_RX_MAX       24u

/* ========================= 配置区结束 ========================= */

/* Enums -------------------------------------------------------------------- */
/**
 * @brief 装填状态机
 */
typedef enum
{
    LOAD_ST_IDLE = 0,       /*!< 空闲/已失能 */
    LOAD_ST_ENABLE,         /*!< 已发使能, 等待反馈 */
    LOAD_ST_MOVE,           /*!< 正在向目标位置移动 */
    LOAD_ST_DONE,           /*!< 到点稳定, 保持位置 */
    LOAD_ST_FAULT           /*!< 故障: 已失能, 等人工复位 */
} LOAD_State_e;

/* Global variable --------------------------------------------------------- */
/**
 * @brief 两路 4310 的电机信息
 * @note  非 static: 方便在 Keil watch 窗口直接看 LOAD_Motor[0].Data.pos/vel
 */
DM_Motor_Info_Typedef LOAD_Motor[LOAD_MOTOR_NUM];

/* Static variable --------------------------------------------------------- */
/* 以下状态只由 LOAD_task 写; s_req/s_abort 由请求方写 */
static volatile LOAD_State_e s_state = LOAD_ST_IDLE;
static volatile uint8_t      s_req   = 0;   /*!< 1 = 请求一次装填 */
static volatile uint8_t      s_abort = 0;   /*!< 1 = 中止并失能 */

/* 每路最近一次收到反馈的 HAL_GetTick(), 在 CAN2 中断里写 */
static volatile uint32_t s_last_rx_ms[LOAD_MOTOR_NUM] = {0u, 0u};

/* 状态机计时 */
static uint32_t s_state_ms  = 0;   /*!< 进入 ENABLE / MOVE 的时间戳 */
static uint32_t s_settle_ms = 0;   /*!< 首次满足到点条件的时间戳, 0 = 未满足 */

/* 配置表: 用数组避免两路电机写两遍, 加第三路时只改 LOAD_MOTOR_NUM 和这里 */
static const uint32_t load_tx_id[LOAD_MOTOR_NUM] = {LOAD_M1_TX_ID, LOAD_M2_TX_ID};
static const uint32_t load_rx_id[LOAD_MOTOR_NUM] = {LOAD_M1_RX_ID, LOAD_M2_RX_ID};
static const float    load_target[LOAD_MOTOR_NUM] = {LOAD_M1_TARGET_POS, LOAD_M2_TARGET_POS};

/* UART10 is owned by this task. Other tasks only post requests. */
typedef struct {
    uint16_t position;
    uint16_t duration_ms;
    uint8_t pending;
} LOAD_ServoRequest_t;

static LOAD_ServoRequest_t s_servo_request[LOAD_SERVO_COUNT];
static uint16_t s_servo_sync_pos[LOAD_SERVO_COUNT];
static uint16_t s_servo_sync_duration;
static uint8_t s_servo_sync_pending;
static uint8_t s_servo_next_request;
static uint8_t s_servo_next_poll;
static uint32_t s_servo_poll_ms;
static volatile uint8_t s_servo_tx_busy;
static volatile uint8_t s_servo_reply_pending;
static volatile uint8_t s_servo_reply_id;
static uint32_t s_servo_reply_ms;
static uint8_t s_servo_tx[24];
static uint8_t s_servo_rx[LOAD_SERVO_RX_MAX];
static uint8_t s_servo_rx_len;
static volatile LOAD_ServoStatus_t s_servo_status[LOAD_SERVO_COUNT];

static uint8_t LOAD_Servo_Send(uint8_t *frame, uint8_t len)
{
    uint8_t i;
    uint8_t sum = 0u;

    if (s_servo_tx_busy) return 0u;
    for (i = 2u; i < len - 1u; i++) sum = (uint8_t)(sum + frame[i]);
    frame[len - 1u] = (uint8_t)(~sum);

    s_servo_tx_busy = 1u;
    if (HAL_UART_Transmit_IT(&huart10, frame, len) != HAL_OK)
    {
        s_servo_tx_busy = 0u;
        return 0u;
    }
    return 1u;
}

static uint8_t LOAD_Servo_SendMove(uint8_t id, uint16_t pos, uint16_t duration)
{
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
        for (i = 0u; i < LOAD_SERVO_COUNT; i++) pos[i] = s_servo_sync_pos[i];
        duration = s_servo_sync_duration;
        s_servo_sync_pending = 0u;
        taskEXIT_CRITICAL();
        if (!LOAD_Servo_SendSync(pos, duration))
        {
            taskENTER_CRITICAL();
            if (!s_servo_sync_pending)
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

    for (i = 0u; i < LOAD_SERVO_COUNT; i++)
    {
        uint8_t idx = (uint8_t)((s_servo_next_request + i) % LOAD_SERVO_COUNT);
        taskENTER_CRITICAL();
        if (s_servo_request[idx].pending)
        {
            uint16_t target = s_servo_request[idx].position;
            uint16_t time = s_servo_request[idx].duration_ms;
            s_servo_request[idx].pending = 0u;
            taskEXIT_CRITICAL();
            if (!LOAD_Servo_SendMove((uint8_t)(idx + 1u), target, time))
            {
                taskENTER_CRITICAL();
                if (!s_servo_request[idx].pending)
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

/* Static Fun -------------------------------------------------------------- */
static void    LOAD_Init(void);
static void    LOAD_Enable(void);
static void    LOAD_Disable(void);
static void    LOAD_Apply_Output(void);
static uint8_t LOAD_At_Target(void);
static uint8_t LOAD_All_Online(void);

/* Functions --------------------------------------------------------------- */
/**
 * @brief  初始化两路 4310 的类型/模式/ID
 * @note   只填结构体, 不使能。使能放在收到 LOAD_Request 之后,
 *         避免上电时机构还没准备好就上力矩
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
}

/**
 * @brief  给两路 4310 发使能帧
 * @note   DM_Enable_Motor 内部是 电机ID + 模式ID 拼使能帧 ID,
 *         delay_time 传 0, 不要在控制循环里阻塞
 */
static void LOAD_Enable(void)
{
    uint8_t i;

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        (void)DM_Enable_Motor(&hfdcan2,
                              (uint16_t)LOAD_Motor[i].ID_Set.TxIdentifier,
                              (uint16_t)LOAD_Motor[i].Mode,
                              0u);
    }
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

/**
 * @brief  下发本轮控制指令
 * @note   ★ 这里就是"装填动作"的出口。默认按 MIT 位置保持给一版:
 *           pos = 目标位置, vel = 0, kp/kd = 上面配置的值, torq = 0
 *         如果装填是"先抬升再推弹"的多段动作, 在 LOAD_ST_MOVE 里按
 *         时间/子步骤改 load_target 或改成逐步切换的目标即可
 */
static void LOAD_Apply_Output(void)
{
    uint8_t i;
    float vel;
    float kp;
    float kd;

    if (LOAD_Motor[0].Mode == Mit_mode)
    {
        vel = 0.0f;
        kp  = LOAD_KP;
        kd  = LOAD_KD;
    }
    else
    {
        /* POS 模式: vel 是速度上限, kp/kd 被驱动忽略;
           SPD 模式: vel 是目标速度, pos 被驱动忽略(见文件头说明) */
        vel = LOAD_VEL_MAX;
        kp  = 0.0f;
        kd  = 0.0f;
    }

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        DM_Motor_Ctrl(&hfdcan2,
                      &LOAD_Motor[i],
                      load_target[i],
                      vel,
                      kp,
                      kd,
                      0.0f,
                      0u);          /* ★ delay = 0, 保持 LOAD_PERIOD_MS 周期 */
    }
}

/**
 * @brief  两路是否都到点并停稳
 * @retval 1: 都满足; 0: 还有一路没到/还在动
 */
static uint8_t LOAD_At_Target(void)
{
    uint8_t i;

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        float dp = LOAD_Motor[i].Data.pos - load_target[i];
        float dv = LOAD_Motor[i].Data.vel;

        if (dp < 0.0f) dp = -dp;
        if (dv < 0.0f) dv = -dv;

        if (dp > LOAD_POS_TOL || dv > LOAD_VEL_TOL)
            return 0u;
    }

    return 1u;
}

/**
 * @brief  两路反馈是否都还在线
 * @retval 1: 都新鲜; 0: 至少一路超过 LOAD_RX_TIMEOUT_MS 没反馈
 */
static uint8_t LOAD_All_Online(void)
{
    uint8_t  i;
    uint32_t now = HAL_GetTick();

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        if ((uint32_t)(now - s_last_rx_ms[i]) > LOAD_RX_TIMEOUT_MS)
            return 0u;
    }

    return 1u;
}

/**
 * @brief  装填任务主体
 * @note   由 freertos.c 的 LOAD_Task 包装函数调用; 内部自带 while(1)
 */
void LOAD_task(void)
{
    LOAD_Init();

    while (1)
    {
        /* -------- 1. 中止优先 -------- */
        if (s_abort)
        {
            if (s_state != LOAD_ST_IDLE)
                LOAD_Disable();

            s_abort = 0;
            s_req   = 0;
            s_state = LOAD_ST_IDLE;
        }

        /* -------- 2. 新请求: IDLE/DONE/FAULT 都允许重新开始一次 -------- */
        if (s_req &&
            (s_state == LOAD_ST_IDLE || s_state == LOAD_ST_DONE || s_state == LOAD_ST_FAULT))
        {
            s_req      = 0;
            s_settle_ms = 0;
            s_state_ms = HAL_GetTick();

            LOAD_Enable();
            s_state = LOAD_ST_ENABLE;
        }

        /* -------- 3. 状态机 -------- */
        switch (s_state)
        {
        case LOAD_ST_ENABLE:
            if ((uint32_t)(HAL_GetTick() - s_state_ms) >= LOAD_ENABLE_WAIT_MS)
            {
                if (!LOAD_All_Online())
                {
                    /* 使能后一直没有反馈: 接线/ID/波特率/终端电阻的问题。
                       先补一帧失能, 别让电机停在"已使能但没有后续指令"的状态 */
                    LOAD_Disable();
                    s_state = LOAD_ST_FAULT;
                }
                else
                {
                    s_settle_ms = 0;
                    s_state_ms  = HAL_GetTick();
                    s_state     = LOAD_ST_MOVE;
                }
            }
            break;

        case LOAD_ST_MOVE:
            /* 反馈掉线: 立即失能, 不能盲推 */
            if (!LOAD_All_Online())
            {
                LOAD_Disable();
                s_state = LOAD_ST_FAULT;
                break;
            }

            LOAD_Apply_Output();

            /* 到点后还要连续稳定 LOAD_SETTLE_MS, 防止路过目标点时误判 */
            if (LOAD_At_Target())
            {
                if (s_settle_ms == 0u)
                    s_settle_ms = HAL_GetTick();
                else if ((uint32_t)(HAL_GetTick() - s_settle_ms) >= LOAD_SETTLE_MS)
                    s_state = LOAD_ST_DONE;
            }
            else
            {
                s_settle_ms = 0u;
            }

            /* 移动超时: 机构卡住/目标位置超出行程 */
            if ((s_state == LOAD_ST_MOVE) &&
                ((uint32_t)(HAL_GetTick() - s_state_ms) >= LOAD_MOVE_TIMEOUT_MS))
            {
                LOAD_Disable();
                s_state = LOAD_ST_FAULT;
            }
            break;

        case LOAD_ST_DONE:
            /* 保持位置, 等 fire 释放后由 LOAD_Abort() 失能。
               如果装填完成后不需要保持力矩, 把这一行删掉即可 */
            LOAD_Apply_Output();
            break;

        case LOAD_ST_FAULT:
            /* 已失能, 什么都不做; 等 LOAD_Abort() 或新的 LOAD_Request() */
            break;

        case LOAD_ST_IDLE:
        default:
            break;
        }

        /* UART10 commands and position polling share this task with CAN2 loading. */
        LOAD_Servo_Process();

        /* 本工程 FreeRTOSConfig.h 里 INCLUDE_vTaskDelayUntil = 0,
           所以用 osDelay。执行时间只有几十微秒, 1ms 周期的漂移可以忽略;
           如果以后要严格等周期, 把 INCLUDE_vTaskDelayUntil 打开并换成
           vTaskDelayUntil(&last, pdMS_TO_TICKS(LOAD_PERIOD_MS)) 即可 */
        osDelay(LOAD_PERIOD_MS);
    }
}

/**
 * @brief  请求装填一次
 * @param  shots: 本周期装弹数(当前模板未使用)
 */
void LOAD_Request(uint8_t shots)
{
    (void)shots;

    s_abort = 0;
    s_req   = 1;
}

/**
 * @brief  中止装填并失能
 */
void LOAD_Abort(void)
{
    uint8_t i;
    taskENTER_CRITICAL();
    s_servo_sync_pending = 0u;
    for (i = 0u; i < LOAD_SERVO_COUNT; i++) s_servo_request[i].pending = 0u;
    taskEXIT_CRITICAL();
    s_req   = 0;
    s_abort = 1;
}

uint8_t LOAD_Is_Busy(void)
{
    return (s_state == LOAD_ST_ENABLE || s_state == LOAD_ST_MOVE) ? 1u : 0u;
}

uint8_t LOAD_Is_Done(void)
{
    return (s_state == LOAD_ST_DONE) ? 1u : 0u;
}

uint8_t LOAD_Is_Fault(void)
{
    return (s_state == LOAD_ST_FAULT) ? 1u : 0u;
}

/**
 * @brief  CAN2 反馈分发(中断上下文)
 * @param  id:  CAN 标准帧 ID
 * @param  data: 数据指针
 * @param  len:  DLC
 * @note   按 RxIdentifier 匹配两路 4310; 0x206(老 yaw 6020)等其它帧直接忽略。
 *         只做解析和时间戳, 不调用任何 RTOS API
 */
void LOAD_RxUpdate(uint32_t id, uint8_t *data, uint32_t len)
{
    uint8_t i;

    for (i = 0; i < LOAD_MOTOR_NUM; i++)
    {
        if (id == LOAD_Motor[i].ID_Set.RxIdentifier)
        {
            DM_Motor_Info_Update(&LOAD_Motor[i], data, len);
            s_last_rx_ms[i] = HAL_GetTick();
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
    status->position_valid = s_servo_status[idx].position_valid;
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
    s_servo_tx_busy = 0u;
}

void LOAD_Servo_UartError(void)
{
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
        s_servo_status[idx].error_status = s_servo_rx[4];
        s_servo_status[idx].last_rx_ms = HAL_GetTick();
        s_servo_status[idx].online = 1u;
        if (s_servo_reply_pending && id == s_servo_reply_id)
            s_servo_reply_pending = 0u;
        if (s_servo_rx[3] == 4u)
        {
            s_servo_status[idx].position =
                (uint16_t)(((uint16_t)s_servo_rx[5] << 8) | s_servo_rx[6]);
            s_servo_status[idx].position_valid = 1u;
        }
    }
    s_servo_rx_len = 0u;
}

/* -------------------------------------------------------------------------- */
