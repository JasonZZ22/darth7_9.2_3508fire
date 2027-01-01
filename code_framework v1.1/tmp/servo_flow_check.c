
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "load_task.h"
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
static struct { uint32_t ErrorCode; } huart10;
static uint32_t tick;
static uint8_t *in_flight;
static uint16_t in_flight_len;
static uint8_t in_flight_copy[24];
static unsigned move_frames, config_frames, read_frames;
static uint8_t last_move_id;
static uint16_t last_move_pos;
static uint8_t fail_next;
static uint32_t HAL_GetTick(void) { return tick; }
static HAL_StatusTypeDef HAL_UART_Transmit_IT(void *uart, uint8_t *frame, uint16_t len) {
    (void)uart;
    if (fail_next) { fail_next = 0; return HAL_BUSY; }
    assert(!in_flight);
    assert(len <= sizeof(in_flight_copy));
    in_flight = frame;
    in_flight_len = len;
    memcpy(in_flight_copy, frame, len);
    return HAL_OK;
}
#define LOAD_SERVO_COUNT        3u
#define LOAD_SERVO_MAX_POS      4095u
#define LOAD_SERVO_POLL_MS      40u
#define LOAD_SERVO_TIMEOUT_MS   300u
#define LOAD_SERVO_REPLY_MS     10u
#define LOAD_SERVO_RX_MAX       24u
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

static uint8_t LOAD_Servo_Send(uint8_t *frame, uint8_t len)
{
    uint8_t i;
    uint8_t sum = 0u;
    HAL_StatusTypeDef status;

    if (s_servo_tx_busy) return 0u;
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
            uint8_t setup_stage = s_servo_setup_stage[idx];
            if (setup_stage >= 2u) s_servo_request[idx].pending = 0u;
            taskEXIT_CRITICAL();

            /* 协议要求的位置控制配置：0x1C=1 选舵机模式，0x28=1 打开扭矩。
             * 每轮只发送一帧，位置请求在两帧配置发出前保持待处理。 */
            if (setup_stage < 2u)
            {
                uint8_t address = (setup_stage == 0u) ? 0x1Cu : 0x28u;
                if (LOAD_Servo_SendWriteByte((uint8_t)(idx + 1u), address, 1u))
                    s_servo_setup_stage[idx]++;
                return;
            }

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
            s_servo_status[idx].position_valid = 1u;
        }
    }
    else
    {
        LOAD_Servo_Debug.rx_rejected_frames++;
    }
    s_servo_rx_len = 0u;
}
static void finish_tx(void) {
    if (!in_flight) return;
    assert(memcmp(in_flight, in_flight_copy, in_flight_len) == 0);
    uint8_t sum = 0;
    for (unsigned i = 2; i < in_flight_len; i++) sum += in_flight[i];
    assert(sum == 0xFF);
    assert(in_flight[3] + 4 == in_flight_len);
    if (in_flight[4] == 3 && in_flight[5] == 0x2A) {
        move_frames++;
        last_move_id = in_flight[2];
        last_move_pos = (uint16_t)((in_flight[6] << 8) | in_flight[7]);
    } else if (in_flight[4] == 3) config_frames++;
    else if (in_flight[4] == 2) read_frames++;
    in_flight = NULL;
    LOAD_Servo_TxDone();
}
static void run(unsigned ms) {
    for (unsigned i = 0; i < ms; i++) {
        LOAD_Servo_Process();
        /* Simulate another task loop while interrupt transmission remains active. */
        LOAD_Servo_Process();
        finish_tx();
        tick++;
    }
}
static void feed(const uint8_t *frame, unsigned len) {
    for (unsigned i = 0; i < len; i++) LOAD_Servo_RxByte(frame[i]);
}
int main(void) {
    /* Match the current startup: three zero-position requests, no servo replies. */
    for (uint8_t id = 1; id <= 3; id++) assert(LOAD_Servo_RequestMove(id, 0, 0));
    run(1000);
    assert(config_frames == 6);
    assert(move_frames == 3);
    assert(read_frames > 0);
    assert(LOAD_Servo_Debug.rx_bytes == 0);
    /* A dial-triggered request is sent despite missing replies. */
    assert(LOAD_Servo_RequestMove(2, 10, 1000));
    run(100);
    assert(move_frames == 4 && last_move_id == 2 && last_move_pos == 10);
    /* HAL refusal retains the request for retry. */
    fail_next = 1;
    assert(LOAD_Servo_RequestMove(1, 2161, 1000));
    run(100);
    assert(LOAD_Servo_Debug.tx_failed == 1);
    assert(move_frames == 5 && last_move_id == 1 && last_move_pos == 2161);
    /* Protocol document's valid position response and write acknowledgement. */
    const uint8_t position_reply[] = {0xFF,0xF5,1,4,0,7,0xFF,0xF4};
    feed(position_reply, sizeof(position_reply));
    assert(s_servo_status[0].position_valid && s_servo_status[0].position == 2047);
    assert(s_servo_status[0].last_rx_ms == tick);
    const uint8_t write_reply[] = {0xFF,0xF5,2,2,0,0xFB};
    feed(write_reply, sizeof(write_reply));
    assert(s_servo_status[1].online);
    assert(LOAD_Servo_Debug.rx_bytes == 14 && LOAD_Servo_Debug.rx_frames == 2);
    uint8_t corrupt_reply[8];
    memcpy(corrupt_reply, position_reply, sizeof(corrupt_reply));
    corrupt_reply[7] ^= 1;
    feed(corrupt_reply, sizeof(corrupt_reply));
    assert(LOAD_Servo_Debug.rx_rejected_frames == 1);
    puts("PASS: startup, move scheduling without replies, HAL failure retry, TX buffer integrity, valid position/ACK parsing, invalid checksum rejection.");
    printf("No-reply test still sent %u move frames; zero raw RX bytes is not caused by frame parsing.\n", move_frames);
    return 0;
}
