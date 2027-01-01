
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
static int huart10;
static uint8_t s_servo_tx_busy, s_servo_reply_id, s_servo_reply_pending;
static uint32_t s_servo_reply_ms;
static uint8_t s_servo_tx[24], Tx_Buffer[32], old_frame[32], new_frame[32];
static uint32_t old_len, new_len;
static struct {
    uint8_t last_tx_len, last_tx[24];
    uint32_t last_hal_status, tx_failed, tx_started;
} LOAD_Servo_Debug;
static uint32_t HAL_GetTick(void) { return 1u; }
static HAL_StatusTypeDef HAL_UART_Transmit_IT(int *uart, uint8_t *frame, uint16_t len) {
    (void)uart; memcpy(new_frame, frame, len); new_len = len; return HAL_OK;
}
static void DMA_Debug_USART_Tx_Data(uint32_t len) {
    memcpy(old_frame, Tx_Buffer, len); old_len = len;
}
#define REG_GOAL_POS 0x2A
uint8_t CalculateChecksum_Corrected(const uint8_t* buf_for_checksum, uint8_t len_to_sum) {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < len_to_sum; i++) {
        sum += buf_for_checksum[i];
    }
    return (uint8_t)(~sum);
}

void SendPacket_Corrected(uint8_t id, uint8_t instruction, const uint8_t* params, uint8_t param_len) 
{
    uint8_t buf[32];

    // --- 1. (修正) 计算 Length 字段的值 ---
    // 根据协议: Length = 指令字节数(2) + 参数字节数(param_len)
    uint8_t length_field = param_len + 2;

    // --- 2. 填充数据包主体 ---
    buf[0] = 0xFF;
    buf[1] = 0xFF;
    buf[2] = id;
    buf[3] = length_field;
    buf[4] = instruction;
    
    if (param_len > 0) {
        memcpy(&buf[5], params, param_len);
    }
    
    // --- 3. (修正) 计算校验和 ---
    // 校验和的计算范围是: ID, Length, Instruction, Params
    // 总字节数 = 1(ID) + 1(Length) + 1(Inst) + param_len
    uint8_t checksum_calc_len = 3 + param_len;
    // buf[2] 是ID的位置，从这里开始计算
    uint8_t checksum = CalculateChecksum_Corrected(&buf[2], checksum_calc_len);
    
    // 填充校验和到数据包末尾
    buf[5 + param_len] = checksum;
    
    // --- 4. (修正) 发送完整的数据包 ---
    // 总发送长度 = 帧头(2) + ID(1) + Length(1) + Inst(1) + Params(param_len) + Checksum(1)
    uint8_t total_len_to_send = 6 + param_len;

    memcpy(Tx_Buffer, buf, total_len_to_send);
    DMA_Debug_USART_Tx_Data(total_len_to_send);
}

void Servo_SetAngle(uint8_t id, int16_t angle, uint16_t duration)
{
    uint16_t pos = (uint16_t)(2048 + (angle * 1024 / 90));
    
    uint8_t params[5];
    params[0] = REG_GOAL_POS;
    params[1] = (pos >> 8) & 0xFF;
    params[2] = pos & 0xFF;
    params[3] = (duration >> 8) & 0xFF;
    params[4] = duration & 0xFF;
    
    // 调用修正后的函数
    SendPacket_Corrected(id, 0x03, params, 5); 
}

void Servo_ReadPos_Request(uint8_t id) {
    uint8_t params[2];
    params[0] = 0x38; // 寄存器地址：当前位置
    params[1] = 0x02; // 读取长度：2个字节
    
    // 注意：读取操作的指令码是 0x02
    SendPacket_Corrected(id, 0x02, params, 2);
}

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
int main(void) {
    const int16_t angles[] = {-179, -91, -13, 0, 10, 90, 125, 138, 153, 179};
    const uint16_t durations[] = {0, 200, 500, 1000};
    unsigned checked = 0;
    for (uint8_t id = 1; id <= 3; id++) {
        for (unsigned a = 0; a < sizeof(angles)/sizeof(angles[0]); a++) {
            for (unsigned t = 0; t < sizeof(durations)/sizeof(durations[0]); t++) {
                int16_t angle = angles[a];
                uint16_t pos = (uint16_t)(2048 + (angle * 1024 / 90));
                Servo_SetAngle(id, angle, durations[t]);
                s_servo_tx_busy = 0;
                assert(LOAD_Servo_SendMove(id, pos, durations[t]));
                assert(old_len == 11 && new_len == old_len);
                assert(memcmp(old_frame, new_frame, old_len) == 0);
                checked++;
            }
        }
        Servo_ReadPos_Request(id);
        s_servo_tx_busy = 0;
        assert(LOAD_Servo_SendRead(id));
        assert(old_len == 8 && new_len == old_len);
        assert(memcmp(old_frame, new_frame, old_len) == 0);
        checked++;
    }
    uint8_t in_flight[24];
    memcpy(in_flight, s_servo_tx, sizeof(in_flight));
    assert(LOAD_Servo_SendMove(1, 2161, 1000) == 0);
    assert(memcmp(in_flight, s_servo_tx, sizeof(in_flight)) == 0);
    printf("PASS: %u frames identical; busy buffer unchanged.\n", checked);
    printf("10 degrees maps to position %u.\n", 2048 + 10 * 1024 / 90);
    return 0;
}
