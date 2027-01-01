from pathlib import Path
import subprocess
import sys

old = Path(sys.argv[1]).read_text(encoding='gbk', errors='replace')
new = Path('User/APP/load_task.c').read_text(encoding='utf-8-sig')

def function(source, name):
    import re
    match = re.search(r'^(?:static\s+)?(?:uint8_t|void)\s+' + name + r'\s*\(', source, re.M)
    if not match:
        raise ValueError(name)
    opening = source.index('{', match.start())
    depth = 1
    cursor = opening + 1
    while depth:
        if source[cursor] == '{':
            depth += 1
        elif source[cursor] == '}':
            depth -= 1
        cursor += 1
    return source[match.start():cursor]

prefix = r'''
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
'''
functions = [function(old, n) for n in [
    'CalculateChecksum_Corrected', 'SendPacket_Corrected',
    'Servo_SetAngle', 'Servo_ReadPos_Request']]
functions += [function(new, n) for n in [
    'LOAD_Servo_Send', 'LOAD_Servo_SendMove', 'LOAD_Servo_SendRead']]
main = r'''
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
'''
out = Path('tmp/servo_frame_comparison.c')
out.write_text(prefix + '\n\n'.join(functions) + main, encoding='utf-8')
subprocess.run(['gcc', '-std=c99', str(out), '-o', 'tmp/servo_frame_comparison.exe'], check=True)
subprocess.run(['tmp/servo_frame_comparison.exe'], check=True)
