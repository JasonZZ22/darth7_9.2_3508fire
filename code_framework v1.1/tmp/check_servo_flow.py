from pathlib import Path
import re
import subprocess

source = Path('User/APP/load_task.c').read_text(encoding='utf-8-sig')

def function(name):
    m = re.search(r'^(?:static\s+)?(?:uint8_t|void)\s+' + name + r'\s*\(', source, re.M)
    opening = source.index('{', m.start())
    depth, cursor = 1, opening + 1
    while depth:
        depth += (source[cursor] == '{') - (source[cursor] == '}')
        cursor += 1
    return source[m.start():cursor]

prefix = r'''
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
'''
defines = '\n'.join(re.findall(r'^#define LOAD_SERVO_.*$', source, re.M))
driver = source[source.index('/* UART10 is owned'):source.index('/* Static Fun')]
public = '\n'.join(function(n) for n in [
    'LOAD_Servo_RequestMove', 'LOAD_Servo_RequestSyncMove', 'LOAD_Servo_GetStatus',
    'LOAD_Servo_TxDone', 'LOAD_Servo_UartError', 'LOAD_Servo_RxByte'])
main = r'''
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
'''
out = Path('tmp/servo_flow_check.c')
out.write_text(prefix + defines + '\n' + driver + public + main, encoding='utf-8')
subprocess.run(['gcc', '-std=c99', '-IUser/APP', str(out), '-o', 'tmp/servo_flow_check.exe'], check=True)
subprocess.run(['tmp/servo_flow_check.exe'], check=True)
