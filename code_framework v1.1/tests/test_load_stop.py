"""Run with Python 3 and GCC. Host-only tests with all hardware outputs mocked."""
from pathlib import Path
import subprocess
import tempfile

app = Path(__file__).resolve().parents[1] / 'User' / 'APP'
stubs = """
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
static uint32_t tick;
static uint8_t last_tx[24];
static int last_len;
static int remote_ok, disables, reads;
#define HAL_GetTick() tick
#define Remote_Has_Fresh_Frame(now, timeout) remote_ok
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define osDelay(ms) ((void)0)
#define Mit_mode 0
#define DM_J4310 1
#define J4310_P_MIN (-12.5f)
#define J4310_P_MAX 12.5f
#define J4310_V_MAX 30.0f
#define FDCAN_DLC_BYTES_8 8u
#define HAL_OK 0
typedef int HAL_StatusTypeDef;
static struct { struct {int16_t ch[5];} rc; } remote_ctrl;
static struct {uint32_t ErrorCode;} huart10;
typedef struct {
    int Mode, Motor_Type;
    struct {uint32_t TxIdentifier,RxIdentifier;} ID_Set;
    struct {float pos,vel; uint16_t state;} Data;
} DM_Motor_Info_Typedef;
#define DM_Motor_Info_Update(...) ((void)0)
#define DM_Enable_Motor(...) assert(0)
#define DM_Motor_Ctrl(...) assert(0)
#define DM_Disable_Motor(...) (++disables)
#define DM_Motor_Refresh(...) HAL_OK
#define HAL_UART_Transmit_IT(h,frame,len) (memcpy(last_tx,frame,len), last_len=len, assert((frame)[4]==2 || (frame)[4]==3), ++reads, HAL_OK)
#include "load_task.c"

static void feedback(void) {
    ++LOAD_RxCount[0]; ++LOAD_RxCount[1];
    s_last_rx_ms[0] = s_last_rx_ms[1] = tick;
}
int main(void) {
    tick = UINT32_MAX - 200u;
    LOAD_Init();
    LOAD_MotorStatus m;
    assert(!LOAD_Motor_GetStatus(0,&m) && !LOAD_Motor_GetStatus(3,&m));
    assert(!LOAD_Motor_GetStatus(1,NULL));
    assert(LOAD_Motor_GetStatus(1,&m) && !m.online && !m.fresh);
    LOAD_Motor[0].Data.pos = 1.5f;
    LOAD_Motor[1].Data.vel = -2.0f;
    LOAD_Supervise();
    assert(LOAD_Blocked() && !s_servo_request[0].pending);
    /* 启动等待期内初始化动作不提交 */
    LOAD_InitRequests();
    assert(!s_m1_req && !s_m2_req && !s_servo_request[0].pending);
    tick += LOAD_STARTUP_MS;
    /* 启动期: 遥控未就绪、电机还没反馈 -> 只等待, 不锁存 */
    remote_ok = 0;
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_NONE && !LOAD_Blocked());
    /* 初始化动作不依赖遥控: 电机反馈就绪后就回 0° */
    feedback();
    LOAD_InitRequests();
    assert(s_m1_req && s_m1_req_rad == 0.0f && s_m2_req && s_m2_req_rad == 0.0f);
    s_m1_req = s_m2_req = 0;
    /* 启动期电机报保护状态也不锁存, 自动使能只跳过该路 */
    remote_ok = 1;
    feedback();
    LOAD_Motor[0].Data.state = 2;
    LOAD_AutoEnable();
    assert(!s_m1_req && s_m2_req && s_m2_req_rad == 0.0f);
    s_m2_req = 0;
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_NONE);
    LOAD_Motor[0].Data.state = 0;
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_NONE && !LOAD_Blocked());
    assert(LOAD_Motor_GetStatus(1,&m) && m.position_rad == 1.5f && m.fresh);
    assert(LOAD_Motor_GetStatus(2,&m) && m.velocity_rad_s == -2.0f && !m.fault);
    assert(!LOAD_Motor_RequestStep(0,0) && !LOAD_Motor_RequestStep(3,0));
    assert(!LOAD_Motor_RequestStep(1,361) && !LOAD_Motor_RequestStep(2,-361));
    /* 上电自动使能: 空闲且反馈新鲜时以当前位置为目标提交一次请求 */
    s_m1_req = s_m2_req = 0;
    LOAD_AutoEnable();
    assert(s_m1_req && s_m1_req_rad == 1.5f && s_m2_req && s_m2_req_rad == 0.0f);
    s_m1_req = s_m2_req = 0;
    /* ch[4] 未扣下也可以使能/提交请求 */
    assert(!LOAD_Ch4TestFlag);
    assert(LOAD_Motor_RequestStep(1,0) && s_m1_req == 1 && s_m1_req_rad == 0.0f);
    s_m1_req = 0;
    /* ch[4] 扣下/松开只影响装填序列触发 */
    remote_ctrl.rc.ch[3] = remote_ctrl.rc.ch[4] = -501;
    LOAD_SampleCh4();
    assert(LOAD_Ch4TestFlag && !LOAD_Blocked());
    remote_ctrl.rc.ch[3] = remote_ctrl.rc.ch[4] = 0;
    LOAD_SampleCh4();
    assert(!LOAD_Ch4TestFlag && !LOAD_Blocked());
    /* 装填触发: ch[4] 上升沿开始一轮, 下一轮发号 +1(1..3 循环), 按住不重复触发 */
    remote_ctrl.rc.ch[4] = -501;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    assert(s_cycle_active && s_shot_id == 1 && s_seq_task == LOAD_SEQ_PUTDOWN_M1);
    LOAD_TriggerUpdate();              /* 电平仍为 1: 不重复触发也不加一 */
    assert(s_cycle_active && s_shot_id == 1);
    s_cycle_active = 0;                /* 模拟本轮完成 */
    remote_ctrl.rc.ch[4] = 0;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    assert(!s_cycle_active && s_shot_id == 1);
    remote_ctrl.rc.ch[4] = -501;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    assert(s_cycle_active && s_shot_id == 2);
    s_cycle_active = 0;
    remote_ctrl.rc.ch[4] = 0;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    remote_ctrl.rc.ch[4] = -501;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    assert(s_cycle_active && s_shot_id == 3);
    s_cycle_active = 0;
    remote_ctrl.rc.ch[4] = 0;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    remote_ctrl.rc.ch[4] = -501;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    assert(s_cycle_active && s_shot_id == 1);   /* 发完 3 发回到 1 */
    s_cycle_active = 0;
    remote_ctrl.rc.ch[3] = remote_ctrl.rc.ch[4] = 0;
    LOAD_SampleCh4();
    LOAD_TriggerUpdate();
    /* 外部任务(如 shoot_task)等价触发 */
    assert(!LOAD_Request(0));
    assert(LOAD_Request(1) && s_cycle_req);
    assert(!LOAD_Request(1));          /* 已有待处理请求 */
    LOAD_TriggerUpdate();              /* ch[4] 为 0, 走 s_cycle_req 开始 */
    assert(s_cycle_active && s_shot_id == 2 && !s_cycle_req);
    s_cycle_active = 0;
    assert(LOAD_Motor_RequestStep(2,0));
    s_m2_req = 0;
    assert(!LOAD_Servo_RequestMove(1,0,0));
    s_m2.state = LOAD_PHASE_HOLDING;
    s_m1.state = LOAD_PHASE_MOVING;
    assert(LOAD_Is_Busy() && !LOAD_Is_Done());
    s_m1_req = s_servo_sync_pending = s_servo_request[1].pending = 1;
    LOAD_Abort();
    assert(!LOAD_Request(1) && LOAD_Is_Fault() && !LOAD_Is_Busy());
    assert(!s_m1_req && !s_servo_sync_pending && !s_servo_request[1].pending);
    LOAD_Supervise();
    LOAD_M1_Process(); LOAD_M2_Process(); LOAD_Servo_Process();
    assert(disables == 2 && reads == 1 && !LOAD_ResetStop());
    LOAD_Servo_TxDone();
    feedback();
    LOAD_Motor[1].Data.state = 1;
    assert(!LOAD_ResetStop());
    LOAD_Motor[1].Data.state = 0;
    assert(LOAD_ResetStop() && !LOAD_Is_Fault() && !LOAD_Is_Busy());
    remote_ok = 0;
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_REMOTE);
    remote_ok = 1;
    feedback(); LOAD_Supervise();
    assert(LOAD_Is_Fault() && LOAD_ResetStop());
    tick += LOAD_M1_RX_MS + 1;
    assert(LOAD_Motor_GetStatus(1,&m) && m.online && !m.fresh);
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_M1_OFFLINE);
    feedback(); assert(LOAD_ResetStop());
    s_m1.state = LOAD_PHASE_FAULT;
    assert(LOAD_Motor_GetStatus(1,&m) && m.fault);
    assert(LOAD_Motor_GetStatus(2,&m) && !m.fault);
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_M1 && !LOAD_Is_Done());
    feedback(); assert(LOAD_ResetStop());
    s_m2.state = LOAD_PHASE_FAULT;
    LOAD_Supervise();
    assert(LOAD_GetStopReason() == LOAD_STOP_M2);
    feedback(); assert(LOAD_ResetStop());
    s_servo_status[0].online = s_servo_status[0].position_valid = 1;
    s_servo_pos_ms[0] = tick;
    tick += LOAD_SERVO_TIMEOUT_MS + 1;
    s_servo_status[0].last_rx_ms = tick;
    LOAD_ServoStatus_t status;
    assert(LOAD_Servo_GetStatus(1,&status) && status.online && !status.position_valid);
    /* 上电自动初始化舵机: 0x1C=1 -> 目标=当前位置 -> 0x28=1, 不需要运动请求 */
    s_servo_status[0].online = 1;
    s_servo_status[0].position_valid = 1;
    s_servo_status[0].error_status = 0;
    s_servo_status[0].position = 1500;
    s_servo_pos_ms[0] = tick;
    s_servo_reply_pending = 0;
    s_servo_tx_busy = 0;
    LOAD_Servo_Process();
    assert(s_servo_setup_stage[0] == 1 && last_tx[4] == 0x03 && last_tx[5] == 0x1C);
    LOAD_Servo_TxDone();
    tick += LOAD_SERVO_REPLY_MS;
    LOAD_Servo_Process();
    assert(s_servo_setup_stage[0] == 2 && last_tx[4] == 0x03 && last_tx[5] == 0x2A &&
           last_tx[6] == 0x05 && last_tx[7] == 0xDC);
    LOAD_Servo_TxDone();
    tick += LOAD_SERVO_REPLY_MS;
    LOAD_Servo_Process();
    assert(s_servo_setup_stage[0] == 3 && last_tx[4] == 0x03 && last_tx[5] == 0x28);
    LOAD_Servo_TxDone();
    /* 舵机就绪后初始化请求: 目标 0, 时长 500ms; 其余两路未就绪不提交 */
    LOAD_InitRequests();
    assert(s_servo_request[0].pending && s_servo_request[0].position == 0 &&
           s_servo_request[0].duration_ms == 500);
    assert(!s_servo_request[1].pending && !s_servo_request[2].pending);
    /* 锁存/中止会终止本轮并丢弃待处理请求 */
    s_cycle_active = 1;
    s_cycle_req = 1;
    LOAD_Abort();
    LOAD_TriggerUpdate();
    assert(!s_cycle_active && !s_cycle_req);
    return 0;
}
"""
with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    for header in ('Remote_Control','cmsis_os','FreeRTOS','task','fdcan','DM_Motor','usart'):
        (root / (header + '.h')).touch()
    exe = root / 'test.exe'
    subprocess.run(['gcc','-std=c11','-I',str(root),'-I',str(app),'-x','c','-','-o',str(exe)],
                   input=stubs.encode(), check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: load task stop and feedback tests')
