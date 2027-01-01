#include "shoot_task.h"
#include "tim.h"
#include "Remote_Control.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "DJI_Motor.h"
#include "pid.h"

#define fire_before 270
#define fire_after 120

/* 测试转速(RPM):中档时两个传送带电机的目标转速 */
#define SHOOT_TEST_SPEED  4500

/* ID1/2 由发射状态机控制；ID3/4 由通道直接调速，共用 CAN1 发送帧。 */
#define SHOOT_MOTOR_NUM       2
#define SHOOT_SCREW_SLOT      2
#define SHOOT_SCREW_SPEED_MAX 5000.0f
#define SHOOT_SCREW_CH_MAX    660.0f
#define SHOOT_SCREW_DEADZONE  20
#define SHOOT_SCREW_RX_TIMEOUT 50u
#define SHOOT_YAW_SLOT        3
#define SHOOT_YAW_SPEED_MAX   1000.0f  /* YAW转子 RPM，首次调试须核对机构方向和行程 */
#define SHOOT_YAW_CURRENT_MAX 2000.0f /* C620 指令值，先从较低限幅试车 */
#define SHOOT_YAW_RX_TIMEOUT  50u
#define SHOOT_YAW_DEADZONE    20
#define SHOOT_REMOTE_TIMEOUT  100u
/* 电流指令限幅(±10000),强转int16前再限一次,防止溢出 */
#define SHOOT_CURRENT_LIMIT   10000

/* ---------------------------------------------------------------------------
 * 传送带归位(正转撞死点)
 * 思路:给 0/1 两个3508一个固定正转转速,皮带走到机械死点后被顶住转不动,
 *       此时"目标转速不为0、实际转速远低于期望"就是到位信号,判定到就停机。
 * 分步方式对齐参考代码:用 osKernelSysTick() 打时间戳,不靠循环计数
 * (计数会随 loop 实际周期漂,时间戳不会)。
 * 注意:工程 include 路径用的是 CMSIS_RTOS(v1) 那份 cmsis_os.h,不是
 *       CMSIS_RTOS_V2,所以这里只有 osKernelSysTick(),没有 osKernelGetTickCount()。
 * -------------------------------------------------------------------------*/
/* 参与归位的电机个数:0/1 两个镜像安装的3508 */
#define SHOOT_BELT_MOTOR_NUM     2
/* 归位转速(转子RPM)的绝对值,靠 shoot_motor_dir 让两个镜像电机物理同向 */
#define SHOOT_BELT_RETURN_SPEED  2000
/* 归位方向系数:+1 = 与中档拉簧同向;-1 = 与拉簧反向(即"正转撞死点")。
   只作用于归位;拉簧仍走 shoot_motor_dir 原方向,改这里不会影响拉簧 */
#define SHOOT_BELT_RETURN_DIR    (-1)
/* step1/2 归位期间的电流限幅:比常规10000小,撞死点时顶得柔和,不容易啃坏皮带/齿轮。 */
#define SHOOT_BELT_MAX_OUT       6000
/* step4 拉簧程的电流限幅。这一程是"电机做功"——弹簧是阻力,末端最硬,
   扭矩预算就是它速度的唯一上限:给小了末端会顶在限幅上掉速,表现成"越拉越慢"。
   所以它和归位那个软限幅是两回事,这里要给足 */
#define SHOOT_BELT_PULL_MAX_OUT  10000
/* step5/6 回位程的电流限幅。这一程是"弹簧做功、电机只当限速器",
   电流在这里不是用来出力的,而是刹车力度上限:弹簧推多猛全靠它顶住。
   调小=刹车更柔,但可能顶不住弹簧(回位会冲过 BACK_SPEED);
   调大=限速更准,但收尾那一下更硬 */
#define SHOOT_BELT_BACK_MAX_OUT  6000
/* step1: 下转速指令前的等待(ms)。0 = 拨到中档立刻起转。
   注意:主循环末尾有 osDelay(10),最快也不可能比一个循环周期更快,
   所以 0 已经是物理极限,不存在"再快一点"的余地 */
#define SHOOT_BELT_START_DELAY   0
/* step2: 起转屏蔽期(ms)。由于电流限幅(MAX_OUT),转速是斜坡爬上去的,
   这段时间一律不判堵转,同时也是"至少正转多久"的下限。
   转动时间太短就加大它,这是最直接的一个旋钮 */
#define SHOOT_BELT_SETTLE_TIME   800
/* step2: 实际转速低于"期望转速×此比值"就算没在转。用比值,换转速不用重调常数。
   调小=更宽容(不容易误判成堵转),调大=更灵敏 */
#define SHOOT_BELT_STALL_RATIO   0.08f
/* step2: 连续满足多久才算真到位(ms),防抖。
   太小会把爬坡末尾的抖动当成撞停,想更稳就加大 */
#define SHOOT_BELT_STALL_TIME    300
/* step4: 连续满足多久才算真到位（总角度）,防抖。
   太小会把爬坡末尾的抖动当成撞停,想更稳就加大 */
#define SHOOT_DISTANCE  		 2200//务必小于2300
/* step5: 反转过渡时间(ms)。目标从 0 线性走到 -SHOOT_BELT_BACK_SPEED,
   避免方向突变的电流冲击。起点是 0 而不是 +SHOOT_TEST_SPEED —— 前面
   HOLD 已经把机构停住了,再从正速度起步会先往弹簧里多压一段才反向
   (线性斜坡的过零点在 dur×TEST/(TEST+BACK)),看起来就是"停了一下"。
   写 0 就跳过过渡、直接反向(不会除零) */
#define SHOOT_BELT_REVERSE_RAMP  200
/* step5/6: 反向驱动回位的转速(转子RPM)。速度环在这里是个定速器:
   弹簧推得猛它就顶住,弹簧劲不够它就帮着推,回位速度始终是这个值。
   SHOOT_DISTANCE=1800、DECEL_DIST=200 时的整段回位耗时(含末段减速区):
   3000 约2.2s / 4500 约1.5s / 6000 约1.2s */
#define SHOOT_BELT_BACK_SPEED    4500
/* step4: 拉簧起步的加速斜坡(ms)。目标从 0 线性升到 SHOOT_TEST_SPEED。
   死点处皮带绷着,直接给满速会让 Pout=Kp*SHOOT_TEST_SPEED 一个周期到底
   (约 10A),冲击全在这一下。调大起步更柔,越小越猛;写 0 就跳过斜坡 */
#define SHOOT_BELT_ACCEL_RAMP    300

/* step4: 卡住判定的窗口长度(ms)。过了起转屏蔽期(复用 SHOOT_BELT_SETTLE_TIME)后,
   每这么长时间检查一次"位置到底推进了多少" */
#define SHOOT_BELT_PROGRESS_TIME  600
/* step4: 一个窗口内至少要推进这么多度(输出轴),否则判定卡住并停机。
   注意这是"动不动"的判据,不是"快不快":正常空转 1500RPM 走 600ms 约 284 度,
   和这个阈值差一个数量级,所以给这么小也不会误判;要抓的本来就是
   SHOOT_DISTANCE 超过真实行程时"顶在硬限位上一点不动" */
#define SHOOT_BELT_PROGRESS_MIN   20.0f

/* step4.5: 拉满到位后原地驻留的时间(ms),时间到才进 step5 反向释放。
   填 0 = 跳过驻留(位置环也不跑),机构一步不停直接进反向。
   这段时间跑的是位置环(见 SHOOT_HOLD_* 那几个宏),不是"目标转速给0" ——
   所以它能长时间停住,不会像速度环给 0 那样退到弹簧说了算的平衡点。
   代价:驻留期间一直吃电流顶弹簧,时间越长发热越多 */
#define SHOOT_BELT_HOLD_TIME     1000

/* 驻留位置环增益。Kp 量纲是 RPM/度 —— 它的输出是"速度指令"不是电流,
   所以不能照抄速度环那个 8.0。退得越多,下给速度环的目标速度越大,
   一路顶到速度环的电流上限(SHOOT_BELT_BACK_MAX_OUT)—— 这才是它能
   长时间压住弹簧的原因。Kp 太小要退几十度才顶住,太大会在目标点来回蹭 */
#define SHOOT_HOLD_KP            20.0f
#define SHOOT_HOLD_KI            0.2f
/* 位置环输出限幅 = 回纠速度上限(RPM)。别给大,否则掉多了会猛地弹回去。
   刻意写死不用 SHOOT_BELT_RETURN_SPEED —— 那是"归位转速",借过来会让
   以后调归位速度时顺手把驻留的回纠速度也一起改了 */
#define SHOOT_HOLD_MAX_OUT       2000.0f
/* 位置环积分限幅(RPM 量纲)。它提供"零误差时也顶着弹簧"的常驻量 */
#define SHOOT_HOLD_MAX_IOUT      500.0f

/* step6: 回位末段减速区(输出轴角度)。剩最后这么多度时,转速按剩余距离
   从 BACK_SPEED 线性降到 CREEP_SPEED,到原位正好最慢,避免高速撞死点急停。
   调大=减速更早更平缓,但最后一段慢。注意速度是按"距离"线性降的,
   所以这段花的时间比匀速走完长得多:200度匀速只要0.14s,实际要0.38s。
   想再快就继续调小,代价是减速更陡 */
#define SHOOT_BELT_DECEL_DIST    100
/* step6: 减速区末端的最低转速(转子RPM)。不能写 0:
   写 0 最后几度会变成无限趋近、永远走不到,还可能被静摩擦卡住。
   它也决定最后刹停那一下有多轻 */
#define SHOOT_BELT_CREEP_SPEED   300

	  /**
	   * @brief 传送带归位分步状态(对齐参考代码的 launch_step 写法)
	   */
	  #define LAUNCH_STEP_IDLE    0   /*!< 空闲:不干预电机,交给拨杆逻辑 */
	  #define LAUNCH_STEP_WAIT    1   /*!< 等 SHOOT_BELT_START_DELAY 后下转速指令 */
	  #define LAUNCH_STEP_STALL   2   /*!< 堵转检测 */
	  #define LAUNCH_STEP_DONE    3   /*!< 已到位开始反转拉动拉簧 */
	  #define LAUNCH_ARRIVED	  4   /*!< 已到达指定位置 */
	  #define LAUNCH_REVERSE	  5   /*!< 释放拉簧 */
	  #define LAUNCH_BACK	  	  6   /*!< 释放拉簧后回到初始位置 */
	  #define LAUNCH_STEP_FAULT   7   /*!< 卡住故障:已停机,等拨杆离开中档复位 */
	  #define LAUNCH_HOLD         8   /*!< 拉满到位后原地驻留(等 SHOOT_BELT_HOLD_TIME ms)再反向释放 实际上是4.5*/
/* 每个电机一个速度环PID实例 */
static PidTypedef      shoot_speed_pid[SHOOT_MOTOR_NUM];
/* 各电机目标转速(RPM) */
static float           shoot_target_speed[SHOOT_MOTOR_NUM] = {0, 0};
/* 每电机方向系数:哪个电机机械转向反了,就把对应位改成-1,使同名方向一致 */
static const int16_t   shoot_motor_dir[SHOOT_MOTOR_NUM]  = {-1, 1};
extern DJI_Motor_Info_Typedef SHOOT_Motor[4];
static PidTypedef      shoot_screw_speed_pid;
static volatile uint32_t shoot_screw_rx_tick;
static volatile uint8_t  shoot_screw_rx_seen;
static PidTypedef      shoot_yaw_speed_pid;
static volatile uint32_t shoot_yaw_rx_tick;
static volatile uint8_t  shoot_yaw_rx_seen;

static void SHOOT_ResetSpeedPid(PidTypedef *pid)
{
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;
    pid->set = pid->fdb = 0.0f;
}

void SHOOT_Screw_RxNotify(void)
{
    shoot_screw_rx_tick = HAL_GetTick();
    shoot_screw_rx_seen = 1u;
}

/* ch[1] 直接控制 ID3；发射流程未退出时断电流并清 PID。 */
static void SHOOT_Screw_Update(void)
{
    float target = 0.0f;
    float current;
    int16_t channel = remote_ctrl.rc.ch[1];
    uint32_t now = HAL_GetTick();
    uint8_t enabled = Remote_Has_Fresh_Frame(now, SHOOT_REMOTE_TIMEOUT) &&
                      !FIRE_Is_Busy() &&
                      shoot_screw_rx_seen &&
                      SHOOT_Motor[SHOOT_SCREW_SLOT].Data.Initlized &&
                      ((uint32_t)(now - shoot_screw_rx_tick) <= SHOOT_SCREW_RX_TIMEOUT);

    if (!enabled)
    {
        SHOOT_Motor[SHOOT_SCREW_SLOT].Data.SET_Current = 0;
        SHOOT_ResetSpeedPid(&shoot_screw_speed_pid);
        return;
    }

    if (channel > SHOOT_SCREW_DEADZONE || channel < -SHOOT_SCREW_DEADZONE)
        target = SHOOT_SCREW_SPEED_MAX * ((float)channel / SHOOT_SCREW_CH_MAX);
    if (target > SHOOT_SCREW_SPEED_MAX) target = SHOOT_SCREW_SPEED_MAX;
    if (target < -SHOOT_SCREW_SPEED_MAX) target = -SHOOT_SCREW_SPEED_MAX;

    current = PID_Calc(&shoot_screw_speed_pid,
                       (float)SHOOT_Motor[SHOOT_SCREW_SLOT].Data.Velocity, target);
    if (current > SHOOT_CURRENT_LIMIT) current = SHOOT_CURRENT_LIMIT;
    if (current < -SHOOT_CURRENT_LIMIT) current = -SHOOT_CURRENT_LIMIT;
    SHOOT_Motor[SHOOT_SCREW_SLOT].Data.SET_Current = (int16_t)current;
}

void SHOOT_Yaw_RxNotify(void)
{
    shoot_yaw_rx_tick = HAL_GetTick();
    shoot_yaw_rx_seen = 1u;
}

static void SHOOT_Yaw_Update(void)
{
    float target = 0.0f;
    float current;
    uint32_t now = HAL_GetTick();
    uint8_t enabled = Remote_Has_Fresh_Frame(now, SHOOT_REMOTE_TIMEOUT) &&
                      shoot_yaw_rx_seen &&
                      SHOOT_Motor[SHOOT_YAW_SLOT].Data.Initlized &&
                      ((uint32_t)(now - shoot_yaw_rx_tick) <= SHOOT_YAW_RX_TIMEOUT);

    if (!enabled)
    {
        SHOOT_Motor[SHOOT_YAW_SLOT].Data.SET_Current = 0;
        SHOOT_ResetSpeedPid(&shoot_yaw_speed_pid);
        return;
    }

    if (remote_ctrl.rc.ch[2] > SHOOT_YAW_DEADZONE ||
        remote_ctrl.rc.ch[2] < -SHOOT_YAW_DEADZONE)
        target = -SHOOT_YAW_SPEED_MAX * ((float)remote_ctrl.rc.ch[2] / 1023.0f);
    if (target > SHOOT_YAW_SPEED_MAX) target = SHOOT_YAW_SPEED_MAX;
    if (target < -SHOOT_YAW_SPEED_MAX) target = -SHOOT_YAW_SPEED_MAX;

    current = PID_Calc(&shoot_yaw_speed_pid,
                       (float)SHOOT_Motor[SHOOT_YAW_SLOT].Data.Velocity, target);
    if (current > SHOOT_YAW_CURRENT_MAX) current = SHOOT_YAW_CURRENT_MAX;
    if (current < -SHOOT_YAW_CURRENT_MAX) current = -SHOOT_YAW_CURRENT_MAX;
    SHOOT_Motor[SHOOT_YAW_SLOT].Data.SET_Current = (int16_t)current;
}
/* 驻留用的位置环:输入"输出轴角度(度)",输出"速度指令(转子RPM)"。
   单独一个实例,不能和 shoot_speed_pid 共用 —— 误差量纲不同,
   误差/积分/微分的历史残留会互相踢一脚 */
static PidTypedef      shoot_hold_pid;
/* 驻留要顶住的目标角度,在 step4 到达那一刻记下来 */
static float           shoot_hold_angle = 0.0f;


  /**
   * @brief 把 0~270 的角度映射为 1000~2500 的脉宽(us)
   */
  static uint32_t Angle_To_Pulse(float angle)
  {
      if (angle < 0.0f)   angle = 0.0f;      /* 限幅,防越界 */
      if (angle > 270.0f) angle = 270.0f;
      return (uint32_t)(1000.0f + angle * (1500.0f / 270.0f));
  }

  /**
   * @brief 设置舵机角度,入参 0~270°
   */
  void SHOOT_Servo_SetAngle(float angle)
  {
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, Angle_To_Pulse(angle));
  }

	  /**
   * @brief 扳机纪律：下是发射前，中是发射后
   */
	void trigger()
	{
		 switch (remote_ctrl.rc.s[0])
          {
          case RC_SW_MID:                         /* 拨杆在中间 */
              SHOOT_Servo_SetAngle(fire_after);       /* 中:发射后*/
              break;

          case RC_SW_DOWN:                        /* 拨杆在最下 */
              SHOOT_Servo_SetAngle(fire_before);         /* 下:发射前 */
              break;

          default:                                /* 没拨到/失联时的杂值,不动 */
              break;
          }
	}

	 /* 电机结构数组:发帧时一次要送4个电流,故大小固定为4,按需初始化 */
  DJI_Motor_Info_Typedef SHOOT_Motor[4];
	  /**
   * @brief 3508发射电机初始化
   */
	  void SHOOT_Fire_Init(void)
  {
      uint8_t i;
      for (i = 0; i < 4; i++)
      {
          SHOOT_Motor[i].Data.SET_Current = 0;
          SHOOT_Motor[i].ID_Set.TxIdentifier = 0x200;   /* 控制帧 */
          SHOOT_Motor[i].Motor_Type         = DJI_M3508;
      }
      SHOOT_Motor[0].ID_Set.RxIdentifier = 0x201;        /* 电机1反馈帧 */
      SHOOT_Motor[1].ID_Set.RxIdentifier = 0x202;        /* 电机2反馈帧 */
      SHOOT_Motor[2].ID_Set.RxIdentifier = 0x203;        /* 电机3反馈帧 */
      SHOOT_Motor[3].ID_Set.RxIdentifier = 0x204;        /* 电机4反馈帧 */
  }

  /**
   * @brief 3508速度环PID初始化(开机只调用一次)
   */
  void SHOOT_PID_Init(void)
  {
      fp32 pp[3] = {8.0f, 0.05f, 0.0f};      /* 速度环 Kp, Ki, Kd,需实测调整 */
      fp32 hp[3] = {SHOOT_HOLD_KP, SHOOT_HOLD_KI, 0.0f};  /* 驻留位置环 Kp, Ki, Kd */
      uint8_t i;
      for (i = 0; i < SHOOT_MOTOR_NUM; i++)
      {
          /* max_out=电流限幅(±SHOOT_CURRENT_LIMIT), max_iout=积分上限 */
          PID_init(&shoot_speed_pid[i], PID_POSITION, pp, SHOOT_CURRENT_LIMIT, 5000.0f);
      }
      PID_init(&shoot_screw_speed_pid, PID_POSITION, pp, SHOOT_CURRENT_LIMIT, 5000.0f);
      /* 驻留位置环:输入角度(度),输出速度指令(RPM)。
         max_out 这里是"速度上限"不是电流 —— 别照抄 SHOOT_CURRENT_LIMIT */
      PID_init(&shoot_hold_pid, PID_POSITION, hp, SHOOT_HOLD_MAX_OUT, SHOOT_HOLD_MAX_IOUT);
      {
          fp32 yaw_pid[3] = {4.0f, 0.0f, 0.0f};
          PID_init(&shoot_yaw_speed_pid, PID_POSITION, yaw_pid, SHOOT_YAW_CURRENT_MAX, 0.0f);
      }
  }

	 /**
   * @brief 传送带断电:目标清零、电流清零、复位PID(保留初始化标志)
   */
	void cut_power()
	{
      uint8_t i;
      for (i = 0; i < SHOOT_MOTOR_NUM; i++)
      {
          shoot_target_speed[i] = 0;
          SHOOT_Motor[i].Data.SET_Current = 0;
          /* 只清PID内部状态,不清Initlized,免得下次中档转不动 */
          shoot_speed_pid[i].error[0] = shoot_speed_pid[i].error[1] = shoot_speed_pid[i].error[2] = 0.0f;
          shoot_speed_pid[i].Dbuf[0]   = shoot_speed_pid[i].Dbuf[1]   = shoot_speed_pid[i].Dbuf[2]   = 0.0f;
          shoot_speed_pid[i].Pout      = shoot_speed_pid[i].Iout      = shoot_speed_pid[i].Dout      = 0.0f;
          shoot_speed_pid[i].out       = 0.0f;
      }
	}
    /**
   * @brief freertos发射任务
   */
	void SHOOT_task(void)
	{
			SHOOT_Servo_SetAngle(fire_before); 
			SHOOT_PID_Init();          /* 只初始化一次 */
      while(1)
      {
				if (!Remote_Has_Fresh_Frame(HAL_GetTick(), SHOOT_REMOTE_TIMEOUT))
				{
					FIRE_Reset_Belt_Return();
					cut_power();
					SHOOT_Screw_Update();
					SHOOT_Yaw_Update();
					DJI_Motor_ctrl(SHOOT_Motor, &hfdcan1, 0);
					osDelay(10);
					continue;
				}
				trigger();
				switch (remote_ctrl.rc.s[1])
				{
					case RC_SW_DOWN:
					    FIRE_Reset_Belt_Return();   /* 离开中位,归位状态机复位 */
					    cut_power();
                        break;
                    case RC_SW_MID:
                        /* 中档:归位 -> 自动切拉簧,id1/id2 的目标转速全程由 fire() 接管。
                           这里绝对不能再清 shoot_target_speed:fire() 每 10ms 才被调一次,
                           清一次就把上一周期刚下的归位转速擦掉,电机只会"抖一下"。
                           ID3/4 在拨杆分支之后独立更新。 */
                        fire();
                        break;
                    case RC_SW_UP:
                        FIRE_Reset_Belt_Return();   /* 离开中位,归位状态机复位 */
                        /* 上档:停止 id1/id2 传送带，ID3/4 仍由通道控制。 */
                        {
                            uint8_t i;
                            for (i = 0; i < SHOOT_MOTOR_NUM; i++) shoot_target_speed[i] = 0;
                        }
                        break;

					default:
                        FIRE_Reset_Belt_Return();   /* 离开中位,归位状态机复位 */
                        /* 其它档位默认停,防止乱动 */
                        {
                            uint8_t i;
                            for (i = 0; i < SHOOT_MOTOR_NUM; i++)
                                shoot_target_speed[i] = 0;
                        }
							break;
				}

				/* 跑速度环,输出作为电流指令(强转int16前再限幅一次,防溢出) */
				{
					uint8_t i;
					for (i = 0; i < SHOOT_MOTOR_NUM; i++)
					{
						float cur;
						if (remote_ctrl.rc.s[1] == RC_SW_DOWN)
						{
							SHOOT_Motor[i].Data.SET_Current = 0;
							continue;
						}
						cur = PID_Calc(&shoot_speed_pid[i], SHOOT_Motor[i].Data.Velocity, shoot_target_speed[i]);
						if (cur >  SHOOT_CURRENT_LIMIT) cur =  SHOOT_CURRENT_LIMIT;
						if (cur < -SHOOT_CURRENT_LIMIT) cur = -SHOOT_CURRENT_LIMIT;
						SHOOT_Motor[i].Data.SET_Current = (int16_t)cur;
					}
				}

				SHOOT_Screw_Update();
				SHOOT_Yaw_Update();
				DJI_Motor_ctrl(SHOOT_Motor, &hfdcan1, 0);
          osDelay(10);
      }
	}


	   uint8_t  launch_step       = LAUNCH_STEP_IDLE;
	  static uint8_t  Speed_Savety_Flag = 0;    /*!< 本次归位是否已经给过转速 */
	  static uint32_t fire_step_timer   = 0;    /*!< 进入当前步骤的时间戳(ms) */
	  static uint32_t fire_stall_timer  = 0;    /*!< 首次判定"没在转"的时间戳(ms) */
	  static uint8_t  fire_stall_timing = 0;    /*!< 是否正在累计堵转时间 */
	  static float    fire_prog_angle = 0.0f;   /*!< 推进监视:上次采样到的位置(度) */
	  static uint32_t fire_prog_timer = 0;      /*!< 推进监视:上次"有推进"的时刻(ms) */
	  static float    fire_distance  = 0.0f;	/*!< 原位(死点)的输出轴角度,在 step3 记录 */
	  /*!< 各电机期望转速,供 step 2 堵转检测和实际转速对比 */
	  static float    expected_speed[SHOOT_BELT_MOTOR_NUM] = {0.0f, 0.0f};

	  /**
	   * @brief 浮点取绝对值(不依赖别处的 abs 宏,避免展开冲突)
	   */
	  static float FIRE_AbsF(float v)
	  {
	      return (v < 0.0f) ? -v : v;
	  }

	  /**
	   * @brief 进入下一步:打时间戳 + 切状态,合成一句
	   * @note  分开写的风险:切了状态却忘了打时间戳,下一步读到的 t 是旧值,
	   *        斜坡/超时会瞬间"走完"。合在一起,这类漏写就写不出来了
	   */
	  static void FIRE_Step_Enter(uint8_t next_step)
	  {
	      fire_step_timer = osKernelSysTick();
	      launch_step     = next_step;
	  }

	  /**
	   * @brief 当前步已经走了多久(ms)
	   */
	  static uint32_t FIRE_Step_Elapsed(void)
	  {
	      return (uint32_t)(osKernelSysTick() - fire_step_timer);
	  }

	  /**
	   * @brief 给 0/1 两个镜像电机下同一个"物理转速"(带符号)
	   * @note  方向系数统一在这里乘,各状态只关心"我想要的速度是多少"
	   */
	  static void FIRE_Set_Belt_Speed(float v)
	  {
	      uint8_t i;
	      for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	          shoot_target_speed[i] = shoot_motor_dir[i] * v;
	  }

	  /**
	   * @brief 给 0/1 两个传送带电机设电流限幅
	   * @note  限幅是按"程"变的(归位要软/拉簧要给足/回位是刹车上限),
	   *        以前三处各写一遍循环,漏一处就串味,统一收在这里
	   */
	  static void FIRE_Set_Belt_MaxOut(float v)
	  {
	      uint8_t i;
	      for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	          shoot_speed_pid[i].max_out = v;
	  }

	  /**
	   * @brief 清掉 0/1 两个速度环的积分和误差历史(不清 Initlized)
	   * @note  PID_POSITION 的 Iout 是累加的,只在 error != 0 时才变 ——
	   *        目标≈实际时它会一直挂着不衰减。驻留把速度环的 Iout 顶到了
	   *        max_iout,不清掉的话反向起步时它还在往原方向顶,斜坡都走到
	   *        负的了净输出还是正的。和 cut_power 里清的那几项同理
	   */
	  static void FIRE_Clear_Speed_PID(void)
	  {
	      uint8_t i;
	      for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	      {
	          shoot_speed_pid[i].error[0] = shoot_speed_pid[i].error[1] = shoot_speed_pid[i].error[2] = 0.0f;
	          shoot_speed_pid[i].Dbuf[0]  = shoot_speed_pid[i].Dbuf[1]  = shoot_speed_pid[i].Dbuf[2]  = 0.0f;
	          shoot_speed_pid[i].Pout = shoot_speed_pid[i].Iout = shoot_speed_pid[i].Dout = 0.0f;
	          shoot_speed_pid[i].out  = 0.0f;
	      }
	  }

	  /**
	   * @brief 线性斜坡:dur(ms) 内把速度从 from 走到 to
	   * @note  dur=0 或已走完时直接返回 to,所以不会除零
	   */
	  static float FIRE_Ramp(uint32_t t, uint16_t dur, float from, float to)
	  {
	      if (dur == 0u || t >= (uint32_t)dur) return to;
	      return from + ((float)t / (float)dur) * (to - from);
	  }

	  /**
	   * @brief 位置推进监视:过了 grace(ms) 之后,位置在 span(ms) 的窗口里
	   *        推进不足 tol(度) 就判定卡住
	   * @note  用位置而不是"总耗时":不依赖转速调参,SHOOT_DISTANCE/转速怎么改
	   *        都不用跟着重调超时。抓的是"完全不动",正常推进是几百度量级,
	   *        两者差一个数量级,阈值很好定
	   */
	  static uint8_t FIRE_No_Progress(float tol, uint16_t span, uint16_t grace)
	  {
	      uint32_t now = osKernelSysTick();

	      /* 起转屏蔽期:刚进本步还在破静摩擦/绷皮带,这时判卡住必然误判 */
	      if (FIRE_Step_Elapsed() < (uint32_t)grace)
	      {
	          fire_prog_angle = SHOOT_Motor[1].Data.Angle;
	          fire_prog_timer = now;
	          return 0;
	      }

	      if ((uint32_t)(now - fire_prog_timer) < (uint32_t)span)
	          return 0;                                  /* 窗口还没走满 */

	      if (FIRE_AbsF(SHOOT_Motor[1].Data.Angle - fire_prog_angle) < tol)
	          return 1;                                  /* 整窗没推进 -> 卡住 */

	      fire_prog_angle = SHOOT_Motor[1].Data.Angle;   /* 有推进,重新开窗 */
	      fire_prog_timer = now;
	      return 0;
	  }

	  /**
	   * @brief 停住 0/1 两个传送带电机:目标清零、电流清零、复原限幅、清PID内部状态
	   * @note  刻意不用 PID_clear(),它会把 Initlized 一起清掉,下次速度环就不动了
	   */
	  static void FIRE_Belt_Stop(void)
	  {
	      uint8_t i;
	      for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	      {
	          shoot_target_speed[i] = 0.0f;
	          expected_speed[i]     = 0.0f;
	          SHOOT_Motor[i].Data.SET_Current = 0;
	          /* 必须把归位用的低限幅还原,否则中档拉簧会一直没劲 */
	          shoot_speed_pid[i].max_out = SHOOT_CURRENT_LIMIT;
	          shoot_speed_pid[i].error[0] = shoot_speed_pid[i].error[1] = shoot_speed_pid[i].error[2] = 0.0f;
	          shoot_speed_pid[i].Dbuf[0]   = shoot_speed_pid[i].Dbuf[1]   = shoot_speed_pid[i].Dbuf[2]   = 0.0f;
	          shoot_speed_pid[i].Pout      = shoot_speed_pid[i].Iout      = shoot_speed_pid[i].Dout      = 0.0f;
	          shoot_speed_pid[i].out       = 0.0f;
	      }
	      fire_stall_timing = 0;
	      fire_stall_timer  = 0;
	  }

	  /**
	   * @brief 启动一次传送带归位(在你想触发的地方调用;重复调用会重新开始)
	   * @note  调用后 fire() 会接管 0/1 电机的目标转速,直到撞到位自动停。
	   *        归位期间 FIRE_Is_Homing() 返回1,拨杆逻辑应当避让。
	   */
	  void FIRE_Start_Belt_Return(void)
	  {
	      FIRE_Belt_Stop();                                    /* 先停下并清PID,保证从干净状态起转 */

	      Speed_Savety_Flag = 0;                               /* 复位,让 step1 重新下转速 */
	      fire_step_timer   = osKernelSysTick();
	      launch_step       = LAUNCH_STEP_WAIT;
	  }

	  /**
	   * @brief 归位是否正在进行
	   * @retval 1:正在归位,此时请勿再改写 0/1 电机的目标转速
	   */
	  uint8_t FIRE_Is_Homing(void)
	  {
	      return ((launch_step == LAUNCH_STEP_WAIT) || (launch_step == LAUNCH_STEP_STALL)) ? 1 : 0;
	  }

      /* 整个发射流程（含回位完成/故障待复位）均禁止手动丝杆控制。
         拨杆离开中档后，FIRE_Reset_Belt_Return() 复位到 IDLE 才解除互锁。 */
      uint8_t FIRE_Is_Busy(void)
      {
          return (launch_step != LAUNCH_STEP_IDLE) ? 1u : 0u;
      }

	  /**
	   * @brief 传送带归位状态机,要和 SHOOT_task 同频调用(每 10ms 一次)
	   */
	  void fire(void)
	  {
	      uint8_t i;

	      switch (launch_step)
	      {
	      /* -------- step 1: 等 SHOOT_BELT_START_DELAY 之后下转速指令 -------- */
	      case LAUNCH_STEP_WAIT:
	          if (FIRE_Step_Elapsed() > SHOOT_BELT_START_DELAY)
	          {
	              if (Speed_Savety_Flag == 0)
	              {
	                  /* 收紧电流限幅:撞死点时顶得柔和些,别硬啃 */
	                  FIRE_Set_Belt_MaxOut(SHOOT_BELT_MAX_OUT);

	                  /* 直接给最终目标转速,交由底层速度环全力加速。
	                     方向 = 镜像方向 × 归位方向系数,后者用来单独翻归位、不动拉簧 */
	                  FIRE_Set_Belt_Speed((float)(SHOOT_BELT_RETURN_DIR * SHOOT_BELT_RETURN_SPEED));

	                  /* 记录期望转速,供 step 2 堵转检测对比 */
	                  for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	                      expected_speed[i] = shoot_target_speed[i];

	                  Speed_Savety_Flag = 1;
	                  FIRE_Step_Enter(LAUNCH_STEP_STALL);
	              }
	              else
	              {
	                  /* 转速已给过(重入),这次只把状态推进到检测 */
	                  for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	                      expected_speed[i] = shoot_target_speed[i];

	                  FIRE_Step_Enter(LAUNCH_STEP_STALL);
	              }
	          }
	          break;

	      /* -------- step 2: 堵转检测 -------- */
	      case LAUNCH_STEP_STALL:
	          {
	              /* 本步起点由上一步的 FIRE_Step_Enter 打好了 */
	              uint32_t elapsed = FIRE_Step_Elapsed();

	              /* 每周期重新写一遍转速指令:WAIT/STALL 期间 id1/id2 的目标由本函数独占,
	                 万一被别处误清也能在一个周期内自愈 */
	              for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	                  shoot_target_speed[i] = expected_speed[i];

	              /* 起转屏蔽期:刚下转速时实际值还没上来,这时判堵转必然误判 */
	              if (elapsed >= SHOOT_BELT_SETTLE_TIME)
	              {
	                  uint8_t stalled = 1;
	                  /* 阈值按期望转速的比例算,换转速不用重调常数;
	                     镜像同带,必须两个电机都停了才算到位 */
	                  for (i = 0; i < SHOOT_BELT_MOTOR_NUM; i++)
	                  {
	                      float th = FIRE_AbsF(expected_speed[i]) * SHOOT_BELT_STALL_RATIO;
	                      if (FIRE_AbsF((float)SHOOT_Motor[i].Data.Velocity) >= th)
	                      {
	                          stalled = 0;   /* 还有电机在转 */
	                          break;
	                      }
	                  }

	                  if (stalled)
	                  {
	                      if (fire_stall_timing == 0)
	                      {
	                          fire_stall_timing = 1;
	                          fire_stall_timer  = osKernelSysTick();
	                      }
	                      else if ((uint32_t)(osKernelSysTick() - fire_stall_timer) >= SHOOT_BELT_STALL_TIME)
	                      {
	                          FIRE_Belt_Stop();
	                          launch_step = LAUNCH_STEP_DONE;
	                          break;
	                      }
	                  }
	                  else
	                  {
	                      fire_stall_timing = 0;   /* 又转起来了,堵转计时作废 */
	                  }
	              }
	          }
	          break;



	      /* -------- step 3: 归位完成 -> id1+id2 一起拉簧 -------- */
	      case LAUNCH_STEP_DONE:
	          /* 清传送带目标；ID3/4 由通道独立控制。 */
	          for (i = 0; i < SHOOT_MOTOR_NUM; i++)
	              shoot_target_speed[i] = 0.0f;
	          /* 这里不再直接给满速:起步的加速斜坡交给 ARRIVED,
	             免得在死点处一个周期把电流顶到底 */
	          fire_distance = SHOOT_Motor[1].Data.Angle;   /* 原位 = 死点位置 */
	          /* 进拉簧程前换预算:归位那个软限幅不够拉簧用 */
	          FIRE_Set_Belt_MaxOut(SHOOT_BELT_PULL_MAX_OUT);
	          FIRE_Step_Enter(LAUNCH_ARRIVED);             /* 顺便打加速斜坡的计时起点 */
	          break;

		  /* -------- step 4: 加速到拉簧转速,并检测是否到达指定位置 -------- */
		  case LAUNCH_ARRIVED:
		  {
		      /* 加速斜坡: 0 -> SHOOT_TEST_SPEED */
		      FIRE_Set_Belt_Speed(FIRE_Ramp(FIRE_Step_Elapsed(), SHOOT_BELT_ACCEL_RAMP,
		                                    0.0f, (float)SHOOT_TEST_SPEED));

		      if (SHOOT_Motor[1].Data.Angle >= SHOOT_DISTANCE + fire_distance)
	          {
	              /* 从这里起弹簧开始帮忙,电机转成限速器,换成回位的刹车预算 */
	              FIRE_Set_Belt_MaxOut(SHOOT_BELT_BACK_MAX_OUT);
	              /* 记下要顶住的角度,并清掉位置环的历史 ——
	                 上一次发射留下的积分/误差是旧量纲,会踢一脚 */
	              shoot_hold_angle = SHOOT_Motor[1].Data.Angle;
	              shoot_hold_pid.error[0] = shoot_hold_pid.error[1] = shoot_hold_pid.error[2] = 0.0f;
	              shoot_hold_pid.Dbuf[0]  = shoot_hold_pid.Dbuf[1]  = shoot_hold_pid.Dbuf[2]  = 0.0f;
	              shoot_hold_pid.Pout = shoot_hold_pid.Iout = shoot_hold_pid.Dout = 0.0f;
	              shoot_hold_pid.out  = 0.0f;
	              FIRE_Step_Enter(LAUNCH_HOLD);      /* 先驻留,时间到由 HOLD 进反向 */
	          }
	          else if (FIRE_No_Progress(SHOOT_BELT_PROGRESS_MIN, SHOOT_BELT_PROGRESS_TIME,
	                                    SHOOT_BELT_SETTLE_TIME))
	          {
	              /* 位置不再推进而目标还没到:多半 SHOOT_DISTANCE 超过了真实行程,
	                 电机正顶在硬限位上。停住进 FAULT,别再拿拉簧程的限幅硬啃 */
	              FIRE_Belt_Stop();
	              for (i = 0; i < SHOOT_MOTOR_NUM; i++)
	                  shoot_target_speed[i] = 0.0f;
	              FIRE_Step_Enter(LAUNCH_STEP_FAULT);
	          }
		  }
		  break;
		  /* -------- step 4.5: 拉满到位后原地驻留(位置环顶住) -------- */
		case LAUNCH_HOLD:
		{
		    if (FIRE_Step_Elapsed() >= SHOOT_BELT_HOLD_TIME)
		    {
		        /* 必须清速度环的积分:驻留期间它被顶到 +max_iout 了,而 Iout
		           只在 error != 0 时才变。不清的话反向目标都走到负的了,
		           净输出还被这坨正的 Iout 拖着,电机继续往弹簧里顶 */
		        FIRE_Clear_Speed_PID();
		        /* 目标也归零:清完积分,这一周期主循环还会拿上一周期残留的目标
		           再算一次 —— 不清就白往弹簧里顶一个循环周期(11ms)。
		           反正下一步 REVERSE 的斜坡本来也是从 0 起步的 */
		        FIRE_Set_Belt_Speed(0.0f);
		        FIRE_Step_Enter(LAUNCH_REVERSE);   /* 驻留结束,启动反向过渡计时 */
		    }
		    else
		        /* 位置环:偏多少度就下多少速度指令去纠,输出喂给速度环当目标。
		           位置基准用 Motor[1],和上面那条到位判据同一个源 */
		        FIRE_Set_Belt_Speed(PID_Calc(&shoot_hold_pid,
		                                     SHOOT_Motor[1].Data.Angle,
		                                     shoot_hold_angle));
		}
		break;

		  /* -------- step 5: 从"顶住弹簧"过渡到"反向驱动" -------- */
		case LAUNCH_REVERSE:
		{
		    /* 反向斜坡: 0 -> -SHOOT_BELT_BACK_SPEED。
		       起点是 0 不是 +SHOOT_TEST_SPEED —— 前面 HOLD 已经把机构停住了,
		       再从 +SHOOT_TEST_SPEED 起步,线性斜坡的过零点在
		       dur×TEST/(TEST+BACK):200ms/4500/4500 时是 100ms,那 100ms
		       目标是正的、会往弹簧里多压约 71 度。从 0 起步没有这个问题。
		       写 0 就跳过斜坡直接反向(FIRE_Ramp 里 dur==0 直接返回 to,不会除零) */
		    uint32_t t = FIRE_Step_Elapsed();

		    if (t >= SHOOT_BELT_REVERSE_RAMP)
		        FIRE_Step_Enter(LAUNCH_BACK);   /* 过渡完成,之后由 BACK 每周期维持 */
		    else
		        FIRE_Set_Belt_Speed(FIRE_Ramp(t, SHOOT_BELT_REVERSE_RAMP,
		                                      0.0f,
		                                      -(float)SHOOT_BELT_BACK_SPEED));
		}
		break;

		/* -------- step 6: 反向驱动,直到回到初始位置 -------- */
		case LAUNCH_BACK:
		{
		    /* 末段减速:按剩余距离线性降速,到原位正好降到 CREEP_SPEED。
		       用位置而不是时间 —— 弹簧出力变化不会让停止点跑偏,
		       也不会出现"减速减完了还没到原点" */
		    float d = SHOOT_Motor[1].Data.Angle - fire_distance;
		    if (d < 0.0f) d = 0.0f;
		    if (d > (float)SHOOT_BELT_DECEL_DIST) d = (float)SHOOT_BELT_DECEL_DIST;
		    
		    float v = (float)SHOOT_BELT_CREEP_SPEED
		            + (d / (float)SHOOT_BELT_DECEL_DIST)
		              * ((float)SHOOT_BELT_BACK_SPEED - (float)SHOOT_BELT_CREEP_SPEED);
		    
		    FIRE_Set_Belt_Speed(-v);

		    if (SHOOT_Motor[1].Data.Angle <= fire_distance)
		    {
		        /* 已回到原位:停住,并把电流限幅复原(否则下次拉簧没劲) */
		        for (i = 0; i < SHOOT_MOTOR_NUM; i++)
		        {
		            shoot_target_speed[i] = 0.0f;
		            shoot_speed_pid[i].max_out = SHOOT_CURRENT_LIMIT;
		        }
//		        if (remote_ctrl.rc.s[0] == RC_SW_MID)
//		        {
//		            launch_step = LAUNCH_STEP_IDLE;
//		        }
		    }
		}
		break;

		 /* -------- step 7: 卡住故障 -> 停机,等人工复位 -------- */
		 case LAUNCH_STEP_FAULT:
		     /* 刻意什么都不做:目标已是 0,速度环会把电流压到 0(卡住时转速也是 0,
		        所以电流约等于 0,不会再啃)。留在这个态而不是回 IDLE,是因为
		        IDLE 会立刻重新归位、变成无限重试;停在这里能在调试器里看到
		        launch_step == 7,知道确实卡过。
		        退出:拨杆离开中档 -> FIRE_Reset_Belt_Return() 复位回 IDLE,
		        再拨回中档就是新的一次归位 */
		     break;

		 /* -------- step 0: 空闲 -> 自动开始一次归位 -------- */
	     case LAUNCH_STEP_IDLE:
	          FIRE_Start_Belt_Return();
	          break;
	      default:
	          break;
	      }
	  }

	  /**
	   * @brief 把归位状态机复位到起点,下次 fire() 会重新走一遍"归位->拉簧"
	   * @note  在拨杆离开中档时调用。本体只是几句赋值,重复调用没有副作用,
	   *        所以不需要检测拨杆跳变,每个非中档的 case 里无条件调就行。
	   */
	  void FIRE_Reset_Belt_Return(void)
	  {
	      launch_step       = LAUNCH_STEP_IDLE;
	      Speed_Savety_Flag = 0;
	      fire_stall_timing = 0;
	      fire_stall_timer  = 0;
	  }
