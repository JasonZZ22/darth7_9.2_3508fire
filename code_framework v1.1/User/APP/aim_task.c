#include "aim_task.h"
/* Legacy GM6020 implementation retained for reference. AIM_Task is not created;
   CAN1 yaw M3508 is now updated and sent only by shoot_task.c. */
#include "tim.h"
#include "Remote_Control.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "DJI_Motor.h"
#include "pid.h"
#include "PC_Comm.h"    /* 视觉 flag 解析 */
#include "main.h"       /* HAL_GetTick() */
#include <math.h>       /* fabsf() */

/* Defines ----------------------------------------------------------------- */
/* GM6020 的控制帧按"控制模式 × 拨码ID"分成 4 个标识符(手册第 7 页):
       0x1FF 电压 / ID 1~4      0x2FF 电压 / ID 5~7
       0x1FE 电流 / ID 1~4      0x2FE 电流 / ID 5~7
   本工程这台 6020 拨码 ID = 2, 且已用 RoboMaster Assistant 打开电流环开关,
   即它处于"电流控制模式", 所以必须发 0x1FE。
   发 0x1FF 会给它"电流控制模式下接收到电压指令"的警告, 并且驱动器会
   关闭输出 —— 实机表现为橙灯, 电机完全不响应。别改回 0x1FF
   (0x1FE 这组覆盖拨码 ID 1~4; ID 5~7 要改用 0x2FE) */
#define AIM_CAN_TX_ID        0x1FEU
/* 反馈帧 = 0x204 + 拨码ID; 本工程这台 6020 拨码 ID = 2 */
#define AIM_CAN_RX_ID        0x206U
/* ★ 拨码 ID 还决定"电流写进数据区的哪两个字节":
       控制帧 0x1FE 的 8 字节按 ID1~4 依次分成 bytes 0-1 / 2-3 / 4-5 / 6-7
       (见 DJI_Motor.c:41-48, 那是射球任务也在用的公共函数, 不能改)
   所以控制逻辑必须用 AIM_Motor[ID-1]。
   本工程拨码 ID = 2 → 用 AIM_Motor[1]。
   只用 AIM_Motor[0] 是错的: 它的值会落到 ID1 的字节上, ID2 的电机读到的是 0 */
#define AIM_MOTOR_SLOT       1

/* --- 位置环: 输入[度] -> 输出[速度指令 RPM] --- */
#define AIM_POS_KP           2.0f
#define AIM_POS_KI           0.03f
#define AIM_POS_KD           0.0f
/* max_out 的单位是 RPM, 不是电流也不是电压 —— 这是最容易炸的地方:
   若把 3508 的 10000 抄到这里, 等于要求 10000 RPM, 而 6020 空载才
   300~400 RPM, 速度环会为追这个不可能的转速把电流顶到饱和。
   这个数只由"你愿意让滑块跑多快"决定 */
#define AIM_POS_MAX_OUT      120.0f    /* 120 RPM = 720 度/秒 */
#define AIM_POS_MAX_IOUT     40.0f     /* 单位同样是 RPM */

/* --- 速度环: 输入[RPM] -> 输出[转矩电流指令] --- */
/* 注意输出的物理含义变了: 以前是电压(量程 25000), 现在是转矩电流
   (量程 16384 = 3A)。"1 个 count 代表多少"整个换了量纲, 所以下面这几个
   Kp/Ki 已经没有任何参考价值, 必须按计划 §7 阶段 2 重新分档调 */
/* ★ 分工: Kp 只管"跟随", 破静摩擦/顶住负载的力交给下面的前馈。
   为什么必须这么分 —— P-only 要出力就必须有"驻留误差":
       稳态顶住摩擦要 3000 counts 的力 → 误差 = 3000 / Kp
       Kp=40 时误差 75 RPM; 摩擦一波动, 误差就波动, 乘 40 放大成电流波动
       → 扭矩脉动 → 稳态抖动。Kp 越高放大越狠, 这就是"越有力越抖"的来源。
   换算: 16384 counts = 3A → 1A ≈ 5461 counts */
#define AIM_SPD_KP           15.0f
#define AIM_SPD_KI           0.0f
#define AIM_SPD_KD           0.0f
/* --- 静摩擦前馈 --- */
/* 目标非零时垫一个恒定电流。它不参与调节, 所以不会引起振荡, 却能把
   "起步"和"顶住"这两件事从 Kp 手里接过来, 让 Kp 得以压低。
   = 满杆起步力: Kp × AIM_SPEED_MAX + AIM_FF_CURR
               = 15 × 200 + 3000 = 6000 counts ≈ 1.1A
   不够大就加这个数, 别加 Kp —— 加它不增加抖动, 加 Kp 会增加 */
#define AIM_FF_CURR          3000.0f
/* 速度环允许输出的最大转矩电流, 也就是机构能受到的最大推力。
   12000/16384 ≈ 73% ≈ 2.2A —— 这个是"瞬态天花板", 只在换向/超调时碰到;
   稳态堵转的电流由上面的 Kp × 目标 决定。
   电调在两种模式下都卡 3A, 所以这个数最大只能到 16384 */
#define AIM_SPD_MAX_OUT      12000.0f
#define AIM_SPD_MAX_IOUT     1500.0f

/* 电流指令的硬上限。手册第 8 页: 0x1FE 量程 -16384~0~16384 对应 -3A~0~3A,
   即 1 count ≈ 0.183mA。名字必须叫 CURR —— 电压模式下这里是 25000,
   抄错就等于把电流指令顶到量程外 */
#define AIM_CURR_ABS_MAX     16384.0f
#define AIM_SPEED_MAX        200.0f     /* 上档满舵对应的转速 RPM。6020 空载才 300~400,
                                           先给 200 留余量, 想快再抬但别超空载 */

/* --- 视觉 flag 控制 --- */
/* flag=1/2 时给的目标转速(RPM)。
   ★ 不要沿用 AIM_SPEED_MAX(200) —— 那是摇杆满行程值, 对视觉闭环太快。
   丝杆按 40~80 起步试, 从慢到快 */
#define AIM_VISION_SPEED     50.0f
/* 摇杆死区: ch[2] 行程约 ±852, 20 ≈ 2.4%。
   用来区分"人在推摇杆"(手动优先)和"摇杆回中"(交还给视觉)。
   取小了会被摇杆零漂触发, 取大了手动接管有延迟 */
#define AIM_STICK_DEADZONE   20

/* --- 堵转保护 --- */
/* 低于此转速判为"不动"。★ 必须明显低于最低正常工作转速, 否则正常低速运行
   会被误判成堵转 */
#define AIM_STALL_RPM        8.0f
/* 连续多少个 10ms 周期"有目标却不动"才判堵转 = 500ms, 留足起步加速时间 */
#define AIM_STALL_TICKS      50u

/* --- CAN 反馈新鲜度看门狗 --- */
/* 连续多少个 10ms 周期收不到 6020 反馈就断电流 (= 50ms) */
#define AIM_RX_STALE_TICKS   5u

/* Global variable --------------------------------------------------------- */
/**
 * @brief 瞄准电机结构数组
 * @note  必须非 static: bsp_can.c 用 extern 引用它来填反馈
 * @note  文件作用域 -> 位于 BSS -> 上电自动清零, 所以各槽位的 SET_Current
 *        在 AIM_Init() 跑之前就已经是 0, 不存在"发出去垃圾值"的时间窗
 */
DJI_Motor_Info_Typedef AIM_Motor[4];

/**
 * @brief 遥控给的速度目标(RPM), 正负对应两个转向
 * @note  只由 AIM_task() 里的遥控解析写, 由速度环读。
 *        必须是文件作用域而不是循环里的局部变量 —— 以后加目标斜坡时要有地方存状态
 */
static float aim_target_speed = 0.0f;

/**
 * @brief 上一周期的使能状态(右拨杆是否在上档)
 * @note  只用来取使能的下降沿, 见 AIM_task() 里清积分那一段。
 *        位置环接进来之后, 上升沿也要用它做"重置目标"的触发
 */
static uint8_t aim_enabled = 0;
/**
 * @brief CAN2 收到 6020 反馈的计数器
 * @note  volatile 必须: 中断里自增、任务里轮询, 否则编译器可能把读提到循环外
 * @note  由 AIM_task() 的反馈看门狗消费: 连续多个周期不增长就判定反馈断流
 */
volatile uint32_t AIM_Rx_Counter = 0;

/**
 * @brief 双环 PID 对象
 * @note  位置环: 角度差(度) -> 速度指令(RPM)
 *        速度环: 转速差(RPM) -> 转矩电流指令
 */
static PidTypedef aim_pos_pid;
static PidTypedef aim_spd_pid;

/* --- 反馈看门狗状态 --- */
static uint32_t rx_last_counter = 0;    /*!< 上一周期看到的 AIM_Rx_Counter */
static uint8_t  rx_stale_ticks  = 0;    /*!< 连续多少个周期计数器没增长 */
static uint8_t  rx_stale        = 0;    /*!< 反馈失效(1=失效, 必须断电流) */

/* --- 堵转保护状态 --- */
static uint16_t stall_ticks     = 0;    /*!< 连续多少个周期"有目标却不动" */
static uint8_t  stall_latch     = 0;    /*!< 堵转闭锁(1=已闭锁, 断电流不跑环) */
static int8_t   stall_dir       = 0;    /*!< 闭锁时的目标方向 +1/-1, 用于反向解锁 */

/* Functions --------------------------------------------------------------- */
/**
 * @brief  瞄准电机结构体初始化
 * @param  无
 * @return 无
 * @note   只初始化电机结构体, 不碰 CAN —— FDCAN2 已在 main.c 里配好并启动
 */
void AIM_Init(void)
{
	uint8_t i;

	/* 4 个槽位统一初始化: DJI_Motor_ctrl 会把 4 个槽位的 SET_Current 一起
	   填进同一帧, 所以每个槽位都要有确定值, 不能只设 [0] */
	for (i = 0; i < 4; i++)
	{
		AIM_Motor[i].Data.SET_Current    = 0;
		AIM_Motor[i].ID_Set.TxIdentifier = AIM_CAN_TX_ID;
		AIM_Motor[i].Motor_Type          = DJI_GM6020;
	}
	/* TxIdentifier 必须留在 [0]: DJI_Motor_ctrl 只用它当帧 ID(DJI_Motor.c:50),
	   和"电机是几号"无关。[0] 的 Data 从此是死数据, 别再往那里写电流 */
	AIM_Motor[AIM_MOTOR_SLOT].ID_Set.RxIdentifier = AIM_CAN_RX_ID;

	/* 槽位 0/2/3 没接电机, 帧里对应的 6 个字节没人看。
	   但 0 不是刹车而是滑行 —— 将来同总线上若挂更多 6020,
	   靠填 0 是"顶住"不了的, 得给它们也跑控制环 */
}

/**
 * @brief  反馈通知(供 CAN 中断调用)
 * @param  无
 * @return 无
 * @note   在 bsp_can.c 的 HAL_FDCAN_RxFifo1Callback 收到 0x206 时调用。
 *         中断上下文, 只做自增, 不做任何可能阻塞或耗时的操作
 */
void AIM_Rx_Notify(void)
{
	AIM_Rx_Counter++;
}

/**
 * @brief  双环 PID 初始化
 * @param  无
 * @return 无
 * @note   开机只调用一次。PID_init 内部有 Initlized 一次性保护, 但别放进循环里调。
 *         下表的 Kp/Ki 只是台架起点, 一定不会正好合适 —— 真实值取决于螺距、
 *         滑块质量、摩擦、母线电压、机构刚度。它们的作用是定住数量级,
 *         让第一次测试不是暴走, 具体数字必须在台架上调
 */
void AIM_PID_Init(void)
{
	fp32 pp[3] = {AIM_POS_KP, AIM_POS_KI, AIM_POS_KD};
	fp32 sp[3] = {AIM_SPD_KP, AIM_SPD_KI, AIM_SPD_KD};

	/* max_out=输出限幅, max_iout=积分限幅;
	   两者与各自 PID 的输出同量纲 —— 位置环是 RPM, 速度环是转矩电流 */
	PID_init(&aim_pos_pid, PID_POSITION, pp, AIM_POS_MAX_OUT, AIM_POS_MAX_IOUT);
	PID_init(&aim_spd_pid, PID_POSITION, sp, AIM_SPD_MAX_OUT, AIM_SPD_MAX_IOUT);
}

/**
 * @brief  断电: 输出(转矩电流)清零 + 复位两个 PID 的内部状态
 * @param  无
 * @return 无
 * @note   绝对不要调 PID_clear() —— 它会连 Initlized 一起清掉, 之后环就永远
 *         不工作了。这里手动清字段。
 *         清速度环积分的原因: Iout 在误差≈0 时是"保持"而不是衰减, 上一次运动
 *         留下的积分会在反向起步时继续往原方向顶。
 *         位置环同理 —— 换坐标系(置零)后残量还是旧坐标系的量纲, 必须清
 */
void AIM_Cut_Power(void)
{
	AIM_Motor[AIM_MOTOR_SLOT].Data.SET_Current = 0;

	aim_pos_pid.error[0] = aim_pos_pid.error[1] = aim_pos_pid.error[2] = 0.0f;
	aim_pos_pid.Dbuf[0]  = aim_pos_pid.Dbuf[1]  = aim_pos_pid.Dbuf[2]  = 0.0f;
	aim_pos_pid.Pout = aim_pos_pid.Iout = aim_pos_pid.Dout = 0.0f;
	aim_pos_pid.out  = 0.0f;

	aim_spd_pid.error[0] = aim_spd_pid.error[1] = aim_spd_pid.error[2] = 0.0f;
	aim_spd_pid.Dbuf[0]  = aim_spd_pid.Dbuf[1]  = aim_spd_pid.Dbuf[2]  = 0.0f;
	aim_spd_pid.Pout = aim_spd_pid.Iout = aim_spd_pid.Dout = 0.0f;
	aim_spd_pid.out  = 0.0f;
}

void AIM_task(void)
{
	float   cmd_curr;      /* 本周期算出的转矩电流指令 */
	uint8_t was_enabled;   /* 上一周期的使能态, 每周期开头重新快照 */

	/* 电机结构体初始化。必须在任何一次发帧之前调用:
	   否则 Motor_Type 只是 BSS 清零的 0(碰巧等于 DJI_GM6020), 而
	   TxIdentifier 也是 0 —— 一发帧就会发到 ID 0 上去 */
	AIM_Init();
	/* PID 也只初始化一次, 必须在自己跑环之前 */
	AIM_PID_Init();

	while (1)
	{
		was_enabled = aim_enabled;

		/* ---- ① 遥控解析: 唯一写 aim_target_speed 的地方 ---- */
		/* 归零必须写在 switch 外面 —— switch 是跳转表: 第一个 case 之前的
		   语句谁都执行不到, 而没匹配上任何 case 时整个 body 会被跳过。
		   写在里面等于从来没归零过, 拨杆离开上档后电机会按最后的转速一直转 */
		aim_target_speed = 0.0f;
		aim_enabled      = 0;

		switch (remote_ctrl.rc.s[0])
		{
			case RC_SW_UP:
				/* 上档 = 使能。中档/下档是控制扳机的, 对 yaw 轴不使能 */
				aim_enabled = 1;

				/* ★ 命令源仲裁: 手动优先。
				   摇杆 ch[2] 推出死区 = 人在操作 -> 用摇杆(手动压过视觉);
				   摇杆回中(死区内)   = 交还给视觉 flag */
				if (remote_ctrl.rc.ch[2] >  AIM_STICK_DEADZONE ||
				    remote_ctrl.rc.ch[2] < -AIM_STICK_DEADZONE)
				{
					/* ch[2] 实际行程约 ±852, 中位 0, 所以松手就是"刹到停" */
					aim_target_speed = -AIM_SPEED_MAX * ((float)remote_ctrl.rc.ch[2] / 1023.0f);
				}
				else
				{
					/* 摇杆在死区内 -> 吃视觉 flag。视觉只给三态, 不给角度。
					   未知值(4/5)和超时都落 default -> 停(不保持上次值) */
					switch (RM_Vision_GetFlag(HAL_GetTick()))
					{
						case RM_FLAG_LEFT:  aim_target_speed = -AIM_VISION_SPEED; break;
						case RM_FLAG_RIGHT: aim_target_speed =  AIM_VISION_SPEED; break;
						default:            aim_target_speed =  0.0f;             break;
					}
				}
				break;

			case RC_SW_MID:
			case RC_SW_DOWN:
				/* 这里什么都不用写, 也不该调 AIM_Cut_Power():
				   在本函数开头调没用 —— ⑤ 会在同一个周期里把 SET_Current
				   重新写一遍, 清掉的只是 PID 的内部状态, 而状态下一周期
				   又会被 PID_Calc 从反馈里重新算出来。
				   真正断电靠的是 ⑤ 里的 !aim_enabled, 真正清 PID 靠的是
				   ② 的下降沿(只在沿上清一次, 每周期清等于 Ki 直接失效) */
			default:
				/* 目标已在上面归零, 这里什么都不写就是"停"。
				   显式列出 default 是防御性的: 以后往 switch 里加
				   "只在上档才执行"的逻辑时, 不至于又掉进"跳转表跳过整段"的坑 */
				break;
		}

		/* ---- ② 使能下降沿清一次 PID 状态 ---- */
		/* 清积分的理由: Iout 停在"维持上一个转速所需的量", 目标突然归零后
		   它要花时间反向退, 表现为停得拖泥带水、甚至先顿一下。
		   只在沿上清, 不能每周期清 —— 每周期清等于 Ki 直接失效 */
		if (was_enabled && !aim_enabled)
		{
			AIM_Cut_Power();
		}

		/* ---- ③ CAN 反馈新鲜度看门狗 ---- */
		/* AIM_Rx_Counter 由 CAN 中断自增(CAN 收不到反馈时它不增长)。
		   若反馈断流, Data.Velocity 会冻结在最后一帧的旧值, 速度环会以为
		   "跟得上"而继续给电流 —— 变成按旧数据开环跑。这里比较计数器是否
		   增长, 连续 AIM_RX_STALE_TICKS 个周期不增长就判定反馈失效, 断电流。
		   没有这道门, 拔掉 CAN 反馈线电机会继续转 */
		if (AIM_Rx_Counter != rx_last_counter)
		{
			rx_last_counter = AIM_Rx_Counter;
			rx_stale_ticks  = 0;
		}
		else if (rx_stale_ticks < 0xFFu)
		{
			rx_stale_ticks++;
		}
		rx_stale = (rx_stale_ticks >= AIM_RX_STALE_TICKS) ? 1u : 0u;

		/* ---- ④ 堵转检测 ---- */
		/* 只在"已使能且反馈新鲜"时才判断; 其余情况直接清掉计时和闭锁,
		   这样离开上档/反馈断流 = 必然解除闭锁, 保证"急停一定生效" */
		if (!AIM_Motor[AIM_MOTOR_SLOT].Data.Initlized || !aim_enabled || rx_stale)
		{
			stall_ticks = 0;
			stall_latch = 0;
		}
		else if (fabsf(aim_target_speed) > 1.0f &&
		         fabsf((float)AIM_Motor[AIM_MOTOR_SLOT].Data.Velocity) < AIM_STALL_RPM)
		{
			/* 有目标却不动 -> 计数。★ 必须先排除"目标本来就是 0",
			   否则每次松手停车都会被误判成堵转(目标为 0 时电机本来就该停) */
			if (stall_ticks < 0xFFFFu) stall_ticks++;
			if (stall_ticks >= AIM_STALL_TICKS)
			{
				stall_latch = 1;
				stall_dir   = (aim_target_speed > 0.0f) ? 1 : -1;
			}
		}
		else
		{
			stall_ticks = 0;    /* 动起来了, 计时清零 */
		}

		/* 解锁: 目标归零(flag=0 / 视觉超时 / 手动摇杆回中), 或目标方向反过来
		   (顶死在机械末端时只能反着走)。目标为 0 时无条件解锁 */
		if (stall_latch)
		{
			if (fabsf(aim_target_speed) <= 1.0f ||
			    ((aim_target_speed > 0.0f) ? 1 : -1) != stall_dir)
			{
				stall_latch = 0;
				stall_ticks = 0;
			}
		}

		/* ---- ⑤ 安全门 + 速度环 ---- */
		/* ★ !aim_enabled 这一条是"断电"的唯一实现, 少了它拨杆就关不掉电机:
		   目标归零只能让环从"驱动"变成"刹到零速", 环还在跑, 还在发电流。
		   在 10ms 周期下这个刹车环自己就会振荡 —— 表现为松手后电机仍然抖。
		   只有把它整条掐掉, SET_Current 才真的是 0(手册: 0 = 滑行, 不是刹车) */
		if (!AIM_Motor[AIM_MOTOR_SLOT].Data.Initlized || !aim_enabled || rx_stale)
		{
			/* 三种情况都绝不输出电流:
			   ① 一帧反馈都没收到过 —— 没有这道门, Velocity 恒为 0,
			      误差 = 整个目标, 比例项直接把电流顶到限幅, 变成开环满速
			   ② 拨杆不在上档 —— 见上
			   ③ 反馈断流 —— 见 ③ 的看门狗 */
			AIM_Motor[AIM_MOTOR_SLOT].Data.SET_Current = 0;
		}
		else if (stall_latch)
		{
			/* 堵转闭锁期间断电流, 且绝不跑环 —— 跑了积分会一直往上顶,
			   解锁瞬间满电流猛冲。AIM_Cut_Power() 每周期调一次也无害 */
			AIM_Cut_Power();
		}
		else
		{
			cmd_curr = PID_Calc(&aim_spd_pid,
			                    (float)AIM_Motor[AIM_MOTOR_SLOT].Data.Velocity,	/* 反馈在前 */
			                    aim_target_speed);								/* 目标在后 */

			/* 静摩擦前馈: 符号跟着目标走, 由它出"起步/顶住"的那份力。
			   目标为 0 时绝不垫 —— 否则松手刹不住, 电机会一直往一个方向爬 */
			if      (aim_target_speed >  1.0f) cmd_curr += AIM_FF_CURR;
			else if (aim_target_speed < -1.0f) cmd_curr -= AIM_FF_CURR;

			/* 强转 int16 之前必须夹: 40000 强转会变成 -25536 = 满反向电流 */
			if (cmd_curr >  AIM_CURR_ABS_MAX) cmd_curr =  AIM_CURR_ABS_MAX;
			if (cmd_curr < -AIM_CURR_ABS_MAX) cmd_curr = -AIM_CURR_ABS_MAX;

			/* SET_Current 在电压模式下是假名, 现在终于是名副其实的了 */
			AIM_Motor[AIM_MOTOR_SLOT].Data.SET_Current = (int16_t)cmd_curr;
		}

		/* ---- ⑥ 发帧 + 睡 ---- */
		DJI_Motor_ctrl(AIM_Motor, &hfdcan2, 0);
		osDelay(10);
	}
}
