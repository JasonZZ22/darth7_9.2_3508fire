#include "shoot_task.h"
#include "tim.h"
#include "Remote_Control.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "DJI_Motor.h"
#include "pid.h"

#define fire_before 270
#define fire_after 0

/* 测试转速(RPM):中档时3个电机的目标转速 */
#define SHOOT_TEST_SPEED  1500

/* 3个3508的速度环PID实例(每个电机一个) */
static PidTypedef      shoot_speed_pid[3];
/* 3个电机的目标转速(RPM) */
static float           shoot_target_speed[3] = {0, 0, 0};
/* 每电机方向系数:哪个电机机械转向反了,就把对应位改成-1,使同名方向一致 */
static const int16_t   shoot_motor_dir[3]  = {1, -1, 1};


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
      fp32 pp[3] = {8.0f, 0.05f, 0.0f};      /* Kp, Ki, Kd,需实测调整 */
      uint8_t i;
      for (i = 0; i < 3; i++)
      {
          /* max_out=电流限幅(±10000), max_iout=积分上限 */
          PID_init(&shoot_speed_pid[i], PID_POSITION, pp, 10000.0f, 5000.0f);
      }
  }

	 /**
   * @brief 断电:目标清零、电流清零、复位PID(保留初始化标志)
   */
	void cut_power()
	{
      uint8_t i;
      for (i = 0; i < 3; i++)
      {
          shoot_target_speed[i] = 0;
          SHOOT_Motor[i].Data.SET_Current = 0;
          /* 只清PID内部状态,不清Initlized,免得下次中档转不动 */
          shoot_speed_pid[i].error[0] = shoot_speed_pid[i].error[1] = shoot_speed_pid[i].error[2] = 0.0f;
          shoot_speed_pid[i].Dbuf[0]   = shoot_speed_pid[i].Dbuf[1]   = shoot_speed_pid[i].Dbuf[2]   = 0.0f;
          shoot_speed_pid[i].Pout      = shoot_speed_pid[i].Iout      = shoot_speed_pid[i].Dout      = 0.0f;
          shoot_speed_pid[i].out       = 0.0f;
      }
      SHOOT_Motor[3].Data.SET_Current = 0;
	}
    /**
   * @brief freertos发射任务
   */
	void SHOOT_task(void)
	{
			SHOOT_Fire_Init();
			SHOOT_PID_Init();          /* 只初始化一次 */
      while(1)
      {
				trigger();
				switch (remote_ctrl.rc.s[1])
				{
					case RC_SW_DOWN:
					    cut_power();
                        break;
                    case RC_SW_MID:
                        /* 目标 = 方向系数 × 测试转速,哪个电机反了改shoot_motor_dir对应位为-1 */
                        shoot_target_speed[0] = shoot_motor_dir[0] * SHOOT_TEST_SPEED;
                        shoot_target_speed[1] = shoot_motor_dir[1] * SHOOT_TEST_SPEED;
                        shoot_target_speed[2] = shoot_motor_dir[2] * SHOOT_TEST_SPEED;
                        break;

					default:
                        /* 其它档位默认停,防止乱动 */
                        shoot_target_speed[0] = 0;
                        shoot_target_speed[1] = 0;
                        shoot_target_speed[2] = 0;
						break;
				}

				/* 跑速度环,输出作为电流指令 */
				{
					uint8_t i;
					for (i = 0; i < 3; i++)
					{
						SHOOT_Motor[i].Data.SET_Current =
							(int16_t)PID_Calc(&shoot_speed_pid[i], SHOOT_Motor[i].Data.Velocity, shoot_target_speed[i]);
					}
				}

				DJI_Motor_ctrl(SHOOT_Motor, &hfdcan1, 1);
          osDelay(10);
      }
	}
