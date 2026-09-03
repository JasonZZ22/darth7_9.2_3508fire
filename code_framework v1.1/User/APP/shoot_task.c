#include "shoot_task.h"
#include "tim.h"
#include "Remote_Control.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "DJI_Motor.h"

#define fire_before 270
#define fire_after 0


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
	void SHOOT_task(void)
	{
      while(1)
      {
				trigger();
					
					
				
          osDelay(20);
      }
	}