
  /**
   ******************************************************************************
   * @file    shoot_task.h
   * @version V1.0.0
   * @date    2026.09.02
   * @brief   射击(发射)相关任务
   * @encoding UTF-8
   ******************************************************************************
   * @attention
   * *
   ******************************************************************************
   */

  /* Define to prevent recursive inclusion ------------------------------------ */
  #ifndef __SHOOT_TASK_H
  #define __SHOOT_TASK_H

  /* Includes ----------------------------------------------------------------- */
  #include <stdint.h>

  /* Defines ------------------------------------------------------------------ */

  /* Externs ------------------------------------------------------------------ */

  /* Functions ---------------------------------------------------------------- */
  void	SHOOT_task(void);
  void  SHOOT_Fire_Init(void);
  void  SHOOT_Yaw_RxNotify(void);
  void  SHOOT_Screw_RxNotify(void);
  void	SHOOT_Servo_SetAngle(float angle);
	void	trigger();
	/* 传送带归位(正转撞死点):在自己的触发点调 Start,然后在主循环里每10ms调一次 fire() */
	void	fire(void);
	void	FIRE_Start_Belt_Return(void);
	void	FIRE_Reset_Belt_Return(void);
	uint8_t	FIRE_Is_Homing(void);
  uint8_t FIRE_Is_Busy(void); /* 发射流程尚未退出复位（含回位完成和故障状态） */
  /* -------------------------------------------------------------------------- */
  #endif /* __SHOOT_TASK_H */
