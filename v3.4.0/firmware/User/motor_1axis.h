/**
  ******************************************************************************
  * @file    motor_1axis.h
  * @brief   42 步进电机 + TB6600/DM542C 类驱动器（扫描转台）
  *          支持两种用法：走指定角度一步、走绝对角度定位
  *
  *          实际接线（共阴接法，与现场图一致）：
  *            PB0  -> 驱动器 PUL+        脉冲（TIM3_CH3）
  *            PB1  -> 驱动器 DIR+        方向
  *            GND  -> 驱动器 PUL- / DIR- （共阴，必须共地）
  *            驱动器 ENA+/ENA- 不接（默认使能）
  *
  *          共阴接法：单片机输出高电平时光耦导通，所以有效电平是高。
  *
  * @note    定时器计数频率 1MHz，ARR+1 = 一个脉冲的周期（单位 us），
  *          CCR 的值就是脉冲宽度（单位 us）。
  ******************************************************************************
  */

#ifndef __MOTOR_1AXIS_H
#define __MOTOR_1AXIS_H

#include "stm32f4xx.h"

/* ============================== 机械参数 ================================= */
/* 42 电机整步 1.8 度，驱动器细分拨码 16 细分 -> 一圈 3200 个脉冲
 * 拨码若不是 16 细分，这里必须同步改，否则角度全错 */
#define MOTOR_PULSES_PER_REV     3200.0f
#define MOTOR_GEAR_RATIO         1.0f     /* 直联 1:1；带 1:60 减速机写 60.0f */

#define MOTOR_DEG_PER_PULSE      (360.0f / (MOTOR_PULSES_PER_REV * MOTOR_GEAR_RATIO))

/* ============================== 电气接线 ================================= */
/* 0 = 共阴接法（PUL+/DIR+ 接 MCU，PUL-/DIR- 接 GND），高电平有效
 * 1 = 共阳接法（+5V 接 PUL+/DIR+），低电平有效
 * 现场是共阴接法，所以这里是 0 */
#define MOTOR_WIRING_MODE        0
#define MOTOR_STEP_ACTIVE_LOW    (MOTOR_WIRING_MODE ? 1 : 0)

/* 方向反了就改成 1，不用改别的代码 */
#define MOTOR_DIR_INVERT         0

/* ============================== 运动参数 ================================= */
#define MOTOR_STEP_PULSE_US      20U     /* 脉冲宽度(us)，驱动器要求 >= 2.5us */
#define MOTOR_DIR_SETUP_US       200U    /* 换向后等多久再发第一个脉冲(us) */
#define MOTOR_MIN_PPS            100U    /* 最慢 10000us/脉冲 */
#define MOTOR_MAX_PPS            5000U   /* 最快 200us/脉冲 */

/* ============================== 对外接口 ================================= */
void    motor_init(void);                                  /* 初始化，上电无脉冲输出 */
void    motor_stop(void);                                  /* 立即停住 */
void    motor_zero(void);                                  /* 把当前位置计为 0 */
uint8_t motor_busy(void);                                  /* 1 = 还在走 */
int32_t motor_get_pulses(void);                            /* 累计脉冲位置 */
float   motor_pulses_to_deg(int32_t pulses);               /* 脉冲数换算成角度 */

int32_t motor_step_pulses(int32_t pulses, uint32_t pps);   /* 走一步（带符号脉冲数） */
int32_t motor_step_deg(float deg, uint32_t pps);           /* 走一步（相对角度） */
int32_t motor_move_to_deg(float abs_deg, uint32_t pps);    /* 走到绝对角度位置 */

#endif
