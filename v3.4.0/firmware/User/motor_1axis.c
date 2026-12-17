/**
  ******************************************************************************
  * @file    motor_1axis.c
  * @brief   单轴步进电机驱动：严格匀速发脉冲，走完停住，不往复、不加减速
  *
  *          原理：
  *            1) TIM3_CH3 输出硬件 PWM，每个周期输出一个固定宽度（20us）的脉冲；
  *               周期完全由 ARR 决定，ARR 不动，速度就是严格恒定的。
  *            2) TIM3 更新中断里把"剩余脉冲数"减 1，同时位置计数 +1/-1；
  *            3) 减到 0 立刻把 CCR 清 0（输出回到无效电平）、关中断、置空闲。
  *          全程匀速，没有加减速，所以不会过冲、不会来回摆。
  *
  *          位置：s_pos 在中断里逐脉冲累加（每真正发出一个脉冲才计一次），
  *          所以即使中途 motor_stop()，位置计数也始终等于实际发出的脉冲数。
  ******************************************************************************
  */
#include "motor_1axis.h"

#define MOTOR_TIM   TIM3

/* ------------------------------ 内部状态 ------------------------------- */
static volatile uint32_t s_remaining;    /* 这一轮还差几个脉冲 */
static volatile uint8_t  s_busy;         /* 1 = 正在走 */
static volatile int32_t  s_pos;          /* 累计脉冲位置（中断里逐脉冲累加） */
static volatile int32_t  s_dir;          /* 当前方向：+1 或 -1 */

/* ---------------------------- 静态函数声明 ----------------------------- */
static uint16_t motor_tim_psc(void);
static void     motor_delay_us(uint32_t us);
static void     motor_set_dir(int32_t sign);
static void     motor_gpio_init(void);
static void     motor_tim_init(void);

/* ---------------------------------------------------------------------------
 * 内部工具
 * -------------------------------------------------------------------------*/

/**
  * @brief  求能让定时器计数到 1MHz 的预分频值
  * @note   APB1 分频不为 1 时，定时器时钟 = PCLK1 x 2
  */
static uint16_t motor_tim_psc(void)
{
    RCC_ClocksTypeDef clk;
    uint32_t timclk;

    RCC_GetClocksFreq(&clk);
    timclk = clk.PCLK1_Frequency;
    if (clk.HCLK_Frequency != clk.PCLK1_Frequency)
    {
        timclk *= 2U;
    }
    return (uint16_t)((timclk / 1000000U) - 1U);
}

/**
  * @brief  粗略微秒延时，只用来给 DIR 建立时间，不追求精确
  */
static void motor_delay_us(uint32_t us)
{
    uint32_t n = us * (SystemCoreClock / 1000000U) / 5U;

    while (n--)
    {
        __NOP();
    }
}

/**
  * @brief  设置方向电平
  * @param  sign  1 = 正转，-1 = 反转
  */
static void motor_set_dir(int32_t sign)
{
    uint8_t level;

    level = (sign > 0) ? 1U : 0U;
    if (MOTOR_DIR_INVERT)
    {
        level = (uint8_t)(!level);
    }

    if (level)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_1);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_1);
    }
}

/* ---------------------------------------------------------------------------
 * 初始化
 * -------------------------------------------------------------------------*/
static void motor_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    /* STEP: PB0 -> TIM3_CH3 (AF2)
     * 共阴接法下高电平才导通，所以上电默认下拉（低电平静止） */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource0, GPIO_AF_TIM3);
    gpio.GPIO_Pin   = GPIO_Pin_0;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = MOTOR_STEP_ACTIVE_LOW ? GPIO_PuPd_UP : GPIO_PuPd_DOWN;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOB, &gpio);

    /* DIR: PB1 */
    gpio.GPIO_Pin   = GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* DIR 先给"不导通"电平 */
    if (MOTOR_STEP_ACTIVE_LOW)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_1);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_1);
    }
}

static void motor_tim_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;
    NVIC_InitTypeDef        nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* 时基：1MHz 计数，初始周期 2ms，CCR=0 不输出脉冲 */
    tb.TIM_Prescaler         = motor_tim_psc();
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 2000U - 1U;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTOR_TIM, &tb);

    /* 输出比较：PWM1 模式，有效电平按接线方式 */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0U;                                   /* 上电无脉冲 */
    oc.TIM_OCPolarity  = (MOTOR_STEP_ACTIVE_LOW ? TIM_OCPolarity_Low
                                               : TIM_OCPolarity_High);
    TIM_OC3Init(MOTOR_TIM, &oc);
    TIM_OC3PreloadConfig(MOTOR_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTOR_TIM, ENABLE);

    TIM_ClearITPendingBit(MOTOR_TIM, TIM_IT_Update);
    TIM_ITConfig(MOTOR_TIM, TIM_IT_Update, DISABLE);

    nvic.NVIC_IRQChannel                   = TIM3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(MOTOR_TIM, ENABLE);               /* 计数器跑，但 CCR=0 无脉冲 */
}

void motor_init(void)
{
    s_remaining = 0U;
    s_busy      = 0U;
    s_pos       = 0;
    s_dir       = 1;

    motor_gpio_init();
    motor_tim_init();
}

/* ---------------------------------------------------------------------------
 * 走一步
 *   pulses : 带符号脉冲数，正 = 正转，负 = 反转
 *   pps    : 速度（脉冲/秒），匀速，不做加减速
 *   返回   : 实际执行的带符号脉冲数，0 表示被拒绝或没动
 * -------------------------------------------------------------------------*/
int32_t motor_step_pulses(int32_t pulses, uint32_t pps)
{
    uint32_t interval;
    int32_t  n;
    int32_t  sign;

    if (s_busy)          return 0;
    if (pulses == 0)     return 0;

    /* 限速，防止参数填错把脉冲挤成一坨 */
    if (pps < MOTOR_MIN_PPS) pps = MOTOR_MIN_PPS;
    if (pps > MOTOR_MAX_PPS) pps = MOTOR_MAX_PPS;

    /* 周期(us)，并给脉冲宽度留足余量 */
    interval = 1000000U / pps;
    if (interval < (MOTOR_STEP_PULSE_US + 20U))
    {
        interval = MOTOR_STEP_PULSE_US + 20U;
    }
    if (interval > 65535U)
    {
        interval = 65535U;
    }

    sign = (pulses > 0) ? 1 : -1;
    n    = (pulses > 0) ? pulses : -pulses;

    /* 1. 定方向，等 DIR 建立时间，再发第一个脉冲 */
    motor_set_dir(sign);
    motor_delay_us(MOTOR_DIR_SETUP_US);

    /* 2. 装参数（s_pos 不在此处累加，由中断逐脉冲累加） */
    s_remaining = (uint32_t)n;
    s_busy      = 1U;
    s_dir       = sign;

    TIM_ITConfig(MOTOR_TIM, TIM_IT_Update, DISABLE);
    TIM_SetAutoreload(MOTOR_TIM, (uint16_t)(interval - 1U));
    TIM_SetCompare3(MOTOR_TIM, MOTOR_STEP_PULSE_US);
    /* UG：让 ARR/CCR 立即生效，同时把 CNT 归零，从完整周期开始计时 */
    TIM_GenerateEvent(MOTOR_TIM, TIM_EventSource_Update);
    TIM_ClearITPendingBit(MOTOR_TIM, TIM_IT_Update);
    TIM_ITConfig(MOTOR_TIM, TIM_IT_Update, ENABLE);

    return sign * n;
}

int32_t motor_step_deg(float deg, uint32_t pps)
{
    int32_t pulses;

    if (deg == 0.0f) return 0;

    /* 四舍五入到最近的整数脉冲 */
    pulses = (int32_t)(deg / MOTOR_DEG_PER_PULSE + (deg >= 0.0f ? 0.5f : -0.5f));

    return motor_step_pulses(pulses, pps);
}

/* 走到绝对角度位置：目标脉冲数 - 当前脉冲数 = 本次要走的增量
 * 注意：这是开环定位，依赖 s_pos 与实际机械位置一致；
 *       如果中途丢步，s_pos 和真实位置就会脱节，需要原点开关校正。 */
int32_t motor_move_to_deg(float abs_deg, uint32_t pps)
{
    int32_t target;

    target = (int32_t)(abs_deg / MOTOR_DEG_PER_PULSE + (abs_deg >= 0.0f ? 0.5f : -0.5f));

    return motor_step_pulses(target - s_pos, pps);
}

float motor_pulses_to_deg(int32_t pulses)
{
    return (float)pulses * MOTOR_DEG_PER_PULSE;
}

/* ---------------------------------------------------------------------------
 * 停止 / 查询 / 归零
 * -------------------------------------------------------------------------*/
void motor_stop(void)
{
    TIM_ITConfig(MOTOR_TIM, TIM_IT_Update, DISABLE);
    TIM_SetCompare3(MOTOR_TIM, 0U);
    TIM_GenerateEvent(MOTOR_TIM, TIM_EventSource_Update);
    TIM_ClearITPendingBit(MOTOR_TIM, TIM_IT_Update);

    s_remaining = 0U;
    s_busy      = 0U;
}

uint8_t motor_busy(void)
{
    return s_busy;
}

int32_t motor_get_pulses(void)
{
    return s_pos;
}

void motor_zero(void)
{
    s_pos = 0;
}

/* ---------------------------------------------------------------------------
 * 更新中断：每个周期 = 已发出 1 个脉冲
 *   计数减 1、位置按方向累加；减到 0 先清 CCR 再关中断，收尾不多发脉冲
 * -------------------------------------------------------------------------*/
void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(MOTOR_TIM, TIM_IT_Update) == RESET)
    {
        return;
    }
    TIM_ClearITPendingBit(MOTOR_TIM, TIM_IT_Update);

    if (s_remaining > 0U)
    {
        s_remaining--;
        s_pos += s_dir;                 /* 刚刚真正发出去了一个脉冲 */
    }

    if (s_remaining == 0U)
    {
        /* 最后一个脉冲了：先把 CCR 清 0，输出回无效电平，
         * 再关中断，保证收尾不会多发一个脉冲，也不会反向 */
        TIM_SetCompare3(MOTOR_TIM, 0U);
        TIM_GenerateEvent(MOTOR_TIM, TIM_EventSource_Update);
        TIM_ClearITPendingBit(MOTOR_TIM, TIM_IT_Update);
        TIM_ITConfig(MOTOR_TIM, TIM_IT_Update, DISABLE);

        s_busy = 0U;
    }
}
