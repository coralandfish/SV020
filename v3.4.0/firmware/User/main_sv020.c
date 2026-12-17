/**
  ******************************************************************************
  * @file    main_sv020.c
  * @brief   STM32F407ZGTx single-axis serial control firmware (SV020).
  ******************************************************************************
  */

#include "main.h"
#include "motor_1axis.h"

#define CMD_BUF_SIZE        40U
#define ID_MAX              2147483647U
#define PULSES_MAX          3200U
#define PPS_MIN             100U
#define PPS_MAX             1000U

static char     s_cmd_buf[CMD_BUF_SIZE];
static uint8_t  s_cmd_len;
static uint8_t  s_cmd_overflow;
static uint32_t s_active_id;
static uint32_t s_last_done_id;

static void clock_init_168m(void);
static void delay_ms(uint32_t ms);
static void led_init(void);
static void led_toggle(void);
static void usart1_init(void);
static void uart_putc(char c);
static void uart_puts(const char *s);
static void uart_put_u32(uint32_t v);
static void reply_done(uint32_t id);
static int  str_eq(const char *a, const char *b);
static int  parse_u32_range(const char *s, uint32_t min_v, uint32_t max_v,
                            uint32_t *out);
static int  parse_pulses(const char *s, int32_t *out);
static int  split_tokens(char *line, char **tok, int max_tok);
static uint8_t is_busy(void);
static void handle_move(char **tok);
static void process_line(void);
static void handle_rx_byte(uint8_t b);

int main(void)
{
    uint8_t ch;

    clock_init_168m();
    led_init();

    if ((RCC_GetFlagStatus(RCC_FLAG_BORRST)  != RESET) ||
        (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) ||
        (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET))
    {
        RCC_ClearFlag();
        while (1)
        {
            led_toggle();
            delay_ms(100U);
        }
    }
    RCC_ClearFlag();

    motor_init();
    usart1_init();

    s_cmd_len = 0U;
    s_cmd_overflow = 0U;
    s_active_id = 0U;
    s_last_done_id = 0U;

    while (1)
    {
        if ((s_active_id != 0U) && (motor_busy() == 0U))
        {
            uint32_t done_id;

            done_id = s_active_id;
            s_active_id = 0U;
            s_last_done_id = done_id;
            reply_done(done_id);
        }

        if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
        {
            ch = (uint8_t)USART_ReceiveData(USART1);
            handle_rx_byte(ch);
        }
    }
}

static void clock_init_168m(void)
{
    RCC_DeInit();

    RCC_HSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_HSIRDY) == RESET)
    {
    }

    FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN |
                 FLASH_ACR_LATENCY_5WS;

    RCC_PLLConfig(RCC_PLLSource_HSI, 16U, 336U, 2U, 7U);
    RCC_PLLCmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET)
    {
    }

    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    RCC_PCLK1Config(RCC_HCLK_Div4);
    RCC_PCLK2Config(RCC_HCLK_Div2);

    RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
    while (RCC_GetSYSCLKSource() != 0x08U)
    {
    }

    SystemCoreClockUpdate();
}

static void delay_ms(uint32_t ms)
{
    if (ms == 0U) return;

    SysTick->LOAD = (uint32_t)(SystemCoreClock / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms--)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }

    SysTick->CTRL = 0U;
}

static void led_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOF, &gpio);

    GPIO_ResetBits(GPIOF, GPIO_Pin_9);
}

static void led_toggle(void)
{
    if (GPIO_ReadOutputDataBit(GPIOF, GPIO_Pin_9))
    {
        GPIO_ResetBits(GPIOF, GPIO_Pin_9);
    }
    else
    {
        GPIO_SetBits(GPIOF, GPIO_Pin_9);
    }
}

static void usart1_init(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef uart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    gpio.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    USART_DeInit(USART1);
    uart.USART_BaudRate            = 115200U;
    uart.USART_WordLength          = USART_WordLength_8b;
    uart.USART_StopBits            = USART_StopBits_1;
    uart.USART_Parity              = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &uart);
    USART_Cmd(USART1, ENABLE);
}

static void uart_putc(char c)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)(uint8_t)c);
}

static void uart_puts(const char *s)
{
    while (*s != '\0')
    {
        uart_putc(*s);
        s++;
    }
}

static void uart_put_u32(uint32_t v)
{
    char     buf[12];
    uint32_t n;
    uint32_t i;

    n = 0U;
    if (v == 0U)
    {
        buf[n] = '0';
        n++;
    }
    else
    {
        while (v != 0U)
        {
            buf[n] = (char)('0' + (char)(v % 10U));
            n++;
            v /= 10U;
        }
    }

    i = n;
    while (i > 0U)
    {
        i--;
        uart_putc(buf[i]);
    }
}

static void reply_done(uint32_t id)
{
    uart_puts("DONE ");
    uart_put_u32(id);
    uart_putc('\n');
}

static int str_eq(const char *a, const char *b)
{
    while ((*a != '\0') && (*b != '\0'))
    {
        if (*a != *b)
        {
            return 0;
        }
        a++;
        b++;
    }
    if (*a == *b)
    {
        return 1;
    }
    return 0;
}

static int parse_u32_range(const char *s, uint32_t min_v, uint32_t max_v,
                           uint32_t *out)
{
    uint32_t v;
    uint32_t d;
    uint8_t  c;
    int      any;

    v = 0U;
    any = 0;
    while (*s != '\0')
    {
        c = (uint8_t)*s;
        if ((c < (uint8_t)'0') || (c > (uint8_t)'9'))
        {
            return 0;
        }
        d = (uint32_t)(c - (uint8_t)'0');
        if (v > ((max_v - d) / 10U))
        {
            return 0;
        }
        v = (v * 10U) + d;
        any = 1;
        s++;
    }

    if (!any)
    {
        return 0;
    }
    if ((v < min_v) || (v > max_v))
    {
        return 0;
    }

    *out = v;
    return 1;
}

static int parse_pulses(const char *s, int32_t *out)
{
    uint32_t mag;
    uint8_t  neg;
    const char *p;

    neg = 0U;
    p = s;
    if (*p == '-')
    {
        neg = 1U;
        p++;
    }
    else if (*p == '+')
    {
        p++;
    }

    if (!parse_u32_range(p, 1U, PULSES_MAX, &mag))
    {
        return 0;
    }

    if (neg != 0U)
    {
        *out = -(int32_t)mag;
    }
    else
    {
        *out = (int32_t)mag;
    }
    return 1;
}

static int split_tokens(char *line, char **tok, int max_tok)
{
    char *p;
    int   n;
    uint8_t c;

    p = line;
    n = 0;
    if (*p == '\0')
    {
        return 0;
    }

    while (*p != '\0')
    {
        c = (uint8_t)*p;
        if ((c < 0x21U) || (c > 0x7EU))
        {
            return 0;
        }
        if (n >= max_tok)
        {
            return 0;
        }
        tok[n] = p;
        n++;

        while ((*p != '\0') && (*p != ' '))
        {
            c = (uint8_t)*p;
            if ((c < 0x21U) || (c > 0x7EU))
            {
                return 0;
            }
            p++;
        }

        if (*p == ' ')
        {
            *p = '\0';
            p++;
            if (*p == '\0')
            {
                return 0;
            }
        }
    }
    return n;
}

static uint8_t is_busy(void)
{
    if (s_active_id != 0U)
    {
        return 1U;
    }
    if (motor_busy() != 0U)
    {
        return 1U;
    }
    return 0U;
}

static void handle_move(char **tok)
{
    uint32_t id;
    uint32_t pps;
    int32_t  pulses;
    int32_t  rc;

    if (!parse_u32_range(tok[1], 1U, ID_MAX, &id) ||
        !parse_pulses(tok[2], &pulses) ||
        !parse_u32_range(tok[3], PPS_MIN, PPS_MAX, &pps))
    {
        uart_puts("ERR\n");
        return;
    }

    if (is_busy() != 0U)
    {
        uart_puts("BUSY\n");
        return;
    }

    if ((s_last_done_id != 0U) && (id == s_last_done_id))
    {
        reply_done(id);
        return;
    }

    s_active_id = id;
    rc = motor_step_pulses(pulses, pps);
    if (rc == 0)
    {
        s_active_id = 0U;
        uart_puts("BUSY\n");
    }
}

static void process_line(void)
{
    char *tok[4];
    int   ntok;

    if (s_cmd_overflow != 0U)
    {
        uart_puts("ERR\n");
        return;
    }

    if ((s_cmd_len > 0U) && (s_cmd_buf[s_cmd_len - 1U] == '\r'))
    {
        s_cmd_len--;
    }
    s_cmd_buf[s_cmd_len] = '\0';

    ntok = split_tokens(s_cmd_buf, tok, 4);
    if (ntok <= 0)
    {
        uart_puts("ERR\n");
        return;
    }

    if ((ntok == 1) && str_eq(tok[0], "HELLO"))
    {
        if (is_busy() != 0U)
        {
            uart_puts("BUSY\n");
        }
        else
        {
            uart_puts("SV020 READY\n");
        }
    }
    else if ((ntok == 1) && str_eq(tok[0], "STOP"))
    {
        motor_stop();
        s_active_id = 0U;
        uart_puts("STOPPED\n");
    }
    else if ((ntok == 4) && str_eq(tok[0], "MOVE"))
    {
        handle_move(tok);
    }
    else
    {
        uart_puts("ERR\n");
    }
}

static void handle_rx_byte(uint8_t b)
{
    if (b == (uint8_t)'\n')
    {
        process_line();
        s_cmd_len = 0U;
        s_cmd_overflow = 0U;
        return;
    }

    if (s_cmd_overflow != 0U)
    {
        return;
    }

    if (s_cmd_len < (uint8_t)(CMD_BUF_SIZE - 1U))
    {
        s_cmd_buf[s_cmd_len] = (char)b;
        s_cmd_len++;
    }
    else
    {
        s_cmd_overflow = 1U;
    }
}

void TimingDelay_Decrement(void)
{
}
