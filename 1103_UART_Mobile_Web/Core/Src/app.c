/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app.c
  * @brief   Application layer for "USART Clock + DHT11 Monitor".
  *
  *          - USART1 7-byte clock packet: ring queue in ISR, packet assembly,
  *            range validation and 256-wrap ACK in main loop.
  *          - DHT11 on PC13 (adapted driver, asynchronous edge capture).
  *          - ILI9341 LCD layout: white top / blue bottom, partial refresh.
  *          - TIM6 software clock, TIM7 seven-segment scan, PE0/1/2 keys.
  *
  *          Board: 星火 STM32F407ZET6, ILI9341 320x208? (320x240), DHT11 PC13.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app.h"
#include "usart.h"
#include "lcd.h"
#include "dht11.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
#define Q_LEN 128u              /* ring queue: one empty slot reserved -> 127 max */

/* Private variables ---------------------------------------------------------*/
/* Clock state (volatile: modified in TIM6 ISR and packet apply) */
volatile uint8_t App_Year   = 26;   /* 00-99, maps to 2000-2099            */
volatile uint8_t App_Month  = 11;
volatile uint8_t App_Day    = 28;
volatile uint8_t App_Week   = 6;    /* 1=Monday ... 7=Sunday               */
volatile uint8_t App_Hour   = 9;
volatile uint8_t App_Minute = 41;
volatile uint8_t App_Second = 33;
volatile uint8_t App_DateFresh = 0;

/* Debug statistics (observe in debugger: uart_bytes/frames/errors/overflows) */
volatile uint32_t uart_bytes     = 0;
volatile uint32_t uart_frames   = 0;
volatile uint32_t uart_errors    = 0;
volatile uint32_t uart_overflows= 0;

/* RX byte handed to HAL_UART_Receive_IT */
uint8_t App_RxByte = 0;

/* Ring queue: head = write (ISR), tail = read (main loop) */
static uint8_t  q[Q_LEN];
static volatile uint16_t q_head = 0, q_tail = 0;

/* 7-byte packet buffer and ACK counter */
static uint8_t  packet[7];
static uint8_t  pos = 0;
static uint8_t  ack = 0;

/* 上报协议状态：采集序号、校时结果、上报节拍记录 */
static uint16_t sampleSeq  = 0;   /* ENV/ERR 采集次序，递增              */
static uint8_t  syncState  = 0;  /* 0=待校时 1=TIME,OK 2=TIME,ERR      */
static uint8_t  lastRepSec  = 255; /* 上一次上报对应的秒值               */

/* Seven-segment display */
uint16_t *SEG_ADDR = (uint16_t *)0x68000000UL;   /* FSMC NE3 */
static const uint8_t smgduan[10] = {0xc0,0xf9,0xa4,0xb0,0x99,0x92,0x82,0xf8,0x80,0x90};
static const uint8_t smgwei[6]    = {0xfe,0xfd,0xfb,0xf7,0xef,0xdf};
static uint8_t ShowBuff[6];

/* Keys: pending bit set in EXTI ISR, debounced in main loop */
static volatile uint8_t keyReq = 0;
static uint32_t keyTick = 0;

/* Weekday names, index = App_Week - 1 */
static const char *WeekName[7] = {
    "Monday", "Tuesday", "Wednesday", "Thursday",
    "Friday", "Saturday", "Sunday"
};

/* Private function prototypes -----------------------------------------------*/
static uint8_t  month_days(uint8_t y, uint8_t m);
static uint8_t  packet_valid(void);
static void     App_ProcessByte(uint8_t b);
static void     App_KeysScan(void);
static void     App_SegUpdate(void);
static uint16_t center_x(const uint8_t *s, uint8_t sizey);
static void     App_RefreshTime(void);
static void     App_RefreshDate(void);
static void     App_RefreshSensor(void);
static void     App_RefreshSync(void);
static void     App_ReportSample(void);

/* USER CODE BEGIN 0 */

/**
  * @brief  Days in month, leap year aware (year given as 00-99 -> 2000-2099).
  */
static uint8_t month_days(uint8_t y, uint8_t m)
{
    static const uint8_t dm[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (m < 1 || m > 12) return 0;
    uint8_t d = dm[m - 1];
    if (m == 2) {
        uint16_t yy = (uint16_t)2000u + y;
        if (((yy % 4 == 0) && (yy % 100 != 0)) || (yy % 400 == 0)) d = 29;
    }
    return d;
}

/**
  * @brief  Validate the completed 7-byte packet. Weekday range only, the
  *         base version does not check weekday against the real calendar date.
  */
static uint8_t packet_valid(void)
{
    uint8_t y  = packet[0];
    uint8_t m  = packet[1];
    uint8_t d  = packet[2];
    uint8_t w  = packet[3];
    uint8_t h  = packet[4];
    uint8_t mi = packet[5];
    uint8_t s  = packet[6];

    if (y > 99) return 0;
    if (m < 1 || m > 12) return 0;
    if (d < 1 || d > month_days(y, m)) return 0;
    if (w < 1 || w > 7) return 0;
    if (h > 23 || mi > 59 || s > 59) return 0;
    return 1;
}

/**
  * @brief  下行协议状态机。
  *         - 0xFF 为边界探测字节：复位组包位置并回 INVALID（对齐步骤，属正常）。
  *         - 其余字节按 7 字节日期包组装；收满后整体校验：
  *             合法 -> 原子应用日期，回 "ACK,<序号>\n" 与 "TIME,OK\n"；
  *             非法 -> 不改动当前时钟，回 "TIME,ERR\n"。
  *         日期包 7 字节顺序：[年-2000, 月, 日, 星期(1-7), 时, 分, 秒]。
  */
static void App_ProcessByte(uint8_t b)
{
    /* 边界探测：补齐/复位分组边界，应答 INVALID（探测结果与实际日期分开处理） */
    if (b == 0xFF) {
        pos = 0;
        {
            static const char probe[] = "INVALID\n";
            HAL_UART_Transmit(&huart1, (uint8_t *)probe, sizeof(probe) - 1, 100);
        }
        return;
    }

    packet[pos] = b;
    pos++;

    if (pos >= 7) {
        uart_frames++;
        if (packet_valid()) {
            /* 关短中断，保证 7 个字段不被 TIM6 秒中断拆开 */
            __disable_irq();
            App_Year   = packet[0];
            App_Month  = packet[1];
            App_Day    = packet[2];
            App_Week   = packet[3];
            App_Hour   = packet[4];
            App_Minute = packet[5];
            App_Second = packet[6];
            __enable_irq();
            App_DateFresh = 1;

            ack++;                              /* 文本 ACK 序号，uint8 回绕 */
            {
                char ackmsg[16];
                int n = snprintf(ackmsg, sizeof(ackmsg), "ACK,%u\n", (unsigned)ack);
                HAL_UART_Transmit(&huart1, (uint8_t *)ackmsg, (uint16_t)n, 100);
            }
            {
                static const char ok[] = "TIME,OK\n";
                HAL_UART_Transmit(&huart1, (uint8_t *)ok, sizeof(ok) - 1, 100);
            }
            syncState = 1;
        } else {
            /* 非法完整日期：拒绝更新，原时钟保持不变 */
            static const char err[] = "TIME,ERR\n";
            HAL_UART_Transmit(&huart1, (uint8_t *)err, sizeof(err) - 1, 100);
            syncState = 2;
        }
        pos = 0;
    }
}

/**
  * @brief  一次有效/失败采样按文本协议上报一条行消息（LF 结束）。
  *         有效：ENV,<序号>,<温度>,<湿度>,OK
  *         失败：ERR,DHT11,<序号>
  *         网络/电脑异常不影响本地采集与显示，此处仅负责发送。
  */
static void App_ReportSample(void)
{
    char msg[48];
    int  n;
    sampleSeq++;

    if (dht11.valid && dht11.status == 0) {
        uint8_t hInt = dht11.raw[0];
        uint8_t hDec = dht11.raw[1];
        uint8_t tInt = dht11.raw[2];
        uint8_t tDec = dht11.raw[3] & 0x7F;
        uint8_t neg  = dht11.raw[3] & 0x80;
        if (neg) {
            n = snprintf(msg, sizeof(msg), "ENV,%u,-%u.%u,%u.%u,OK\n",
                         (unsigned)sampleSeq, tInt, tDec, hInt, hDec);
        } else {
            n = snprintf(msg, sizeof(msg), "ENV,%u,%u.%u,%u.%u,OK\n",
                         (unsigned)sampleSeq, tInt, tDec, hInt, hDec);
        }
    } else {
        n = snprintf(msg, sizeof(msg), "ERR,DHT11,%u\n", (unsigned)sampleSeq);
    }
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)n, 100);
}

/* 校时状态行：y=176，蓝底白字，仅在状态变化时重画 */
static void App_RefreshSync(void)
{
    static uint8_t lastSync = 255;
    if (syncState == lastSync) return;
    lastSync = syncState;

    LCD_Fill(0, 176, lcddev.width, 196, BLUE);
    if (syncState == 1)
        LCD_ShowString(16, 178, (u8 *)"Sync: TIME OK", WHITE, BLUE, 16, 0);
    else if (syncState == 2)
        LCD_ShowString(16, 178, (u8 *)"Sync: REJECT", WHITE, BLUE, 16, 0);
    else
        LCD_ShowString(16, 178, (u8 *)"Sync: Wait...", WHITE, BLUE, 16, 0);
}

static void App_KeysScan(void)
{
    if (keyReq == 0) return;
    if (HAL_GetTick() - keyTick < 20) return;   /* main-loop debounce */
    keyTick = HAL_GetTick();

    if ((keyReq & 0x01) && HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET) {
        if (++App_Hour == 24) App_Hour = 0;
    }
    if ((keyReq & 0x02) && HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1) == GPIO_PIN_RESET) {
        if (++App_Minute == 60) App_Minute = 0;
    }
    if ((keyReq & 0x04) && HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2) == GPIO_PIN_RESET) {
        if (++App_Second == 60) App_Second = 0;
    }
    keyReq = 0;
}

static void App_SegUpdate(void)
{
    ShowBuff[0] = App_Hour / 10;   ShowBuff[1] = App_Hour % 10;
    ShowBuff[2] = App_Minute / 10; ShowBuff[3] = App_Minute % 10;
    ShowBuff[4] = App_Second / 10; ShowBuff[5] = App_Second % 10;
}

static uint16_t center_x(const uint8_t *s, uint8_t sizey)
{
    uint16_t len = 0;
    const uint8_t *p = s;
    while (*p++) len++;
    uint16_t w = len * (sizey / 2);
    return (lcddev.width > w) ? (uint16_t)((lcddev.width - w) / 2) : 0;
}

static void App_RefreshTime(void)
{
    char buf[16];
    sprintf(buf, "%02d:%02d:%02d", App_Hour, App_Minute, App_Second);
    LCD_ShowString(80, 64, (u8 *)buf, RED, GREEN, 32, 0);
}

static void App_RefreshDate(void)
{
    char buf[32];
    /* Clear the whole date line first: short weekday must not leave old glyphs. */
    LCD_Fill(0, 100, lcddev.width, 116, WHITE);
    sprintf(buf, "20%02d-%02d-%02d %s",
            App_Year, App_Month, App_Day, WeekName[App_Week - 1]);
    LCD_ShowString(center_x((u8 *)buf, 16), 100, (u8 *)buf, BLUE, WHITE, 16, 0);
}

static void App_RefreshSensor(void)
{
    static uint8_t lastOk = 0;

    if (dht11.valid) {
        uint8_t hInt = dht11.raw[0];
        uint8_t hDec = dht11.raw[1];
        uint8_t tInt = dht11.raw[2];
        uint8_t tDec = dht11.raw[3] & 0x7F;
        uint8_t neg  = dht11.raw[3] & 0x80;
        char buf[24];

        sprintf(buf, "Temp: %s%d.%d C", neg ? "-" : "", tInt, tDec);
        LCD_ShowString(16, 120, (u8 *)buf, WHITE, BLUE, 24, 0);
        sprintf(buf, "Humi: %d.%d %%RH", hInt, hDec);
        LCD_ShowString(16, 144, (u8 *)buf, WHITE, BLUE, 24, 0);

        /* 只在读取成功后显示一次 OK；失败时保留上次的 OK，不显示 Error */
        if (dht11.status == 0 && !lastOk) {
            lastOk = 1;
            LCD_ShowString(16, 208, (u8 *)"DHT11: OK", WHITE, BLUE, 16, 0);
        }
    }
}

/* USER CODE END 0 */

/* ------------------------- Public application API ------------------------- */

void App_Init(void)
{
    char buf[24];

    LCD_Init();
    LCD_Clear(WHITE);
    LCD_Fill(0, 120, lcddev.width, lcddev.height, BLUE);

    /* Title: centered, y=24, 16 px, blue on white */
    LCD_ShowString(center_x((u8 *)"USART Clock + DHT11 Monitor", 16), 24,
                   (u8 *)"USART Clock + DHT11 Monitor", BLUE, WHITE, 16, 0);

    /* Placeholder sensor rows before the first valid acquisition */
    sprintf(buf, "Temp: --.- C");
    LCD_ShowString(16, 120, (u8 *)buf, WHITE, BLUE, 24, 0);
    sprintf(buf, "Humi: --.- %%RH");
    LCD_ShowString(16, 144, (u8 *)buf, WHITE, BLUE, 24, 0);

    DHT11_Init();

    App_SegUpdate();
    App_RefreshDate();
    App_RefreshTime();
    App_RefreshSync();
}

void App_Task(void)
{
    /* Dequeue at most one byte per loop iteration */
    if (q_head != q_tail) {
        uint8_t b = q[q_tail];
        q_tail = (uint16_t)((q_tail + 1) % Q_LEN);
        App_ProcessByte(b);
    }

    App_KeysScan();

    DHT11_Task();
    App_RefreshSensor();

    /* 秒节拍：每到新的一秒上报一条 ENV/ERR 文本消息（失败不停本地功能） */
    if (App_Second != lastRepSec) {
        lastRepSec = App_Second;
        App_ReportSample();
    }
    App_RefreshSync();

    App_SegUpdate();

    /* Time row redrawn only when h/m/s change */
    static uint8_t ls = 255, lm = 255, lh = 255;
    if (App_Second != ls || App_Minute != lm || App_Hour != lh) {
        ls = App_Second; lm = App_Minute; lh = App_Hour;
        App_RefreshTime();
    }

    if (App_DateFresh) {
        App_DateFresh = 0;
        App_RefreshDate();
    }
}

void App_RxIRQ(uint8_t b)
{
    uint16_t next = (uint16_t)((q_head + 1) % Q_LEN);
    if (next == q_tail) { uart_overflows++; return; }
    q[q_head] = b;
    q_head = next;
    uart_bytes++;
}

void App_OnSecond(void)
{
    if (++App_Second == 60) {
        App_Second = 0;
        if (++App_Minute == 60) {
            App_Minute = 0;
            if (++App_Hour == 24) App_Hour = 0;
        }
    }
}

void App_SegScan(uint8_t idx)
{
    if (idx > 5) return;
    uint8_t code = smgduan[ShowBuff[idx]];
    if (idx == 1 || idx == 3 || idx == 5) code &= 0x7F;   /* decimal point */
    *SEG_ADDR = ((uint16_t)smgwei[idx] << 8) | code;
}

void App_KeyISR(uint16_t pin)
{
    if (pin == GPIO_PIN_0)       keyReq |= 0x01;
    else if (pin == GPIO_PIN_1) keyReq |= 0x02;
    else if (pin == GPIO_PIN_2) keyReq |= 0x04;
}
