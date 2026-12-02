/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app.h
  * @brief   Application layer: 7-byte UART clock packet, DHT11 monitor,
  *          LCD layout, seven-segment scan and keys.
  *          STM32F407ZET6 / USART Clock + DHT11 Monitor
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ---------------- Clock state (shared with TIM6 ISR) ---------------- */
extern volatile uint8_t App_Year;    /* year last two digits, 00-99 -> 2000-2099 */
extern volatile uint8_t App_Month;
extern volatile uint8_t App_Day;
extern volatile uint8_t App_Week;    /* 1-7, Monday-Sunday */
extern volatile uint8_t App_Hour;
extern volatile uint8_t App_Minute;
extern volatile uint8_t App_Second;
extern volatile uint8_t App_DateFresh; /* set when a valid whole packet is applied */

/* ---------------- Debug statistics (read in debugger) --------------- */
extern volatile uint32_t uart_bytes;      /* bytes handed to the queue */
extern volatile uint32_t uart_frames;     /* complete 7-byte packets seen */
extern volatile uint32_t uart_errors;     /* UART hardware errors */
extern volatile uint32_t uart_overflows;  /* queue overflow drops */

/* RX byte owned by application, handed to HAL_UART_Receive_IT */
extern uint8_t App_RxByte;

/* ---------------- Public application interface ---------------------- */
void App_Init(void);              /* LCD layout, DHT11 init, first paint    */
void App_Task(void);              /* main loop: queue / packet / keys / DHT / LCD */
void App_RxIRQ(uint8_t b);        /* called inside USART1 RX ISR: enqueue only */
void App_OnSecond(void);          /* called inside TIM6 ISR: clock increment  */
void App_SegScan(uint8_t idx);    /* called inside TIM7 ISR: one digit refresh */
void App_KeyISR(uint16_t pin);    /* called inside GPIO EXTI callback        */

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
