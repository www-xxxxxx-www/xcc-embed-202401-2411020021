#ifndef DHT11_H
#define DHT11_H
#include "main.h"
typedef struct { uint32_t attempts, successes, failures; uint8_t raw[5]; uint8_t valid, status; } DHT11_State;
extern volatile DHT11_State dht11;
void DHT11_Init(void);
void DHT11_Task(void);
void DHT11_EdgeIRQ(void);
#endif
