#ifndef GPIO_H
#define GPIO_H

#include "gd32f10x.h"


void LED_Init(void);
void LED_On(void);
void LED_Off(void);
int  WS_OS_Task_LED(void * date);
void DIDO_Init(void);
uint8_t Get_DI_States(uint8_t di_num);
void Set_DO_States(uint8_t do_num,uint8_t state);


#endif
