#ifndef WIFI232_H
#define WIFI232_H

#include "gd32f10x.h"


void WIFI232_Hardware_Init(void);
int WS_OS_Task_WIFI(void * date);
void WIFI232_Send_Data(uint8_t *data,uint16_t size);
uint8_t Get_WIFI232_Ready_status(void);
uint8_t Enter_Command_Mode(void);

#endif
