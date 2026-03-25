#ifndef CAN_H
#define CAN_H

#include "gd32f10x.h"





extern FlagStatus CAN1_receive_flag;
extern can_receive_message_struct g_can0_recv_mess;
extern can_receive_message_struct g_can1_recv_mess;

void CAN_CHX_Init(uint8_t chx);
uint8_t CANExt_Send_Data(uint32_t can_periph,uint32_t tx_efid, uint8_t *data,uint8_t tx_dlen);
uint8_t CANStd_Send_Data(uint32_t can_periph,uint32_t tx_sfid, uint8_t *data,uint8_t tx_dlen);

#endif
