#include "CAN/can.h"
#include <string.h>
#include <stdbool.h>
#include "systick.h"
#include <stdarg.h>
#include <stdio.h>
#include "UART/uart.h"
#include <stdio.h>


FlagStatus CAN0_receive_flag,CAN1_receive_flag;
can_trasnmit_message_struct g_transmit_message;
can_receive_message_struct g_can0_recv_mess,g_can1_recv_mess;
/* 
 * pre = CAN_CLOCK/((1+SJW+BS1+BS2)*Baud)
*/
void CAN_networking_init(uint32_t can_periph)
{
    can_parameter_struct can_parameter;
    can_filter_parameter_struct can_filter;
    /* initialize CAN register */
    can_deinit(can_periph);
    
    /* initialize CAN */
    can_parameter.time_triggered = DISABLE;
    can_parameter.auto_bus_off_recovery = DISABLE;
    can_parameter.auto_wake_up = DISABLE;
    can_parameter.auto_retrans = DISABLE;
    can_parameter.rec_fifo_overwrite = DISABLE;
    can_parameter.trans_fifo_order = DISABLE;
    can_parameter.working_mode = CAN_NORMAL_MODE;
    can_parameter.resync_jump_width = CAN_BT_SJW_1TQ;
    can_parameter.time_segment_1 = CAN_BT_BS1_5TQ;
    can_parameter.time_segment_2 = CAN_BT_BS2_3TQ;
    /* baudrate 250Kbps  */
    can_parameter.prescaler = 24;
    can_init(can_periph, &can_parameter);
    
    /* initialize filter */
    /* CAN0 filter number */
    if(can_periph == CAN0)
    {
        can_filter.filter_number = 0;
        can_filter.filter_mode = CAN_FILTERMODE_MASK;
        can_filter.filter_bits = CAN_FILTERBITS_32BIT;
        can_filter.filter_list_high = 0x0000;
        can_filter.filter_list_low = 0x0000;   //扩展帧
        can_filter.filter_mask_high = 0x0000;
        can_filter.filter_mask_low = 0x0000;  
        can_filter.filter_fifo_number = CAN_FIFO0;
        can_filter.filter_enable = ENABLE;
        can_filter_init(&can_filter);
    }
    else if(can_periph == CAN1)
    {
        can_filter.filter_number = 14;
        can_filter.filter_mode = CAN_FILTERMODE_MASK;   //ID掩码模式
        can_filter.filter_bits = CAN_FILTERBITS_32BIT;
        can_filter.filter_list_high = (((uint32_t)0x1800F601<< 3) >> 16) & 0xFFFF;
        can_filter.filter_list_low = ((uint32_t)0x1800F601 << 3 | CAN_FT_DATA | CAN_FF_EXTENDED) & 0xFFFF;   //扩展帧
        can_filter.filter_mask_high = (((uint32_t)0x1F00FFFF << 3) >> 16) & 0xFFFF;
        can_filter.filter_mask_low = ((uint32_t)0x1F00FFFF << 3 | CAN_FT_DATA | CAN_FF_EXTENDED) & 0xFFFF;  
        can_filter.filter_fifo_number = CAN_FIFO0;
        can_filter.filter_enable = ENABLE;
        can_filter_init(&can_filter);
    }
}

void CAN_Pin_config(uint32_t can_periph)
{
    switch(can_periph)
    {
        case CAN0:
            /* enable can clock */
            rcu_periph_clock_enable(RCU_CAN0);
            rcu_periph_clock_enable(RCU_GPIOD);

            /* configure CAN0 GPIO, CAN0_TX(PD1) and CAN0_RX(PD0) */
            gpio_init(GPIOD, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_1);
            
            gpio_init(GPIOD, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_0);

            gpio_pin_remap_config(GPIO_CAN0_FULL_REMAP, ENABLE);
        break;
        
        case CAN1:
            /* enable can clock */
            rcu_periph_clock_enable(RCU_CAN0);
            rcu_periph_clock_enable(RCU_CAN1);
            rcu_periph_clock_enable(RCU_GPIOB);

            /* configure CAN1 GPIO, CAN1_TX(PB6) and CAN1_RX(PB5) */
            gpio_init(GPIOB, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_6);
            
            gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_5);

            gpio_pin_remap_config(GPIO_CAN1_REMAP, ENABLE);
        break;
    }
}

void CAN_nvic_config(uint32_t can_periph)
{
    if(can_periph == CAN0)
    {
        nvic_irq_enable(CAN0_RX0_IRQn,2,0);
        can_interrupt_enable(CAN0, CAN_INT_RFNE0);  //CAN0 : CAN_FIFO0
    }
    else if(can_periph == CAN1)
    {
        nvic_irq_enable(CAN1_RX0_IRQn,2,0);
        can_interrupt_enable(CAN1, CAN_INT_RFNE0);//CAN1 : CAN_FIFO0
    }
}

void CAN_CHX_Init(uint8_t chx)
{
    switch(chx)
    {
        case 0:
            CAN_Pin_config(CAN0);
            CAN_networking_init(CAN0);
            CAN_nvic_config(CAN0);
        break;
        
        case 1:
            CAN_Pin_config(CAN1);
            CAN_networking_init(CAN1);
            CAN_nvic_config(CAN1);
        break;
    }
}

/* 标准帧 */
uint8_t CANStd_Send_Data(uint32_t can_periph,uint32_t tx_sfid, uint8_t *data,uint8_t tx_dlen)
{
    g_transmit_message.tx_sfid = tx_sfid;
    g_transmit_message.tx_efid = 0;
    g_transmit_message.tx_ft = CAN_FT_DATA;
    g_transmit_message.tx_ff = CAN_FF_STANDARD;
    g_transmit_message.tx_dlen = tx_dlen;
    
    memset(g_transmit_message.tx_data,0,sizeof(g_transmit_message.tx_data));
    memcpy(g_transmit_message.tx_data,data,tx_dlen);
    
    UARTX_Debug(UART4,"CAN sfid = %#X ,Send Data:",g_transmit_message.tx_sfid);
    for(uint8_t i = 0;i < tx_dlen;i++)
        UARTX_Debug(UART4,"%#X ",g_transmit_message.tx_data[i]);
    UARTX_Debug(UART4,"\r\n");
    
    uint8_t mbox = can_message_transmit(can_periph, &g_transmit_message);
    while(can_transmit_states(CAN0,mbox) == CAN_TRANSMIT_PENDING);	//等待发送完成
    if(can_transmit_states(CAN0,mbox) == CAN_TRANSMIT_OK)
    {
        return 0;
    }
    return 1;
}

/* 扩展帧 */
uint8_t CANExt_Send_Data(uint32_t can_periph,uint32_t tx_efid, uint8_t *data,uint8_t tx_dlen)
{
    g_transmit_message.tx_sfid = 0;
    g_transmit_message.tx_efid = tx_efid;
    g_transmit_message.tx_ft = CAN_FT_DATA;
    g_transmit_message.tx_ff = CAN_FF_EXTENDED;
    g_transmit_message.tx_dlen = tx_dlen;
    
    memset(g_transmit_message.tx_data,0,sizeof(g_transmit_message.tx_data));
    memcpy(g_transmit_message.tx_data,data,tx_dlen);
    
    UARTX_Debug(UART4,"CAN efid = %#X ,Send Data:",g_transmit_message.tx_efid);
    for(uint8_t i = 0;i < tx_dlen;i++)
        UARTX_Debug(UART4,"%#X ",g_transmit_message.tx_data[i]);
    UARTX_Debug(UART4,"\r\n");
    
    uint8_t mbox = can_message_transmit(can_periph, &g_transmit_message);
    while(can_transmit_states(can_periph,mbox) == CAN_TRANSMIT_PENDING);//等待发送完成
    if(can_transmit_states(can_periph,mbox) == CAN_TRANSMIT_OK)
    {
        return 0;
    }
    return 1;
}

uint8_t buff[20];

void CAN0_RX0_IRQHandler(void)
{
    /* check the receive message */
    can_message_receive(CAN0, CAN_FIFO0, &g_can0_recv_mess);
    CAN0_receive_flag = SET;
}

void CAN1_RX0_IRQHandler(void)
{
    /* check the receive message */
    can_message_receive(CAN1, CAN_FIFO0, &g_can1_recv_mess);
    CAN1_receive_flag = SET;
}


