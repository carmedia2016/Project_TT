#ifndef UART_H
#define UART_H

#include "gd32f10x.h"
#include <stdbool.h>

#include "RingBuff/ringbuff.h"

#define UART0_TX_SIZE    64
#define UART0_RX_SIZE    128
#define UART0_RX_MAX     128

#define UART1_TX_SIZE    64
#define UART1_RX_SIZE    128
#define UART1_RX_MAX     128

#define UART2_TX_SIZE    64
#define UART2_RX_SIZE    256
#define UART2_RX_MAX     256

#define UART4_TX_SIZE    64
#define UART4_RX_SIZE    128



extern uint8_t UART0_Tx_Buffer[UART0_TX_SIZE];
extern uint8_t UART0_Rx_Buffer[UART0_RX_SIZE];
extern uint8_t UART1_Tx_Buffer[UART1_TX_SIZE];
extern uint8_t UART1_Rx_Buffer[UART1_RX_SIZE];
extern uint8_t UART2_Tx_Buffer[UART2_TX_SIZE];
extern uint8_t UART2_Rx_Buffer[UART2_RX_SIZE];
extern uint8_t UART4_Tx_Buffer[UART4_TX_SIZE];
extern uint8_t UART4_Rx_Buffer[UART4_RX_SIZE];

//UART0环形buff
extern RingBuff_t Uart0RingBuff;

extern uint16_t UART0_Rx_data_count;
extern uint16_t UART1_Rx_data_count;
extern uint16_t UART2_Rx_data_count;
extern uint16_t UART4_Rx_data_count;

extern bool uart4_rx_completed;


typedef struct {
    rcu_periph_enum    uart_clk_port;   //串口号 
    rcu_periph_enum    tx_clk_port;     //发送引脚组
    rcu_periph_enum    rx_clk_port;     //接收引脚组
    uint32_t           tx_port;         //发送引脚组号
    uint32_t           rx_port;         //接收引脚组号
    uint32_t           tx_pin;         //发送引脚号
    uint32_t           rx_pin;         //接收引脚号
    uint32_t           uart_remap;     //串口映射
}uart_config;

extern uart_config uartx_info[5];

//void UART0_Pin_Init(void);
//void UART1_Pin_Init(void);
//void UART2_Pin_Init(void);
//void UART4_Pin_Init(void);
void UARTX_Pin_Init(uart_config* uart_info);
void UARTX_Init(uint32_t usart_periph,uint32_t baudval);
void UARTX_DMA0_Config(uint32_t usart_periph);
void UARTX_NVIC_Config(uint32_t usart_periph) ;
int WS_OS_Task_UART(void * date);
int8_t UARTX_DMA_Send(uint32_t usart_periph,uint8_t* data, uint16_t size);
void UART_Send(uint32_t usart_periph,uint8_t* data, uint16_t size) ;
void UARTX_Debug(uint32_t usart_periph,char *p,...);

#endif
