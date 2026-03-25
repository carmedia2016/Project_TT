#include "RS485/rs485.h"
#include "UART/uart.h"
#include <string.h>
#include <stdbool.h>
#include "systick.h"
#include <stdarg.h>
#include <stdio.h>



// 初始化 RS485_0 - USART0 配置
void RS485_CH0_Pin_Init(void)
{
    //PA11-RS485_DE
    rcu_periph_clock_enable(RCU_GPIOA);
    
    UARTX_Pin_Init(&uartx_info[0]);

    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_11);
    gpio_bit_reset(GPIOA,GPIO_PIN_11);
}

// 初始化 RS485_1 - USART1 配置
void RS485_CH1_Pin_Init(void)
{
    
    // PD4-RS485_DE
    rcu_periph_clock_enable(RCU_GPIOD);
    
    UARTX_Pin_Init(&uartx_info[1]); 

    gpio_init(GPIOD, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_4);
    gpio_bit_reset(GPIOD,GPIO_PIN_4);
}

// 初始化 RS485_2 - USART2 配置
void RS485_CH2_Pin_Init(void)
{
    //PD10-RS485_DE
    rcu_periph_clock_enable(RCU_GPIOD);
    
    UARTX_Pin_Init(&uartx_info[2]);
    
    gpio_init(GPIOD, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_10);
    gpio_bit_reset(GPIOD,GPIO_PIN_10);
}


void RS485_CHX_Init(uint8_t chx,uint32_t baudval)
{
    switch(chx)
    {
        case 0:
            RS485_CH0_Pin_Init();
            UARTX_Init(USART0,baudval);
            UARTX_DMA0_Config(USART0);
            UARTX_NVIC_Config(USART0);
        break;
        
        case 1:
            RS485_CH1_Pin_Init();
            UARTX_Init(USART1,baudval);
            UARTX_DMA0_Config(USART1);
            UARTX_NVIC_Config(USART1);
        break;
        
        case 2:
            RS485_CH2_Pin_Init();
            UARTX_Init(USART2,baudval);
            UARTX_DMA0_Config(USART2);
            UARTX_NVIC_Config(USART2);
        break;
        
    }
}
