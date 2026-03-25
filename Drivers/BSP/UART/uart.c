#include "UART/uart.h"
#include <string.h>

#include "systick.h"
#include <stdarg.h>
#include <stdio.h>



uint8_t UART0_Tx_Buffer[UART0_TX_SIZE] = {0};
uint8_t UART0_Rx_Buffer[UART0_RX_SIZE] = {0};
uint8_t UART1_Tx_Buffer[UART1_TX_SIZE] = {0};
uint8_t UART1_Rx_Buffer[UART1_RX_SIZE] = {0};
uint8_t UART2_Tx_Buffer[UART2_TX_SIZE] = {0};
uint8_t UART2_Rx_Buffer[UART2_RX_SIZE] = {0};

uint8_t UART4_Rx_Buffer[UART4_RX_SIZE];

//UART0环形buff
RingBuff_t Uart0RingBuff;

uint16_t UART0_Rx_data_count = 0;
uint16_t UART1_Rx_data_count = 0;
uint16_t UART2_Rx_data_count = 0;
uint16_t UART4_Rx_data_count = 0;

bool uart0_dma_tx_completed = 1;
bool uart0_tx_completed = 1;

bool uart1_dma_tx_completed = 1;
bool uart1_tx_completed = 1;
bool uart2_dma_tx_completed = 1;
bool uart2_tx_completed = 1;

bool uart4_rx_completed = 0;

/* retarget the C library printf function to the USART */
int fputc(int ch, FILE *f)
{
    usart_data_transmit(USART2, (uint8_t)ch);
    while(RESET == usart_flag_get(USART2, USART_FLAG_TBE));
    return ch;
}

uart_config uartx_info[5] = 
{
    {RCU_USART0,RCU_GPIOA,RCU_GPIOA,GPIOA,GPIOA,GPIO_PIN_9,GPIO_PIN_10,0},                   // USART0 : PA9-TX， PA10-RX
    {RCU_USART1,RCU_GPIOD,RCU_GPIOD,GPIOD,GPIOD,GPIO_PIN_5,GPIO_PIN_6,GPIO_USART1_REMAP},       // USART1 : PD5-TX， PD6-RX
    {RCU_USART2,RCU_GPIOD,RCU_GPIOD,GPIOD,GPIOD,GPIO_PIN_8,GPIO_PIN_9,GPIO_USART2_FULL_REMAP},  // USART2 : PD8-TX， PD9-RX
    {RCU_UART3,RCU_GPIOC,RCU_GPIOC,GPIOC,GPIOC,GPIO_PIN_10,GPIO_PIN_11,0},                   // UART3  : PC10-TX, PC11-RX
    {RCU_UART4,RCU_GPIOC,RCU_GPIOD,GPIOC,GPIOD,GPIO_PIN_12,GPIO_PIN_2,0},                    // UART4 :  PC12-TX，PD2-RX
};

// 初始化 UART 配置
void UARTX_Pin_Init(uart_config *uart_info)
{
    // 启用的时钟
    rcu_periph_clock_enable(uart_info->tx_clk_port);
    rcu_periph_clock_enable(uart_info->rx_clk_port);
    rcu_periph_clock_enable(uart_info->uart_clk_port);
    rcu_periph_clock_enable(RCU_AF);

    gpio_init(uart_info->tx_port, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, uart_info->tx_pin);  // TX 引脚（推挽输出）
    gpio_init(uart_info->rx_port, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, uart_info->rx_pin);  // RX 引脚（浮空输入）
    
    if(uart_info->uart_remap != 0)
    {
        gpio_pin_remap_config(uart_info->uart_remap, ENABLE); //打开重映射
    }
}


// 初始化 UART 配置
void UARTX_Init(uint32_t usart_periph,uint32_t baudval)
{
    // 重置 USART 配置
    usart_deinit(usart_periph);

    // 设置 USART 波特率
    usart_baudrate_set(usart_periph, baudval);
    
    // 配置数据位，默认为 8 位数据
    usart_word_length_set(usart_periph, USART_WL_8BIT);

    // 配置停止位，1 位停止位
    usart_stop_bit_set(usart_periph, USART_STB_1BIT);

    // 配置无校验位
    usart_parity_config(usart_periph, USART_PM_NONE);

    // 禁用 RTS 和 CTS 流控制（硬件流控制）
    usart_hardware_flow_rts_config(usart_periph, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(usart_periph, USART_CTS_DISABLE);

    // 启用接收器和发送器
    usart_receive_config(usart_periph, USART_RECEIVE_ENABLE);
    usart_transmit_config(usart_periph, USART_TRANSMIT_ENABLE);

    // 启用 USART
    usart_enable(usart_periph);
}

// 配置 DMA 来支持 UART0 数据传输
void UARTX_DMA0_Config(uint32_t usart_periph) 
{
    dma_parameter_struct dma_init_struct;
    dma_channel_enum Rx_channelx,Tx_channelx;
    uint8_t nvic_irq;
    
    
    // 启用 DMA0 时钟
    rcu_periph_clock_enable(RCU_DMA0);

    dma_init_struct.periph_inc = DMA_PERIPH_INCREASE_DISABLE;      // 外设地址不递增
    dma_init_struct.memory_inc = DMA_MEMORY_INCREASE_ENABLE;      // 内存地址递增
    dma_init_struct.periph_width = DMA_PERIPHERAL_WIDTH_8BIT;      // 外设宽度 8 位
    dma_init_struct.memory_width = DMA_MEMORY_WIDTH_8BIT;          // 内存宽度 8 位
    dma_init_struct.direction = DMA_MEMORY_TO_PERIPHERAL;         // 数据方向从内存到外设
    dma_init_struct.priority = DMA_PRIORITY_HIGH;                  // 高优先级
    
    switch (usart_periph)
    {
        case USART0:
            
            RingBuff_Init(&Uart0RingBuff, UART0_Rx_Buffer, UART0_RX_SIZE);
        
            dma_deinit(DMA0, DMA_CH3);  // 重置 DMA 通道 3
            dma_init_struct.periph_addr = (uint32_t)&USART_DATA(USART0);
            dma_init_struct.memory_addr = (uint32_t)UART0_Tx_Buffer;
            dma_init_struct.number = UART0_TX_SIZE;                       // 发送数据大小
            dma_init(DMA0, DMA_CH3, &dma_init_struct);                    // 初始化USART0_TX-DMA0_CH3
            Tx_channelx = DMA_CH3;
        
            nvic_irq = DMA0_Channel3_IRQn;
        
            dma_deinit(DMA0, DMA_CH4);  // 重置 DMA 通道 4
            dma_init_struct.memory_addr = (uint32_t)UART0_Rx_Buffer;
            dma_init_struct.direction = DMA_PERIPHERAL_TO_MEMORY;         // 数据方向从外设到内存
            dma_init_struct.number = UART0_RX_MAX;                       // 接收数据大小
            dma_init(DMA0, DMA_CH4, &dma_init_struct);                     // 初始化 DMA 通道 4
            Rx_channelx = DMA_CH4;

        break;
        
        case USART1:
            dma_deinit(DMA0, DMA_CH6);  // 重置 DMA 通道 6
            dma_init_struct.periph_addr = (uint32_t)&USART_DATA(USART1);    // 设置外设地址为 USART0 数据寄存器
            dma_init_struct.memory_addr = (uint32_t)UART1_Tx_Buffer;
            dma_init_struct.number = UART1_TX_SIZE;                       // 发送数据大小
            dma_init(DMA0, DMA_CH6, &dma_init_struct);                    // 初始化USART0_TX-DMA0_CH3
            Tx_channelx = DMA_CH6;
        
            nvic_irq = DMA0_Channel6_IRQn;
        
            dma_deinit(DMA0, DMA_CH5);  // 重置 DMA 通道 5
            dma_init_struct.memory_addr = (uint32_t)UART1_Rx_Buffer;
            dma_init_struct.direction = DMA_PERIPHERAL_TO_MEMORY;         // 数据方向从外设到内存
            dma_init_struct.number = UART0_RX_MAX;                       // 接收数据大小
            dma_init(DMA0, DMA_CH5, &dma_init_struct);                     // 初始化 DMA 通道 4
            Rx_channelx = DMA_CH5;

        break;
        
        
        case USART2:
            dma_deinit(DMA0, DMA_CH1);  // 重置 DMA 通道 1
            dma_init_struct.periph_addr = (uint32_t)&USART_DATA(USART2);
            dma_init_struct.memory_addr = (uint32_t)UART2_Tx_Buffer;
            dma_init_struct.number = UART2_TX_SIZE;                       // 发送数据大小
            dma_init(DMA0, DMA_CH1, &dma_init_struct);                    // 初始化USART0_TX-DMA0_CH3
            Tx_channelx = DMA_CH1;
        
            nvic_irq = DMA0_Channel1_IRQn;
        
            dma_deinit(DMA0, DMA_CH2);  // 重置 DMA 通道 4
            dma_init_struct.memory_addr = (uint32_t)UART2_Rx_Buffer;
            dma_init_struct.direction = DMA_PERIPHERAL_TO_MEMORY;         // 数据方向从外设到内存
            dma_init_struct.number = UART2_RX_MAX;                       // 接收数据大小
            dma_init(DMA0, DMA_CH2, &dma_init_struct);                   // 初始化 DMA 通道 4
            Rx_channelx = DMA_CH2;

        break;
    }

    // 开启接收 DMA 通道的循环模式（即当缓冲区数据处理完后，自动重载接收缓冲区）
    dma_circulation_disable(DMA0, Rx_channelx); // 关闭 RX DMA 的循环模式
    dma_memory_to_memory_disable(DMA0, Rx_channelx);
    // 启用DMA 发送通道 （RX）
    dma_channel_enable(DMA0, Rx_channelx);  // 启动 RX DMA 通道
    
    usart_dma_receive_config(usart_periph, USART_RECEIVE_DMA_ENABLE);//使能 DMA接收 功能

    // 配置 DMA 中断
    nvic_irq_enable(nvic_irq, 3, 0);  // 配置 DMA0_CH3 中断
    dma_interrupt_enable(DMA0, Tx_channelx, DMA_INT_FTF);  // 启用传输完成中断
}


// 配置 NVIC 和 UART 中断
void UARTX_NVIC_Config(uint32_t usart_periph) 
{
    uint8_t nvic_irq;
    switch(usart_periph)
    {
        case USART0:
            nvic_irq = USART0_IRQn;
        break;
        
        case USART1:
            nvic_irq = USART1_IRQn;
        break;
        
        case USART2:
            nvic_irq = USART2_IRQn;
        break;
        
        case UART3:
            nvic_irq = UART3_IRQn;
        break;
        
        case UART4:
            nvic_irq = UART4_IRQn;
        break;
    }
    

    //清除IDLE空闲标志，防止上电即误触发空闲。
    usart_interrupt_flag_clear(usart_periph,USART_INT_FLAG_TC);
    // 检查空闲中断标志
    if (usart_interrupt_flag_get(usart_periph, USART_INT_FLAG_IDLE)) 
        usart_data_receive(usart_periph);                 /* 清除空闲中断标志,清除接收完成标志位 */
    
    // 启用 USART 中断
    nvic_irq_enable(nvic_irq, 2, 0);
    
    if(usart_periph == UART3 || usart_periph == UART4)
    {
        usart_interrupt_flag_clear(usart_periph,USART_INT_FLAG_RBNE);
        /* enable receive interrupt */
        usart_interrupt_enable(usart_periph, USART_INT_RBNE);
    }
    
    // 启用 USART 传输完成中断和空闲中断（用于检查接收完成）
    if(usart_periph == USART0 || usart_periph == USART1 || usart_periph == USART2)
        usart_interrupt_enable(usart_periph, USART_INT_TC);
    usart_interrupt_enable(usart_periph, USART_INT_IDLE);
}

void UART_Send(uint32_t usart_periph,uint8_t* data, uint16_t size) 
{
    for(uint16_t i = 0; i < size; i++)
    {
        usart_data_transmit(usart_periph, (uint8_t)data[i]);
        while(RESET == usart_flag_get(usart_periph, USART_FLAG_TBE));
    }
}

// 使用 DMA 发送数据
int8_t UARTX_DMA_Send(uint32_t usart_periph,uint8_t* data, uint16_t size) 
{
    uint32_t timeout = 0xFFFFFFFF;  // 设置一个超时阈值
    dma_channel_enum channelx;
    
    
    // 如果上次传输未完成，则等待
    if(usart_periph == USART0)
    {
        while (!(uart0_dma_tx_completed && uart0_tx_completed) && timeout > 0) {
            timeout--;
            delay_1us(1);
        }
    }
    else if(usart_periph == USART1)
    {
        while (!(uart1_dma_tx_completed && uart1_tx_completed)  && timeout > 0) {
            timeout--;
            delay_1us(1);
        }
    }
    else if(usart_periph == USART2)
    {
        while (!(uart2_dma_tx_completed && uart2_tx_completed)  && timeout > 0) {
            timeout--;
            delay_1us(1);
        }
    }
    
    if (timeout == 0) {
        // 如果超时，执行一些错误处理（例如重置 DMA 或返回错误）
        return -1;
    }
    switch(usart_periph)
    {
        case USART0:
            channelx = DMA_CH3;
            //设置发送使能引脚
            gpio_bit_set(GPIOA,GPIO_PIN_11);
            delay_1ms(1);
            uart0_dma_tx_completed = 0;
            uart0_tx_completed = 0;
            UART0_Rx_data_count = 0;
            memset(UART0_Tx_Buffer,0,UART0_TX_SIZE);
            // 设置 TX DMA 的内存地址和数据大小
            memcpy(UART0_Tx_Buffer,data,size);
        break;
        
        case USART1:
            channelx = DMA_CH6;
            //设置发送使能引脚
            gpio_bit_set(GPIOD,GPIO_PIN_4);
            delay_1ms(1);
            uart1_dma_tx_completed = 0;
            uart1_tx_completed = 0;
            UART1_Rx_data_count = 0;
            memset(UART1_Tx_Buffer,0,UART1_TX_SIZE);
            // 设置 TX DMA 的内存地址和数据大小
            memcpy(UART1_Tx_Buffer,data,size);
        break;
        
        case USART2:
            channelx = DMA_CH1;
            //设置发送使能引脚
            gpio_bit_set(GPIOD,GPIO_PIN_10);
            delay_1ms(1);
            uart2_dma_tx_completed = 0;
            uart2_tx_completed = 0;
            UART2_Rx_data_count = 0;
            memset(UART2_Tx_Buffer,0,UART2_TX_SIZE);
            // 设置 TX DMA 的内存地址和数据大小
            memcpy(UART2_Tx_Buffer,data,size);
        break;
    }

    // 禁用 TX DMA 通道，准备发送数据
    dma_channel_disable(DMA0, channelx);
    usart_dma_transmit_config(usart_periph, USART_TRANSMIT_DMA_DISABLE);

     // 更新 DMA 传输的字节数
    dma_transfer_number_config(DMA0, channelx, size);
    // 启用 TX DMA 通道，开始传输数据
    dma_channel_enable(DMA0, channelx);
    usart_dma_transmit_config(usart_periph, USART_TRANSMIT_DMA_ENABLE);


    timeout = 0xFFFFFFFF;
    if(usart_periph == USART0)
    {
        while (!(uart0_dma_tx_completed && uart0_tx_completed) && timeout > 0) {
            timeout--;
            delay_1us(1);
        }
    }
    else if(usart_periph == USART1)
    {
        while (!(uart1_dma_tx_completed && uart1_tx_completed)  && timeout > 0) {
            timeout--;
            delay_1us(1);
        }
    }
    else if(usart_periph == USART2)
    {
        while (!(uart2_dma_tx_completed && uart2_tx_completed)  && timeout > 0) {
            timeout--;
            delay_1us(1);
        }
    }
    return 0;
}


// USART0 中断处理函数
void USART0_IRQHandler(void)
{
    // 检查空闲中断标志USART_INT_FLAG_IDLE
    if (usart_interrupt_flag_get(USART0, USART_INT_FLAG_IDLE)) 
    {
        // 清除空闲中断标志
        UART0_Rx_data_count = UART0_RX_MAX - dma_transfer_number_get(DMA0,DMA_CH4);

        // 清除空闲中断标志
        usart_data_receive(USART0);                 /* 清除接收完成标志位 */
        
        //UARTX_DMA_Send(USART2,UART0_Rx_Buffer,UART0_Rx_data_count);
        
        if(UART0_Rx_data_count)
            RingBuff_WriteFrame(&Uart0RingBuff, UART0_Rx_Buffer, UART0_Rx_data_count);
        
        
        dma_channel_disable(DMA0, DMA_CH4);
        dma_transfer_number_config(DMA0, DMA_CH4, UART0_RX_MAX);
        dma_channel_enable(DMA0, DMA_CH4); 
        
    }
    else if (usart_interrupt_flag_get(USART0, USART_INT_FLAG_TC)) 
    {
        usart_interrupt_flag_clear(USART0,USART_INT_FLAG_TC);
         // 传输完成后，设置标志位
        uart0_tx_completed = 1;

        gpio_bit_reset(GPIOA,GPIO_PIN_11);
    }
}

// USART1 中断处理函数
void USART1_IRQHandler(void)
{
    // 检查空闲中断标志USART_INT_FLAG_IDLE
    if (usart_interrupt_flag_get(USART1, USART_INT_FLAG_IDLE)) 
    {
        UART1_Rx_data_count = UART1_RX_MAX - dma_transfer_number_get(DMA0,DMA_CH5);

        // 清除空闲中断标志
        usart_data_receive(USART1);                 /* 清除接收完成标志位 */

        dma_channel_disable(DMA0, DMA_CH5);
        dma_transfer_number_config(DMA0, DMA_CH5, UART1_RX_MAX);
        dma_channel_enable(DMA0, DMA_CH5); 
        
    }
    else if (usart_interrupt_flag_get(USART1, USART_INT_FLAG_TC)) 
    {
        usart_interrupt_flag_clear(USART1,USART_INT_FLAG_TC);
         // 传输完成后，设置标志位
        uart1_tx_completed = 1;

        gpio_bit_reset(GPIOD,GPIO_PIN_4);
    }
}

// USART2 中断处理函数
void USART2_IRQHandler(void)
{
    // 检查空闲中断标志USART_INT_FLAG_IDLE
    if (usart_interrupt_flag_get(USART2, USART_INT_FLAG_IDLE)) 
    {
        UART2_Rx_data_count = UART2_RX_MAX - dma_transfer_number_get(DMA0,DMA_CH2);

        // 清除空闲中断标志
        usart_data_receive(USART2);                 /* 清除接收完成标志位 */

        dma_channel_disable(DMA0, DMA_CH2);
        dma_transfer_number_config(DMA0, DMA_CH2, UART2_RX_MAX);
        dma_channel_enable(DMA0, DMA_CH2); 
        
    }
    else if (usart_interrupt_flag_get(USART2, USART_INT_FLAG_TC)) 
    {
        usart_interrupt_flag_clear(USART2,USART_INT_FLAG_TC);
         // 传输完成后，设置标志位
        uart2_tx_completed = 1;

        gpio_bit_reset(GPIOD,GPIO_PIN_10);
    }
}

//DMA传输完成中断
void DMA0_Channel3_IRQHandler(void)
{
    // 检查 DMA 传输完成标志（接收）
    if (dma_interrupt_flag_get(DMA0, DMA_CH3, DMA_INT_FLAG_FTF)) 
    {
        // 清除中断标志
        dma_interrupt_flag_clear(DMA0, DMA_CH3, DMA_INT_FLAG_FTF);
        // 传输完成后，设置标志位
        uart0_dma_tx_completed = 1;
    }
}

//DMA传输完成中断
void DMA0_Channel6_IRQHandler(void)
{
    // 检查 DMA 传输完成标志（接收）
    if (dma_interrupt_flag_get(DMA0, DMA_CH6, DMA_INT_FLAG_FTF)) 
    {
        // 清除中断标志
        dma_interrupt_flag_clear(DMA0, DMA_CH6, DMA_INT_FLAG_FTF);
        // 传输完成后，设置标志位
        uart1_dma_tx_completed = 1;
    }
}

//DMA传输完成中断
void DMA0_Channel1_IRQHandler(void)
{
    // 检查 DMA 传输完成标志（接收）
    if (dma_interrupt_flag_get(DMA0, DMA_CH1, DMA_INT_FLAG_FTF)) 
    {
        // 清除中断标志
        dma_interrupt_flag_clear(DMA0, DMA_CH1, DMA_INT_FLAG_FTF);
        // 传输完成后，设置标志位
        uart2_dma_tx_completed = 1;
    }
}

////DMA接收完成中断
//void DMA0_Channel4_IRQHandler(void)
//{
//    // 检查 DMA 传输完成标志（发送）
//    if (dma_interrupt_flag_get(DMA0, DMA_CH4, DMA_INT_FLAG_FTF)) 
//    {
//        // 清除中断标志
//        dma_interrupt_flag_clear(DMA0, DMA_CH4, DMA_INT_FLAG_FTF);
//        UART0_DMA_Send((uint8_t *)"get ok",strlen((char *)"get ok"));
//        UART0_Rx_data_count = UART0_RX_MAX - dma_transfer_number_get(DMA0, DMA_CH4);
//        memcpy(UART0_Rx_Buffer,UART0_Rx_Buffer,UART0_Rx_data_count);
//        
//        // 启用循环模式，以便自动接收新的数据
//        dma_circulation_enable(DMA0, DMA_CH4);
//    }
//}

void UART3_IRQHandler(void)
{

}

extern void WIFI232_Send_String(char *p,...);
void UART4_IRQHandler(void)
{
    // 检查空闲中断标志USART_INT_FLAG_IDLE
    if (usart_interrupt_flag_get(UART4, USART_INT_FLAG_IDLE)) 
    {
        // 清除空闲中断标志
        usart_data_receive(UART4);                 /* 清除接收完成标志位 */
        uart4_rx_completed = 1;
    }
    
    else if(usart_interrupt_flag_get(UART4, USART_INT_FLAG_RBNE))
    {
        /* read one byte from the receive data register */
        UART4_Rx_Buffer[UART4_Rx_data_count++] = (uint8_t)usart_data_receive(UART4);
        if(UART4_Rx_data_count >= UART4_RX_SIZE)
        {
            usart_data_receive(UART4);                 /* 清除接收完成标志位 */
            uart4_rx_completed = 1;
        }
        usart_interrupt_flag_clear(UART4, USART_INT_FLAG_RBNE);
    }
    else if (usart_interrupt_flag_get(UART4, USART_INT_FLAG_TC)) 
    {
        usart_interrupt_flag_clear(UART4,USART_INT_FLAG_TC);
    }
}

//   格式化可变变量字符串缓存
char  formatBuf[128];
// 格式化输出的调试函数
void UARTX_Debug(uint32_t usart_periph,char *p,...)
{
    /*  格式化数据  */
    va_list ap;
    va_start(ap,p);
    vsprintf(formatBuf,p,ap);
    va_end(ap);
    
    //  信息输出接口
    if((usart_periph == USART0) || (usart_periph == USART2) || (usart_periph == USART1))
        UARTX_DMA_Send(usart_periph,(uint8_t *)formatBuf,strlen(formatBuf));
    else if((usart_periph == UART3) || (usart_periph == UART4))
        UART_Send(usart_periph,(uint8_t *)formatBuf,strlen(formatBuf));
}



int WS_OS_Task_UART(void * date)
{

    if(UART0_Rx_data_count > 0)
    {
        UARTX_DMA_Send(USART0,UART0_Rx_Buffer,UART0_Rx_data_count);
        UART0_Rx_data_count = 0;
    }
    
    else if(UART1_Rx_data_count > 0)
    {
        UARTX_DMA_Send(USART1,UART1_Rx_Buffer,UART1_Rx_data_count);
        UART1_Rx_data_count = 0;
    }
    
    else if(UART2_Rx_data_count > 0)
    {
        UARTX_DMA_Send(USART2,UART2_Rx_Buffer,UART2_Rx_data_count);
        UART2_Rx_data_count = 0;
    }
    
    return 1000;
}
