#include "WIFI232/wifi232.h"
#include "UART/uart.h"
#include <string.h>
#include <stdbool.h>
#include "systick.h"
#include <stdarg.h>
#include <stdio.h>



uint8_t wifi232_cmd_mode = 0;

/* 
 SSID USR-WIFI232-B2_196C
 加密方式 : OPEN，NONE
 串口参数 : 57600,8,1,None,NFC
 网络参数 : TCP,Server,8899,10.10.100.254
 模块IP:10.10.100.254
 Pin3 : UART_TXD--UART4_RX
 Pin4 : UART_RXD--UART4_TX
 Pin7 : RESET--PB15 模组复位,低电平复位，复位时间 >300ms
 Pin8 : nLink--PD14 WIFI状态指示,WIFI 有连接时，输出“0”，否则输 出“1”
 Pin9 : nReady--PD13 模块起动状态指示,模块起动完毕后，输出“0”(或心 跳信号)，否则输出“1”
 Pin10: nReload--PD12 恢复出厂设置,输入低电平“0”大于 3 秒后拉高， 模块恢复出厂设置后重起
 */

void Set_WIFI232_Reset(void);
void Set_WIFI232_Reload(void);
void WIFI232_Send_String(char *p,...);

/* WIFI232 硬件初始化 */
void WIFI232_Hardware_Init(void)
{
    UARTX_Pin_Init(&uartx_info[4]);
    UARTX_Init(UART4,115200);
    UARTX_NVIC_Config(UART4);
    
//    rcu_periph_clock_enable(RCU_GPIOB);
//    rcu_periph_clock_enable(RCU_GPIOD);
//    gpio_init(GPIOB, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_15);     //RESET PB15
//    gpio_init(GPIOD, GPIO_MODE_IPD, GPIO_OSPEED_50MHZ, GPIO_PIN_14);        //nLink PD14
//    gpio_init(GPIOD, GPIO_MODE_IPD, GPIO_OSPEED_50MHZ, GPIO_PIN_13);        //nReady PD13
//    gpio_init(GPIOD, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12);     //nReload PD12
//    
////    Set_WIFI232_Reload();
//    delay_1ms(5000);
////    
////    uint32_t timout = 0xFFFF;
////    while(Get_WIFI232_Ready_status() && timout > 0)
////    {
////        timout--;
////        delay_1us(1);
////    }
////    if(timout <= 0)
////        UARTX_Debug(UART4,"timout = %#X,Get_WIFI232_Ready_status Err\n",timout);
//    Enter_Command_Mode();
}

/* WIFI232-B2 模块复位*/
void Set_WIFI232_Reset(void)
{
    gpio_bit_reset(GPIOB,GPIO_PIN_15);
    delay_1ms(500);
    gpio_bit_set(GPIOB,GPIO_PIN_15);
}

/* WIFI232-B2 连接状态 */
uint8_t Get_WIFI232_Link_status(void)
{
    return gpio_input_bit_get(GPIOD,GPIO_PIN_14);
}

/* WIFI232-B2 启动状态 */
uint8_t Get_WIFI232_Ready_status(void)
{
    return gpio_input_bit_get(GPIOD,GPIO_PIN_13);
}

/* WIFI232-B2 模块恢复出厂设置 */
void Set_WIFI232_Reload(void)
{
    gpio_bit_reset(GPIOB,GPIO_PIN_12);
    delay_1ms(5000);
    gpio_bit_set(GPIOB,GPIO_PIN_12);
}

void WIFI232_Send_Data(uint8_t *data,uint16_t size)
{
    UART_Send(UART4,data,size);
}



//   格式化可变变量字符串缓存
char  formatbuf[128];
// 格式化输出的调试函数
void WIFI232_Send_String(char *p,...)
{
    /*  格式化数据  */
    va_list ap;
    va_start(ap,p);
    vsprintf(formatbuf,p,ap);
    va_end(ap);	
    
    //  信息输出接口
    //memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART_Send(UART4,(uint8_t *)formatbuf,strlen(formatbuf));
}

uint8_t cnt = 0;
uint8_t num = 0;

int WS_OS_Task_WIFI(void * date)
{
    if((wifi232_cmd_mode == 0) && (uart4_rx_completed == 1))
    {
        UARTX_Debug(UART4,"uart4 : %s \n",UART4_Rx_Buffer);
        UART4_Rx_data_count = 0;
        uart4_rx_completed = 0;
    }
    
    cnt++;
    if(cnt >= 20)
    {
        //WIFI232_Send_String("uart4 send %d \n",num++);
        cnt = 0;
    }
    
    return 10;
}

//进入AT命令模式
uint8_t Enter_Command_Mode(void)
{
    uint32_t timout = 0x1FFFFF;

    uint8_t AT_Cmd = 'a';
    uint8_t AT_Resp1 = 'a';
    uint8_t AT_Resp2[] = {"+ok"};
    
    wifi232_cmd_mode = 1;
    

    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    
    
    WIFI232_Send_String("AT+ENTM=1\r\n");
    while((!uart4_rx_completed) && (timout > 0))
    {
        timout--;
        delay_1us(1);
    }
    
    UARTX_Debug(UART4,"timout = %#X,UART4 data: %s\n",timout,UART4_Rx_Buffer);
    
    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    WIFI232_Send_String("+++\r\n");
    timout = 0x1FFFFF;
    while((!uart4_rx_completed) && (timout > 0))
    {
        timout--;
        delay_1us(1);
    }
    
    UARTX_Debug(UART4,"timout = %#X,UART4 data: %s\n",timout,UART4_Rx_Buffer);
    
    if((timout == 0) || (memcmp(UART4_Rx_Buffer,(const char *)&AT_Resp1,1) != 0))
    {
        goto ERR;
    }
    
    UARTX_Debug(UART4,"Enter_Command_Mode1 ok\n");
    
    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    WIFI232_Send_String((char *)&AT_Cmd);
    
    timout = 0x1FFFFF;
    while((!uart4_rx_completed) && (timout > 0))
    {
        timout--;
        delay_1us(1);
    }
    UARTX_Debug(UART4,"timout = %#X,UART4 data: %s\n",timout,UART4_Rx_Buffer);
    if((timout == 0) || memcmp(UART4_Rx_Buffer,(const char *)&AT_Resp2,3) != 0)
        goto ERR;
    
    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    wifi232_cmd_mode = 0;
    UARTX_Debug(UART4,"Enter_Command_Mode ok\n");
    return 0;
    
ERR:
    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    wifi232_cmd_mode = 0;
    UARTX_Debug(UART4,"Enter_Command_Mode Err\n");
    return 1;
}

//返回之前模式
uint8_t Return_Previous_Mode(void)
{
    uint8_t AT_Cmd[] = {"AT+ENTM\r\n"};
    uint8_t AT_Resp1[] = "+ok";
    
    wifi232_cmd_mode = 1;
    
    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    WIFI232_Send_String("%s\r\n",AT_Cmd);
    while(!uart4_rx_completed);
    if(memcmp(UART4_Rx_Buffer,(const void *)&AT_Resp1,1) != 0)
        goto ERR;
    
    wifi232_cmd_mode = 0;
    return 0; 
    
ERR:
    memset(UART4_Rx_Buffer,0,UART4_RX_SIZE);
    UART4_Rx_data_count = 0;
    uart4_rx_completed = 0;
    
    wifi232_cmd_mode = 0;
    UARTX_Debug(UART4,"Return_Previous_Mode Err\n");
    return 1;
}


