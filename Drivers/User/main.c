#include "gd32f10x.h"
#include "systick.h"
#include "GPIO/gpio.h"
#include "TASK/task.h"
#include "DWT/dwt.h"
#include "UART/uart.h"
#include "RS485/rs485.h"
#include <string.h>
#include "CAN/can.h"
#include "I2C/i2c.h"
#include "PCF8563/pcf8563.h"
#include "EEPROM/eeprom.h"
#include "Modbus_RTU/Modbus_RTU.h"
#include "WIFI232/wifi232.h"
#include "BMS_Protocol/BMS_Protocol_RS485.h"
#include "Tactics/tactics.h"
#include "PCSInfo/pcsInfo.h"
#include "ShangWeiJi/shangweiji.h"
#include "IWDG/iwdg.h"
#include "TIMER/timer.h"



void get_sys_freq(void)
{
    /* get the CK_SYS source */
    uint32_t cksys_status = rcu_system_clock_source_get();
    uint32_t sys_freq = rcu_clock_freq_get(CK_SYS);
    uint32_t ahb_freq = rcu_clock_freq_get(CK_AHB);
    uint32_t apb1_freq = rcu_clock_freq_get(CK_APB1);
    uint32_t apb2_freq = rcu_clock_freq_get(CK_APB2);
}

int main(void)
{
    systick_config();

    LED_Init();
    
    BmsProtocolInit();          //bms - usart2
    CAN_CHX_Init(1);            //pcs - can1
    WIFI232_Hardware_Init();    //debug/wifi - uart4

    PCF8563_Init();
    EEPROM_Init();
    //writeTactics();
    readTacticsInfo();
    ACR10Init();  //arc10 - usart1
    ShangWeiJi_Init();  //swj - usart0
    TIMER0_UP_Init();
    iwdg_init(FWDGT_PSC_DIV64, 625); 
    delay_1ms(2000);
    
    
    WS_OS_Init_Task();
    
    WS_OS_Create_Task(1,WS_OS_Task_LED,100);
    WS_OS_Create_Task(2,WS_OS_Task_PCS,50);
    WS_OS_Create_Task(3,WS_OS_Task_ACR10,100); 
    WS_OS_Create_Task(4,WS_OS_Task_BMS,10);
    WS_OS_Create_Task(5,WS_OS_Task_RTC,10);
    WS_OS_Create_Task(6,WS_OS_Task_SWJ,150);
    
    while(1)
    {
        WS_OS_Run_Task();
    }
}
