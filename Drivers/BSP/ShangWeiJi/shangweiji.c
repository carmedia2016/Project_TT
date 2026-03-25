#include "ShangWeiJi/shangweiji.h"

#include "UART/uart.h"
#include <string.h>
#include <stdbool.h>
#include "systick.h"
#include <stdarg.h>
#include <stdio.h>

#include "RS485/rs485.h"
#include "Modbus_RTU/Modbus_RTU.h"
#include "PCSInfo/pcsInfo.h"
#include "BMS_Protocol/BMS_Protocol_Rs485.h"
#include "Tactics/tactics.h"
#include "RingBuff/ringbuff.h"
#include "DWT/dwt.h"
//调试使用串口0
uint8_t ShangWeiJi_Init(void)
{
    RS485_CHX_Init(0,9600);
    
    return 1;
}


#if 1
int WS_OS_Task_SWJ(void * date)
{
    static uint32_t sendCmd = 0;
    uint16_t argNum = 0;
    
    // 获取总写入次数
    uint16_t totalWrites = RingBuff_GetUnreadFrames(&Uart0RingBuff);
    
    UARTX_Debug(UART4,"RingBuff WriteCount = %d \r\n",totalWrites);

    //串口接收到数据
    if(totalWrites)
    {
        stc_modbus rData;

        if(RingBuff_ReadFrame(&Uart0RingBuff, rData.frame, &rData.frame_len))
        {
            UARTX_Debug(UART4,"SWJ rata len = %d ,data:",rData.frame_len);
            for(uint8_t i = 0; i < rData.frame_len;i++)
                UARTX_Debug(UART4,"%#X ",rData.frame[i]);
            UARTX_Debug(UART4,"\r\n");

            if(0 != ModbusSlaveParseData(&rData))
            {
                if(rData.function == READ_HOLD_REG)
                {
                    switch(rData.reg_addr & 0XF000)
                    {
                        /* 系统控制 */
                        case 0x0000: 
                           Write_Fault_Data(rData.reg_addr,rData.reg_num);
                        break;
                        /* 电表数据 */
                        case 0x1000: 
                           Write_ACR10_AllData();
                        break;
                        
                        /* PCS数据 */
                        case 0x2000: 
                           Write_PCS_Data(rData.reg_addr,rData.reg_num);
                        break;
                        
                        /* BMS数据 */
                        case 0x3000: 
                           Write_BMS_Data(rData.reg_addr,rData.reg_num);
                        break;
                        
                        /* 策略控制数据 */
                        case 0x4000: 
                           Write_Tactics_Data(rData.reg_addr,rData.reg_num);
                        break;
                    }
                }
                /* 控制 */
                else if(rData.function == WRITE_MULT_HOLD_REG)
                {
                    switch(rData.reg_addr & 0xF000)
                    {       
                        case 0x4000:
                            sendCmd = write_Tactics_Data(rData);
                            argNum = rData.reg_num;
                        break;
                        
                        case 0x0000:
                            sendCmd = Commd_SysRunInfo(rData);
                            argNum = rData.reg_num;
                        break;
                    }
                }
            }
            
        }
    }
    if(sendCmd)
    {
        TacticsReply(sendCmd,argNum);
        sendCmd = 0;
    }
    return 50;
}
#endif
