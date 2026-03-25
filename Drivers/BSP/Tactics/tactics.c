#include "Tactics/tactics.h"
#include "BMS_Protocol/BMS_Protocol_Rs485.h"
#include "UART/uart.h"
#include "CAN/can.h"
#include "PCF8563/pcf8563.h"

#include "Modbus_RTU/Modbus_RTU.h"
#include "PCSInfo/pcsInfo.h"
#include "EEPROM/eeprom.h"



BMSRunOption_t BMSRunOption[24] = 
{
    0
//    {1,8,0,11,0,5803},
//    {2,11,0,11,5,3000},
//    {1,11,5,11,10,5000},
//    {2,11,10,11,15,5000},
//    {2,11,15,11,20,5700},
//    {1,11,20,11,25,5800},
//    {2,11,25,11,30,5800},
//    {1,11,35,11,40,5800},
//    {2,11,40,11,45,5800},
//    {1,11,45,11,50,5800},
//    {2,11,50,12,0,5800},
//    {1,12,0,12,20,5800},
//    {2,12,20,12,25,3000},
//    {1,12,25,12,52,5000},
//    {2,12,52,12,59,5000},
//    {2,12,59,13,20,5700},
//    {1,13,20,13,55,5800},
//    {2,13,55,14,5,5800},
//    {1,14,5,14,35,5800},
//    {2,14,35,15,0,5800},
//    {2,18,0,7,50,3006},
};

uint8_t SYSMode = 2;            /* 系统模式 1:自发自用 2:削峰填谷 3:电池优先 4:调试模式 (上位机配置) */
int16_t DebugModePower = -4999; /* 调试模式设置的给定功率 */

uint8_t last_deviceStatus;            /* 旧值，开启(1)或关闭(0)设备 */

SysRunInfo_t sysRunInfo = {0};

//保存数据
void writeSysMode(void)
{
    UARTX_Debug(UART4,"sysmode = %d \r\n",SYSMode);
    x24Cxx_WriteMultiPage(32,&SYSMode, sizeof(SYSMode));
}

//保存数据
void writeTactics(void)
{
    UARTX_Debug(UART4,"size = %d \r\n",sizeof(BMSRunOption));
    x24Cxx_WriteMultiPage(33,(uint8_t *)BMSRunOption, sizeof(BMSRunOption));
}

//读取数据
void readTacticsInfo(void)
{
    x24Cxx_ReadMultiPage(32,&SYSMode, sizeof(SYSMode));
    UARTX_Debug(UART4,"sysmode = %d \r\n",SYSMode);
    x24Cxx_ReadMultiPage(33,(uint8_t *)BMSRunOption, sizeof(BMSRunOption));
    for(uint8_t i = 0; i < 24;i++)
    {
        UARTX_Debug(UART4," i = %d,mode = %d \r\n",i,BMSRunOption[i].mode);
        UARTX_Debug(UART4,"%d:%d - %d:%d \r\n",BMSRunOption[i].startHour,BMSRunOption[i].startMinute, \
                                            BMSRunOption[i].endHour,BMSRunOption[i].endMinute);
        UARTX_Debug(UART4,"planPower = %d \r\n",BMSRunOption[i].planPower);
    }
}

//获取系统模 1:自发自用 2:削峰填谷 3:电池优先 4:调试模式 (上位机配置)
uint8_t getSYSMode(void)
{
    return SYSMode;
}

//获取调试模式下的功率
int16_t getDebugModePower(void)
{
    return DebugModePower;
}


uint16_t write_Tactics_Data(stc_modbus pData)
{
    uint16_t regAddr = 0;
    uint16_t TacticsNum = 0;
    uint8_t TacticsStartNum = 0xFF;
    uint16_t year;
    uint8_t months,day,hour,minu,sec,week;
    
    UARTX_Debug(UART4,"reg_addr = %#X \r\n",pData.reg_addr);
    switch(pData.reg_addr)
    {
        case 0x4200:  /* 运行模式 */
            SYSMode = (pData.data[0] << 8) | pData.data[1];
            regAddr = pData.reg_addr;
            UARTX_Debug(UART4,"SYSMode = %d \r\n",SYSMode);
            
        break;
        
        case 0x4201:  /* 调试模式功率 */
            DebugModePower = (pData.data[0] << 8) | pData.data[1];
            regAddr = pData.reg_addr;
            UARTX_Debug(UART4,"DebugModePower = %d \r\n",DebugModePower);
        break;
        
        case 0x4202:  /* 校准时间 */
            year = (pData.data[0] << 8) | pData.data[1];
            months = (pData.data[2] << 8) | pData.data[3];
            day = (pData.data[4] << 8) | pData.data[5];
            hour = (pData.data[6] << 8) | pData.data[7];
            minu = (pData.data[8] << 8) | pData.data[9];
            sec = (pData.data[10] << 8) | pData.data[11];
            regAddr = pData.reg_addr;
        
            week = get_Week(year,months,day);
            PFC8563_Set_DecTimes(PCF_Century_20xx,year-2000,months,day,week,hour,minu,sec+1);
        
            UARTX_Debug(UART4,"%d-%d-%d  %d  %d:%d:%d\r\n",year,months,day,week,hour,minu,sec);
            
        break;
        
        case 0x4208:    /* 防逆流 */
            sysRunInfo.reverseFlag = (pData.data[0] << 8) | pData.data[1];
            regAddr = pData.reg_addr;
        
            UARTX_Debug(UART4,"sysRunInfo.reverseFlag = %d\r\n",sysRunInfo.reverseFlag);
        break;
        
        /* 策略 */
        case 0x4210: TacticsNum = pData.reg_num; regAddr = pData.reg_addr; break;
        case 0x4240: TacticsNum = pData.reg_num; regAddr = pData.reg_addr; break;
        

    }
    if((TacticsNum != 0) && (TacticsNum*2 == pData.byte_num))
    {
        if(regAddr == 0x4210) TacticsStartNum = 0;
        else if(regAddr == 0x4240) TacticsStartNum = 12;
        
        uint8_t i = 0;
        while(i < pData.byte_num)
        {
            BMSRunOption[TacticsStartNum].mode = (pData.data[i] << 8) | pData.data[i+1];
            uint16_t startTime = (pData.data[i+2] << 8) | pData.data[i+3];
            BMSRunOption[TacticsStartNum].startHour = startTime / 100;
            BMSRunOption[TacticsStartNum].startMinute = startTime % 100;
            uint16_t endTime = (pData.data[i+4] << 8) | pData.data[i+5];
            BMSRunOption[TacticsStartNum].endHour = endTime / 100;
            BMSRunOption[TacticsStartNum].endMinute = endTime % 100;
            BMSRunOption[TacticsStartNum].planPower = (pData.data[i+6] << 8) | pData.data[i+7];
            
            BMSRunOption[TacticsStartNum].startTimes = BMSRunOption[TacticsStartNum].startHour * 60 + BMSRunOption[TacticsStartNum].startMinute;
            BMSRunOption[TacticsStartNum].endTimes = BMSRunOption[TacticsStartNum].endHour * 60 + BMSRunOption[TacticsStartNum].endMinute;
            
            UARTX_Debug(UART4," TacticsNum = %d,mode = %d \r\n",TacticsStartNum,BMSRunOption[TacticsStartNum].mode);
            UARTX_Debug(UART4,"%d h:%d m - %d:%d \r\n",BMSRunOption[TacticsStartNum].startHour,BMSRunOption[TacticsStartNum].startMinute, \
                                                BMSRunOption[TacticsStartNum].endHour,BMSRunOption[TacticsStartNum].endMinute);
            UARTX_Debug(UART4,"%d min - %d min \r\n",BMSRunOption[TacticsStartNum].startTimes,BMSRunOption[TacticsStartNum].endTimes);
            
            UARTX_Debug(UART4,"planPower = %d \r\n",BMSRunOption[TacticsStartNum].planPower);
            
            TacticsStartNum++;
            i += 8;
        }
        writeTactics();
    }
    
    return regAddr;
}

uint8_t Write_Fault_Data(uint16_t regAddr,uint8_t regNum)
{
    uint8_t cnt = 0;
    stc_modbus pdata = 
    {
        .dev_addr = DEV_ADDRESS,
        .function = READ_HOLD_REG,
        .reg_addr = regAddr,
        .reg_num = regNum,
        .byte_num = regNum * 2,
    };
    
    UARTX_Debug(UART4,"Tactics regAddr = %#X ,regNum = %d\r\n",regAddr,regNum);
    
    sysRunInfo.commFault = (getARC10CmmdFlag() << 2) | (getPCSCmmdFlag() << 1) | (getBMSCmmdFlag() << 0);
    
    cnt = 0;
    pdata.data[cnt] = 0;
    pdata.data[cnt+1] = sysRunInfo.commFault;
    
    ModbusSalvePackData(&pdata);
        
    UARTX_DMA_Send(USART0,pdata.frame,pdata.frame_len);
    
    UARTX_Debug(UART4,"Tactics send len = %d ,data:",pdata.frame_len);
    for(uint8_t i = 0; i < pdata.frame_len;i++)
        UARTX_Debug(UART4,"%#X ",pdata.frame[i]);
    UARTX_Debug(UART4,"\r\n");
    
    return 0;
}

uint8_t Commd_SysRunInfo(stc_modbus pData)
{
    uint16_t data = 0;
    switch(pData.reg_addr)
    {
        case 0x0002:  /* 启停机 */
            data = (pData.data[0] << 8) | pData.data[1];
            UARTX_Debug(UART4,"-------------------data = %d ----------------------\r\n",data);
            last_deviceStatus = sysRunInfo.deviceStatus;
            if(data == 0x01)    
                sysRunInfo.deviceStatus = 1;
            else
            {
                sysRunInfo.deviceStatus = 0;
            }
        break;
        
        case 0x0003:  /* 清除故障 */
            data = (pData.data[0] << 8) | pData.data[1];
            UARTX_Debug(UART4,"----------------------------data = %d ------------------------\r\n",data);
            if(data == 0x01)    
                sysRunInfo.cleanFault = 1;
            else
                sysRunInfo.cleanFault = 0;

        break;

        default:    break;
    }
    
    return pData.reg_addr;
}

uint8_t Write_Tactics_Data(uint16_t regAddr,uint8_t regNum)
{
    uint8_t cnt = 0;
    static uint8_t index = 0;
    uint8_t pDataStatus = 0;
    uint8_t SetBMSRunOptionNum = 0;
    uint16_t startTime,endTime;
    stc_modbus pdata = 
    {
        .dev_addr = DEV_ADDRESS,
        .function = READ_HOLD_REG,
        .reg_addr = regAddr,
        .reg_num = regNum,
        .byte_num = regNum * 2,
    };
    
    UARTX_Debug(UART4,"Tactics regAddr = %#X ,regNum = %d\r\n",regAddr,regNum);
    switch (regAddr)
    {
        case 0x4200:
            UARTX_Debug(UART4,"--------------------0x4200--------------------\r\n");
            cnt = 0;
            pdata.data[cnt] = 0;
            pdata.data[cnt+1] = SYSMode;
            cnt = 2;
            pdata.data[cnt] = (DebugModePower >> 8) & 0xFF;
            pdata.data[cnt+1] = DebugModePower & 0xFF;
            
            pDataStatus = 1;
            
            UARTX_Debug(UART4,"DebugModePower = %d \r\n",DebugModePower);
            UARTX_Debug(UART4,"SYSMode = %d \r\n",SYSMode);
        break;
        
        case 0x4202:
            UARTX_Debug(UART4,"--------------------0x4202--------------------\r\n");
            cnt = 0;
            pdata.data[cnt] = ((RTC_Info.RTC_Years + 2000) >> 8) & 0xFF;
            pdata.data[cnt+1] = (RTC_Info.RTC_Years + 2000) & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (RTC_Info.RTC_Months >> 8) & 0xFF;
            pdata.data[cnt+1] = RTC_Info.RTC_Months & 0xFF;
            cnt = 4;
            pdata.data[cnt] = (RTC_Info.RTC_Days >> 8) & 0xFF;
            pdata.data[cnt+1] = RTC_Info.RTC_Days & 0xFF;
            cnt = 6;
            pdata.data[cnt] = (RTC_Info.RTC_Hours >> 8) & 0xFF;
            pdata.data[cnt+1] = RTC_Info.RTC_Hours & 0xFF;
            cnt = 8;
            pdata.data[cnt] = (RTC_Info.RTC_Minutes >> 8) & 0xFF;
            pdata.data[cnt+1] = RTC_Info.RTC_Minutes & 0xFF;
            cnt = 10;
            pdata.data[cnt] = (RTC_Info.RTC_Seconds >> 8) & 0xFF;
            pdata.data[cnt+1] = RTC_Info.RTC_Seconds & 0xFF;
            cnt = 12;
            pdata.data[cnt] = (sysRunInfo.reverseFlag >> 8) & 0xFF;
            pdata.data[cnt+1] = sysRunInfo.reverseFlag & 0xFF;
            
            pDataStatus = 1;
           
        break;
        
        case 0x4210:
            UARTX_Debug(UART4,"--------------------0x4210--------------------\r\n");
            index = 0;
            SetBMSRunOptionNum = 5;
            pDataStatus = 1;

        break;
        
        case 0x4224:
            UARTX_Debug(UART4,"--------------------0x4224--------------------\r\n");
            index = 5;
            SetBMSRunOptionNum = 5;
        
            
            pDataStatus = 1;
        break;
        
        case 0x4238:
            UARTX_Debug(UART4,"--------------------0x4238--------------------\r\n");
            index = 10;
            SetBMSRunOptionNum = 5;
            pDataStatus = 1;
        break;
        
        case 0x424C:
            UARTX_Debug(UART4,"--------------------0x424C--------------------\r\n");
            index = 15;
            SetBMSRunOptionNum = 5;
            pDataStatus = 1;

        break;
        
        case 0x4260:
            UARTX_Debug(UART4,"--------------------0x4260--------------------\r\n");
            index = 20;
            SetBMSRunOptionNum = 4;
            
            pDataStatus = 1;
        break;
        
        default:
            pDataStatus = 0;
            break;
    }
    
    for(uint8_t i = 0;i < SetBMSRunOptionNum;i++)
    {
        pdata.data[cnt] = (BMSRunOption[index].mode >> 8) & 0xFF;
        pdata.data[cnt+1] = BMSRunOption[index].mode & 0xFF;
        startTime = BMSRunOption[index].startHour * 100 + BMSRunOption[index].startMinute;
        pdata.data[cnt+2] = (startTime >> 8) & 0xFF;
        pdata.data[cnt+3] = startTime & 0xFF;
        endTime = BMSRunOption[index].endHour * 100 + BMSRunOption[index].endMinute;
        pdata.data[cnt+4] = (endTime >> 8) & 0xFF;
        pdata.data[cnt+5] = endTime & 0xFF;
        pdata.data[cnt+6] = (BMSRunOption[index].planPower >> 8) & 0xFF;
        pdata.data[cnt+7] = BMSRunOption[index].planPower & 0xFF;
        UARTX_Debug(UART4,"index = %d,sysmode = %d \r\n",index,BMSRunOption[index].mode);
        UARTX_Debug(UART4,"startTime = %d ,endTime = %d \r\n",startTime,endTime);
        UARTX_Debug(UART4,"planPower = %d \r\n",BMSRunOption[index].planPower);
        
        cnt += 8;
        index += 1;
    }
    
    
    if(pDataStatus == 0)
        return 1;
    
    ModbusSalvePackData(&pdata);
        
    UARTX_DMA_Send(USART0,pdata.frame,pdata.frame_len);
    
    UARTX_Debug(UART4,"Tactics send len = %d ,data:",pdata.frame_len);
    for(uint8_t i = 0; i < pdata.frame_len;i++)
        UARTX_Debug(UART4,"%#X ",pdata.frame[i]);
    UARTX_Debug(UART4,"\r\n");
    
    return 0;
}

void TacticsReply(uint16_t regAddr,uint8_t regNum)
{
    stc_modbus pdata = 
    {
        .dev_addr = DEV_ADDRESS,
        .function = WRITE_MULT_HOLD_REG,
        .reg_addr  = regAddr,
        .reg_num = regNum,
        .byte_num = 0,
    };
    
    ModbusSalvePackData(&pdata);
      
    UARTX_DMA_Send(USART0,pdata.frame,pdata.frame_len);
    
    UARTX_Debug(UART4,"TacticsReply len = %d ,data:",pdata.frame_len);
    for(uint8_t i = 0; i < pdata.frame_len;i++)
        UARTX_Debug(UART4,"%#X ",pdata.frame[i]);
    UARTX_Debug(UART4,"\r\n");
}
