#include "PCSInfo/pcsInfo.h"
#include "Tactics/tactics.h"
#include "UART/uart.h"
#include "CAN/can.h"
#include "Modbus_RTU/Modbus_RTU.h"
#include "BMS_Protocol/BMS_Protocol_Rs485.h"
#include "Tactics/tactics.h"
#include "PCF8563/pcf8563.h"

PCSInfo_t PCSInfo = {0};

void readPCSInfo(can_receive_message_struct *pData)
{
    UARTX_Debug(UART4,"efid = %#X ",pData->rx_efid);

    PCSInfo.frameId = (pData->rx_data[0] << 8) | pData->rx_data[1];
    UARTX_Debug(UART4,"frameId = 0X%#X \n", PCSInfo.frameId);
    switch(pData->rx_efid)
    {
//        case 0x1800F601:
//            if( PCSInfo.frameId == 0x0000) //指令
//            {
//                PCSInfo.cmd = (pData->rx_data[2] << 8) | pData->rx_data[3];
//                UARTX_Debug(UART4,"cmd = %#X \n",PCSInfo.cmd);
//            }
//            else if( PCSInfo.frameId == 0x0001) //工作模式
//            {
//                PCSInfo.workMode = (pData->rx_data[2] << 8) | pData->rx_data[3];
//                UARTX_Debug(UART4,"workMode = %#X \n",PCSInfo.workMode);
//            }
//            else if( PCSInfo.frameId == 0x0002) //清除故障
//            {
//                PCSInfo.clearFault = (pData->rx_data[2] << 8) | pData->rx_data[3];
//                UARTX_Debug(UART4,"clearFault = %#X \n",PCSInfo.clearFault);
//            }
//            
//        break;
            
        case 0x1801F601:
            if( PCSInfo.frameId == 0x0000) //故障及指令
            {
                PCSInfo.fault = (pData->rx_data[2] << 24) | (pData->rx_data[3] << 16) | (pData->rx_data[4] << 8) | pData->rx_data[5];
                PCSInfo.cmdRespond = (pData->rx_data[6] << 8) | pData->rx_data[7];
                UARTX_Debug(UART4,"fault = %#X \n",PCSInfo.fault);
                UARTX_Debug(UART4,"cmdRespond = %#X \n",PCSInfo.cmdRespond);
            }
        break;
            
        case 0x1802F601:
            if( PCSInfo.frameId == 0x0000) //电池低压、高压1、高压2
            {
                PCSInfo.BatLVolt = (pData->rx_data[2] << 8) | pData->rx_data[3];
                PCSInfo.BatHVolt1 = (pData->rx_data[4] << 8) | pData->rx_data[5];
                PCSInfo.BatHVolt2 = (pData->rx_data[6] << 8) | pData->rx_data[7];
                UARTX_Debug(UART4,"BatLowVolt = %d \n",PCSInfo.BatLVolt);
                UARTX_Debug(UART4,"BatHightVolt1 = %d \n",PCSInfo.BatHVolt1);
                UARTX_Debug(UART4,"BatHightVolt2 = %d \n",PCSInfo.BatHVolt2);
            }
            
            else if( PCSInfo.frameId == 0x0001) //pv1电压、pv2电压、直流母线电压
            {
                PCSInfo.Pv1Volt = (pData->rx_data[2] << 8) | pData->rx_data[3];
                PCSInfo.Pv2Volt = (pData->rx_data[4] << 8) | pData->rx_data[5];
                PCSInfo.DcBusVolt = (pData->rx_data[6] << 8) | pData->rx_data[7];
                UARTX_Debug(UART4,"Pv1Volt = %d \n",PCSInfo.Pv1Volt);
                UARTX_Debug(UART4,"Pv2Volt = %d \n",PCSInfo.Pv2Volt);
                UARTX_Debug(UART4,"DcBusVolt = %d \n",PCSInfo.DcBusVolt);
            }
            
            else if( PCSInfo.frameId == 0x0002) //逆变电压、电网电压、负载电压
            {
                PCSInfo.InverseVolt = (pData->rx_data[2] << 8) | pData->rx_data[3];
                PCSInfo.GridVolt = (pData->rx_data[4] << 8) | pData->rx_data[5];
                PCSInfo.LoadVolt = (pData->rx_data[6] << 8) | pData->rx_data[7];
                UARTX_Debug(UART4,"InverseVolt = %d \n",PCSInfo.InverseVolt);
                UARTX_Debug(UART4,"GridVolt = %d \n",PCSInfo.GridVolt);
                UARTX_Debug(UART4,"LoadVolt = %d \n",PCSInfo.LoadVolt);
            }
            else if( PCSInfo.frameId == 0x0003) //电池高压电流1、电池高压电流2、pv1电流
            {
                PCSInfo.BatHVoltCurr1 = (pData->rx_data[2] << 8) | pData->rx_data[3];
                PCSInfo.BatHVoltCurr2 = (pData->rx_data[4] << 8) | pData->rx_data[5];
                PCSInfo.Pv1Curr = (pData->rx_data[6] << 8) | pData->rx_data[7];
                UARTX_Debug(UART4,"BatHightVoltCurr1 = %d \n",PCSInfo.BatHVoltCurr1);
                UARTX_Debug(UART4,"BatHightVoltCurr2 = %d \n",PCSInfo.BatHVoltCurr2);
                UARTX_Debug(UART4,"Pv1Curr = %d \n",PCSInfo.Pv1Curr);
            }
            else if( PCSInfo.frameId == 0x0004) //pv2电流、逆变电流、负载电流
            {
                PCSInfo.Pv2Curr = (pData->rx_data[2] << 8) | pData->rx_data[3];
                PCSInfo.InverseCurr = (pData->rx_data[4] << 8) | pData->rx_data[5];
                PCSInfo.LoadCurr = (pData->rx_data[6] << 8) | pData->rx_data[7];
                UARTX_Debug(UART4,"Pv2Curr = %d \n",PCSInfo.Pv2Curr);
                UARTX_Debug(UART4,"InverseCurr = %d \n",PCSInfo.InverseCurr);
                UARTX_Debug(UART4,"LoadCurr = %d \n",PCSInfo.LoadCurr);
            }
        break;
    }
}

uint8_t Write_PCS_Data(uint16_t regAddr,uint8_t regNum)
{
    uint8_t cnt = 0;
    uint8_t pcsDataStatus = 0;
    stc_modbus pdata = 
    {
        .dev_addr = DEV_ADDRESS,
        .function = READ_HOLD_REG,
        .reg_addr = regAddr,
        .reg_num = regNum,
        .byte_num = regNum * 2,
    };
    
    UARTX_Debug(UART4,"PCS regAddr = %#X ,regNum = %d\r\n",regAddr,regNum);
    switch (regAddr)
    {
        case 0x2001:
//            PCSInfo.workMode = 2;
//            PCSInfo.cmd = 0x3;
        
            cnt = 0;
            pdata.data[cnt] = (PCSInfo.workMode >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.workMode & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (PCSInfo.cmd >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.cmd & 0xFF;

            pcsDataStatus = 1;
        break;
        
        case 0x2003:
            cnt = 0;
            pdata.data[cnt] = (PCSInfo.fault >> 24) & 0xFF;
            pdata.data[cnt+1] = (PCSInfo.fault >> 16) & 0xFF;
            pdata.data[cnt+2] = (PCSInfo.fault >> 8) & 0xFF;
            pdata.data[cnt+3] = PCSInfo.fault & 0xFF;
        
            pcsDataStatus = 1;
        break;
        
        case 0x2005:
            
//            PCSInfo.BatLVolt = 509;
//            PCSInfo.BatHVolt1 = 586;
//            PCSInfo.BatHVolt2 = 458;
//            PCSInfo.Pv1Volt = 582;
//            PCSInfo.Pv2Volt = 562;
//            PCSInfo.GridVolt = 9623;
//            PCSInfo.LoadVolt = 456;
//            PCSInfo.BatHVoltCurr1 = 564;
//            PCSInfo.BatHVoltCurr2 = -568;
//            PCSInfo.Pv1Curr = -365;
//            PCSInfo.LoadCurr = 789;
            
            cnt = 0;
            pdata.data[cnt] = (PCSInfo.BatLVolt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.BatLVolt & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (PCSInfo.BatHVolt1 >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.BatHVolt1 & 0xFF;
            cnt = 4;
            pdata.data[cnt] = (PCSInfo.BatHVolt2 >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.BatHVolt2 & 0xFF;
            cnt = 6;
            pdata.data[cnt] = (PCSInfo.Pv1Volt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.Pv1Volt & 0xFF;
            cnt = 8;
            pdata.data[cnt] = (PCSInfo.Pv2Volt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.Pv2Volt & 0xFF;
            cnt = 10;
            pdata.data[cnt] = (PCSInfo.DcBusVolt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.DcBusVolt & 0xFF;
            cnt = 12;
            pdata.data[cnt] = (PCSInfo.InverseVolt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.InverseVolt & 0xFF;
            cnt = 14;
            pdata.data[cnt] = (PCSInfo.GridVolt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.GridVolt & 0xFF;
            cnt = 16;
            pdata.data[cnt] = (PCSInfo.LoadVolt >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.LoadVolt & 0xFF;
            cnt = 18;
            pdata.data[cnt] = (PCSInfo.BatHVoltCurr1 >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.BatHVoltCurr1 & 0xFF;
            cnt = 20;
            pdata.data[cnt] = (PCSInfo.BatHVoltCurr2 >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.BatHVoltCurr2 & 0xFF;
            cnt = 22;
            pdata.data[cnt] = (PCSInfo.Pv1Curr >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.Pv1Curr & 0xFF;
            cnt = 24;
            pdata.data[cnt] = (PCSInfo.Pv2Curr >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.Pv2Curr & 0xFF;
            cnt = 26;
            pdata.data[cnt] = (PCSInfo.InverseCurr >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.InverseCurr & 0xFF;
            cnt = 28;
            pdata.data[cnt] = (PCSInfo.LoadCurr >> 8) & 0xFF;
            pdata.data[cnt+1] = PCSInfo.LoadCurr & 0xFF;
            
            pcsDataStatus = 1;
        break;
        
        default:
            pcsDataStatus = 0;
            break;
    }
    
    
    if(pcsDataStatus == 0)
        return 1;
    ModbusSalvePackData(&pdata);
        
    UARTX_DMA_Send(USART0,pdata.frame,pdata.frame_len);
    
    UARTX_Debug(UART4,"PCS send len = %d ,data:",pdata.frame_len);
    for(uint8_t i = 0; i < pdata.frame_len;i++)
        UARTX_Debug(UART4,"%#X ",pdata.frame[i]);
    UARTX_Debug(UART4,"\r\n");
    
    return 0;
}

uint8_t getPCSCmmdFlag(void)
{
    UARTX_Debug(UART4,"PCS cmmdFault = %d \r\n",PCSInfo.cmmdFault);
    
    if(PCSInfo.cmmdFault == 0)
        return 0;
    else
        return 1;
}

void writePCSControlFrame(uint16_t frameId)
{
    uint8_t canBuff[8] = {0};
    
    canBuff[0] = 0;         //帧ID
    canBuff[1] = frameId;
    
    switch(frameId) 
    {
        case 0x00:  /* 开启/关闭设备 */
            canBuff[2] = (sysRunInfo.deviceStatus >> 8) & 0xFF;
            canBuff[3] = sysRunInfo.deviceStatus & 0xFF;
        break;
        
        case 0x10: 
            
        break;
        
        case 0x20:  /* 清除故障 */  
            canBuff[2] = (sysRunInfo.cleanFault >> 8) & 0xFF;         //帧ID
            canBuff[3] = sysRunInfo.cleanFault & 0xFF;
            sysRunInfo.cleanFault = 0;
        break;
        
    }
    UARTX_Debug(UART4,"++++++++++++++++++++++++++++++++++++++++++++\r\n");
    CANExt_Send_Data(CAN1,0x1803F601,canBuff,8);
}

void writeDataFrame(void)
{
    for(uint8_t i = 0;i < sizeof(BMSRunOption)/sizeof(BMSRunOption[0]);i++)
    {
        if(BMSRunOption[i].mode != 0)
        {
            uint32_t currTimes = RTC_Info.RTC_Hours * 60 + RTC_Info.RTC_Minutes;
            
            
            if(((BMSRunOption[i].startTimes < BMSRunOption[i].endTimes) && \
                (currTimes >= BMSRunOption[i].startTimes) && (currTimes < BMSRunOption[i].endTimes))
                || ((BMSRunOption[i].startTimes > BMSRunOption[i].endTimes) && \
                (currTimes >= BMSRunOption[i].startTimes)))
            {
                UARTX_Debug(UART4,"----------i = %d-------------\r\n",i);
                UARTX_Debug(UART4,"h = %d,m = %d\r\n",RTC_Info.RTC_Hours,RTC_Info.RTC_Minutes);
                UARTX_Debug(UART4,"currTimes = %d\r\n",currTimes);
                UARTX_Debug(UART4,"startTimes = %d\r\n",BMSRunOption[i].startTimes);
                UARTX_Debug(UART4,"endTimes = %d\r\n",BMSRunOption[i].endTimes);
                
                sysRunInfo.sysMode = getSYSMode();
                sysRunInfo.chargPowerLimit = 45;//getpowerChargeLimit();
                sysRunInfo.disChargPowerLimit = 40;//getpowerDischargeLimit();
                
                if(sysRunInfo.sysMode == 2)   /* 削峰填谷模式 (计划曲线中获取)*/
                {
                    if(BMSRunOption[i].mode == 2)
                        sysRunInfo.planPower = 0 - BMSRunOption[i].planPower;
                    else
                        sysRunInfo.planPower = BMSRunOption[i].planPower;
                }
                else if(sysRunInfo.sysMode == 4)   /* 调试模式 (上位机配置)*/
                    sysRunInfo.planPower = getDebugModePower();
                else
                    sysRunInfo.planPower = 0;
                break;
            }
        }
    }
    
    uint8_t canBuff[8] = {0};

    canBuff[0] = 0;                     //帧ID
    canBuff[1] = sysRunInfo.sysMode | (sysRunInfo.reverseFlag << 7);    //加防逆流标志(最高位)
    canBuff[2] = (sysRunInfo.planPower >> 8) & 0xFF;
    canBuff[3] = sysRunInfo.planPower & 0xFF;
    canBuff[4] = (sysRunInfo.chargPowerLimit >> 8) & 0xFF;
    canBuff[5] = sysRunInfo.chargPowerLimit & 0xFF;
    canBuff[6] = (sysRunInfo.disChargPowerLimit >> 8) & 0xFF;
    canBuff[7] = sysRunInfo.disChargPowerLimit & 0xFF;
    
    
    UARTX_Debug(UART4,"chargPowerLimit = %d \r\n",sysRunInfo.chargPowerLimit);
    UARTX_Debug(UART4,"disChargPowerLimit = %d \r\n",sysRunInfo.disChargPowerLimit);
    UARTX_Debug(UART4,"planPower = %d \r\n",sysRunInfo.planPower);
    CANExt_Send_Data(CAN1,0x1803F601,canBuff,8);
    UARTX_Debug(UART4,"------------------------- \r\n");
}


//每一帧间隔100ms
int WS_OS_Task_PCS(void * date)
{
    static uint8_t cmmdErr = 0;
    uint16_t frameId = 0xFF; 
    
    //启停机
    if(last_deviceStatus != sysRunInfo.deviceStatus)
    {
        frameId = 0x00;
    
        last_deviceStatus = sysRunInfo.deviceStatus;
    }
    
    //清故障
    if(sysRunInfo.cleanFault)
    {
        frameId = 0x20;
    }
    
    if(frameId == 0xFF)
        writeDataFrame();
    else
        writePCSControlFrame(frameId);
    
    
    if(CAN1_receive_flag == SET)
    {
        CAN1_receive_flag = RESET;
        readPCSInfo(&g_can1_recv_mess);
        
        PCSInfo.cmmdFault = 0;

        UARTX_Debug(UART4,"----------------------- \r\n");
    }
    else
    {
        cmmdErr++;
        if(cmmdErr % 20 == 0)    //2S
        {
            PCSInfo.cmmdFault = 1;
        }
    }
    
    
    UARTX_Debug(UART4,"PCSInfo.cmmdFault = %d \r\n",PCSInfo.cmmdFault);
    
    return 100;
}
