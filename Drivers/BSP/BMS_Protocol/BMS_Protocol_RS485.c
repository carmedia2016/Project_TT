#include "BMS_Protocol/BMS_Protocol_Rs485.h"
#include "UART/uart.h"
#include "RS485/rs485.h"
#include <string.h>
#include <stdbool.h>
#include "systick.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include "Tactics/tactics.h"


#include "Modbus_RTU/Modbus_RTU.h"

static uint8_t BMSRunOptionStep = 0;
static uint8_t BMSCmdStep = 0;
//static uint8_t BMScmmdFault = 0;

uint16_t powerChargeLimit = 0;                /* 充电限制功率:当前电压*限制电流  0.1kw (扩大10倍)*/ 
uint16_t powerDischargeLimit = 0;             /* 放电限制功率  0.1kw (扩大10倍)*/

//ascii 转 16进制
uint8_t char_to_hex(uint8_t char_num)
{
    if ((char_num >= '0') &&(char_num <= '9'))
    {
        char_num = 0x30+(char_num - '0');
    }
    else if ((char_num >= 'A') &&(char_num <= 'Z'))
    {
        char_num = 0x41+(char_num - 'A');
    }
    else if ((char_num >= 'a') &&(char_num <= 'z'))
    {
        char_num = 0x61+(char_num - 'a');
    }
    else 
        char_num = 0xff;
    
    return char_num;
}


//16进制转ascii
uint8_t hex_to_char(uint8_t hex_num)
{
    if ((hex_num>=0x30) && (hex_num<=0x39))
    {
        hex_num = '0'+ hex_num - 0x30;
    }
    else if ((hex_num>=0x41) && (hex_num<=0x5A))
    {
        hex_num = 'A' + (hex_num - 0x41);
    }
    else if ( (hex_num>=0x61) && (hex_num<=0x7A))
    {
        hex_num = 'a' + (hex_num - 0x61);
    }
    else
        hex_num = 0xff;
    
    return hex_num;
}

/* 
    功能：十六进制转ASCII码十六进制 
    hdata:带转换的16进制数据缓冲区
    size：待转换数据长度
    ahdata:转换为ASCII码对应的十六进制
 */
void hex_to_asciihex(uint8_t *hdata,uint16_t size,uint8_t *ahdata)
{
    for(uint16_t i = 0;i < size;i++)
    {
        uint8_t Hdata = (hdata[i] >> 4) & 0x0F; /* 获取高四位 */
        uint8_t Ldata = hdata[i] & 0x0F;        /* 获取低四位 */
        
        /* 将高4位和低4位转换为相应的ASCII字符 */
        ahdata[2*i] = (Hdata < 10) ? ('0'+ Hdata) : ('A' + Hdata - 10);
        ahdata[2*i+1] = (Ldata < 10) ? ('0'+ Ldata) : ('A' + Ldata - 10);
    }
}


uint8_t asciihexTohex(uint8_t ahex)
{
    uint8_t hex = 0;
     
     // 如果是数字字符 ('0' - '9')
    if (ahex >= '0' && ahex <= '9') 
        hex = ahex - '0';
    
    // 如果是字母字符 ('A' - 'F')
    else if (ahex >= 'A' && ahex <= 'F') 
        hex = ahex - 'A' + 10;
    
    // 如果是小写字母 ('a' - 'f')
    else if (ahex >= 'a' && ahex <= 'f') 
        hex = ahex - 'a' + 10;  
   
    else  // 如果不是有效的十六进制字符，返回 0（或者可以根据需求返回一个错误值）
        hex = 0;
    
    return hex;
}
/* 
    功能：十六进制的ASCII码 转 十六进制 
    hdata:带转换的十六进制的ASCII码数据缓冲区
    size：待转换数据长度
    ahdata:转换后十六进制缓冲区
 */
void asciihex_to_hex(uint8_t *ahdata,uint16_t size,uint8_t *hdata)
{
    for(uint16_t i = 0,j = 0;i < size;i += 2,j++)
    {
        uint8_t Hdata = asciihexTohex(ahdata[i]);      /* 获取高四位 */
        uint8_t Ldata = asciihexTohex(ahdata[i+1]);    /* 获取低四位 */
        hdata[j] = (Hdata << 4) | Ldata;
    }
}

/*
 * LENID 表示 INFO 项的 ASCII 码字节数，当 LENID＝0 时，INFO 为空，即无该项。
 * 
*/
uint16_t get_Length_Format(uint16_t lenid)
{
    if(lenid == 0)
        return 0;
    
    uint8_t lchksum = 0;
    uint16_t length = 0;
    
    uint8_t d3 = (lenid >> 8) & 0x0f;
    uint8_t d2 = (lenid >> 4) & 0x0f;
    uint8_t d1 = lenid & 0x0f;
    
    lchksum = ( ~((d3 + d2 + d1) % 16) + 1) & 0x0f;
    length = (lchksum << 12) | lenid;
    
    return length;
}

/* 计算CHKSUM (传入的是ASCII码的十六进制 )*/
uint16_t get_Chksum_Format(uint8_t *data,uint16_t size)
{
    uint16_t sum = 0;
    uint16_t chksum = 0;
    
    for(uint16_t i = 0;i < size;i++)
    {
        sum += data[i];
    }
    chksum = ~(sum % 65535) + 1;
    
    return chksum;
}


/* 组包 */
uint8_t BmsPackData(pylon_info *pData)
{
    uint16_t chksum = 0;
    //十六进制缓冲区
    uint8_t buff[128] = {0};
    
    //最终发送（组包）数据长度
    pData->frame_len = 2*(8 + pData->lenid/2) + 2;
    
    memset(pData->frame,0,pData->frame_len);
    
    pData->frame[0] = pData->soi;
    pData->frame[pData->frame_len - 1] = pData->eoi;
    buff[0] = pData->ver;
    buff[1] = pData->adr;
    buff[2] = pData->cid1;
    buff[3] = pData->cid2;
    uint16_t length = get_Length_Format(pData->lenid);
    buff[4] = (length >> 8) & 0xFF;
    buff[5] = length & 0xFF;
    if(length != 0)
    {
        for(uint8_t i = 0;i < pData->lenid/2;i++)
            buff[6+i] = pData->info[i];
    }
    
    hex_to_asciihex(buff,6 + pData->lenid/2,&pData->frame[1]);
    
    chksum = get_Chksum_Format(&pData->frame[1],2 * (6 + pData->lenid/2));

    buff[6+pData->lenid] = (chksum >> 8) & 0xFF;
    buff[7+pData->lenid] = chksum & 0xFF;
    hex_to_asciihex(&buff[6+pData->lenid],2,&pData->frame[2 * (6 + pData->lenid/2) + 1]);
    
    UARTX_Debug(UART4,"--------------------------------------------------------\r\n:");
    UARTX_Debug(UART4,"BmsPackData:");
    for(uint8_t i = 0;i < pData->frame_len;i++)
        UARTX_Debug(UART4,"%X ",pData->frame[i]);
    UARTX_Debug(UART4,"\n");
    UARTX_Debug(UART4,"--------------------------------------------------------\r\n:");
    
    //delay_1ms(10);
    UARTX_DMA_Send(USART2,pData->frame,pData->frame_len);

    return 0;
}


/* 解包数据 */
uint8_t BmsParseData(pylon_info *pData)
{
    /* 除SOI和EOI的长度 */
    uint16_t size = pData->frame_len - 2;
    uint16_t hsize = size / 2;
    /* 除SOI和EOI的 16进制数据的长度 */
    uint8_t hbuff[128];
    
//    UARTX_Debug(UART4,"BmsParseData: ");
//    for(uint16_t i = 0; i < pData->frame_len;i++)
//        UARTX_Debug(UART4," %#X ",pData->frame[i]);
//    UARTX_Debug(UART4,"\n");
    
    pData->soi = pData->frame[0];
    pData->eoi = pData->frame[pData->frame_len-1];
    
    /* 帧头/尾 格式不对 */
    if((pData->soi != PROTOCOL_SOI) || (pData->eoi != PROTOCOL_EOI))
    {
        UARTX_Debug(UART4,"SOI/EOI ERR SOI = %#X,EOI = %#X \n",pData->soi,pData->eoi);
        return 1;
    }

    //UARTX_Debug(UART4,"\r\n frame_len = %d \n",pData->frame_len);
    
    memset(hbuff,0,sizeof(hbuff));
    /* 检验 SHKSUM */
    uint16_t chksum = get_Chksum_Format(&pData->frame[1],pData->frame_len - 6);
    /* 将SOI，EOI除外的所有数据转换为HEX  */
    asciihex_to_hex(&pData->frame[1],size,hbuff);
//    for(uint8_t i = 0;i < hsize;i++)
//        UARTX_Debug(UART4,"buff[%d] = %#X ",i,hbuff[i]);
//    UARTX_Debug(UART4,"\r\n");
//    UARTX_Debug(UART4,"hsize = %d,schksum1 = %#X ,schksum2 = %#X \n",hsize,hbuff[hsize - 2],hbuff[hsize - 1]);
    if(chksum != ((hbuff[hsize - 2] << 8) | hbuff[hsize - 1]))
    {
        UARTX_Debug(UART4,"CHKSUM ERR chksum = %#X ,schksum = %#X \n",chksum,((hbuff[hsize - 2]<<8) | hbuff[hsize - 1]));
        return 2;
    }
    
    /* 软件版本 */
    pData->ver = hbuff[0];
    if(pData->ver != PROTOCOL_VER)
    {
        UARTX_Debug(UART4,"VER ERR VER = %#X \n",pData->ver);
        return 3;
    }
    
    /* 设备地址 */
    pData->adr = hbuff[1];
    if(pData->adr != BMS_ADDR)
    {
        UARTX_Debug(UART4,"ADR ERR ADR = %#X \n",pData->adr);
        return 4;
    }
    
    /* cid1 和 cid2 */
    pData->cid1 = hbuff[2];  
    pData->cid2 = hbuff[3];
    
    if(pData->cid2 != CID2_RESPONSE_NORMAL)
    {
        UARTX_Debug(UART4,"cid2 = %#X \n",pData->cid2);
        return 5;
    }
    
    
    /* INFO数据长度 */
    pData->lenid = ((hbuff[4]<<8 | hbuff[5]) & 0xFFF)/2;
    if(hsize != 8 + pData->lenid)
    {
        UARTX_Debug(UART4,"LENID ERR ,hsize = %d,lenid = %d \n",hsize,pData->lenid);
        return 6;
    }
    for(uint16_t i = 0;i < pData->lenid;i++)
    {
        pData->info[i] = hbuff[6+i];
    }
    
    
    
//    UARTX_Debug(UART4,"HData: ");
//    for(uint16_t i = 0; i < hsize;i++)
//        UARTX_Debug(UART4," %#X ",hbuff[i]);
//    UARTX_Debug(UART4,"\n");
    
    UARTX_Debug(UART4,"Data len = %d,INFO: ",pData->lenid);
    for(uint16_t i = 0; i < pData->lenid;i++)
        UARTX_Debug(UART4," %#X ",pData->info[i]);
    UARTX_Debug(UART4,"\r\n");

    return 0;
}

uint8_t sendCmd = 0;
/* 获取电池组系统基本信息 */
void get_bms_info(BMS_SendCmd_t sendcmd)
{
    pylon_info bmsInfo = 
    {
        .soi = PROTOCOL_SOI,
        .ver = PROTOCOL_VER,
        .adr = BMS_ADDR,
        .cid1 = CID1_BATTERY_DATA,
        .cid2 = sendcmd.cmd,
        .lenid = sendcmd.datalen,
        .eoi = PROTOCOL_EOI,
    };
    sendCmd = sendcmd.cmd;
    for(uint8_t i = 0; i < sendcmd.datalen;i++)
        bmsInfo.info[i] = sendcmd.data[i];
    BmsPackData(&bmsInfo);
}

pylon_info pdata = {0};
dev_info BMSInfo = {0};
dev_alarm_t bms_alarm_info;
dev_protection_t bms_prot_info;
dev_chDis_t bms_chDis_info;

void get_bmsDev_info(pylon_info *pData)
{
    uint8_t Index = 0;
    switch (sendCmd)
    {

        case CID2_GET_MANUFACTURER_INFO:
            memset(BMSInfo.devName,'\0',17);
            memset(BMSInfo.manuName,'\0',21);
            memcpy(BMSInfo.devName,&pData->info[0],10);    /* 主机设备名称 */
            BMSInfo.softVersion = (pData->info[10] << 8) | pData->info[11];    /* 主机软件版本 */
            memcpy(BMSInfo.manuName,&pData->info[12],20);  /* 主机厂商名称 */
            BMSCmdStep = 1;
            UARTX_Debug(UART4,"devName = %s \n",BMSInfo.devName);
            UARTX_Debug(UART4,"manuName = %s \n",BMSInfo.manuName);
            UARTX_Debug(UART4,"softVersion = %#x \n",BMSInfo.softVersion);
        break;
        
        case CID2_GET_ANALOG_VALUE: //1
            BMSInfo.infoFlag = pData->info[0];
            BMSInfo.cmdValue = pData->info[1];
            BMSInfo.cellNum = pData->info[2];
            
            Index = 3; /* 下一个数据的位置 */
            for(uint8_t i = 0; i < BMSInfo.cellNum;i++)
                BMSInfo.cellVolt[i] = pData->info[Index + 2*i] << 8 | pData->info[Index + 1 + 2*i];
            Index += 2 * BMSInfo.cellNum;
            BMSInfo.tempNum = pData->info[Index];
            Index += 1;
            BMSInfo.tempBms = ((pData->info[Index]) << 8 | pData->info[Index + 1]) - 2731 + 10;
            Index += 2;
            for(uint8_t i = 0; i < BMSInfo.tempNum-1;i++)
                BMSInfo.cellTemp[i] = ((pData->info[Index + 2*i]) << 8 | pData->info[Index + 1 + 2*i]) - 2731 + 1;
            Index += 2 * (BMSInfo.tempNum - 1) ;
            BMSInfo.current = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.totalVolt = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.remainCap = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.userDefNum = pData->info[Index];
            Index += 1;
            BMSInfo.totalCap = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.cycleNum = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.remainCap1 = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.totalCap1 = pData->info[Index] << 8 | pData->info[Index + 1];
            
            BMSRunOptionStep = 1;
            
            UARTX_Debug(UART4,"infoFlag = %#X \n",BMSInfo.infoFlag);
            UARTX_Debug(UART4,"cmdValue = %#X \n",BMSInfo.cmdValue);
            UARTX_Debug(UART4,"cellNum = %#X \n",BMSInfo.cellNum);
            for(uint8_t i = 0; i < BMSInfo.cellNum;i++)
                UARTX_Debug(UART4,"cellVolt[%d] = %d\n",i,BMSInfo.cellVolt[i]);
            UARTX_Debug(UART4,"tempNum = %#X \n",BMSInfo.tempNum);
            UARTX_Debug(UART4,"tempBms = %d\n",BMSInfo.tempBms);
            for(uint8_t i = 0; i < BMSInfo.tempNum-1;i++)
                UARTX_Debug(UART4,"cellTemp[%d] = %d\n",i,BMSInfo.cellTemp[i]);
            UARTX_Debug(UART4,"current = %d \n",BMSInfo.current);
            UARTX_Debug(UART4,"totalVolt = %d \n",BMSInfo.totalVolt);
            UARTX_Debug(UART4,"remainCap = %d \n",BMSInfo.remainCap);
            UARTX_Debug(UART4,"userDefNum = %d \n",BMSInfo.userDefNum);
            UARTX_Debug(UART4,"totalCap = %d \n",BMSInfo.totalCap);
            UARTX_Debug(UART4,"cycleNum = %d \n",BMSInfo.cycleNum);
            UARTX_Debug(UART4,"remainCap1 = %d \n",BMSInfo.remainCap1);
            UARTX_Debug(UART4,"totalCap1 = %d \n",BMSInfo.totalCap1);
        break;
        
        case CID2_GET_SYSTEM_PARAMETER: //1
            
            BMSInfo.infoFlag = pData->info[0];
            Index = 1;
            BMSInfo.cellHighVoltLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.cellLowVoltLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.cellUnderVoltLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.chargHightTempLimit = (pData->info[Index] << 8 | pData->info[Index + 1]) - 2731 + 1;
            Index += 2;
            BMSInfo.chargLowTempLimit = (pData->info[Index] << 8 | pData->info[Index + 1]) - 2731 + 1;
            Index += 2;
            BMSInfo.chargCurrLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.hightVoltLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.lowVoltLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.underVoltLimit = pData->info[Index] << 8 | pData->info[Index + 1];
            Index += 2;
            BMSInfo.dischargHightTempLimit = (pData->info[Index] << 8 | pData->info[Index + 1]) - 2731 + 1;
            Index += 2;
            BMSInfo.dischargLowTempLimit = (pData->info[Index] << 8 | pData->info[Index + 1]) - 2731 + 1;
            Index += 2;
            BMSInfo.dischargCurrLimit = pData->info[Index] << 8 | pData->info[Index + 1];

            BMSRunOptionStep = 2;
            
            UARTX_Debug(UART4,"infoFlag = %#X \n",BMSInfo.infoFlag);
            UARTX_Debug(UART4,"cellHighVoltLimit = %d \n",BMSInfo.cellHighVoltLimit);
            UARTX_Debug(UART4,"cellLowVoltLimit = %d \n",BMSInfo.cellLowVoltLimit);
            UARTX_Debug(UART4,"cellUnderVoltLimit = %d \n",BMSInfo.cellUnderVoltLimit);
            UARTX_Debug(UART4,"chargHightTempLimit = %d \n",BMSInfo.chargHightTempLimit);
            UARTX_Debug(UART4,"chargLowTempLimit = %d \n",BMSInfo.chargLowTempLimit);
            UARTX_Debug(UART4,"chargCurrLimit = %d \n",BMSInfo.chargCurrLimit);
            UARTX_Debug(UART4,"hightVoltLimit = %d \n",BMSInfo.hightVoltLimit);
            UARTX_Debug(UART4,"lowVoltLimit = %d \n",BMSInfo.lowVoltLimit);
            UARTX_Debug(UART4,"underVoltLimit = %d \n",BMSInfo.underVoltLimit);
            UARTX_Debug(UART4,"dischargHightTempLimit = %d \n",BMSInfo.dischargHightTempLimit);
            UARTX_Debug(UART4,"dischargLowTempLimit = %d \n",BMSInfo.dischargLowTempLimit);
            UARTX_Debug(UART4,"dischargCurrLimit = %d \n",BMSInfo.dischargCurrLimit);
        break;
        
        case CID2_GET_ALARM_INFO:   //1
            BMSInfo.dataFlag = pData->info[0];
            BMSInfo.cmdValue = pData->info[1];
            BMSInfo.aCellNum = pData->info[2];
            Index = 3;
            for(uint8_t i = 0; i < BMSInfo.aCellNum;i++)
                BMSInfo.aCellVolt[i] = pData->info[Index + i];
            Index += BMSInfo.aCellNum;
            BMSInfo.aTempNum = pData->info[Index];
            Index += 1;
            BMSInfo.aTempBms = pData->info[Index];
            Index += 1;
            for(uint8_t i = 0; i < BMSInfo.aTempNum-1;i++)
                BMSInfo.aCellTemp[i] = pData->info[Index + i];
            Index += BMSInfo.aTempNum;
            BMSInfo.aMosfetTemp = pData->info[Index];
            Index += 1;
            BMSInfo.aChargeCurr = pData->info[Index];
            Index += 1;
            BMSInfo.aTotalVolt = pData->info[Index];
            Index += 1;
            BMSInfo.aDischargeCurr = pData->info[Index];
            Index += 1;
            BMSInfo.aStatus1 = pData->info[Index];
            Index += 1;
            BMSInfo.aStatus2 = pData->info[Index];
            Index += 1;
            BMSInfo.aStatus3 = pData->info[Index];
            Index += 1;
            BMSInfo.aStatus1 = pData->info[Index];
            Index += 1;
            BMSInfo.aStatus5 = pData->info[Index];
            Index += 1;
            
            UARTX_Debug(UART4,"dataFlag = %#X \n",BMSInfo.dataFlag);
            UARTX_Debug(UART4,"cmdValue = %#X \n",BMSInfo.cmdValue);
            UARTX_Debug(UART4,"aCellNum = %#X \n",BMSInfo.aCellNum);
            for(uint8_t i = 0; i < BMSInfo.aCellNum;i++)
                UARTX_Debug(UART4,"aCellVolt[%d] = %#X \n",i,BMSInfo.aCellVolt[i]);
            UARTX_Debug(UART4,"aTempNum = %#X \n",BMSInfo.aTempNum);
            UARTX_Debug(UART4,"aTempBms = %#X \n",BMSInfo.aTempBms);
            for(uint8_t i = 0; i < BMSInfo.aTempNum-1;i++)
                UARTX_Debug(UART4,"aCellTemp[%d] = %#X \n",i,BMSInfo.aCellTemp[i]);
            UARTX_Debug(UART4,"aMosfetTemp = %#X \n",BMSInfo.aMosfetTemp);
            UARTX_Debug(UART4,"aChargeCurr = %#X \n",BMSInfo.aChargeCurr);
            UARTX_Debug(UART4,"aTotalVolt = %#X \n",BMSInfo.aTotalVolt);
            UARTX_Debug(UART4,"aDischargeCurr = %#X \n",BMSInfo.aDischargeCurr);
            UARTX_Debug(UART4,"aStatus1 = %#X \n",BMSInfo.aStatus1);
            UARTX_Debug(UART4,"aStatus2 = %#X \n",BMSInfo.aStatus2);
            UARTX_Debug(UART4,"aStatus3 = %#X \n",BMSInfo.aStatus3);
            UARTX_Debug(UART4,"aStatus4 = %#X \n",BMSInfo.aStatus4);
            UARTX_Debug(UART4,"aStatus5 = %#X \n",BMSInfo.aStatus5);
        break;
        
//        case CID2_GET_CHAGE_AND_DISCHAGE_INFO:  //CID2_GET_SYSTEM_CHAGE_AND_DISCHAGE_INFO
//            BMSInfo.cmdValue = pData->info[0];
//            BMSInfo.chargeVoltLimit = (pData->info[1] << 8) | pData->info[2];            /* 充电电压上限 */
//            BMSInfo.dischargeVoltLimit = (pData->info[3] << 8) | pData->info[4];         /* 放电电压下限 */
//            BMSInfo.chargeCurrtLimit = (pData->info[5] << 8) | pData->info[6];            /* 最大充电电流 */
//            BMSInfo.dischargeCurrtLimit = (pData->info[7] << 8) | pData->info[8];         /* 最大放电电流 */
//            BMSInfo.dis_chargeStatus = pData->info[9];                               /* 充放电状态 */
//            
//            UARTX_Debug(UART4,"cmdValue = %#X \n",BMSInfo.cmdValue);
//            UARTX_Debug(UART4,"chargeVoltLimit = %d \n",BMSInfo.chargeVoltLimit);
//            UARTX_Debug(UART4,"dischargeVoltLimit = %d \n",BMSInfo.dischargeVoltLimit);
//            UARTX_Debug(UART4,"chargeCurrtLimit = %d \n",BMSInfo.chargeCurrtLimit);
//            UARTX_Debug(UART4,"dischargeCurrtLimit = %d \n",BMSInfo.dischargeCurrtLimit);
//            UARTX_Debug(UART4,"dis_chargeStatus = 0X%2X \n",BMSInfo.dis_chargeStatus);
//        break;
        
        case CID2_GET_FIRMWARE_INFO:
            BMSInfo.cmdValue = pData->info[0];
            BMSInfo.manuVersion = pData->info[1] << 8 | pData->info[2];
            BMSInfo.mainSoftVersion = pData->info[3] << 16 | pData->info[4] << 8 | pData->info[5];
            
            BMSCmdStep = 3;
            UARTX_Debug(UART4,"cmdValue = %#X \n",BMSInfo.cmdValue);
            
            UARTX_Debug(UART4,"manuVersion: %#X \n",BMSInfo.manuVersion);
            UARTX_Debug(UART4,"mainSoftVersion: %#X \n",BMSInfo.mainSoftVersion);
        break;
        
        case CID2_GET_SN_NUMBER_BATTERY:
            BMSInfo.cmdValue = pData->info[0];
            memset(BMSInfo.devSNNum,'\0',17);
            for(uint8_t i = 0; i < 16;i++)
                BMSInfo.devSNNum[i] = pData->info[1+i];
            
            BMSCmdStep = 2;
            UARTX_Debug(UART4,"cmdValue = %#X \n",BMSInfo.cmdValue);
            UARTX_Debug(UART4,"SN: %s \n",BMSInfo.devSNNum);
        break;

        case CID2_GET_SYSTEM_BASE_INFO:
            memset(BMSInfo.devName,'\0',11);
            memset(BMSInfo.bat1Num,'\0',17);
            memset(BMSInfo.bat2Num,'\0',17);
            memcpy(BMSInfo.devName,&pData->info[0],10);    /* 主机设备名称 */
            memcpy(BMSInfo.manuName,&pData->info[10],20);  /* 主机厂商名称 */
            BMSInfo.softVersion = (pData->info[30] << 8) | pData->info[31];    /* 主机软件版本 */
            BMSInfo.batCnt = pData->info[32];              /* 电池数量 */
            memcpy(BMSInfo.bat1Num,&pData->info[33],16);   /* 电池1的条形码 */
            memcpy(BMSInfo.bat2Num,&pData->info[49],16);   /* 电池2的条形码 */
            
            BMSCmdStep = 4;
        
            UARTX_Debug(UART4,"devName = %s \n",BMSInfo.devName);
            UARTX_Debug(UART4,"manuName = %s \n",BMSInfo.manuName);
            UARTX_Debug(UART4,"softVersion = %#x \n",BMSInfo.softVersion);
            UARTX_Debug(UART4,"batCnt = %#X \n",BMSInfo.batCnt);
            UARTX_Debug(UART4,"bat1Num = %s \n",BMSInfo.bat1Num);
            UARTX_Debug(UART4,"bat2Num = %s \n",BMSInfo.bat2Num);
        break;
        
        case CID2_GET_SYSTEM_ANALOG_DATA:   //1
            
            BMSInfo.volt = (pData->info[0] << 8) | pData->info[1];                 /* 电池组系统总平均电压 */
            BMSInfo.curr = (pData->info[2] << 8) | pData->info[3];                 /* 电池组系统总电流 */
            BMSInfo.soc = pData->info[4];                                           /* 电池组系统SOC */
            BMSInfo.cycleCnt = (pData->info[5] << 8) | pData->info[6];             /* 平均循环次数 */
            BMSInfo.cycleCntMax = (pData->info[7] << 8) | pData->info[8];          /* 最大循环次数 */
            BMSInfo.soh = pData->info[9];                    /* 平均SOH */
            BMSInfo.sohMin = pData->info[10];                 /* 最小SOH */
            BMSInfo.voltCellMax = (pData->info[11] << 8) | pData->info[12];           /* 单芯最高电压 */
            BMSInfo.voltCellMaxNum = (pData->info[13] << 8) | pData->info[14];        /* 单芯最高电压所在模块 */
            BMSInfo.voltCellMin = (pData->info[15] << 8) | pData->info[16];           /* 单芯最低电压 */
            BMSInfo.voltCellMinNum = (pData->info[17] << 8) | pData->info[18];        /* 单芯最低电压所在模块 */
            BMSInfo.tempCell = ((pData->info[19] << 8) | pData->info[20]) - 2731 + 1;              /* 单芯平均温度 */
            BMSInfo.tempCellMax = ((pData->info[21] << 8) | pData->info[22]) - 2731 + 1;           /* 单芯最高温度 */
            BMSInfo.tempCellMaxNum = (pData->info[23] << 8) | pData->info[24];        /* 单芯最高温度所在模块 */
            BMSInfo.tempCellMin = ((pData->info[25] << 8) | pData->info[26]) - 2731 + 1;           /* 单芯最低温度 */
            BMSInfo.tempCellMinNum = (pData->info[27] << 8) | pData->info[28];        /* 单芯最低温度所在模块 */
            BMSInfo.tempMosfet = ((pData->info[29] << 8) | pData->info[30]) - 2731 + 1;            /* MOSFET平均温度 */
            BMSInfo.tempMosfetMax = ((pData->info[31] << 8) | pData->info[32]) - 2731 + 1;         /* MOSFET最高温度 */
            BMSInfo.tempMosfetMaxNum = (pData->info[33] << 8) | pData->info[34];      /* MOSFET最高温度所在模块 */
            BMSInfo.tempMosfetMin = ((pData->info[35] << 8) | pData->info[36]) - 2731 + 1;         /* MOSFET最低温度 */
            BMSInfo.tempMosfetMinNum = (pData->info[37] << 8) | pData->info[38];      /* MOSFET最低温度所在模块 */
            BMSInfo.bmsTemp = ((pData->info[39] << 8) | pData->info[40]) - 2731 + 1;                  /* BMS平均温度 */
            BMSInfo.bmsTempMax = ((pData->info[41] << 8) | pData->info[42]) - 2731 + 1;               /* BMS最高温度 */
            BMSInfo.bmsTempMaxNum = (pData->info[43] << 8) | pData->info[44];            /* BMS最高温度所在模块 */
            BMSInfo.bmsTempMin = ((pData->info[45] << 8) | pData->info[46]) - 2731 + 1;               /* BMS最低温度 */
            BMSInfo.bmsTempMinNum = (pData->info[47] << 8) | pData->info[48];            /* BMS最低温度所在模块 */
            
            UARTX_Debug(UART4,"volt = %d mV \n",BMSInfo.volt);
            UARTX_Debug(UART4,"curr = %d mA \n",BMSInfo.curr);
            UARTX_Debug(UART4,"soc = %d  \n",BMSInfo.soc);
            UARTX_Debug(UART4,"cycleCnt = %d  \n",BMSInfo.cycleCnt);
            UARTX_Debug(UART4,"cycleCntMax = %d  \n",BMSInfo.cycleCntMax);
            UARTX_Debug(UART4,"soh = %d  \n",BMSInfo.soh);
            UARTX_Debug(UART4,"sohMin = %d  \n",BMSInfo.sohMin);
            UARTX_Debug(UART4,"voltCellMax = %d mV \n",BMSInfo.voltCellMax);
            UARTX_Debug(UART4,"voltCellMaxNum = %d \n",BMSInfo.voltCellMaxNum);
            UARTX_Debug(UART4,"voltCellMin = %d mV \n",BMSInfo.voltCellMin);
            UARTX_Debug(UART4,"voltCellMinNum = %d \n",BMSInfo.voltCellMinNum);
            UARTX_Debug(UART4,"tempCell = %d ℃ \n",BMSInfo.tempCell);
            UARTX_Debug(UART4,"tempCellMax = %d ℃ \n",BMSInfo.tempCellMax);
            UARTX_Debug(UART4,"tempCellMaxNum = %d  \n",BMSInfo.tempCellMaxNum);
            UARTX_Debug(UART4,"tempCellMin = %d ℃ \n",BMSInfo.tempCellMin);
            UARTX_Debug(UART4,"tempCellMinNum = %d  \n",BMSInfo.tempCellMinNum);
            UARTX_Debug(UART4,"tempMosfet = %d ℃\n",BMSInfo.tempMosfet);
            UARTX_Debug(UART4,"tempMosfetMax = %d ℃ \n",BMSInfo.tempMosfetMax);
            UARTX_Debug(UART4,"tempMosfetMaxNum = %d \n",BMSInfo.tempMosfetMaxNum);
            UARTX_Debug(UART4,"tempMosfetMin = %d ℃ \n",BMSInfo.tempMosfetMin);
            UARTX_Debug(UART4,"tempMosfetMinNum = %d \n",BMSInfo.tempMosfetMinNum);
            UARTX_Debug(UART4,"bmsTtemp = %d ℃\n",BMSInfo.bmsTemp);
            UARTX_Debug(UART4,"bmsTempMax = %d ℃ \n",BMSInfo.bmsTempMax);
            UARTX_Debug(UART4,"bmsTempMaxNum = %d \n",BMSInfo.bmsTempMaxNum);
            UARTX_Debug(UART4,"bmsTempMin = %d ℃ \n",BMSInfo.bmsTempMin);
            UARTX_Debug(UART4,"bmsTempMinNum = %d \n",BMSInfo.bmsTempMinNum);
        break;
        
        case CID2_GET_SYSTEM_ALARM_INFO:    //1
            BMSInfo.alarmStatus1 = pData->info[0];             /* 系统告警状态1 */
            BMSInfo.alarmStatus2 = pData->info[1];             /* 系统告警状态1 */
            BMSInfo.protectionStatus1 = pData->info[2];        /* 系统保护状态1 */
            BMSInfo.protectionStatus2 = pData->info[3];        /* 系统保护状态1 */
            UARTX_Debug(UART4,"alarmStatus1 = 0X%2X \n",BMSInfo.alarmStatus1);
            UARTX_Debug(UART4,"alarmStatus2 = 0X%2X \n",BMSInfo.alarmStatus2);
            UARTX_Debug(UART4,"protectionStatus1 = 0X%2X \n",BMSInfo.protectionStatus1);
            UARTX_Debug(UART4,"protectionStatus2 = 0X%2X \n",BMSInfo.protectionStatus2);
        
//            bms_alarm_info.a_volt_max = (BMSInfo.alarmStatus1 >> 7) & 0x1;        /* 模块总压高 */
//            bms_alarm_info.a_volt_min = (BMSInfo.alarmStatus1 >> 6) & 0X1;        /* 模块总压低 */
//            bms_alarm_info.a_cvolt_max = (BMSInfo.alarmStatus1 >>5) & 0X1;       /* 单芯电压高 */
//            bms_alarm_info.a_cvolt_min = (BMSInfo.alarmStatus1 >> 4) & 0X1;       /* 单芯电压低 */
//            bms_alarm_info.a_ctemp_max = (BMSInfo.alarmStatus1 >> 3) & 0X1;       /* 单芯温度高 */
//            bms_alarm_info.a_ctemp_min = (BMSInfo.alarmStatus1 >> 2) & 0X1;       /* 单芯温度低 */
//            bms_alarm_info.a_mosfet_max = (BMSInfo.alarmStatus1 >> 1) & 0X1;      /* MOSFET 高温 */
//            bms_alarm_info.a_cvolt_coh = (BMSInfo.alarmStatus1 >> 0) & 0X1;       /* 单芯电压一致性告警 */
//            bms_alarm_info.a_ctemp_coh = (BMSInfo.alarmStatus2 >> 7) & 0X1;       /* 单芯温度一致性告警 */
//            bms_alarm_info.a_chCurr_max = (BMSInfo.alarmStatus2 >> 6) & 0X1;      /* 充电过流 */
//            bms_alarm_info.a_disCurr_max = (BMSInfo.alarmStatus2 >> 5) & 0X1;     /* 放电过流 */
//            bms_alarm_info.a_comm_err = (BMSInfo.alarmStatus2 >> 4) & 0X1;        /* 内部通信错误 */
//        
//            bms_prot_info.p_volt_max = (BMSInfo.protectionStatus1 >> 7) & 0X1;        /* 模块总压高 */
//            bms_prot_info.p_volt_min = (BMSInfo.protectionStatus1 >> 6) & 0X1;        /* 模块总压低 */
//            bms_prot_info.p_cvolt_max = (BMSInfo.protectionStatus1 >> 5) & 0X1;       /* 单芯电压高 */
//            bms_prot_info.p_cvolt_min = (BMSInfo.protectionStatus1 >> 4) & 0X1;       /* 单芯电压低 */
//            bms_prot_info.p_ctemp_max = (BMSInfo.protectionStatus1 >> 3) & 0X1;       /* 单芯温度高 */
//            bms_prot_info.p_ctemp_min = (BMSInfo.protectionStatus1 >> 2) & 0X1;       /* 单芯温度低 */
//            bms_prot_info.p_mosfet_max = (BMSInfo.protectionStatus1 >> 1) & 0X1;      /* MOSFET 高温 */
//            bms_prot_info.p_chCurr_max = (BMSInfo.protectionStatus2 >> 6) & 0X1;      /* 充电过流 */
//            bms_prot_info.p_disCurr_max = (BMSInfo.protectionStatus2 >> 5) & 0X1;     /* 放电过流 */
//            bms_prot_info.p_sys_err = (BMSInfo.protectionStatus2 >> 3) & 0X1;         /* 系统故障 */
    
        break;
        
        case CID2_GET_SYSTEM_CHAGE_AND_DISCHAGE_INFO:
            BMSInfo.chargeVoltLimit = (pData->info[0] << 8) | pData->info[1];            /* 充电电压上限 */
            BMSInfo.dischargeVoltLimit = (pData->info[2] << 8) | pData->info[3];         /* 放电电压下限 */
            BMSInfo.chargeCurrtLimit = (pData->info[4] << 8) | pData->info[5];            /* 最大充电电流 */
            BMSInfo.dischargeCurrtLimit = (pData->info[6] << 8) | pData->info[7];         /* 最大放电电流 */
            BMSInfo.dis_chargeStatus = pData->info[8];                               /* 充放电状态 */
            UARTX_Debug(UART4,"chargeVoltLimit = %d \n",BMSInfo.chargeVoltLimit);
            UARTX_Debug(UART4,"dischargeVoltLimit = %d \n",BMSInfo.dischargeVoltLimit);
            UARTX_Debug(UART4,"chargeCurrtLimit = %d \n",BMSInfo.chargeCurrtLimit);
            UARTX_Debug(UART4,"dischargeCurrtLimit = %d \n",BMSInfo.dischargeCurrtLimit);
            UARTX_Debug(UART4,"dis_chargeStatus = 0X%2X \n",BMSInfo.dis_chargeStatus);
//            bms_chDis_info.charge_en =  (BMSInfo.dis_chargeStatus >> 7) & 0X1;        /* 充电使能 */
//            bms_chDis_info.discharge_en =  (BMSInfo.dis_chargeStatus >> 6) & 0X1;      /* 放电使能 */
//            bms_chDis_info.charge_force =  (BMSInfo.dis_chargeStatus >> 5) & 0X1;     /* 强充,立即充 */
//            bms_chDis_info.charge_full = (BMSInfo.dis_chargeStatus >> 4) & 0X1;      /* 满充请求 */
        break;
    }
}



//BMS协议初始化
uint8_t BmsProtocolInit(void)
{
    /*
     ***************************************************************************
     * 初始化硬件
     * 例如上图使用串口与485芯片相连，则此步骤主要为串口初始化
     * 主要流程为串口时钟初始化、串口配置、串口中断配置等
     * 由于不同项目使用的单片机、硬件外设及连接不同，所以这里不对硬件层初始化进行举例
     ***************************************************************************
     */
    RS485_CHX_Init(2,9600);
    
    return SUCCESS;
}


uint8_t Write_BMS_Data(uint16_t regAddr,uint8_t regNum)
{
    uint8_t cnt = 0;
    uint8_t pDataStatus = 0;
    stc_modbus pdata = 
    {
        .dev_addr = DEV_ADDRESS,
        .function = READ_HOLD_REG,
        .reg_addr = regAddr,
        .reg_num = regNum,
        .byte_num = regNum * 2,
    };
    
    UARTX_Debug(UART4,"BMS regAddr = %#X ,regNum = %d\r\n",regAddr,regNum);
    switch (regAddr)
    {
        case 0x304A:
        
            cnt = 0;
            pdata.data[cnt] = BMSInfo.alarmStatus1;
            pdata.data[cnt+1] = BMSInfo.alarmStatus2;
            cnt = 2;
            pdata.data[cnt] = BMSInfo.protectionStatus1;
            pdata.data[cnt+1] = BMSInfo.protectionStatus2;
            pDataStatus = 1;
        break;
        
        case 0x315D:
        
            cnt = 0;
            pdata.data[cnt] = BMSInfo.aStatus1;
            pdata.data[cnt+1] = BMSInfo.aStatus2;
            cnt = 2;
            pdata.data[cnt] = 0;
            pdata.data[cnt+1] = BMSInfo.aStatus3;
            cnt = 4;
            pdata.data[cnt] = BMSInfo.aStatus4;
            pdata.data[cnt+1] = BMSInfo.aStatus5;
        
            pDataStatus = 1;
        break;
        
        case 0x3030:
            cnt = 0;
            pdata.data[cnt] = (BMSInfo.volt >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.volt & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (BMSInfo.curr >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.curr;
            cnt = 4;
            pdata.data[cnt] = (BMSInfo.soc >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.soc;
            cnt = 6;
            pdata.data[cnt] = (BMSInfo.cycleCnt >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cycleCnt;
            cnt = 8;
            pdata.data[cnt] = (BMSInfo.cycleCntMax >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cycleCntMax;
            cnt = 10;
            pdata.data[cnt] = (BMSInfo.soh >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.soh;
            cnt = 12;
            pdata.data[cnt] = (BMSInfo.sohMin >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.sohMin;
            cnt = 14;
            pdata.data[cnt] = (BMSInfo.voltCellMax >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.voltCellMax;
            cnt = 16;
            pdata.data[cnt] = (BMSInfo.voltCellMaxNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.voltCellMaxNum;
            cnt = 18;
            pdata.data[cnt] = (BMSInfo.voltCellMin >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.voltCellMin;
            cnt = 20;
            pdata.data[cnt] = (BMSInfo.voltCellMinNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.voltCellMinNum;
            cnt = 22;
            pdata.data[cnt] = (BMSInfo.tempCell >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempCell;
            cnt = 24;
            pdata.data[cnt] = (BMSInfo.tempCellMax >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempCellMax;
            cnt = 26;
            pdata.data[cnt] = (BMSInfo.tempCellMaxNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempCellMaxNum;
            cnt = 28;
            pdata.data[cnt] = (BMSInfo.tempCellMin >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempCellMin;
            cnt = 30;
            pdata.data[cnt] = (BMSInfo.tempCellMinNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempCellMinNum;
            cnt = 32;
            pdata.data[cnt] = (BMSInfo.tempMosfet >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempMosfet;
            cnt = 34;
            pdata.data[cnt] = (BMSInfo.tempMosfetMax >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempMosfetMax;
            cnt = 36;
            pdata.data[cnt] = (BMSInfo.tempMosfetMaxNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempMosfetMaxNum;
            cnt = 38;
            pdata.data[cnt] = (BMSInfo.tempMosfetMin >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempMosfetMin;
            
            pDataStatus = 1;
        break;
        
        case 0x3044:
            cnt = 0;
            pdata.data[cnt] = (BMSInfo.tempMosfetMinNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempMosfetMinNum & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (BMSInfo.bmsTemp >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.bmsTemp;
            cnt = 4;
            pdata.data[cnt] = (BMSInfo.bmsTempMax >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.bmsTempMax;
            cnt = 6;
            pdata.data[cnt] = (BMSInfo.bmsTempMaxNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.bmsTempMaxNum;
            cnt = 8;
            pdata.data[cnt] = (BMSInfo.bmsTempMin >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.bmsTempMin;
            cnt = 10;
            pdata.data[cnt] = (BMSInfo.bmsTempMinNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.bmsTempMinNum;
            
            pDataStatus = 1;
        break;
        
        case 0x3100:
            
            cnt = 0;
            pdata.data[cnt] = (BMSInfo.cellNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cellNum & 0xFF;
            
            for(uint8_t i = 0;i < 16;i++)
            {
                cnt = 2 * (i+1);
                pdata.data[cnt] = (BMSInfo.cellVolt[i] >> 8) & 0xFF;
                pdata.data[cnt+1] = BMSInfo.cellVolt[i] & 0xFF;
            }
            pDataStatus = 1;
            break;
            
         case 0x3130:
            
            cnt = 0;
            pdata.data[cnt] = (BMSInfo.cellNum >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cellNum & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (BMSInfo.tempBms >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.tempBms & 0xFF;
            for(uint8_t i = 0;i < 4;i++)
            {
                cnt = 4 + 2*i;
                pdata.data[cnt] = (BMSInfo.cellTemp[i] >> 8) & 0xFF;
                pdata.data[cnt+1] = BMSInfo.cellTemp[i] & 0xFF;
            }
            pDataStatus = 1;
            break;
            
        case 0x3140:
            cnt = 0;
            pdata.data[cnt] = (BMSInfo.current >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.current & 0xFF;
            cnt = 2;
            pdata.data[cnt] = (BMSInfo.totalCap >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.totalCap;
            cnt = 4;
            pdata.data[cnt] = (BMSInfo.remainCap >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.remainCap;
            cnt = 6;
            pdata.data[cnt] = (BMSInfo.cellHighVoltLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cellHighVoltLimit;
            cnt = 8;
            pdata.data[cnt] = (BMSInfo.cellLowVoltLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cellLowVoltLimit;
            cnt = 10;
            pdata.data[cnt] = (BMSInfo.cellUnderVoltLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.cellUnderVoltLimit;
            cnt = 12;
            pdata.data[cnt] = (BMSInfo.chargHightTempLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.chargHightTempLimit;
            cnt = 14;
            pdata.data[cnt] = (BMSInfo.chargLowTempLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.chargLowTempLimit;
            cnt = 16;
            pdata.data[cnt] = (BMSInfo.chargCurrLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.chargCurrLimit;
            cnt = 18;
            pdata.data[cnt] = (BMSInfo.hightVoltLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.hightVoltLimit;
            cnt = 20;
            pdata.data[cnt] = (BMSInfo.lowVoltLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.lowVoltLimit;
            cnt = 22;
            pdata.data[cnt] = (BMSInfo.underVoltLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.underVoltLimit;
            cnt = 24;
            pdata.data[cnt] = (BMSInfo.dischargHightTempLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.dischargHightTempLimit;
            cnt = 26;
            pdata.data[cnt] = (BMSInfo.dischargLowTempLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.dischargLowTempLimit;
            
            pDataStatus = 1;
            break;
            
        case 0x314F:
            cnt = 0;
            pdata.data[cnt] = (BMSInfo.dischargCurrLimit >> 8) & 0xFF;
            pdata.data[cnt+1] = BMSInfo.dischargCurrLimit & 0xFF;
            cnt = 2;
            pdata.data[cnt] = BMSInfo.aCellTemp[0];
            pdata.data[cnt+1] = BMSInfo.aCellTemp[1];
            cnt = 4;
            pdata.data[cnt] = BMSInfo.aCellTemp[2];
            pdata.data[cnt+1] = BMSInfo.aCellTemp[3];
            
            pDataStatus = 1;
            break;
        
        case 0x3158:
        
            cnt = 0;
            pdata.data[cnt] = BMSInfo.aTempBms;
            pdata.data[cnt+1] = BMSInfo.aMosfetTemp;
            cnt = 2;
            pdata.data[cnt] = (BMSInfo.aCellVolt[0] << 6) | (BMSInfo.aCellVolt[1] << 4) \
                              | (BMSInfo.aCellVolt[2] << 2) | (BMSInfo.aCellVolt[3]);
            pdata.data[cnt+1] = (BMSInfo.aCellVolt[4] << 6) | (BMSInfo.aCellVolt[5] << 4) \
                              | (BMSInfo.aCellVolt[6] << 2) | (BMSInfo.aCellVolt[7]);
            cnt = 4;
            pdata.data[cnt] = (BMSInfo.aCellVolt[8] << 6) | (BMSInfo.aCellVolt[9] << 4) \
                              | (BMSInfo.aCellVolt[10] << 2) | (BMSInfo.aCellVolt[11]);
            pdata.data[cnt+1] = (BMSInfo.aCellVolt[12] << 6) | (BMSInfo.aCellVolt[13] << 4) \
                              | (BMSInfo.aCellVolt[14] << 2) | (BMSInfo.aCellVolt[15]);
            cnt = 6;
            pdata.data[cnt] = BMSInfo.aChargeCurr;
            pdata.data[cnt+1] = BMSInfo.aDischargeCurr;
            cnt = 8;
            pdata.data[cnt] = 0;
            pdata.data[cnt+1] = BMSInfo.aTotalVolt;
            
            pDataStatus = 1;
            break;
        
        default:
            pDataStatus = 0;
            break;
    }
    
    
    if(pDataStatus == 0)
        return 1;
    ModbusSalvePackData(&pdata);
        
    UARTX_DMA_Send(USART0,pdata.frame,pdata.frame_len);
    
    UARTX_Debug(UART4,"BMS send len = %d ,data:",pdata.frame_len);
    for(uint8_t i = 0; i < pdata.frame_len;i++)
        UARTX_Debug(UART4,"%#X ",pdata.frame[i]);
    UARTX_Debug(UART4,"\r\n");
    
    return 0;
}

uint8_t getBMSCmmdFlag(void)
{
    UARTX_Debug(UART4,"BMS ERR = %d \r\n",BMSInfo.cmmdFault);
    if(BMSInfo.cmmdFault == 0)
        return 0;
    else
        return 1;
}

//获取充电限制功率
uint16_t getpowerChargeLimit(void)
{
    return powerChargeLimit;
}

//获取放电限制功率
uint16_t getpowerDischargeLimit(void)
{
    return powerDischargeLimit;
}


BMS_SendCmd_t SendCmd[11] = 
{
    {CID2_GET_MANUFACTURER_INFO,0,{0}},                 /* 获取厂商信息 */
    {CID2_GET_SN_NUMBER_BATTERY,0x02,{BMS_ADDR}},       /* 获取设备序列号(ADR:设备地址) */
    {CID2_GET_FIRMWARE_INFO,0x02,{BMS_ADDR}},           /* 获取软件版本 */
    {CID2_GET_SYSTEM_BASE_INFO,0x00,{0}},               /* 系统基本信息 */
    {CID2_GET_ANALOG_VALUE,0x02,{BMS_ADDR}},            /* 获取模拟量量化数据(ADR:设备地址) */
    {CID2_GET_SYSTEM_PARAMETER,0,{0}},                  /* 获取系统参数，定点数 */
    {CID2_GET_ALARM_INFO,0x02,{BMS_ADDR}},              /* 获取告警信息(ADR:设备地址) */
    {CID2_GET_CHAGE_AND_DISCHAGE_INFO,0x02,{BMS_ADDR}}, /* 获取电池充放电管理信息(ADR:设备地址) */
    {CID2_GET_SYSTEM_ANALOG_DATA,0x00,{0}},             /* 系统模拟量 */
    {CID2_GET_SYSTEM_ALARM_INFO,0x00,{0}},              /* 系统告警保护 */
    {CID2_GET_SYSTEM_CHAGE_AND_DISCHAGE_INFO,0x00,{0}}, /* 系统交互信息 */
};

int  WS_OS_Task_BMS(void * date)
{
    static uint8_t wStep = 0;
    static uint8_t errorCnt = 0;
    static uint8_t sendFlag = 0;
    
    
    
    //接收到数据，数据处理
    if(UART2_Rx_data_count != 0)
    {
        errorCnt = 0;
        BMSInfo.cmmdFault = 0;
        
        UARTX_Debug(UART4,"+++++++++++ bms read = %d +++++++++++++\r\n",UART2_Rx_data_count);

        pdata.frame_len = UART2_Rx_data_count;
        memcpy(pdata.frame,UART2_Rx_Buffer,pdata.frame_len);
        if(BmsParseData(&pdata) == 0)
        {
            sendFlag = 0;
            wStep++;

            get_bmsDev_info(&pdata);

            //BMS运行策略表赋值
            if(BMSRunOptionStep == 2)
            {
                powerChargeLimit = ((BMSInfo.chargCurrLimit * BMSInfo.totalVolt)/10000);
                powerDischargeLimit = ((BMSInfo.dischargCurrLimit * BMSInfo.totalVolt)/10000);

                BMSRunOptionStep = 0;

                UARTX_Debug(UART4,"chargCurrLimit = %d \n",BMSInfo.chargCurrLimit);
                UARTX_Debug(UART4,"dischargCurrLimit = %d \n",BMSInfo.dischargCurrLimit);
                UARTX_Debug(UART4,"totalVolt = %d \n",BMSInfo.totalVolt);
                UARTX_Debug(UART4,"powerChargeLimit = %d \n",powerChargeLimit);
                UARTX_Debug(UART4,"powerDischargeLimit = %d \n",powerDischargeLimit);

            }
        }
        
        memset(UART2_Rx_Buffer,0,sizeof(UART2_Rx_Buffer));
        UART2_Rx_data_count = 0;
    }

    
    //请求数据
    if(sendFlag == 0)
    {
        errorCnt = 0;
        UART2_Rx_data_count = 0;
        memset(UART2_Rx_Buffer,0,sizeof(UART2_Rx_Buffer));
       
        if(wStep >= 11)
        {
            if(BMSCmdStep >= 4)
                wStep = 4;
            else
                wStep = 0;
        }
        
        get_bms_info(SendCmd[wStep]);
        sendFlag = 1;
    }

    errorCnt++;
    if(errorCnt > 5)
    {
        UARTX_Debug(UART4,"BMS err \r\n");
        BMSInfo.cmmdFault = 1;

        UARTX_Debug(UART4,"BMS num = %d \r\n",errorCnt);
        if(errorCnt >= 30)
        {
            errorCnt = 0;
            sendFlag = 0;
        }
    }

    return 100;
}
