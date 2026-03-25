#ifndef PCSINFO_H
#define PCSINFO_H

#include "gd32f10x.h"

/* 
    清除故障 :
    bit0:电池低压1使能
    bit1:电池低压2使能
    bit2:电池高压1使能
    bit3:电池高压2使能
    bit4:Pv1使能
    bit5:Pv2使能
    bit6:逆变使能
    bit7:预充使能
*/
/* 
    故障:
    bit0:采样故障
    bit2:电网过压
    bit3:负载过压
    bit4:逆变过压
    bit5:直流母线过压
    bit6:直流母线欠压
    bit7:逆变过流
    bit8:负载过流
    bit16:电池低压过压
    bit17:电池低压欠压
    bit18:电池高压1过压
    bit19:电池高压2过压
    bit20:电池高压1过流
    bit21:电池高压2过流
    bit24:Pv1欠压
    bit25:Pv1过压
    bit26:Pv1过流
    bit28:Pv2欠压
    bit29:Pv2过压
    bit30:Pv2过流
*/

typedef struct
{
    uint8_t cmmdFault;          /* 通讯错误 */
    uint16_t frameId;           /* 帧ID */
    uint16_t cmd;               /* 指令 */
    uint16_t workMode;          /* 工作模式 */
    uint16_t clearFault;        /* 清除故障 */
    uint32_t fault;             /* 故障 */
    uint16_t cmdRespond;        /* 指令反馈 */
    uint16_t BatLVolt;          /* 电池低压电压 */
    uint16_t BatHVolt1;         /* 电池高压电压1 */
    uint16_t BatHVolt2;         /* 电池高压电压2 */
    uint16_t Pv1Volt;           /* Pv1电压 */
    uint16_t Pv2Volt;           /* Pv2电压 */
    uint16_t DcBusVolt;         /* 直流母线电压 */
    uint16_t InverseVolt;       /* 逆变电压 */
    uint16_t GridVolt;          /* 电网电压 */
    uint16_t LoadVolt;          /* 负载电压 */
    int16_t BatHVoltCurr1;      /* 电池高压电流1 */
    int16_t BatHVoltCurr2;      /* 电池高压电流2 */
    int16_t Pv1Curr;            /* Pv1电流 */
    int16_t Pv2Curr;            /* Pv2电流 */
    int16_t InverseCurr;        /* 逆变电流 */
    int16_t LoadCurr;           /* 负载电流 */
}PCSInfo_t;

uint8_t getPCSCmmdFlag(void);
void PCSRecvData(can_receive_message_struct *pData);
int WS_OS_Task_PCS(void * date);
uint8_t Write_PCS_Data(uint16_t regAddr,uint8_t regNum);
#endif
