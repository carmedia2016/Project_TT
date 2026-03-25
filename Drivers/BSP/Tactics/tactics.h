#ifndef TACTICS_H
#define TACTICS_H

#include "gd32f10x.h"
#include "Modbus_RTU/Modbus_RTU.h"

#pragma pack(4)
typedef struct
{
    uint8_t mode;                       /* 充放电模式 1:充电 2:放电,0:待机 */
    uint8_t startHour;                  /* 起始时间 */
    uint8_t startMinute;
    uint8_t endHour;                    /* 结束时间 */
    uint8_t endMinute;
    uint16_t planPower;                  /* 计划功率(计划曲线功率) */
    uint16_t startTimes;                /* startHour*60 + startMinute*/
    uint16_t endTimes;
}BMSRunOption_t;
#pragma pack()

#pragma pack(2)
typedef struct
{
    uint8_t commFault;               /* b0:BMS、b1:PCS、b2电表*/
    uint8_t deviceStatus;            /* 开启(1)或关闭(0)设备 */
    uint8_t cleanFault;              /* 清除故障 */
    uint8_t reverseFlag;             /* 防逆流标志 */
    uint8_t sysMode;                    /* 系统模式 1:自发自用 2:削峰填谷 3:电池优先 4:调试模式 (上位机配置)*/
    uint16_t chargPowerLimit;            /* 充电限制功率(绝对值) */
    uint16_t disChargPowerLimit;         /* 放电限制功率(绝对值) */
    int16_t planPower;                  /* 计划功率(计划曲线功率) */
}SysRunInfo_t;
#pragma pack()

extern uint8_t last_deviceStatus;            /* 旧值，开启(1)或关闭(0)设备 */


extern BMSRunOption_t BMSRunOption[24];
extern SysRunInfo_t sysRunInfo;


//保存数据
void writeSysMode(void);
void writeTactics(void);
//读取数据
void readTacticsInfo(void);

int16_t getDebugModePower(void);
uint8_t getSYSMode(void);

uint16_t write_Tactics_Data(stc_modbus pData);
void TacticsReply(uint16_t regAddr,uint8_t regNum);
uint8_t Write_Tactics_Data(uint16_t regAddr,uint8_t regNum);
uint8_t Write_Fault_Data(uint16_t regAddr,uint8_t regNum);
uint8_t Commd_SysRunInfo(stc_modbus pData);
int WS_OS_Task_SendTactics(void * date);
#endif
