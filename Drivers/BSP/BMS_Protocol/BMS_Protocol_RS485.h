#ifndef BMS_PROTOCOL_RS485_H
#define BMS_PROTOCOL_RS485_H

#include "gd32f10x.h"



#define CID1_BATTERY_DATA               0x46    /* 电池数据 */
            
#define CID2_GET_ANALOG_VALUE               0x42    /* 获取模拟量量化后数据，定点数 */
#define CID2_GET_ALARM_INFO                 0x44    /* 获取告警 */ 
#define CID2_GET_SYSTEM_PARAMETER           0x47    /* 获取系统参数 */
#define CID2_GET_PROTOCOL_VERSION           0x4F    /* 获取通信协议版本 */
#define CID2_GET_MANUFACTURER_INFO          0x51    /* 获取厂商信息 */
#define CID2_GET_CHAGE_AND_DISCHAGE_INFO    0x92    /* 获取充放电管理信息 */
#define CID2_GET_SN_NUMBER_BATTERY          0x93    /* 获取序列号 */
#define CID2_SET_CHAGE_AND_DISCHAGE_INFO    0x94    /* 设置充放电管理信息 */
#define CID2_SET_TURNOFF                    0x95    /* 关机 */
#define CID2_GET_FIRMWARE_INFO              0x96    /* 获取软件版本 */
/* 以下命令仅针对主机地址 */
#define CID2_GET_SYSTEM_BASE_INFO           0x60    /* 获取电池组系统基本信息 */
#define CID2_GET_SYSTEM_ANALOG_DATA         0x61    /* 获取电池组系统运行模拟数据 */
#define CID2_GET_SYSTEM_ALARM_INFO          0x62    /* 获取电池组系统状态告警信息 */
#define CID2_GET_SYSTEM_CHAGE_AND_DISCHAGE_INFO 0x63 /* 获取电池组系统充放电管理交互信息 */ 
#define CID2_SET_SYSTEM_SHUTDOWN            0x64    /* 控制电池组系统关机指令 */ 


/* 响应信息 */
#define CID2_RESPONSE_NORMAL                0x00    /* 正常 */
#define CID2_RESPONSE_VER_ERR               0x01    /* VER错误 */
#define CID2_RESPONSE_CHKSUM_ERR            0x02    /* CHKSUM 错误 */
#define CID2_RESPONSE_LCHKSUM_ERR           0x03    /* LCHKSUM 错误 */
#define CID2_RESPONSE_INVALID               0x04    /* CID2无效 */
#define CID2_RESPONSE_COMMAND_ERR           0x05    /* Command 错误 */
#define CID2_RESPONSE_DATA_INVALID          0x06    /* INFO Data 错误 */
#define CID2_RESPONSE_ADR_ERR               0x90    /* ADR 错误*/
#define CID2_RESPONSE_COMMUN_ERR            0x91    /* Communication 错误 */

#define PROTOCOL_SOI                        0x7E
#define PROTOCOL_EOI                        0x0D
#define PROTOCOL_VER                        0x20    /* 协议版本 2.0 */
#define BMS_ADDR                            0x02

typedef struct
{
    bool a_volt_max;        /* 模块总压高 */
    bool a_volt_min;        /* 模块总压低 */
    bool a_cvolt_max;       /* 单芯电压高 */
    bool a_cvolt_min;       /* 单芯电压低 */
    bool a_ctemp_max;       /* 单芯温度高 */
    bool a_ctemp_min;       /* 单芯温度低 */
    bool a_mosfet_max;      /* MOSFET 高温 */
    bool a_cvolt_coh;       /* 单芯电压一致性告警 */
    bool a_ctemp_coh;       /* 单芯温度一致性告警 */
    bool a_chCurr_max;      /* 充电过流 */
    bool a_disCurr_max;     /* 放电过流 */
    bool a_comm_err;        /* 内部通信错误 */
}dev_alarm_t;

typedef struct
{
    bool p_volt_max;        /* 模块总压高 */
    bool p_volt_min;        /* 模块总压低 */
    bool p_cvolt_max;       /* 单芯电压高 */
    bool p_cvolt_min;       /* 单芯电压低 */
    bool p_ctemp_max;       /* 单芯温度高 */
    bool p_ctemp_min;       /* 单芯温度低 */
    bool p_mosfet_max;      /* MOSFET 高温 */
    bool p_chCurr_max;      /* 充电过流 */
    bool p_disCurr_max;     /* 放电过流 */
    bool p_sys_err;         /* 系统故障 */
}dev_protection_t;

typedef struct
{
    bool charge_en;        /* 充电使能 */
    bool discharge_en;      /* 放电使能 */
    bool charge_force;     /* 强充,立即充 */
    bool charge_full;      /* 满充请求 */
}dev_chDis_t;

typedef struct
{
    uint8_t cmmdFault;                  /* 通讯故障 */
    uint8_t devName[11];                /* 设备名称 */
    uint8_t manuName[21];               /* 厂商名称 */
    uint16_t softVersion;               /* 软件版本 */
    uint8_t batCnt;                     /* 电池组数量 */
    uint8_t bat1Num[17];                /* 电池组1条码 */
    uint8_t bat2Num[17];                /* 电池组2条码 */
    uint16_t manuVersion;               /* 厂商软件版本 */
    uint32_t mainSoftVersion;           /* 软件主线版本 */
    uint8_t infoFlag;                   /* INFO Flag */
    uint8_t cmdValue;                   /* Command value */
    uint8_t dataFlag;                   /* Data Flag*/
    uint16_t volt;                      /* 电池组系统总平均电压 */
    uint16_t curr;                      /* 电池组系统总电流 */
    uint8_t soc;                        /* 电池组系统SOC */
    uint16_t cycleCnt;                  /* 平均循环次数 */
    uint16_t cycleCntMax;               /* 最大循环次数 */
    uint8_t soh;                        /* 平均SOH */
    uint8_t sohMin;                     /* 最小SOH */
    uint16_t voltCellMax;               /* 单芯最高电压 */
    uint16_t voltCellMaxNum;            /* 单芯最高电压所在模块 */
    uint16_t voltCellMin;               /* 单芯最低电压 */
    uint16_t voltCellMinNum;            /* 单芯最低电压所在模块 */
    int16_t tempCell;                   /* 单芯平均温度 */
    int16_t tempCellMax;                /* 单芯最高温度 */
    uint16_t tempCellMaxNum;            /* 单芯最高温度所在模块 */
    int16_t tempCellMin;                /* 单芯最低温度 */
    uint16_t tempCellMinNum;            /* 单芯最低温度所在模块 */
    int16_t tempMosfet;                 /* MOSFET平均温度 */
    int16_t tempMosfetMax;              /* MOSFET最高温度 */
    uint16_t tempMosfetMaxNum;          /* MOSFET最高温度所在模块 */
    int16_t tempMosfetMin;              /* MOSFET最低温度 */
    uint16_t tempMosfetMinNum;          /* MOSFET最低温度所在模块 */
    int16_t bmsTemp;                    /* BMS平均温度 */
    int16_t bmsTempMax;                 /* BMS最高温度 */
    uint16_t bmsTempMaxNum;             /* BMS最高温度所在模块 */
    int16_t bmsTempMin;                 /* BMS最低温度 */
    uint16_t bmsTempMinNum;             /* BMS最低温度所在模块 */
    uint8_t alarmStatus1;               /* 系统告警状态1 */
    uint8_t alarmStatus2;               /* 系统告警状态1 */
    uint8_t protectionStatus1;          /* 系统保护状态1 */
    uint8_t protectionStatus2;          /* 系统保护状态1 */
    uint8_t devSNNum[17];               /* 模块SN码 */
    uint8_t cellNum;                    /* 电芯节数 */
    uint16_t cellVolt[16];              /* 电芯电压 */
    uint8_t tempNum;                    /* 温度点数量 */
    int16_t tempBms;                    /* BMS温度 */
    int16_t  cellTemp[4];               /* 单个温度1-4T,5-8T,9-12T,13-16T */
    int16_t current;                    /* 系统电流 */
    uint16_t totalVolt;                 /* 模块总电压 */
    uint16_t remainCap;                 /* 剩余容量 */
    uint8_t userDefNum;                 /* 用户自定义个数 */
    uint16_t totalCap;                  /* 模块总容量 */
    uint16_t cycleNum;                  /* 周期编号 */
    uint16_t remainCap1;                /* 剩余容量1 */
    uint16_t totalCap1;                 /* 模块总容量1 */
    uint16_t cellHighVoltLimit;         /* 单芯高压上限 */
    uint16_t cellLowVoltLimit;          /* 单芯低压下限 */
    uint16_t cellUnderVoltLimit;        /* 单芯欠压 */
    int16_t chargHightTempLimit;        /* 充电温度上限 */
    int16_t chargLowTempLimit;          /* 充电温度下限 */
    int16_t chargCurrLimit;             /* 充电电流限值 */
    uint16_t hightVoltLimit;            /* 模块高压上限 */
    uint16_t lowVoltLimit;              /* 模块低压 */
    uint16_t underVoltLimit;            /* 模块欠压 */
    int16_t dischargHightTempLimit;     /* 放电温度上限 */
    int16_t dischargLowTempLimit;       /* 放电温度下限 */
    int16_t dischargCurrLimit;          /* 放电电流限值(传输值/10 A) */
    /* 告警信息 00：正常 01:低于下限 02:高于上限 F0:其他错误 */
    uint8_t aCellNum;                   /* 告警信息:电芯节数 */
    uint16_t aCellVolt[16];             /* 告警信息:电芯电压 */
    uint8_t aTempNum;                   /* 告警信息:温度点数量 */
    uint8_t aTempBms;                   /* 告警信息:BMS温度 */
    uint8_t aCellTemp[4];              /* 告警信息:单个温度（4个电芯平均值） */
    uint8_t aMosfetTemp;                /* 告警信息:MOSFET温度 */
    uint8_t aChargeCurr;                /* 告警信息:充电电流 */
    uint8_t aTotalVolt;                 /* 告警信息:模块电压 */
    uint8_t aDischargeCurr;             /* 告警信息:放电电流 */
    uint8_t aStatus1;
    uint8_t aStatus2;
    uint8_t aStatus3;
    uint8_t aStatus4;
    uint8_t aStatus5;
    uint16_t chargeVoltLimit;           /* 充电电压建议上限 */
    uint16_t dischargeVoltLimit;        /* 放电电压建议下限 */
    uint16_t chargeCurrtLimit;          /* 最大充电电流 */
    uint16_t dischargeCurrtLimit;       /* 最大放电电流 */
    uint8_t dis_chargeStatus;           /* 充放电状态 */
}dev_info;




typedef struct {
    uint8_t soi;        /* 起始标志位 ~：7E */
    uint8_t ver;        /* 协议版本号 */
    uint8_t adr;        /* 地址 从机从2开始 */
    uint8_t cid1;       /* 控制标识码 */
    uint8_t cid2;       /* 命令信息 */
    uint16_t lenid;     /* INFO字节长度，包括 LENID 和 LCHKSUM */
    uint8_t info[64];   /* 控制数据信息 */
    uint16_t chksum;    /* 校验和码 */
    uint8_t eoi;        /* 结束码 */
    uint16_t frame_len; /* 打包帧时存放帧有效长度 */
    uint8_t frame[150];     /* 存放打包后或解析前的帧数据 */
}pylon_info;

typedef struct {
    uint8_t cmd;
    uint8_t datalen;
    uint8_t data[10];
}BMS_SendCmd_t;



//extern dev_info bms_info;
extern dev_alarm_t bms_alarm_info;
extern dev_protection_t bms_prot_info;
extern dev_chDis_t bms_chDis_info;

uint16_t getpowerChargeLimit(void);
//获取放电限制功率
uint16_t getpowerDischargeLimit(void);
    
uint8_t getBMSCmmdFlag(void);
uint8_t BmsProtocolInit(void);
uint8_t BmsParseData(pylon_info *pData);
uint16_t get_Length_Format(uint16_t lenid);
uint16_t get_Chksum_Format(uint8_t *data,uint16_t size);
void hex_to_asciihex(uint8_t *hdata,uint16_t size,uint8_t *ahdata);
void asciihex_to_hex(uint8_t *ahdata,uint16_t size,uint8_t *hdata);
void asciihex_to_ascii(uint8_t *ahdata,uint16_t size,char *hdata);
void get_bms_info(BMS_SendCmd_t sendcmd);
int WS_OS_Task_BMS(void * date);
uint8_t Write_BMS_Data(uint16_t regAddr,uint8_t regNum);
#endif
