#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include "gd32f10x.h"

//定义设备地址，仅举例用，根据实际情况定义
//#define MASTER_ADDRESS          0x01     //本机地址为0x01
//#define SLAVE1_ADDRESS          0x02     //从机1地址为0x02
//#define SLAVE2_ADDRESS          0x03     //从机2地址为0x03
#define DEV_ADDRESS              0x01     //设备地址
//定义功能码
#define READ_COIL_REG           0x01     //读线圈
#define READ_DIS_INPUT_REG      0x02     //读离散输入
#define READ_HOLD_REG           0x03     //读保持寄存器
#define READ_INPUT_REG          0x04     //读输入寄存器
#define WRITE_SIN_COIL_REG      0x05     //写单个线圈
#define WRITE_SIN_HOLD_REG      0x06     //写单个保持寄存器
#define WRITE_MULT_COIL_REG     0x0F     //写多个线圈
#define WRITE_MULT_HOLD_REG     0x10     //写多个保持寄存器

//定义会操作到的寄存器地址，仅举例用，根据实际情况定义
enum dev_reg
{
    DEV_PASSWORD_REG = 0x00,    //保护密码
    DEV_ADDR_BAUD_REG,          //通讯地址和波特率
    DEV_PARITY_REG,             //设备通讯校验方式寄存器
    DEV_PT_REG = 0x03,          //PT 变比
    DEV_CT_REG,                 //CT 变比
    DEV_U_REG = 0x61,           //电压
    DEV_I_REG = 0x64,           //电流
    DEV_P_REG = 0x67,           //有功功率
    DEV_Q_REG = 0x6B,            //无功功率
    DEV_S_REG = 0x6F,            //视在功率
    DEV_PF_REG = 0x73,           //功率因素
    DEV_F_REG = 0x77,            //频率
    DEV_EP1_REG = 0x47,          //吸收有功电能
    DEV_EPE_REG = 0x49,          //释放有功电能
    DEV_EQL_REG = 0x4B,          //感性无功电能
    DEV_EQC_REG = 0x4D,          //容性无功电能
};

typedef struct {
    uint8_t frame[128];     //存放打包后或解析前的帧数据
    uint8_t dev_addr;        //设备地址
    uint8_t function;       //功能码
    uint16_t reg_addr;      //当操作单个寄存器时存放寄存器地址，当操作多个寄存器时存放起始地址
    uint16_t reg_num;       //当操作多个寄存器时存放操作寄存器数量
    uint8_t byte_num;       //写入或返回数据的字节数
    uint8_t data[126];      //数据域
    uint16_t crc;           //校验码
    uint16_t frame_len;     //打包帧时存放帧有效长度，方便串口发送用；解析帧时存放数据域有效数据长度，方便使用
} stc_modbus;


typedef struct 
{
    uint16_t reg_addr;      //当操作单个寄存器时存放寄存器地址，当操作多个寄存器时存放起始地址
    uint16_t reg_num;       //当操作多个寄存器时存放操作寄存器数量
} dev_reg;

typedef struct 
{
    uint8_t cmmdFault;      //通讯故障
    uint16_t pt;            //PT 变比
    uint16_t ct;            //CT 变比
    uint16_t u;             //电压
    uint16_t i;             //电流
    int16_t p ;            //有功功率
    int16_t q ;             //无功功率
    uint16_t s ;             //视在功率
    int16_t pf;            //功率因素
    uint16_t f ;             //频率
    uint32_t epl;          //吸收有功电能
    uint32_t epe;          //释放有功电能
    uint32_t eql;          //感性无功电能
    uint32_t eqc;          //容性无功电能
} acr10_info;


uint8_t getARC10CmmdFlag(void);
//Modbus初始化

//打包数据
uint8_t ModbusMasterPackData(stc_modbus *pstcModbus);
//解析数据
uint8_t ModbusMasterParseData(stc_modbus *pstcModbus);
//解析命令(从机)
uint8_t ModbusSlaveParseData(stc_modbus *pstcModbus);
//从机打包数据
uint8_t ModbusSalvePackData(stc_modbus *pstcModbus);
//CRC查表法计算
uint16_t CRC16table(uint8_t *ptr, uint16_t len);


uint8_t Write_Dev_Data(uint16_t reg_addr,uint16_t data);


uint8_t ACR10Init(void); 
int  WS_OS_Task_ACR10(void * date);
uint8_t Write_ACR10_AllData(void);
#endif
