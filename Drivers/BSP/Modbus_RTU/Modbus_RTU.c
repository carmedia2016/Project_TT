#include "Modbus_RTU/Modbus_RTU.h"
#include "UART/uart.h"
#include "RS485/rs485.h"
#include <string.h>
#include <stdbool.h>
#include "systick.h"
#include <stdarg.h>
#include <stdio.h>


dev_reg sendData[3] = 
{
//    {DEV_PASSWORD_REG,1}, //0:保护密码
//    {DEV_ADDR_BAUD_REG,1},//1:通讯地址+波特率
    {DEV_PT_REG,2},      //2:PT变化
//    {DEV_CT_REG,1},      //3:CT变化
    {DEV_U_REG,23},       //4:电压
//    {DEV_I_REG,1},       //5:电流
//    {DEV_P_REG,1},       //6:有功功率
//    {DEV_Q_REG,1},       //7:无功功率
//    {DEV_S_REG,1},       //8:视在功率
//    {DEV_PF_REG,1},      //9:功率因素
//    {DEV_F_REG,1},       //10:频率
    {DEV_EP1_REG,8},     //11:吸收有功电能
//    {DEV_EPE_REG,2},     //12:释放有功电能
//    {DEV_EQL_REG,2},     //13:感性无功电能
//    {DEV_EQC_REG,2}      //14:容性无功电能
};


/* CRC高字节表 */
const static uint8_t crctableh[] = {
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
    0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01,
    0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81,
    0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0,
    0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01,
    0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
    0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01,
    0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0,
    0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01,
    0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81,
    0x40
};
/* CRC低字节表 */
const static uint8_t crctablel[] = {
    0x00, 0xC0, 0xC1, 0x01, 0xC3, 0x03, 0x02, 0xC2, 0xC6, 0x06, 0x07, 0xC7, 0x05, 0xC5, 0xC4,
    0x04, 0xCC, 0x0C, 0x0D, 0xCD, 0x0F, 0xCF, 0xCE, 0x0E, 0x0A, 0xCA, 0xCB, 0x0B, 0xC9, 0x09,
    0x08, 0xC8, 0xD8, 0x18, 0x19, 0xD9, 0x1B, 0xDB, 0xDA, 0x1A, 0x1E, 0xDE, 0xDF, 0x1F, 0xDD,
    0x1D, 0x1C, 0xDC, 0x14, 0xD4, 0xD5, 0x15, 0xD7, 0x17, 0x16, 0xD6, 0xD2, 0x12, 0x13, 0xD3,
    0x11, 0xD1, 0xD0, 0x10, 0xF0, 0x30, 0x31, 0xF1, 0x33, 0xF3, 0xF2, 0x32, 0x36, 0xF6, 0xF7,
    0x37, 0xF5, 0x35, 0x34, 0xF4, 0x3C, 0xFC, 0xFD, 0x3D, 0xFF, 0x3F, 0x3E, 0xFE, 0xFA, 0x3A,
    0x3B, 0xFB, 0x39, 0xF9, 0xF8, 0x38, 0x28, 0xE8, 0xE9, 0x29, 0xEB, 0x2B, 0x2A, 0xEA, 0xEE,
    0x2E, 0x2F, 0xEF, 0x2D, 0xED, 0xEC, 0x2C, 0xE4, 0x24, 0x25, 0xE5, 0x27, 0xE7, 0xE6, 0x26,
    0x22, 0xE2, 0xE3, 0x23, 0xE1, 0x21, 0x20, 0xE0, 0xA0, 0x60, 0x61, 0xA1, 0x63, 0xA3, 0xA2,
    0x62, 0x66, 0xA6, 0xA7, 0x67, 0xA5, 0x65, 0x64, 0xA4, 0x6C, 0xAC, 0xAD, 0x6D, 0xAF, 0x6F,
    0x6E, 0xAE, 0xAA, 0x6A, 0x6B, 0xAB, 0x69, 0xA9, 0xA8, 0x68, 0x78, 0xB8, 0xB9, 0x79, 0xBB,
    0x7B, 0x7A, 0xBA, 0xBE, 0x7E, 0x7F, 0xBF, 0x7D, 0xBD, 0xBC, 0x7C, 0xB4, 0x74, 0x75, 0xB5,
    0x77, 0xB7, 0xB6, 0x76, 0x72, 0xB2, 0xB3, 0x73, 0xB1, 0x71, 0x70, 0xB0, 0x50, 0x90, 0x91,
    0x51, 0x93, 0x53, 0x52, 0x92, 0x96, 0x56, 0x57, 0x97, 0x55, 0x95, 0x94, 0x54, 0x9C, 0x5C,
    0x5D, 0x9D, 0x5F, 0x9F, 0x9E, 0x5E, 0x5A, 0x9A, 0x9B, 0x5B, 0x99, 0x59, 0x58, 0x98, 0x88,
    0x48, 0x49, 0x89, 0x4B, 0x8B, 0x8A, 0x4A, 0x4E, 0x8E, 0x8F, 0x4F, 0x8D, 0x4D, 0x4C, 0x8C,
    0x44, 0x84, 0x85, 0x45, 0x87, 0x47, 0x46, 0x86, 0x82, 0x42, 0x43, 0x83, 0x41, 0x81, 0x80,
    0x40
};
//CRC查表函数，返回CRC-16校验码低字节在前
uint16_t CRC16table(uint8_t *ptr, uint16_t len)
{
    uint8_t crch = 0xFF;
    uint8_t crcl = 0xFF; 
    uint16_t index;
    while (len--) 
    {
        index = crcl ^ *ptr++; 
        crcl = crch ^ crctableh[index];
        crch = crctablel[index];
    }
    return ((uint16_t)(crch | crcl << 8));
}



//Modbus初始化
uint8_t ACR10Init(void)
{
    /*
     ***************************************************************************
     * 初始化硬件
     * 例如上图使用串口与485芯片相连，则此步骤主要为串口初始化
     * 主要流程为串口时钟初始化、串口配置、串口中断配置等
     * 由于不同项目使用的单片机、硬件外设及连接不同，所以这里不对硬件层初始化进行举例
     ***************************************************************************
     */
    RS485_CHX_Init(1,9600);
    return SUCCESS;
}


//打包数据,将pstcModbus结构体内相关元素根据不同功能码帧结构存入发送帧缓存，并加CRC校验
//函数运行完毕后可根据pstcModbus.frame_len直接调用串口发送函数发送指定字节数的帧数据
//主机发送的数据
uint8_t ModbusMasterPackData(stc_modbus *pstcModbus)
{
    uint16_t i   =   0;
    uint16_t crc    =   0;
    //将地址、功能码、操作寄存器地址或首地址存入帧，任何功能码此部分相同
    pstcModbus->frame[0]    =   pstcModbus->dev_addr;
    pstcModbus->frame[1]    =   pstcModbus->function;
    pstcModbus->frame[2]    =   (pstcModbus->reg_addr >> 8) & 0xFF;
    pstcModbus->frame[3]    =   pstcModbus->reg_addr & 0xFF;
    
    //判断功能码，并根据不同功能码进行处理
    switch (pstcModbus->function) 
    {
        //读线圈/离散输入/保持寄存器/输入寄存器帧格式在寄存器地址或首地址后均是读取数量、CRC,故可以将case条件合并
        case READ_COIL_REG:
        case READ_DIS_INPUT_REG:
        case READ_HOLD_REG:
        case READ_INPUT_REG:
            //存放读取数量
            pstcModbus->frame[4]    =   (pstcModbus->reg_num >> 8) & 0xFF;
            pstcModbus->frame[5]    =   pstcModbus->reg_num & 0xFF;
            //CRC计算
            crc    =   CRC16table(pstcModbus->frame, 6);
            //存放CRC校验码
            pstcModbus->frame[6]    =   (crc >> 8) & 0xFF;
            pstcModbus->frame[7]    =   crc & 0xFF;
            //帧长度
            pstcModbus->frame_len    =   8;
            break;
        //写单个寄存器线圈/保持寄存器帧格式在寄存器地址后均是写入数据、CRC,故可以将case条件合并
        case WRITE_SIN_COIL_REG:
        case WRITE_SIN_HOLD_REG:
            //存入要写入寄存器的数据
            pstcModbus->frame[4]    =   pstcModbus->data[0];
            pstcModbus->frame[5]    =   pstcModbus->data[1];
            //CRC计算
            crc    =   CRC16table(pstcModbus->frame, 6);
            //存放CRC校验码
            pstcModbus->frame[6]    =   (crc >> 8) & 0xFF;
            pstcModbus->frame[7]    =   crc & 0xFF;
            //帧长度
            pstcModbus->frame_len    =   8;
            break;
        //写多个线圈/保持寄存器帧格式在寄存器地址后均是写入寄存器数量、写入数据、CRC,故可以将case条件合并
        case WRITE_MULT_COIL_REG:
        case WRITE_MULT_HOLD_REG:
            //存放写入寄存器数量
            pstcModbus->frame[4]    =   (pstcModbus->reg_num >> 8) & 0xFF;
            pstcModbus->frame[5]    =   pstcModbus->reg_num & 0xFF;
            //存放写入数据字节数
            pstcModbus->frame[6]    =   pstcModbus->byte_num;
            //存放写入数据
            for(i=0;i<pstcModbus->byte_num;i++)
                pstcModbus->frame[7+i]    =   pstcModbus->data[i];
            //CRC计算
            crc    =   CRC16table(pstcModbus->frame, pstcModbus->byte_num+7);
            //存放CRC校验码
            pstcModbus->frame[pstcModbus->byte_num+7]    =   (crc >> 8) & 0xFF;
            pstcModbus->frame[pstcModbus->byte_num+8]    =   crc & 0xFF;
            //帧长度
            pstcModbus->frame_len    =   pstcModbus->byte_num+9;
            break;
        default:
            break;
    }
    
    return SUCCESS;
}

//解析数据，将帧缓存中的数据解析到pstcModbus结构体相关元素中
//解析从机返回的数据
uint8_t ModbusMasterParseData(stc_modbus *pstcModbus)
{
    uint8_t sta    =   ERROR;  
    uint16_t i   =   0; 
    uint16_t crc    =   0;
    //将帧缓存中不同功能码共有的元素解析到pstcModbus结构体对应元素：设备地址、功能码
    pstcModbus->dev_addr    =   pstcModbus->frame[0];
    pstcModbus->function   =   pstcModbus->frame[1];
    //判断功能码，并根据不同功能码进行处理
    switch (pstcModbus->function) 
    {
        //读线圈/离散输入/保持寄存器/输入寄存器帧格式在功能码后均是返回的读取字节数量、返回的读取数据、CRC,故可以将case条件合并
        case READ_COIL_REG:
        case READ_DIS_INPUT_REG:
        case READ_HOLD_REG:
        case READ_INPUT_REG:
            //存放接收帧中的返回数据域字节数量
            pstcModbus->byte_num    =   pstcModbus->frame[2];
            //将接收帧中的返回数据域数据存入 pstcModbus->data[i]
            for(i=0;i<pstcModbus->byte_num;i++)
                pstcModbus->data[i]    =   pstcModbus->frame[3+i];
            //根据有原始帧数据进行CRC计算并与接收的CRC进行验证
            crc    =   ((pstcModbus->frame[pstcModbus->byte_num+3]&0x00FF)  <<8);
            crc    |=  (pstcModbus->frame[pstcModbus->byte_num+4]&0x00FF);
            pstcModbus->frame_len    =   pstcModbus->byte_num;
            if(crc == CRC16table(pstcModbus->frame, pstcModbus->byte_num+3))
                sta    =   SUCCESS;
            break;
        //写单个寄存器线圈/保持寄存器帧格式在功能码后均是写入寄存器地址、写入的数据、CRC,故可以将case条件合并
        case WRITE_SIN_COIL_REG:
        case WRITE_SIN_HOLD_REG:
            //存放接收帧中的寄存器地址、数据域数据
            pstcModbus->dev_addr    =   ((pstcModbus->frame[2]&0x00FF) <<8);
            pstcModbus->dev_addr    |=  (pstcModbus->frame[3]&0x00FF);
            pstcModbus->data[0]    =   pstcModbus->frame[4];
            pstcModbus->data[1]    =   pstcModbus->frame[5];
            pstcModbus->frame_len    =   2;
            //根据有原始帧数据进行CRC计算并与接收的CRC进行验证
            crc    =   ((pstcModbus->frame[6]&0x00FF)  <<8);
            crc    |=  (pstcModbus->frame[7]&0x00FF);
            if(crc == CRC16table(pstcModbus->frame, 6))
                sta    =   SUCCESS;
            break;
        //写多个线圈/保持寄存器帧格式在功能码后均是写入寄存器地址、操作的寄存器数量、CRC,故可以将case条件合并
        case WRITE_MULT_COIL_REG:
        case WRITE_MULT_HOLD_REG:
            //存放接收帧中的寄存器地址、操作的寄存器数量
            pstcModbus->dev_addr    =   ((pstcModbus->frame[2]&0x00FF) <<8);
            pstcModbus->dev_addr    |=  (pstcModbus->frame[3]&0x00FF);
            pstcModbus->reg_num    =   ((pstcModbus->frame[4]&0x00FF) <<8);
            pstcModbus->reg_num    |=  (pstcModbus->frame[5]&0x00FF);
            //根据有原始帧数据进行CRC计算并与接收的CRC进行验证
            crc    =   ((pstcModbus->frame[6]&0x00FF)  <<8);
            crc    |=  (pstcModbus->frame[7]&0x00FF);
            if(crc == CRC16table(pstcModbus->frame, 6))
                sta    =   SUCCESS;
            break;
        default:
            break;
    }
    return sta;
}


//解析命令(从机)
uint8_t ModbusSlaveParseData(stc_modbus *pstcModbus)
{
    uint8_t sta    =   ERROR;
    uint16_t crc    =   0;
    //将帧缓存中不同功能码共有的元素解析到pstcModbus结构体对应元素：设备地址、功能码
    pstcModbus->dev_addr = pstcModbus->frame[0];
    pstcModbus->function = pstcModbus->frame[1];
    
    //判断功能码，并根据不同功能码进行处理
    switch (pstcModbus->function) 
    {
        //读线圈/离散输入/保持寄存器/输入寄存器帧格式在功能码后均是返回的读取字节数量、返回的读取数据、CRC,故可以将case条件合并
        case READ_COIL_REG:
        case READ_DIS_INPUT_REG:
        case READ_HOLD_REG:
        case READ_INPUT_REG:
            pstcModbus->reg_addr = ((pstcModbus->frame[2]&0x00FF) <<8);
            pstcModbus->reg_addr |= (pstcModbus->frame[3]&0x00FF);
            pstcModbus->reg_num = ((pstcModbus->frame[4]&0x00FF) <<8);
            pstcModbus->reg_num |= (pstcModbus->frame[5]&0x00FF);
            
            crc = ((pstcModbus->frame[6]&0x00FF)  <<8);
            crc |= (pstcModbus->frame[7]&0x00FF);
            if(crc == CRC16table(pstcModbus->frame, 6))
                sta = SUCCESS;
            break;
        //写多个线圈/保持寄存器帧格式在功能码后均是写入寄存器地址、操作的寄存器数量、CRC,故可以将case条件合并
        case WRITE_MULT_COIL_REG:
        case WRITE_MULT_HOLD_REG:
            //存放接收帧中的寄存器地址、操作的寄存器数量
            pstcModbus->reg_addr    =   ((pstcModbus->frame[2]&0x00FF) <<8);
            pstcModbus->reg_addr    |=  (pstcModbus->frame[3]&0x00FF);
            pstcModbus->reg_num    =   ((pstcModbus->frame[4]&0x00FF) <<8);
            pstcModbus->reg_num    |=  (pstcModbus->frame[5]&0x00FF);
            pstcModbus->byte_num = pstcModbus->frame[6];
            //将接收帧中的返回数据域数据存入 
            for(uint8_t i = 0;i < pstcModbus->byte_num;i++)
                pstcModbus->data[i] = pstcModbus->frame[7+i];
        
            //根据有原始帧数据进行CRC计算并与接收的CRC进行验证
            crc = ((pstcModbus->frame[pstcModbus->byte_num+7]&0x00FF)  <<8);
            crc |= (pstcModbus->frame[pstcModbus->byte_num+8]&0x00FF);
            if(crc == CRC16table(pstcModbus->frame, pstcModbus->byte_num+7))
            {
                sta = SUCCESS;
            }
            break;

        default:
            break;
    }
    return sta;
}

//从机打包数据
uint8_t ModbusSalvePackData(stc_modbus *pstcModbus)
{
    uint16_t i   =   0;
    uint16_t crc    =   0;
    //将地址、功能码存入帧，任何功能码此部分相同
    pstcModbus->frame[0] = pstcModbus->dev_addr;
    pstcModbus->frame[1] = pstcModbus->function;
    
    //判断功能码，并根据不同功能码进行处理
    switch (pstcModbus->function) 
    {
        //读线圈/离散输入/保持寄存器/输入寄存器帧格式在功能码后均是返回的读取字节数量、返回的读取数据、CRC,故可以将case条件合并
        case READ_COIL_REG:
        case READ_DIS_INPUT_REG:
        case READ_HOLD_REG:
        case READ_INPUT_REG:
            //存放写入数据字节数
            pstcModbus->frame[2] = pstcModbus->byte_num;
            //存放写入数据
            for(i=0;i<pstcModbus->byte_num;i++)
                pstcModbus->frame[3+i]    =   pstcModbus->data[i];
            //CRC计算
            crc = CRC16table(pstcModbus->frame, pstcModbus->byte_num+3);
            //存放CRC校验码
            pstcModbus->frame[pstcModbus->byte_num+3] = (crc >> 8) & 0xFF;
            pstcModbus->frame[pstcModbus->byte_num+4] = crc & 0xFF;
            //帧长度
            pstcModbus->frame_len = pstcModbus->byte_num+5;
        break;
        
         //写多个线圈/保持寄存器帧格式在功能码后均是写入寄存器地址、操作的寄存器数量、CRC,故可以将case条件合并
        case WRITE_MULT_COIL_REG:
        case WRITE_MULT_HOLD_REG:
            //存放接收帧中的寄存器地址、操作的寄存器数量
            pstcModbus->frame[2] = (pstcModbus->reg_addr >> 8) & 0xFF;
            pstcModbus->frame[3] = pstcModbus->reg_addr & 0xFF;
            pstcModbus->frame[4] = (pstcModbus->reg_num >> 8) & 0xFF;
            pstcModbus->frame[5] = pstcModbus->reg_num & 0xFF;

            //存放写入数据
            for(i=0;i<pstcModbus->byte_num;i++)
                pstcModbus->frame[6+i]    =   pstcModbus->data[i];
            //CRC计算
            crc    =   CRC16table(pstcModbus->frame, pstcModbus->byte_num+6);
            //存放CRC校验码
            pstcModbus->frame[pstcModbus->byte_num+6]    =   (crc >> 8) & 0xFF;
            pstcModbus->frame[pstcModbus->byte_num+7]    =   crc & 0xFF;
            //帧长度
            pstcModbus->frame_len    =   pstcModbus->byte_num+8;
            
         break;

        default:
            break;
    }

    return SUCCESS;
}

acr10_info ACR10Info = {0};

uint8_t Write_ACR10_AllData(void)
{
    stc_modbus pdata = 
    {
        .dev_addr = DEV_ADDRESS,
        .function = READ_HOLD_REG,
        .reg_addr = 0x1001,
        .reg_num = 17,
        .byte_num = 17 * 2,
    };
    
//    ACR10Info.pt = 8888;
//    ACR10Info.ct = 200;
//    ACR10Info.u = 5336;
//    ACR10Info.i = 2003;
//    ACR10Info.p = -28563;
//    ACR10Info.q = 4853;
//    ACR10Info.f = 5002;
//    ACR10Info.eqc = 465789;
    
    uint8_t cnt = 0;
    pdata.data[cnt] = (ACR10Info.pt >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.pt & 0xFF;
    cnt = 2;
    pdata.data[cnt] = (ACR10Info.ct >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.ct & 0xFF;
    cnt = 4;
    pdata.data[cnt] = (ACR10Info.u >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.u & 0xFF;
    cnt = 6;
    pdata.data[cnt] = (ACR10Info.i >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.i & 0xFF;
    cnt = 8;
    pdata.data[cnt] = (ACR10Info.p >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.p & 0xFF;
    cnt = 10;
    pdata.data[cnt] = (ACR10Info.q >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.q & 0xFF;
    cnt = 12;
    pdata.data[cnt] = (ACR10Info.s >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.s & 0xFF;
    cnt = 14;
    pdata.data[cnt] = (ACR10Info.pf >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.pf & 0xFF;
    cnt = 16;
    pdata.data[cnt] = (ACR10Info.f >> 8) & 0xFF;
    pdata.data[cnt+1] = ACR10Info.f & 0xFF;
    cnt = 18;
    pdata.data[cnt] = (ACR10Info.epl >> 24) & 0xFF;
    pdata.data[cnt+1] = (ACR10Info.epl >> 16) & 0xFF;
    pdata.data[cnt+2] = (ACR10Info.epl >> 8) & 0xFF;
    pdata.data[cnt+3] = ACR10Info.epl & 0xFF;
    cnt = 22;
    pdata.data[cnt] = (ACR10Info.epe >> 24) & 0xFF;
    pdata.data[cnt+1] = (ACR10Info.epe >> 16) & 0xFF;
    pdata.data[cnt+2] = (ACR10Info.epe >> 8) & 0xFF;
    pdata.data[cnt+3] = ACR10Info.epe & 0xFF;
    cnt = 26;
    pdata.data[cnt] = (ACR10Info.eql >> 24) & 0xFF;
    pdata.data[cnt+1] = (ACR10Info.eql >> 16) & 0xFF;
    pdata.data[cnt+2] = (ACR10Info.eql >> 8) & 0xFF;
    pdata.data[cnt+3] = ACR10Info.eql & 0xFF;
    cnt = 30;
    pdata.data[cnt] = (ACR10Info.eqc >> 24) & 0xFF;
    pdata.data[cnt+1] = (ACR10Info.eqc >> 16) & 0xFF;
    pdata.data[cnt+2] = (ACR10Info.eqc >> 8) & 0xFF;
    pdata.data[cnt+3] = ACR10Info.eqc & 0xFF;
    
    ModbusSalvePackData(&pdata);
        
    UARTX_DMA_Send(USART0,pdata.frame,pdata.frame_len);
    
    UARTX_Debug(UART4,"ACR10 send len = %d ,data:",pdata.frame_len);
    for(uint8_t i = 0; i < pdata.frame_len;i++)
        UARTX_Debug(UART4,"%#X ",pdata.frame[i]);
    UARTX_Debug(UART4,"\r\n");
    
    return 0;
}


uint8_t getARC10CmmdFlag(void)
{
    UARTX_Debug(UART4,"ACR10 ERR = %d \r\n",ACR10Info.cmmdFault);
    if(ACR10Info.cmmdFault == 0)
        return 0;
    else
        return 1;
}

//int  WS_OS_Task_ACR10(void * date)
//{
//    static uint8_t wstep = 0;
//    static uint8_t errorCnt = 0;
//    static uint8_t num = 0;
//    static uint8_t ACR10CmmdErr = 0;

//    
//    if(ACR10CmmdErr == 1)
//    {
//        num++;
//        UARTX_Debug(UART4,"ACR10CmmdErr num = %d \r\n",num);
//        if(num >= 10)
//        {
//            ACR10CmmdErr = 0;
//            num = 0;
//            wstep = 0;
//        }
//        
//        return 300;
//    }
//    
//    stc_modbus wacr10 = 
//    {
//        .dev_addr = 0x01,//DEV_ADDRESS,
//        .function = 0x03,//READ_HOLD_REG,
//    };

//    wacr10.reg_addr = sendData[wstep].reg_addr;
//    wacr10.reg_num = sendData[wstep].reg_num;
//    
//    ModbusMasterPackData(&wacr10);

//    UARTX_Debug(UART4,"ACR10 read data len = %d :",wacr10.frame_len);
//    for(uint8_t i = 0; i < wacr10.frame_len;i++)
//        UARTX_Debug(UART4,"%#X ",wacr10.frame[i]);
//    UARTX_Debug(UART4,"\r\n");
//    
//    UART1_Rx_data_count = 0;
//    UARTX_DMA_Send(USART1,wacr10.frame,wacr10.frame_len);

//    uint32_t timeout = 100;
//    
//    while(UART1_Rx_data_count == 0)
//    {
//        timeout--;
//        delay_1ms(1);
//        if(timeout <= 0)
//        {
//            break;
//        }
//    }
//    
//    if(UART1_Rx_data_count != 0)
//    {
//        stc_modbus racr10;
//        UARTX_Debug(UART4,"wcr10 rata len = %d ,data:",UART1_Rx_data_count);
//        for(uint8_t i = 0; i < UART1_Rx_data_count;i++)
//            UARTX_Debug(UART4,"%#X ",UART1_Rx_Buffer[i]);
//        UARTX_Debug(UART4,"\r\n");
//        
//        errorCnt = 0;
//        ACR10Info.cmmdFault = 0;    //通讯正常
//        ACR10CmmdErr = 0;
//        
//        racr10.frame_len = UART1_Rx_data_count;
//        memcpy(racr10.frame,UART1_Rx_Buffer,racr10.frame_len);

//        if(0 != ModbusMasterParseData(&racr10))
//        {
//            if((wacr10.dev_addr == racr10.dev_addr) &&(wacr10.function == racr10.function)\
//                && (wacr10.reg_num == racr10.byte_num/2))
//            {
//                uint8_t datanum = 0;
//                if(wstep == 0)
//                {
//                    datanum = 0;
//                    ACR10Info.pt = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 2;
//                    ACR10Info.ct = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    UARTX_Debug(UART4,"PT = %d \r\n",ACR10Info.pt);
//                    UARTX_Debug(UART4,"CT = %d \r\n",ACR10Info.ct);
//                }
//                else if(wstep == 1)
//                {
//                    datanum = 0;
//                    ACR10Info.u = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 6;
//                    ACR10Info.i = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 12;
//                    ACR10Info.p = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 20;
//                    ACR10Info.q = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 28;
//                    ACR10Info.s = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 36;
//                    ACR10Info.pf = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    datanum = 44;
//                    ACR10Info.f = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
//                    
//                    UARTX_Debug(UART4,"U = %d \r\n",ACR10Info.u);
//                    UARTX_Debug(UART4,"I = %d \r\n",ACR10Info.i);
//                    UARTX_Debug(UART4,"P = %d \r\n",ACR10Info.p);
//                    UARTX_Debug(UART4,"Q = %d \r\n",ACR10Info.q);
//                    UARTX_Debug(UART4,"S = %d \r\n",ACR10Info.s);
//                    UARTX_Debug(UART4,"PF = %d \r\n",ACR10Info.pf);
//                    UARTX_Debug(UART4,"F = %d \r\n",ACR10Info.f);
//                }
//                else if(wstep == 2)
//                {
//                    datanum = 0;
//                    ACR10Info.epl = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
//                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];
//                    datanum = 4;
//                    ACR10Info.epe = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
//                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];
//                    datanum = 8;
//                    ACR10Info.eql = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
//                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];
//                    datanum = 12;
//                    ACR10Info.eqc = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
//                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];

//                    UARTX_Debug(UART4,"EPL = %d \r\n",ACR10Info.epl);
//                    UARTX_Debug(UART4,"EPE = %d \r\n",ACR10Info.epe);
//                    UARTX_Debug(UART4,"EQL = %d \r\n",ACR10Info.eql);
//                    UARTX_Debug(UART4,"EQC = %d \r\n",ACR10Info.eqc);
//                }
//            }
//        }
//    }
//    else
//    {
//        errorCnt++;
//        UARTX_Debug(UART4,"ACR10_errorCnt = %d \r\n",errorCnt);
//        if(errorCnt >= 3)
//        {
//            UARTX_Debug(UART4,"ACR10 err \r\n");
//            ACR10Info.cmmdFault = 1;
//            ACR10CmmdErr = 1;
//            errorCnt = 0;
//        }
//    }
//    
//    wstep++;
//    if(wstep == sizeof(sendData)/sizeof(sendData[0]))
//        wstep = 0;
//    
//    return 300;
//}

stc_modbus wacr10 = 
{
    .dev_addr = 0x01,//DEV_ADDRESS,
    .function = 0x03,//READ_HOLD_REG,
};
    
int  WS_OS_Task_ACR10(void * date)
{
    static uint8_t wstep = 0;
    static uint8_t errorCnt = 0;
    static uint8_t sendFlag = 0;

    if(UART1_Rx_data_count != 0)
    {
        stc_modbus racr10;
        UARTX_Debug(UART4,"ACR10- data len = %d ,data:",UART1_Rx_data_count);
        for(uint8_t i = 0; i < UART1_Rx_data_count;i++)
            UARTX_Debug(UART4,"%#X ",UART1_Rx_Buffer[i]);
        UARTX_Debug(UART4,"\r\n");
        
        errorCnt = 0;
        ACR10Info.cmmdFault = 0;    //通讯正常
        
        racr10.frame_len = UART1_Rx_data_count;
        memcpy(racr10.frame,UART1_Rx_Buffer,racr10.frame_len);

        if(0 != ModbusMasterParseData(&racr10))
        {
            if((wacr10.dev_addr == racr10.dev_addr) &&(wacr10.function == racr10.function)\
                && (wacr10.reg_num == racr10.byte_num/2))
            {
                uint8_t datanum = 0;
                
                sendFlag = 0;
                
                if(wstep == 0)
                {
                    wstep = 1;
                    datanum = 0;
                    ACR10Info.pt = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 2;
                    ACR10Info.ct = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    UARTX_Debug(UART4,"PT = %d \r\n",ACR10Info.pt);
                    UARTX_Debug(UART4,"CT = %d \r\n",ACR10Info.ct);
                }
                else if(wstep == 1)
                {
                    wstep = 2;
                    datanum = 0;
                    ACR10Info.u = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 6;
                    ACR10Info.i = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 12;
                    ACR10Info.p = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 20;
                    ACR10Info.q = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 28;
                    ACR10Info.s = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 36;
                    ACR10Info.pf = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    datanum = 44;
                    ACR10Info.f = (racr10.data[datanum] << 8) | racr10.data[datanum+1];
                    
                    UARTX_Debug(UART4,"U = %d \r\n",ACR10Info.u);
                    UARTX_Debug(UART4,"I = %d \r\n",ACR10Info.i);
                    UARTX_Debug(UART4,"P = %d \r\n",ACR10Info.p);
                    UARTX_Debug(UART4,"Q = %d \r\n",ACR10Info.q);
                    UARTX_Debug(UART4,"S = %d \r\n",ACR10Info.s);
                    UARTX_Debug(UART4,"PF = %d \r\n",ACR10Info.pf);
                    UARTX_Debug(UART4,"F = %d \r\n",ACR10Info.f);
                }
                else if(wstep == 2)
                {
                    wstep = 0;
                    datanum = 0;
                    ACR10Info.epl = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];
                    datanum = 4;
                    ACR10Info.epe = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];
                    datanum = 8;
                    ACR10Info.eql = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];
                    datanum = 12;
                    ACR10Info.eqc = (racr10.data[datanum]<<24) | (racr10.data[datanum+1]<<16) | \
                                (racr10.data[datanum+2]<<8) | racr10.data[datanum+3];

                    UARTX_Debug(UART4,"EPL = %d \r\n",ACR10Info.epl);
                    UARTX_Debug(UART4,"EPE = %d \r\n",ACR10Info.epe);
                    UARTX_Debug(UART4,"EQL = %d \r\n",ACR10Info.eql);
                    UARTX_Debug(UART4,"EQC = %d \r\n",ACR10Info.eqc);
                }
            }
        }
        
        UART1_Rx_data_count = 0;
        memset(UART1_Rx_Buffer,0,sizeof(UART1_Rx_Buffer));
        
    }

    if(sendFlag == 0)
    {
        UART1_Rx_data_count = 0;
        memset(UART1_Rx_Buffer,0,sizeof(UART1_Rx_Buffer));
        
        wacr10.reg_addr = sendData[wstep].reg_addr;
        wacr10.reg_num = sendData[wstep].reg_num;
        
        ModbusMasterPackData(&wacr10);

        UARTX_Debug(UART4,"ACR10- read data len = %d :",wacr10.frame_len);
        for(uint8_t i = 0; i < wacr10.frame_len;i++)
            UARTX_Debug(UART4,"%#X ",wacr10.frame[i]);
        UARTX_Debug(UART4,"\r\n");
        
        UART1_Rx_data_count = 0;
        UARTX_DMA_Send(USART1,wacr10.frame,wacr10.frame_len);
        
        errorCnt = 0;
        sendFlag = 1; 
    }
    
    errorCnt++;
    if(errorCnt > 5)
    {
        ACR10Info.cmmdFault = 1;
        errorCnt = 0;
        UARTX_Debug(UART4,"ACR10CmmdErr num = %d \r\n",errorCnt);
        if(errorCnt >= 30)
        {
            sendFlag = 0;
            errorCnt = 0;
        }
    }

    return 100;
}


