#ifndef I2C_H
#define I2C_H

#include "gd32f10x.h"

#define I2C1_WP_PORT    GPIOB
#define I2C1_WP_PIN     GPIO_PIN_12


//IIC所有操作函数
void I2C0_Soft_Pin_Init(void);
void I2C0_Start(void);   //I2C0启动
void I2C0_Stop(void);    //I2C0停止
uint8_t I2C0_Wait_Ack(void);
void I2C0_Ack(uint8_t a); //主机向从机发送应答信号
uint8_t I2C0_Write_Byte(uint8_t dat);  //向I2C0总线发送一个字节数据
uint8_t I2C0_Read_Byte(void); //从I2C0总线上读取一个字节数据


void I2C0_Pin_Init(void);
void I2C1_Pin_Init(void);
void IICX_Config(uint32_t i2c_periph,uint32_t addr);
void IICx_Mem_Read(uint32_t i2c_periph,uint8_t DevAddress,uint16_t MemAddress,uint8_t MenAddrSize,uint8_t* ndata,uint8_t size);
void IICx_Mem_Write(uint32_t i2c_periph,uint8_t DevAddress,uint16_t MemAddress,uint8_t MenAddrSize,uint8_t* ndata,uint8_t size);


void I2C1_Soft_Pin_Init(void);
void I2C1_Start(void);   //I2C0启动
void I2C1_Stop(void);    //I2C0停止
void I2C1_Ack(uint8_t a); //主机向从机发送应答信号
uint8_t I2C1_Wait_Ack(void);
uint8_t I2C1_Write_Byte(uint8_t dat);  //向I2C0总线发送一个字节数据
uint8_t I2C1_Read_Byte(void); //从I2C0总线上读取一个字节数据


#endif
