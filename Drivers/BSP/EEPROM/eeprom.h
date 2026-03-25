#ifndef EEPROM_H
#define EEPROM_H

#include "gd32f10x.h"


#define READ_CMD    1
#define WRITE_CMD   0

#define x24C32      //器件名称，AT24C32、AT24C64、AT24C128、AT24C256、AT24C512
#define x24Cxx_ADDR    0xA0    //设备硬件地址

#ifdef x24C32
    #define PAGE_NUM        128     //页数
    #define PAGE_SIZE       32      //页面大小(字节)
    #define CAPACITY_SIZE   (PAGE_NUM * PAGE_SIZE)	//总容量(字节)
    #define ADDR_BYTE_NUM   2       //地址字节个数
#endif
 
#ifdef x24C64
    #define PAGE_NUM        256 //页数
    #define PAGE_SIZE       32  //页面大小(字节)
    #define CAPACITY_SIZE   (PAGE_NUM * PAGE_SIZE)	//总容量(字节)
    #define ADDR_BYTE_NUM   2   //地址字节个数
#endif
 
#ifdef x24C128
    #define PAGE_NUM        256 //页数
    #define PAGE_SIZE       64  //页面大小(字节)
    #define CAPACITY_SIZE   (PAGE_NUM * PAGE_SIZE)	//总容量(字节)
    #define ADDR_BYTE_NUM   2   //地址字节个数
#endif
 
#ifdef x24C256
    #define PAGE_NUM        512 //页数
    #define PAGE_SIZE       64  //页面大小(字节)
    #define CAPACITY_SIZE   (PAGE_NUM * PAGE_SIZE)	//总容量(字节)
    #define ADDR_BYTE_NUM   2   //地址字节个数
#endif
 
#ifdef x24C512
    #define PAGE_NUM        512 //页数
    #define PAGE_SIZE       128 //页面大小(字节) 
    #define CAPACITY_SIZE   (PAGE_NUM * PAGE_SIZE)	//总容量(字节)
    #define ADDR_BYTE_NUM   2   //地址字节个数
#endif


void EEPROM_Init(void);
void x24Cxx_WriteByte(uint16_t u16Addr, uint8_t u8Data);
uint8_t x24Cxx_ReadByte(uint16_t u16Addr);
void x24Cxx_WritePage(uint16_t u16Addr, uint8_t *pData, uint16_t u8Len);
void x24Cxx_ReadPage(uint16_t u16Addr,  uint8_t *pBuff, uint16_t u8Len);
void x24Cxx_WriteCrossPage(uint16_t u16Addr, uint8_t *pData, uint16_t u8Len);
void x24Cxx_Read_nByte(uint16_t u16Addr,uint8_t *pData, uint16_t u8Len);

void x24Cxx_WriteMultiPage(uint16_t u16Addr, uint8_t *pData, uint16_t u16Len);
void x24Cxx_ReadMultiPage(uint16_t u16Addr, uint8_t *pData, uint16_t u16Len);
#endif
