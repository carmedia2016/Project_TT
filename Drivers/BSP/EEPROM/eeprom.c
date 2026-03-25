#include "EEPROM/eeprom.h"
#include "systick.h"
#include "I2C/i2c.h"
#include "UART/uart.h"

#define x24Cxx_WriteEnable()    gpio_bit_reset(I2C1_WP_PORT,I2C1_WP_PIN)
#define x24Cxx_WriteDisble()    gpio_bit_set(I2C1_WP_PORT,I2C1_WP_PIN)

#define I2C1_WaitAck()  I2C1_Wait_Ack()
#define I2C1_WriteByte  I2C1_Write_Byte
#define I2C1_ReadByte   I2C1_Read_Byte

//#define I2C1_NoAck()    I2C1_Ack(1)
//#define I2C1_Ack()      I2C1_Ack(0)




/*******************************************************************************
  * 函数名：x24Cxx_WriteByte
  * 功  能：写一个字节
  * 参  数：u16Addr要写入的地址
            u8Data要写入的数据
  * 返回值：无
  * 说  明：器件地址（包含写入命令） -> 1或2个字节WORD ADDR -> 数据
*******************************************************************************/
void x24Cxx_WriteByte(uint16_t u16Addr, uint8_t u8Data)
{
    x24Cxx_WriteEnable();//使能写入
    
    IICx_Mem_Write(I2C1,x24Cxx_ADDR,u16Addr,ADDR_BYTE_NUM,&u8Data,1);
#if 0
    I2C1_Start();//起始信号	
    #if	(ADDR_BYTE_NUM == 1)//地址只有1个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD | (((uint8_t)((u16Addr >> 8) & 0x07)) << 1));//器件寻址+写+页选择位
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//只取地址的低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    #if	(ADDR_BYTE_NUM == 2)//地址有2个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD);//器件寻址+写
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)((u16Addr >> 8) & 0xFF));//地址高字节
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//地址低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    I2C1_WriteByte(u8Data);
    I2C1_WaitAck();//等待应答
    I2C1_Stop();
    
#endif    
    delay_1ms(10);      //等待eeprom内部写入完成 不能太快 
    x24Cxx_WriteDisble();//禁止写入
}

/*******************************************************************************
  * 函数名：x24Cxx_ReadByte
  * 功  能：读一个字节
  * 参  数：u16Addr要读取的地址
  * 返回值：u8Data读出的数据
  * 说  明：无

指定地址读取一个字节:
启动总线-->发送设备地址+写-->等待应答-->发送数据存储地址-->
等待应答-->发送设备地址+读-->等待应答-->读取数据-->主机发送是否应答……

*******************************************************************************/
uint8_t x24Cxx_ReadByte(uint16_t u16Addr)
{
    uint8_t u8Data = 0;
    
    IICx_Mem_Read(I2C1,x24Cxx_ADDR,u16Addr,ADDR_BYTE_NUM,&u8Data,1);
#if 0
    I2C1_Start();//起始信号	
    #if	(ADDR_BYTE_NUM == 1)//地址只有1个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD | (((uint8_t)((u16Addr >> 8) & 0x07)) << 1));//器件寻址+写+页选择位
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//只取地址的低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    #if	(ADDR_BYTE_NUM == 2)//地址有2个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD);//器件寻址+写
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)((u16Addr >> 8) & 0xFF));//地址高字节
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//地址低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    I2C1_Start();//起始信号
    I2C1_WriteByte(x24Cxx_ADDR | READ_CMD);//器件寻址+读
    I2C1_WaitAck();//等待应答
    u8Data = I2C1_ReadByte();
    I2C1_Ack(1);//I2C1_NoAck();
    
    I2C1_Stop();
#endif

    return u8Data;
}
/*******************************************************************************
  * 函数名：x24Cxx_WritePage
  * 功  能：页写
  * 参  数：u16Addr要写入的首地址；
            u8Len写入数据字节数，最大为PAGE_SIZE
            pData要写入的数据首地址
  * 返回值：无
  * 说  明：最多写入1页，防止翻卷，如果地址跨页则去掉跨页的部分
*******************************************************************************/
void x24Cxx_WritePage(uint16_t u16Addr,uint8_t *pData,uint16_t u8Len)
{
    if (u8Len > PAGE_SIZE)//长度大于页的长度
    {
        u8Len = PAGE_SIZE;
    }
    if ((u16Addr + (uint16_t)u8Len) > CAPACITY_SIZE)//超过容量
    {
        u8Len = (uint8_t)(CAPACITY_SIZE - u16Addr);
    }
    if (((u16Addr % PAGE_SIZE) + (uint16_t)u8Len) > PAGE_SIZE)//判断是否跨页
    {
        u8Len -= (uint8_t)((u16Addr + (uint16_t)u8Len) % PAGE_SIZE);//跨页，截掉跨页的部分
    }
    x24Cxx_WriteEnable();//使能写入
    
    IICx_Mem_Write(I2C1,x24Cxx_ADDR,u16Addr,ADDR_BYTE_NUM,pData,u8Len);
#if 0
    I2C1_Start();//起始信号
    #if	(ADDR_BYTE_NUM == 1)//地址只有1个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD | (((uint8_t)((u16Addr >> 8) & 0x07)) << 1));//器件寻址+写+页选择位
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//只取地址的低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    #if(ADDR_BYTE_NUM == 2)//地址有2个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD);//器件寻址+写
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)((u16Addr >> 8) & 0xFF));//地址高字节
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//地址低字节
        I2C1_WaitAck();//等待应答
    }
    #endif	
    for (uint8_t i = 0; i < u8Len; i++)
    {
        I2C1_WriteByte(*(pData + i));
        I2C1_WaitAck();//等待应答
    }
    I2C1_Stop(); 
#endif
    
    x24Cxx_WriteDisble();//禁止写入
    delay_1ms(5);
}
/*******************************************************************************
  * 函数名：x24Cxx_ReadPage
  * 功  能：页读
  * 参  数：u16Addr要读取的首地址；
            u8Len读取数据字节数，最大为PAGE_SIZE
            pBuff读取数据存入的缓存
  * 返回值：无
  * 说  明：无
*******************************************************************************/
void x24Cxx_ReadPage(uint16_t u16Addr, uint8_t *pBuff,uint16_t u8Len)
{
    if (u8Len > PAGE_SIZE)//长度大于页的长度
    {
        u8Len = PAGE_SIZE;
    }
    if ((u16Addr + (uint16_t)u8Len) > CAPACITY_SIZE)//超过容量
    {
        u8Len = (uint8_t)(CAPACITY_SIZE - u16Addr);
    }
    if (((u16Addr % PAGE_SIZE) + (uint16_t)u8Len) > PAGE_SIZE)//判断是否跨页
    {
        u8Len -= (uint8_t)((u16Addr + (uint16_t)u8Len) % PAGE_SIZE);//跨页，截掉跨页的部分
    }
    
    IICx_Mem_Read(I2C1,x24Cxx_ADDR,u16Addr,ADDR_BYTE_NUM,pBuff,u8Len);
#if 0
    I2C1_Start();//起始信号	
    #if	(ADDR_BYTE_NUM == 1)//地址只有1个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD | (((uint8_t)((u16Addr >> 8) & 0x07)) << 1));//器件寻址+写+页选择位
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//只取地址的低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    #if	(ADDR_BYTE_NUM == 2)//地址有2个字节
    {
        I2C1_WriteByte(x24Cxx_ADDR | WRITE_CMD);//器件寻址+写
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)((u16Addr >> 8) & 0xFF));//地址高字节
        I2C1_WaitAck();//等待应答
        I2C1_WriteByte((uint8_t)(u16Addr & 0xFF));//地址低字节
        I2C1_WaitAck();//等待应答
    }
    #endif
    I2C1_Start();//起始信号
    I2C1_WriteByte(x24Cxx_ADDR | READ_CMD);//器件寻址+读
    I2C1_WaitAck();//等待应答
    for (uint8_t i = 0; i < (u8Len - 1); i++)
    {
        *(pBuff + i) = I2C1_ReadByte();
        I2C1_Ack(0);
    }
    *(pBuff + u8Len - 1) = I2C1_ReadByte();
    I2C1_Ack(1);//I2C1_NoAck();//最后一个不应答
    I2C1_Stop();
#endif
}

/*******************************************************************************
  * 函数名：x24Cxx_WriteCrossPage
  * 功  能：跨页写入
  * 参  数：u16Addr - 起始地址
  *           u8Len - 写入数据的长度，最大为 PAGE_SIZE
  *           pData - 要写入的数据指针
  * 返回值：无
  * 说  明：如果写入的数据跨越了 EEPROM 页的边界，会分两次写入。
*******************************************************************************/
void x24Cxx_WriteCrossPage(uint16_t u16Addr,uint8_t *pData, uint16_t u8Len)
{
    uint16_t firstWriteLen = 0;  // 第一次写入的数据长度
    uint16_t secondWriteLen = 0; // 第二次写入的数据长度

    // 计算第一次写入的数据长度，不能超过当前页的剩余空间
    firstWriteLen = PAGE_SIZE - (u16Addr % PAGE_SIZE);
    if (u8Len <= firstWriteLen) 
    {
        secondWriteLen = 0;  // 不需要跨页
    } else 
    {
        secondWriteLen = u8Len - firstWriteLen;  // 第二次写入的数据长度
        firstWriteLen = u8Len - secondWriteLen;  // 第一次写入的数据长度
    }

    // 写入第一部分数据（当前页）
    x24Cxx_WritePage(u16Addr, pData,firstWriteLen);

    // 写入第二部分数据（下一页）
    if (secondWriteLen > 0) 
    {
        x24Cxx_WritePage(u16Addr + firstWriteLen, pData + firstWriteLen,secondWriteLen);
    }
}

/*******************************************************************************
  * 函数名：x24Cxx_Read_nByte
  * 功  能：连续读多个字节
  * 参  数：u16Addr - 起始地址
  *           u8Len - 写入数据的长度
  *           pData - 读取的数据指针
  * 返回值：无
*******************************************************************************/
void x24Cxx_Read_nByte(uint16_t u16Addr,uint8_t *pData, uint16_t u8Len)
{
    IICx_Mem_Read(I2C1,x24Cxx_ADDR,u16Addr,ADDR_BYTE_NUM,pData,u8Len);
}

/*******************************************************************************
  * 函数名：x24Cxx_WriteMultiPage
  * 功  能：连续多页写入
  * 参  数：u16Addr - 起始地址
  *         pData   - 要写入的数据指针
  *         u16Len  - 写入数据的总长度
  * 返回值：无
  * 说  明：自动处理跨页写入，支持任意长度的连续写入
*******************************************************************************/
void x24Cxx_WriteMultiPage(uint16_t u16Addr, uint8_t *pData, uint16_t u16Len)
{
    uint16_t remaining = u16Len;  // 剩余需要写入的数据长度
    uint16_t writeLen = 0;        // 单次写入长度
    uint16_t pageOffset = 0;      // 当前页内偏移量

    // 检查地址和长度是否超出容量
    if ((u16Addr + u16Len) > CAPACITY_SIZE) {
        return; // 超出容量，直接返回
    }

    while (remaining > 0) {
        // 计算当前页剩余空间
        pageOffset = u16Addr % PAGE_SIZE;
        writeLen = PAGE_SIZE - pageOffset;

        // 调整写入长度（不超过剩余数据量）
        writeLen = (writeLen > remaining) ? remaining : writeLen;

        // 执行页写入
        x24Cxx_WritePage(u16Addr, pData, writeLen);

        // 更新参数
        u16Addr += writeLen;  // 地址递增
        pData += writeLen;    // 数据指针偏移
        remaining -= writeLen; // 剩余长度减少

        // 添加必要的延时（根据器件要求）
        delay_1ms(10);
    }
}

/*******************************************************************************
  * 函数名：x24Cxx_ReadMultiPage
  * 功  能：连续多页读取
  * 参  数：u16Addr - 起始地址
  *         pData   - 读取数据存入的缓存
  *         u16Len  - 读取数据的总长度
  * 返回值：无
  * 说  明：自动处理跨页读取，支持任意长度的连续读取
*******************************************************************************/
void x24Cxx_ReadMultiPage(uint16_t u16Addr, uint8_t *pData, uint16_t u16Len)
{
    uint16_t remaining = u16Len;  // 剩余需要读取的数据长度
    uint16_t readLen = 0;         // 单次读取长度
    uint16_t pageOffset = 0;      // 当前页内偏移量

    // 检查地址和长度是否超出容量
    if ((u16Addr + u16Len) > CAPACITY_SIZE) {
        return; // 超出容量，直接返回
    }

    while (remaining > 0) 
    {
        // 计算当前页剩余空间
        pageOffset = u16Addr % PAGE_SIZE;
        readLen = PAGE_SIZE - pageOffset;

        // 调整读取长度（不超过剩余数据量）
        readLen = (readLen > remaining) ? remaining : readLen;

        // 执行页读取
        x24Cxx_ReadPage(u16Addr, pData, readLen);

        // 更新参数
        u16Addr += readLen;  // 地址递增
        pData += readLen;    // 数据指针偏移
        remaining -= readLen; // 剩余长度减少
    }
}
//检查AT24CXX是否正常
//这里用了24XX的最后一个地址(255)来存储标志字.
//如果用其他24C系列,这个地址要修改
//返回1:检测失败
//返回0:检测成功
uint8_t x24Cxx_Check(void)
{
    uint8_t temp = 0x1;
    temp = x24Cxx_ReadByte(0); //避免每次开机都写AT24CXX
    UARTX_Debug(UART4,"temp = %#X \r\n",temp);
    if (temp == 0x55)   return 0;
    else//排除第一次初始化的情况
    {
        x24Cxx_WriteByte(0, 0x55);
        temp = x24Cxx_ReadByte(0);
        UARTX_Debug(UART4,"temp1 = %#X \r\n",temp);
        if (temp == 0x55)   return 0;
    }
    return 1;
}

void EEPROM_Init(void)
{
    //I2C1_Soft_Pin_Init();
    I2C1_Pin_Init();
    IICX_Config(I2C1,x24Cxx_ADDR);
    
    delay_1ms(10);
    if(x24Cxx_Check())
    {
        UARTX_Debug(UART4,"x24Cxx_Check Err \r\n");
    }
    else    //自检成功
    {
        UARTX_Debug(UART4,"x24Cxx_Check Ok \r\n");
    }
    
//    uint8_t buf[32];
//    for(uint8_t i = 0;i < 32;i++)
//        buf[i] = i+100;
//    
//    x24Cxx_WriteCrossPage(15,buf,32);
//    
//    uint8_t buf1[32];
//    x24Cxx_Read_nByte(15,buf1,32);
//    for(uint8_t i = 0;i < 32;i++)
//        UARTX_Debug(UART4,"buf1[%d] = %d \n",i,buf1[i]);
//    
//    UARTX_Debug(UART4,"\n");
}
