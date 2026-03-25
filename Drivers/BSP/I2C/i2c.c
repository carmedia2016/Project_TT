#include "I2C/i2c.h"
#include "systick.h"

//I2C0 PB8：SCL  PB9：SDA
//---SCL
#define I2C0_SDA_CLK_PORT   RCU_GPIOB
#define I2C0_SCL_CLK_PORT   RCU_GPIOB

#define I2C0_SCL_PORT    GPIOB
#define I2C0_SCL_PIN     GPIO_PIN_8

//---SDA
#define I2C0_SDA_PORT    GPIOB
#define I2C0_SDA_PIN     GPIO_PIN_9

#define I2C0_SCL_SET    gpio_bit_set(I2C0_SCL_PORT, I2C0_SCL_PIN)
#define I2C0_SCL_RESET  gpio_bit_reset(I2C0_SCL_PORT, I2C0_SCL_PIN)
            

#define I2C0_SDA_SET    gpio_bit_set(I2C0_SDA_PORT, I2C0_SDA_PIN)
#define I2C0_SDA_RESET  gpio_bit_reset(I2C0_SDA_PORT, I2C0_SDA_PIN)

#define I2C0_SDA_INData   gpio_input_bit_get(I2C0_SDA_PORT, I2C0_SDA_PIN)

#define I2C0_SDA_IN()  {GPIO_CTL1(GPIOB)&=~GPIO_MODE_MASK(1);GPIO_CTL1(GPIOB)|=GPIO_MODE_SET(1,0x8);}//PB9输入模式
#define I2C0_SDA_OUT() {GPIO_CTL1(GPIOB)&=~GPIO_MODE_MASK(1);GPIO_CTL1(GPIOB)|=GPIO_MODE_SET(1,0x3);}//PB9输出模式


//I2C1 PB10：SCL  PB11：SDA    PB12:WP

#define I2C1_SDA_CLK_PORT   RCU_GPIOB
#define I2C1_SCL_CLK_PORT   RCU_GPIOB
#define I2C1_WP_CLK_PORT    RCU_GPIOB
//---SCL
#define I2C1_SCL_PORT    GPIOB
#define I2C1_SCL_PIN     GPIO_PIN_10
//---SDA
#define I2C1_SDA_PORT    GPIOB
#define I2C1_SDA_PIN     GPIO_PIN_11
            
#define I2C1_SCL_SET    gpio_bit_set(I2C1_SCL_PORT, I2C1_SCL_PIN)
#define I2C1_SCL_RESET  gpio_bit_reset(I2C1_SCL_PORT, I2C1_SCL_PIN)

#define I2C1_SDA_SET    gpio_bit_set(I2C1_SDA_PORT, I2C1_SDA_PIN)
#define I2C1_SDA_RESET  gpio_bit_reset(I2C1_SDA_PORT, I2C1_SDA_PIN)
            
#define I2C1_SDA_INData   gpio_input_bit_get(I2C1_SDA_PORT, I2C1_SDA_PIN)
            
#define I2C1_SDA_IN()  {GPIO_CTL1(GPIOB)&=~GPIO_MODE_MASK(3);GPIO_CTL1(GPIOB)|=GPIO_MODE_SET(3,0x8);}//PB11输入模式
#define I2C1_SDA_OUT() {GPIO_CTL1(GPIOB)&=~GPIO_MODE_MASK(3);GPIO_CTL1(GPIOB)|=GPIO_MODE_SET(3,0x3);}//PB11输出模式



#define I2C_Delay()          delay_1us(2) //要改变请修改delay_us()中的数值即可

#define I2C0_SPEED              400000

void I2C1_WP_Pin_Init(void)
{
    /* enable GPIOB clock */
    rcu_periph_clock_enable(I2C1_WP_CLK_PORT);
    /* PB12:WP  */
    gpio_init(I2C1_WP_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, I2C1_WP_PIN);
    
    gpio_bit_reset(I2C1_WP_PORT,I2C1_WP_PIN);
}

void I2C0_Pin_Init(void)
{
    rcu_periph_clock_enable(RCU_AF);//使能映射功能的时钟
    //使能GPIOB端口的外设时
    rcu_periph_clock_enable(I2C0_SDA_CLK_PORT);
    
    /* PB8：I2C0_SCL  PB9：I2C0_SDA */
    gpio_init(I2C0_SCL_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ, I2C0_SCL_PIN | I2C0_SDA_PIN);
    gpio_pin_remap_config(GPIO_I2C0_REMAP, ENABLE); //打开重映射
}

// I2C1引脚 初始化
void I2C1_Pin_Init(void)
{
    /* enable GPIOB clock */
    rcu_periph_clock_enable(I2C1_SDA_CLK_PORT);

    /* I2C1 PB10：SCL  PB11：SDA */
    gpio_init(I2C1_SCL_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ, I2C1_SCL_PIN | I2C1_SDA_PIN);
    
    I2C1_WP_Pin_Init();
}

/* IIC配置函数   */
void IICX_Config(uint32_t i2c_periph,uint32_t addr)
{
    //使能IIC时钟
    if(i2c_periph == I2C0)
    {
        rcu_periph_clock_enable(RCU_I2C0);
    }
    else if(i2c_periph == I2C1)
    {
        rcu_periph_clock_enable(RCU_I2C1);
    }
    //配置I2C0 时钟
    i2c_clock_config(i2c_periph, I2C0_SPEED, I2C_DTCY_2);
    //配置为I2C模式,I2C从机设备使用7位地址为I2C0_SLAVE_ADDRESS7(0xA0)
    i2c_mode_addr_config(i2c_periph,I2C_I2CMODE_ENABLE, I2C_ADDFORMAT_7BITS, addr);
    //使能I2C外设
    i2c_enable(i2c_periph);
    //I2C_ACK_ENABLE:ACKEN=1,允许发送ACK应答
    i2c_ack_config(i2c_periph, I2C_ACK_ENABLE);
}
/*******************************************************************************
  * 函数名：IICx_Mem_Write
  * 功  能：IIC写入数据
  * 参  数：uint32_t i2c_periph : I2C外设
            uint8_t DevAddress  : 从设备地址
            uint16_t MemAddress : 操作的内存地址
            uint8_t MenAddrSize : 地址长度
            uint8_t* ndata      : 数据缓存
            uint8_t size        : 数据长度
            pBuff读取数据存入的缓存
  * 返回值：无
  * 说  明：无
*******************************************************************************/
void IICx_Mem_Write(uint32_t i2c_periph,uint8_t DevAddress,uint16_t MemAddress,uint8_t MenAddrSize,uint8_t* ndata,uint8_t size)
{
    /* wait until I2C bus is idle */
    while(i2c_flag_get(i2c_periph, I2C_FLAG_I2CBSY));

    /* send a start condition to I2C bus */
    i2c_start_on_bus(i2c_periph);

    /* wait until SBSEND bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_SBSEND));

    /* send slave address to I2C bus */
    i2c_master_addressing(i2c_periph, DevAddress, I2C_TRANSMITTER);

    /* wait until ADDSEND bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_ADDSEND));

    /* clear the ADDSEND bit */
    i2c_flag_clear(i2c_periph,I2C_FLAG_ADDSEND);

    if(MenAddrSize > 1)
    {
        /* wait until the transmit data buffer is empty */
        while(SET != i2c_flag_get(i2c_periph, I2C_FLAG_TBE));

        /* send the EEPROM's internal address to write to : only one byte address */
        i2c_data_transmit(i2c_periph, MemAddress >> 8);
    }
    /* wait until BTC bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_BTC));
    
    /* send the EEPROM's internal address to write to : only one byte address */
    i2c_data_transmit(i2c_periph, MemAddress & 0xFF);

    /* wait until BTC bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_BTC));

    for(uint8_t i=0;i < size;i++)
    {

        /* send the byte to be written */
        i2c_data_transmit(i2c_periph, *(ndata+i)); 

        /* wait until BTC bit is set */
        while(!i2c_flag_get(i2c_periph, I2C_FLAG_TBE));

    }

    /* send a stop condition to I2C bus */
    i2c_stop_on_bus(i2c_periph);

    /* wait until the stop condition is finished */
    while(I2C_CTL0(i2c_periph)&0x0200);
}

/*******************************************************************************
  * 函数名：IICx_Mem_Read
  * 功  能：IIC读出数据
  * 参  数：uint32_t i2c_periph : I2C外设
            uint8_t DevAddress  : 从设备地址
            uint16_t MemAddress : 操作的内存地址
            uint8_t MenAddrSize : 地址长度
            uint8_t* ndata      : 数据缓存
            uint8_t size        : 数据长度
  * 返回值：无
  * 说  明：无
*******************************************************************************/
void IICx_Mem_Read(uint32_t i2c_periph,uint8_t DevAddress,uint16_t MemAddress,uint8_t MenAddrSize,uint8_t* ndata,uint8_t size)
{
    /* wait until I2C bus is idle */
    while(i2c_flag_get(i2c_periph, I2C_FLAG_I2CBSY));

    if(2 == size)
    {
        i2c_ackpos_config(i2c_periph,I2C_ACKPOS_NEXT);
    }
    
    /* send a start condition to I2C bus */
    i2c_start_on_bus(i2c_periph);
    
    /* wait until SBSEND bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_SBSEND));
    
    /* send slave address to I2C bus */
    i2c_master_addressing(i2c_periph, DevAddress, I2C_TRANSMITTER);
    
    /* wait until ADDSEND bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_ADDSEND));
    
    /* clear the ADDSEND bit */
    i2c_flag_clear(i2c_periph, I2C_FLAG_ADDSEND);
    
    /* wait until the transmit data buffer is empty */
    while(SET != i2c_flag_get( i2c_periph , I2C_FLAG_TBE));

    /* enable i2c_periph*/
    i2c_enable(i2c_periph);
    
    if(MenAddrSize > 1)
    {
        /* send the EEPROM's internal address to write to */
        i2c_data_transmit(i2c_periph, MemAddress >> 8);  
        
        /* wait until BTC bit is set */
        while(!i2c_flag_get(i2c_periph, I2C_FLAG_BTC));
    }
    /* send the EEPROM's internal address to write to */
    i2c_data_transmit(i2c_periph, MemAddress & 0xFF);  
    
    /* wait until BTC bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_BTC));
    
    //delay_1us(10);
    
    /* send a start condition to I2C bus */
    i2c_start_on_bus(i2c_periph);
    
    /* wait until SBSEND bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_SBSEND));
    
    /* send slave address to I2C bus */
    i2c_master_addressing(i2c_periph, DevAddress, I2C_RECEIVER);

    if(size < 3){
        /* disable acknowledge */
        i2c_ack_config(i2c_periph,I2C_ACK_DISABLE);
    }
    
    /* wait until ADDSEND bit is set */
    while(!i2c_flag_get(i2c_periph, I2C_FLAG_ADDSEND));
    
    /* clear the ADDSEND bit */
    i2c_flag_clear(i2c_periph,I2C_FLAG_ADDSEND);
    
    if(1 == size){
        /* send a stop condition to I2C bus */
        i2c_stop_on_bus(i2c_periph);
    }
    
    /* while there is data to be read */
    while(size){
        if(3 == size){
            /* wait until BTC bit is set */
            while(!i2c_flag_get(i2c_periph, I2C_FLAG_BTC));

            /* disable acknowledge */
            i2c_ack_config(i2c_periph,I2C_ACK_DISABLE);
        }
        if(2 == size){
            /* wait until BTC bit is set */
            while(!i2c_flag_get(i2c_periph, I2C_FLAG_BTC));
            
            /* send a stop condition to I2C bus */
            i2c_stop_on_bus(i2c_periph);
        }
        
        //delay_1us(2);
        /* wait until the RBNE bit is set and clear it */
        if(i2c_flag_get(i2c_periph, I2C_FLAG_RBNE)){
            /* read a byte from the EEPROM */
            *ndata = i2c_data_receive(i2c_periph);
            
            /* point to the next location where the byte read will be saved */
            ndata++; 
            
            /* decrement the read bytes counter */
            size--;
        } 
    }
    
    /* wait until the stop condition is finished */
    while(I2C_CTL0(i2c_periph)&0x0200);
    
    /* enable acknowledge */
    i2c_ack_config(i2c_periph, I2C_ACK_ENABLE);

    i2c_ackpos_config(i2c_periph, I2C_ACKPOS_CURRENT);
}

#if 0
// I2C0引脚 初始化
void I2C0_Soft_Pin_Init(void)
{
    /* enable GPIOB clock */
    rcu_periph_clock_enable(I2C0_SDA_CLK_PORT);
    /* enable I2C0 clock */

    /* PB8：I2C0_SCL  PB9：I2C0_SDA */
    gpio_init(I2C0_SCL_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, I2C0_SCL_PIN);
    gpio_init(I2C0_SDA_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, I2C0_SDA_PIN);
    
    I2C0_SCL_SET;   //置IIC总线空闲
    I2C0_SDA_SET;
}


// I2C1引脚 初始化
void I2C1_Soft_Pin_Init(void)
{
    /* enable GPIOB clock */
    rcu_periph_clock_enable(I2C1_SDA_CLK_PORT);

    /* I2C1 PB10：SCL  PB11：SDA    PB12:WP */
    gpio_init(I2C1_SCL_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, I2C1_SCL_PIN);
    gpio_init(I2C1_SDA_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, I2C1_SDA_PIN);
    
    I2C1_WP_Pin_Init();
    
    I2C1_SCL_SET;   //置IIC总线空闲
    I2C1_SDA_SET;
}



/******************************************************************************
* Function Name --> SDA_OUT
* Description   --> SDA输出配置
* Input         --> none
* Output        --> none
* Reaturn       --> none 
******************************************************************************/
//void I2C0_SDA_OUT(void)
//{
//    gpio_init(I2C0_SDA_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, I2C0_SDA_PIN);
//}

//void I2C1_SDA_OUT(void)
//{
////    gpio_init(I2C1_SDA_PORT, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, I2C1_SDA_PIN);
//}

/******************************************************************************
* Function Name --> SDA_IN
* Description   --> SDA输入配置
* Input         --> none
* Output        --> none
* Reaturn       --> none 
******************************************************************************/
//void I2C0_SDA_IN(void)
//{
//    gpio_init(I2C0_SDA_PORT, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, I2C0_SDA_PIN);
//}

//void I2C1_SDA_IN(void)
//{
//    gpio_init(I2C1_SDA_PORT, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, I2C1_SDA_PIN);
//}

/******************************************************************************
* Function Name --> IIC启动
* Description   --> SCL高电平期间，SDA由高电平突变到低电平时启动总线
*                   SCL: __________
*                                  \__________
*                   SDA: _____
*                             \_______________
* Input         --> none
* Output        --> none
* Reaturn       --> none 
******************************************************************************/
void I2C0_Start(void)
{
    I2C0_SDA_OUT(); //设置成输出

    I2C0_SDA_SET;   //为SDA下降启动做准备
    I2C0_SCL_SET;   //在SCL高电平时，SDA为下降沿时候总线启动

    I2C_Delay();
    I2C0_SDA_RESET; //突变，总线启动
    I2C_Delay();
    I2C0_SCL_RESET;
}  

void I2C1_Start(void)
{
    I2C1_SDA_OUT(); //设置成输出

    I2C1_SDA_SET;   //为SDA下降启动做准备
    I2C1_SCL_SET;   //在SCL高电平时，SDA为下降沿时候总线启动

    I2C_Delay();
    I2C1_SDA_RESET; //突变，总线启动
    I2C_Delay();
    I2C1_SCL_RESET;
}
/******************************************************************************
* Function Name --> IIC停止
* Description   --> SCL高电平期间，SDA由低电平突变到高电平时停止总线
*                   SCL: ____________________
*                                  __________
*                   SDA: _________/
* Input         --> none
* Output        --> none
* Reaturn       --> none 
******************************************************************************/
void I2C0_Stop(void)
{
    I2C0_SDA_OUT(); //设置成输出
    
    I2C0_SCL_RESET;
    I2C0_SDA_RESET; //为SDA上升做准备

    I2C_Delay();
    I2C0_SCL_SET;   //在SCL高电平时，SDA为上升沿时候总线停止
    I2C_Delay();
    I2C0_SDA_SET;   //突变，总线停止
    I2C_Delay();
}

void I2C1_Stop(void)
{
    I2C1_SDA_OUT(); //设置成输出
    
    I2C1_SCL_RESET;
    I2C1_SDA_RESET; //为SDA上升做准备

    I2C_Delay();
    I2C1_SCL_SET;   //在SCL高电平时，SDA为上升沿时候总线停止
    I2C_Delay();
    I2C1_SDA_SET;   //突变，总线停止
    I2C_Delay();
}

/******************************************************************************
* Function Name --> 主机向从机发送应答信号
* Description   --> none
* Input         --> ack：应答信号
*                      0：应答信号
*                      1：非应答信号
* Output        --> none
* Reaturn       --> none 
******************************************************************************/
void I2C0_Ack(uint8_t ack)
{
    I2C0_SCL_RESET;
    
    I2C0_SDA_OUT(); //设置成输出
    
    if(ack)   I2C0_SDA_SET;   //放上应答信号电平
    else        I2C0_SDA_RESET;

    I2C_Delay();
    I2C0_SCL_SET;   //为SCL下降做准备
    I2C_Delay();
    I2C0_SCL_RESET; //突变，将应答信号发送过去
}

void I2C1_Ack(uint8_t ack)
{
    I2C1_SCL_RESET;
    I2C1_SDA_OUT(); //设置成输出
    
    if(ack)   I2C1_SDA_SET;	//放上应答信号电平
    else        I2C1_SDA_RESET;

    I2C_Delay();
    I2C1_SCL_SET;   //为SCL下降做准备
    I2C_Delay();
    I2C1_SCL_RESET; //突变，将应答信号发送过去
}

uint8_t I2C0_Wait_Ack(void)
{
    uint8_t uErrTime = 0;
    
    I2C0_SDA_SET;   delay_1us(1);
    I2C0_SDA_IN();  //设置成输入

    I2C0_SCL_SET;   delay_1us(1);
   
    while(I2C0_SDA_INData)  //读入应答位
    {
        uErrTime++;
        if(uErrTime > 250)
        {
            I2C0_Stop();
            return 1;
        }
    }
    I2C0_SCL_RESET;
    
    return 0;   //返回应答信号
    
}

uint8_t I2C1_Wait_Ack(void)
{
    uint8_t uErrTime = 0;
    
    I2C1_SDA_IN();  //设置成输入
    
    I2C1_SDA_SET;   delay_1us(1);
    I2C1_SCL_SET;   delay_1us(1);
   
    while(I2C1_SDA_INData)  //读入应答位
    {
        uErrTime++;
        if(uErrTime > 250)
        {
            I2C1_Stop();
            return 1;
        }
    }
    I2C1_SCL_RESET;
    
    return 0;   //返回应答信号
    
}
/******************************************************************************
* Function Name --> 向IIC总线发送一个字节数据
* Description   --> none
* Input         --> dat：要发送的数据
* Output        --> none
* Reaturn       --> ack：返回应答信号
******************************************************************************/
uint8_t I2C0_Write_Byte(uint8_t dat)
{
    uint8_t i;

    I2C0_SDA_OUT();	//设置成输出
    I2C0_SCL_RESET;
    
    for(i = 0;i < 8;i++)
    {
        if((dat & 0x80) >> 7)
            I2C0_SDA_SET;   //判断发送位，先发送高位
        else    
            I2C0_SDA_RESET;

        dat <<= 1;    //数据左移一位
        I2C_Delay();
        I2C0_SCL_SET;   //为SCL下降做准备
        I2C_Delay();
        I2C0_SCL_RESET; //突变，将数据位发送过去
        I2C_Delay();
        
    }   //字节发送完成，开始接收应答信号

    return 0;	//返回应答信号
}

uint8_t I2C1_Write_Byte(uint8_t dat)
{
    uint8_t i;

    I2C1_SDA_OUT();	//设置成输出
    I2C1_SCL_RESET;
    
    for(i = 0;i < 8;i++)
    {
        if((dat & 0x80) >> 7)
            I2C1_SDA_SET;   //判断发送位，先发送高位
        else    
            I2C1_SDA_RESET;

        dat <<= 1;    //数据左移一位
        I2C_Delay();
        I2C1_SCL_SET;   //为SCL下降做准备
        I2C_Delay();
        I2C1_SCL_RESET; //突变，将数据位发送过去
        I2C_Delay();
        
    }   //字节发送完成，开始接收应答信号

    return 0;	//返回应答信号
}
/******************************************************************************
* Function Name --> 从IIC总线上读取一个字节数据
* Description   --> none
* Input         --> none
* Output        --> none
* Reaturn       --> x：读取到的数据
******************************************************************************/
uint8_t I2C0_Read_Byte(void)
{
    uint8_t i;
    uint8_t receive = 0;

//    I2C0_SDA_SET;    //首先置数据线为高电平

    I2C0_SDA_IN();   //设置成输入

    for(i = 0;i < 8;i++)
    {
        I2C0_SCL_RESET;
        I2C_Delay();
        I2C0_SCL_SET;   //突变
        receive <<= 1;
        if(I2C0_SDA_INData) receive++;
        delay_1us(1);
//        I2C_Delay();
    }   //数据接收完成
    I2C0_SCL_RESET;

    return receive;   //返回读取到的数据
}


uint8_t I2C1_Read_Byte(void)
{
    uint8_t i;
    uint8_t receive = 0;

//    I2C1_SDA_SET;    //首先置数据线为高电平

    I2C1_SDA_IN();   //设置成输入

    for(i = 0;i < 8;i++)
    {
        I2C1_SCL_RESET;
        I2C_Delay();
        I2C1_SCL_SET;   //突变
        receive <<= 1;
        if(I2C1_SDA_INData) receive++;
        delay_1us(1);
//        I2C_Delay();
    }   //数据接收完成
    I2C1_SCL_RESET;

    return receive;   //返回读取到的数据
}
#endif
