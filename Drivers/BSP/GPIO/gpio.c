#include "GPIO/gpio.h"
#include "systick.h"

void LED_Init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    /* PA0 推挽输出 */ 
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0);
    gpio_bit_set(GPIOA, GPIO_PIN_0);
}

void LED_On(void)
{
    gpio_bit_reset(GPIOA, GPIO_PIN_0);
}

void LED_Off(void)
{
    gpio_bit_set(GPIOA, GPIO_PIN_0);
}


int  WS_OS_Task_LED(void * date)
{
    gpio_bit_write(GPIOA, GPIO_PIN_0, 
        (bit_status)(1 - gpio_input_bit_get(GPIOA,GPIO_PIN_0)));

    return 1000;
}
void DIDO_Init(void)
{
    rcu_periph_clock_enable(RCU_GPIOE);
    /* DI PE0,2 上拉输入 */ 
    gpio_init(GPIOE, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_2);
    /* DO PE1,3 开漏输出 */ 
    gpio_init(GPIOE, GPIO_MODE_OUT_OD, GPIO_OSPEED_50MHZ, GPIO_PIN_1 | GPIO_PIN_3);
    
//    gpio_bit_set(GPIOE, GPIO_PIN_1 | GPIO_PIN_3);
}

uint8_t Get_DI_States(uint8_t di_num)
{
    uint8_t io = 0;
    if(di_num == 0)
        io = GPIO_PIN_0;
    else
        io = GPIO_PIN_2;
    return gpio_input_bit_get(GPIOE,io);
}

void Set_DO_States(uint8_t do_num,uint8_t state)
{
    uint8_t io = 0;
    if(do_num == 0)
        io = GPIO_PIN_1;
    else
        io = GPIO_PIN_3;
    
    gpio_bit_write(GPIOE,io,(bit_status)state);
}

