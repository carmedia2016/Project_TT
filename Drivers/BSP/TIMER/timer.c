#include "TIMER/timer.h"
#include "IWDG/iwdg.h"

uint8_t Timer0Flag = 0;

// Tout = (prescaler+1)×(period+1)/SystemCoreClock
void TIMER0_UP_Init(void)
{
    /* TIMER0 configuration: generate PWM signals with different duty cycles:
       TIMER0CLK = SystemCoreClock / 108 = 1MHz */
    timer_parameter_struct timer_initpara;

    rcu_periph_clock_enable(RCU_TIMER0);
    timer_deinit(TIMER0);

    /* TIMER0 configuration */
    timer_initpara.prescaler         = 107;
    timer_initpara.alignedmode       = TIMER_COUNTER_EDGE;
    timer_initpara.counterdirection  = TIMER_COUNTER_UP;
    timer_initpara.period            = 999;
    timer_initpara.clockdivision     = TIMER_CKDIV_DIV1;
    timer_initpara.repetitioncounter = 0;
    timer_init(TIMER0,&timer_initpara);

    nvic_irq_enable(TIMER0_UP_IRQn,4,0);
    timer_interrupt_enable(TIMER0,TIMER_INT_UP);
    timer_auto_reload_shadow_enable(TIMER0);
    timer_enable(TIMER0);
}


void TIMER0_UP_IRQHandler(void)
{
    static uint16_t TIMER0Cnt = 0;
    //清除中断标志
    timer_interrupt_flag_clear(TIMER0,TIMER_FLAG_UP);
    
    TIMER0Cnt++;
    if(TIMER0Cnt >= 500) //500ms
    {
        feed_iwdg();
        TIMER0Cnt = 0;
    }
}
