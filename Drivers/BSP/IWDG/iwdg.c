#include "IWDG/iwdg.h"

#include "systick.h"

void iwdg_init(uint8_t prer, uint16_t rlr)
{
    // 开启内部低速RC振荡器（40kHz）
    rcu_osci_on(RCU_IRC40K);

    // 等待时钟稳定
    while(SUCCESS != rcu_osci_stab_wait(RCU_IRC40K));
    
    // 设置重装载值和预分频 1000/(40k/64) = 1.6s
    fwdgt_config(rlr, prer);
    
    // 启动看门狗
    fwdgt_enable();
}

void feed_iwdg(void)
{
    fwdgt_counter_reload();
}

