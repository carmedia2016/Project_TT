#ifndef __IWDG_H__
#define __IWDG_H__


#include "gd32f10x.h"

void iwdg_init(uint8_t prer, uint16_t rlr);
void feed_iwdg(void);


#endif
