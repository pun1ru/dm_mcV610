#include "system_init.h"

#include "WS2812.h"
#include "bsp_timer.h"
#include "spi.h"
#include "system_define.h"

void Base_Init(void)
{
    BSP_Timer_Init(SYSTEM_CPU_FREQUENCY_MHZ);
    WS2812_SPI_Init(&hspi6);
}
