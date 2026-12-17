#include "system_init.h"

#include "WS2812.h"
#include "bsp_gpio.h"
#include "bsp_timer.h"
#include "spi.h"
#include "system_define.h"

static const BSP_GPIO_Pin_t pc15 = {GPIOC, GPIO_PIN_15};

void Base_Init(void)
{
    BSP_GPIO_Write(&pc15, BSP_GPIO_LEVEL_HIGH);
    BSP_Timer_Init(SYSTEM_CPU_FREQUENCY_MHZ);
    WS2812_SPI_Init(&hspi6);
}
