#ifndef MAIN_H
#define MAIN_H

#include "stm32h5xx_hal.h"
#include "board.h"

void Error_Handler(void);

/* Set by tx_application_define(); SysTick only drives ThreadX after this. */
extern volatile int g_tx_kernel_running;

#endif /* MAIN_H */
