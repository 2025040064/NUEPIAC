#include "main.h"

extern TIM_HandleTypeDef htim6;

void NMI_Handler(void) { for (;;) {} }
void HardFault_Handler(void) { for (;;) {} }
void MemManage_Handler(void) { for (;;) {} }
void BusFault_Handler(void) { for (;;) {} }
void UsageFault_Handler(void) { for (;;) {} }
void TIM6_DAC_IRQHandler(void) { HAL_TIM_IRQHandler(&htim6); }
