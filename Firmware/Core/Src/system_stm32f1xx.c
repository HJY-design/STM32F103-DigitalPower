#include "stm32f1xx.h"

uint32_t SystemCoreClock = 8000000U;
const uint8_t AHBPrescTable[16] = {0,0,0,0,0,0,0,0,1,2,3,4,6,7,8,9};
const uint8_t APBPrescTable[8] = {0,0,0,0,1,2,3,4};

/* 在 C 全局变量初始化之前执行，不依赖 RAM 状态。
 * 尽早关闭 Q5 和四个驱动输入。复位到执行这里之间仍需硬件下拉保证。
 */
void SystemInit(void)
{
    RCC->CR |= RCC_CR_HSION;
    RCC->CFGR = 0;
    RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_CSSON | RCC_CR_PLLON);
    RCC->CIR = 0;
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE; /* PA15 脱离 JTAG，保留 PA13/14 SWD */
    GPIOA->BRR = (1U << 8) | (1U << 9) | (1U << 15);
    GPIOB->BRR = (1U << 13) | (1U << 14);
    GPIOA->CRH = (GPIOA->CRH & ~0xF00000FFUL) | 0x20000022UL;
    GPIOB->CRH = (GPIOB->CRH & ~0x0FF00000UL) | 0x02200000UL;
    SCB->VTOR = FLASH_BASE;
}

/* 本工程固定 HSE=8MHz / PLL×9；失败则保留 HSI 检查模式。 */
void SystemCoreClockUpdate(void)
{
    SystemCoreClock = (RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL ? 72000000U : 8000000U;
}
