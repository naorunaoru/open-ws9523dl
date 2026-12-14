/* Minimal Cortex-M0 startup and vector table for Nuvoton M052LBN.
 * Avoids newlib crt0/atexit overhead so the full firmware fits comfortably in 8 KB APROM.
 */

#include <stdint.h>
#include "M051Series.h"

extern uint32_t __StackTop;
extern uint32_t __etext;
extern uint32_t __data_start__;
extern uint32_t __data_end__;
extern uint32_t __bss_start__;
extern uint32_t __bss_end__;

uint32_t SystemCoreClock = 48000000u;
uint32_t CyclesPerUs = 48u;
uint32_t PllClock = 48000000u;

extern int main(void);
void Reset_Handler(void);
void Default_Handler(void);

void NMI_Handler(void)          __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)          __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)      __attribute__((weak, alias("Default_Handler")));

void BOD_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void WDT_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void EINT0_IRQHandler(void)     __attribute__((weak, alias("Default_Handler")));
void EINT1_IRQHandler(void)     __attribute__((weak, alias("Default_Handler")));
void GPIOP0P1_IRQHandler(void)  __attribute__((weak, alias("Default_Handler")));
void GPIOP2P3P4_IRQHandler(void)__attribute__((weak, alias("Default_Handler")));
void PWMA_IRQHandler(void)      __attribute__((weak, alias("Default_Handler")));
void PWMB_IRQHandler(void)      __attribute__((weak, alias("Default_Handler")));

typedef void (*isr_fn_t)(void);

/* PWMA_IRQn (IRQ 6) is the sole enabled NVIC interrupt in this firmware */
__attribute__((section(".vectors"), used))
const isr_fn_t g_vectors[24] = {
    (isr_fn_t)(uintptr_t)&__StackTop, /* 0: Initial SP */
    Reset_Handler,                    /* 1: Reset */
    NMI_Handler,                      /* 2: NMI */
    HardFault_Handler,                /* 3: HardFault */
    0, 0, 0, 0, 0, 0, 0,              /* 4..10: Reserved */
    SVC_Handler,                      /* 11: SVCall */
    0, 0,                             /* 12..13: Reserved */
    PendSV_Handler,                   /* 14: PendSV */
    SysTick_Handler,                  /* 15: SysTick */

    /* External IRQs 0..7 */
    BOD_IRQHandler,                   /* IRQ 0 */
    WDT_IRQHandler,                   /* IRQ 1 */
    EINT0_IRQHandler,                 /* IRQ 2 */
    EINT1_IRQHandler,                 /* IRQ 3 */
    GPIOP0P1_IRQHandler,              /* IRQ 4 */
    GPIOP2P3P4_IRQHandler,            /* IRQ 5 */
    PWMA_IRQHandler,                  /* IRQ 6 */
    PWMB_IRQHandler                   /* IRQ 7 */
};

void Reset_Handler(void)
{
    /* Unlock protected registers and stop WDT immediately */
    SYS->REGWRPROT = 0x59u;
    SYS->REGWRPROT = 0x16u;
    SYS->REGWRPROT = 0x88u;
    WDT->WTCR = 0u;

    uint32_t *src = &__etext;
    uint32_t *dst = &__data_start__;
    while (dst < &__data_end__) {
        *dst++ = *src++;
    }

    dst = &__bss_start__;
    while (dst < &__bss_end__) {
        *dst++ = 0u;
    }

    (void)main();
    for (;;) {
        __NOP();
    }
}

void Default_Handler(void)
{
    for (;;) {
        __NOP();
    }
}

/* Compact 32-bit unsigned division replacing 276-byte unrolled libgcc _udivsi3.o */
__attribute__((used))
uint64_t __aeabi_uidivmod(uint32_t n, uint32_t d)
{
    if (d == 0u) {
        return 0u;
    }
    uint32_t q = 0u;
    uint32_t r = 0u;
    for (uint32_t i = 0u; i < 32u; i++) {
        r = (r << 1) | (n >> 31);
        n <<= 1;
        q <<= 1;
        if (r >= d) {
            r -= d;
            q |= 1u;
        }
    }
    return ((uint64_t)r << 32) | q;
}

__attribute__((used))
uint32_t __aeabi_uidiv(uint32_t n, uint32_t d)
{
    return (uint32_t)__aeabi_uidivmod(n, d);
}
