/**
 * @file startup_cm4.c
 * @brief Minimal deterministic ARM Cortex-M4F bare-metal startup, FPU enable,
 *        and 1 kHz SysTick interrupt vector table for ALTAY Turret Mission ECU.
 */

#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);

volatile uint32_t g_systick_ms = 0u;

void Reset_Handler(void);
void Default_Handler(void);
void SysTick_Handler(void);

/* Cortex-M4F System Control Block CPACR register for FPU CP10/CP11 full access */
#define SCB_CPACR  (*(volatile uint32_t *)0xE000ED88u)
#define SYST_CSR   (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR   (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR   (*(volatile uint32_t *)0xE000E018u)

void SysTick_Handler(void) {
    g_systick_ms++;
}

void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

void Reset_Handler(void) {
    /* Copy .data from Flash to SRAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* Zero-initialize .bss */
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0u;
    }

    /* Enable Cortex-M4F Hardware FPU (CP10 & CP11 Full Access) */
    SCB_CPACR |= (0xFu << 20u);
    __asm__ volatile("dsb");
    __asm__ volatile("isb");

    /* Configure SysTick for 1 kHz @ 168 MHz core clock */
    SYST_RVR = 168000u - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 0x07u; /* CLKSOURCE | TICKINT | ENABLE */

    (void)main();

    for (;;) {
        __asm__ volatile("wfi");
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_isr_vector[16] = {
    (uint32_t)&_estack,         /* Initial Stack Pointer */
    (uint32_t)Reset_Handler,    /* Reset */
    (uint32_t)Default_Handler,  /* NMI */
    (uint32_t)Default_Handler,  /* HardFault */
    (uint32_t)Default_Handler,  /* MemManage */
    (uint32_t)Default_Handler,  /* BusFault */
    (uint32_t)Default_Handler,  /* UsageFault */
    0u, 0u, 0u, 0u,             /* Reserved */
    (uint32_t)Default_Handler,  /* SVCall */
    (uint32_t)Default_Handler,  /* DebugMonitor */
    0u,                         /* Reserved */
    (uint32_t)Default_Handler,  /* PendSV */
    (uint32_t)SysTick_Handler   /* SysTick (1 kHz RTOS base tick) */
};
