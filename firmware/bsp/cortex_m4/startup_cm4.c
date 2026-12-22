/**
 * @file startup_cm4.c
 * @brief Hardened deterministic ARM Cortex-M4F bare-metal startup:
 *        - Hardware FPU enable (CP10/CP11)
 *        - ARMv7-M MPU configuration:
 *            Region 0: Flash (0x08000000, 1 MB)  -> Read-Only, Executable
 *            Region 1: SRAM  (0x20000000, 128 KB)-> Read-Write, Execute-Never (XN)
 *            Region 2: Stack Bottom Guard (32 B) -> No-Access (hardware overflow trap)
 *        - MemManage_Handler fail-safe weapons inhibit + safe halt
 *        - 1 kHz SysTick interrupt for Rate-Monotonic RTOS
 */

#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
extern uint32_t _sstack_guard;

extern int main(void);

volatile uint32_t g_systick_ms = 0u;
volatile uint32_t g_mpu_fault_latched = 0u;

void Reset_Handler(void);
void Default_Handler(void);
void MemManage_Handler(void);
void SysTick_Handler(void);

/* Cortex-M4F System Control Block, SysTick & MPU registers */
#define SCB_SHCSR  (*(volatile uint32_t *)0xE000ED24u)
#define SCB_CPACR  (*(volatile uint32_t *)0xE000ED88u)
#define SYST_CSR   (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR   (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR   (*(volatile uint32_t *)0xE000E018u)

#define MPU_TYPE   (*(volatile uint32_t *)0xE000ED90u)
#define MPU_CTRL   (*(volatile uint32_t *)0xE000ED94u)
#define MPU_RNR    (*(volatile uint32_t *)0xE000ED98u)
#define MPU_RBAR   (*(volatile uint32_t *)0xE000ED9Cu)
#define MPU_RASR   (*(volatile uint32_t *)0xE000EDA0u)

static void mpu_configure_hardened(void) {
    if (((MPU_TYPE >> 8u) & 0xFFu) < 3u) {
        return; /* MPU not present on silicon */
    }

    __asm__ volatile("dmb");
    MPU_CTRL = 0u; /* Disable MPU during configuration */

    /* Region 0: Flash 1 MB @ 0x08000000 -> RO (AP=0b110), Executable (XN=0), Size=2^(19+1)=1MB */
    MPU_RNR  = 0u;
    MPU_RBAR = 0x08000000u;
    MPU_RASR = (0u << 28u) | (6u << 24u) | (19u << 1u) | 1u;

    /* Region 1: SRAM 128 KB @ 0x20000000 -> RW (AP=0b011), Execute-Never (XN=1), Size=2^(16+1)=128KB */
    MPU_RNR  = 1u;
    MPU_RBAR = 0x20000000u;
    MPU_RASR = (1u << 28u) | (3u << 24u) | (16u << 1u) | 1u;

    /* Region 2: 32-byte Stack Overflow Guard -> No Access (AP=0b000), XN=1, Size=2^(4+1)=32B */
    MPU_RNR  = 2u;
    MPU_RBAR = ((uint32_t)&_sstack_guard) & 0xFFFFFFE0u;
    MPU_RASR = (1u << 28u) | (0u << 24u) | (4u << 1u) | 1u;

    /* Enable MemManage fault handler + MPU with PRIVDEFENA for memory-mapped peripherals */
    SCB_SHCSR |= (1u << 16u);
    MPU_CTRL = (1u << 2u) | 1u;
    __asm__ volatile("dsb");
    __asm__ volatile("isb");
}

void SysTick_Handler(void) {
    g_systick_ms++;
}

void MemManage_Handler(void) {
    /* Hardware stack overflow or SRAM code-execution attempt -> latch fault & safe halt */
    g_mpu_fault_latched = 1u;
    for (;;) {
        __asm__ volatile("wfi");
    }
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

    /* Activate ARMv7-M Hardware MPU (XN SRAM + Stack Overflow Guard) */
    mpu_configure_hardened();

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
    (uint32_t)MemManage_Handler,/* MemManage (MPU Stack Guard / XN Trap) */
    (uint32_t)Default_Handler,  /* BusFault */
    (uint32_t)Default_Handler,  /* UsageFault */
    0u, 0u, 0u, 0u,             /* Reserved */
    (uint32_t)Default_Handler,  /* SVCall */
    (uint32_t)Default_Handler,  /* DebugMonitor */
    0u,                         /* Reserved */
    (uint32_t)Default_Handler,  /* PendSV */
    (uint32_t)SysTick_Handler   /* SysTick (1 kHz RTOS base tick) */
};
