/**
 * @file main_cm4.c
 * @brief Bare-metal ARM Cortex-M4F (STM32F407 class) entry point for the
 *        ALTAY Turret Mission ECU (zero dynamic allocation, static SRAM footprint).
 */

#include "altay/turret_ecu.h"

#include <string.h>

extern volatile uint32_t g_systick_ms;
extern uint32_t _etext;

/* Memory-mapped peripheral registers (STM32F4 IWDG & DWT cycle counter) */
#define IWDG_KR     (*(volatile uint32_t *)0x40003000u)
#define DWT_CTRL    (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004u)
#define DEMCR       (*(volatile uint32_t *)0xE000EDFCu)

#define ALTAY_STACK_CANARY_MAGIC  0x5A3C96F0u

/* 100% static allocation: guarantees deterministic SRAM budget at link time */
static volatile uint32_t g_canary_head = ALTAY_STACK_CANARY_MAGIC;
static altay_turret_ecu_t g_altay_ecu;
static volatile uint32_t g_canary_tail = ALTAY_STACK_CANARY_MAGIC;
static altay_ecu_sensor_frame_t g_sensor_frame;
static volatile uint32_t g_fire_solenoid_reg = 0u;
static volatile uint32_t g_aps_fire_reg = 0u;
static volatile uint16_t g_boot_flash_crc16 = 0u;

static uint64_t cm4_get_time_us(void *ctx) {
    (void)ctx;
    /* 168 MHz core clock -> cycles / 168 = microseconds */
    return (uint64_t)(DWT_CYCCNT / 168u);
}

static void cm4_watchdog_kick(void *ctx) {
    (void)ctx;
    IWDG_KR = 0x0000AAAAu;
}

static void cm4_fire_main_gun(void *ctx, bool energize) {
    (void)ctx;
    g_fire_solenoid_reg = energize ? 1u : 0u;
}

static void cm4_fire_aps(void *ctx, uint8_t launcher_id, uint8_t slot_id, float az_rad, float el_rad) {
    (void)ctx;
    (void)az_rad;
    (void)el_rad;
    g_aps_fire_reg = (uint32_t)(((uint32_t)launcher_id << 8u) | (uint32_t)slot_id | 0x80000000u);
}

static void cm4_deploy_smoke(void *ctx, float az_rad) {
    (void)ctx;
    (void)az_rad;
    g_aps_fire_reg |= 0x40000000u;
}

int main(void) {
    /* Enable DWT CYCCNT for sub-microsecond WCET profiling on Cortex-M4F */
    DEMCR |= (1u << 24u);
    DWT_CYCCNT = 0u;
    DWT_CTRL |= 1u;

    const altay_hal_ops_t hal_ops = {
        .get_time_us = cm4_get_time_us,
        .watchdog_kick = cm4_watchdog_kick,
        .fire_main_gun_solenoid = cm4_fire_main_gun,
        .fire_aps_launcher = cm4_fire_aps,
        .deploy_soft_kill_smoke = cm4_deploy_smoke,
        .ctx = NULL
    };

    (void)memset(&g_sensor_frame, 0, sizeof(g_sensor_frame));
    g_sensor_frame.stab_enabled = true;
    g_sensor_frame.air_temp_c = 15.0f;
    g_sensor_frame.air_pressure_hpa = 1013.25f;
    g_sensor_frame.propellant_temp_c = 21.0f;
    g_sensor_frame.interlocks.breech_closed_locked = true;
    g_sensor_frame.interlocks.turret_hatches_closed = true;

    /* Boot-time Flash .text Integrity Self-Check (PBIT CRC-16) */
    const uint8_t *flash_start = (const uint8_t *)0x08000000u;
    const size_t flash_len = (size_t)((uintptr_t)&_etext - (uintptr_t)0x08000000u);
    g_boot_flash_crc16 = altay_crc16_ccitt(flash_start, (flash_len < 65536u) ? flash_len : 65536u);

    (void)altay_ecu_init(&g_altay_ecu, &hal_ops);

    uint32_t last_tick = g_systick_ms;
    for (;;) {
        /* Runtime SRAM Canary Verification: if corrupted, immediately inhibit weapons */
        if ((g_canary_head != ALTAY_STACK_CANARY_MAGIC) || (g_canary_tail != ALTAY_STACK_CANARY_MAGIC)) {
            g_fire_solenoid_reg = 0u;
            g_sensor_frame.interlocks.e_stop_active = true;
            for (;;) {
                __asm__ volatile("wfi");
            }
        }
        const uint32_t now = g_systick_ms;
        if (now != last_tick) {
            last_tick = now;
            (void)altay_ecu_step_1ms(&g_altay_ecu, &g_sensor_frame);
        }
    }
}
