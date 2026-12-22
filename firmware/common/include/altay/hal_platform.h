/**
 * @file hal_platform.h
 * @brief Hardware Abstraction Layer (HAL) decoupling the ALTAY Turret Mission
 *        ECU firmware from target silicon (ARM Cortex-M4F / STM32F407 vs Host HIL).
 */

#ifndef ALTAY_HAL_PLATFORM_H
#define ALTAY_HAL_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Hardware discrete safety interlock lines read via redundant GPIO.
 */
typedef struct {
    bool master_arm_switch;       /**< Master ARM hardware keyswitch */
    bool gunner_palm_switch;      /**< Deadman / palm safety switch held */
    bool commander_override_btn;  /**< Commander priority override button */
    bool breech_closed_locked;    /**< 120mm gun breech mechanical lock */
    bool turret_hatches_closed;   /**< Commander & loader hatches closed */
    bool friendly_infantry_near;  /**< External / crew infantry proximity inhibit */
    bool e_stop_active;           /**< Emergency turret power kill active */
} altay_hal_interlocks_t;

/**
 * @brief Platform callbacks injected into firmware (enables both bare-metal BSP
 *        and deterministic lockstep HIL/unit-test execution).
 */
typedef struct {
    uint64_t (*get_time_us)(void *ctx);
    void (*watchdog_kick)(void *ctx);
    void (*fire_main_gun_solenoid)(void *ctx, bool energize);
    void (*fire_aps_launcher)(void *ctx, uint8_t launcher_id, uint8_t slot_id, float launch_az_rad, float launch_el_rad);
    void (*deploy_soft_kill_smoke)(void *ctx, float threat_az_rad);
    void *ctx;
} altay_hal_ops_t;

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_HAL_PLATFORM_H */
