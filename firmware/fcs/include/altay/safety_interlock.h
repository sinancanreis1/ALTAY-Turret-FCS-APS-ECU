/**
 * @file safety_interlock.h
 * @brief DO-178C / MIL-STD-882E Dual-Channel Lockstep Firing Safety Interlock
 *        & ALTAY Hunter-Killer (Commander CITV <-> Gunner GPS <-> AKKOR Auto-Slew)
 *        State Machine.
 */

#ifndef ALTAY_SAFETY_INTERLOCK_H
#define ALTAY_SAFETY_INTERLOCK_H

#include "altay/altay_types.h"
#include "altay/hal_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Bitmask of firing safety inhibits */
#define ALTAY_INH_MASTER_SAFE       (1u << 0u)
#define ALTAY_INH_PALM_RELEASED     (1u << 1u)
#define ALTAY_INH_BREECH_OPEN       (1u << 2u)
#define ALTAY_INH_HATCH_OPEN        (1u << 3u)
#define ALTAY_INH_ESTOP_ACTIVE      (1u << 4u)
#define ALTAY_INH_RECOIL_LOCK       (1u << 5u)
#define ALTAY_INH_DECK_NO_FIRE      (1u << 6u)
#define ALTAY_INH_STAB_OUT_OF_GATE  (1u << 7u)
#define ALTAY_INH_NO_BALLISTIC_SOL  (1u << 8u)
#define ALTAY_INH_LOCKSTEP_FAULT    (1u << 9u)

typedef enum {
    ALTAY_FIRE_STATE_SAFE = 0u,
    ALTAY_FIRE_STATE_ARMED = 1u,
    ALTAY_FIRE_STATE_READY = 2u,
    ALTAY_FIRE_STATE_FIRING = 3u,
    ALTAY_FIRE_STATE_RECOIL_LOCK = 4u,
    ALTAY_FIRE_STATE_FAULT_LOCKSTEP = 5u
} altay_fire_state_t;

typedef enum {
    ALTAY_HK_GUNNER_MANUAL = 0u,
    ALTAY_HK_GUNNER_TRACK = 1u,
    ALTAY_HK_COMMANDER_HANDOVER = 2u,
    ALTAY_HK_COMMANDER_OVERRIDE = 3u,
    ALTAY_HK_APS_COUNTERFIRE_SLEW = 4u
} altay_hk_mode_t;

typedef struct {
    altay_hal_interlocks_t hw;
    bool trigger_pulled;
    bool coincidence_gate_ok;
    bool ballistic_solution_valid;
    bool deck_clearance_clamped;
    bool inject_lockstep_fault;     /**< HIL fault injection: Channel B disagrees */

    /* Hunter-Killer inputs */
    bool gunner_track_active;
    bool commander_handover_req;
    float commander_citv_az_rad;
    float commander_citv_el_rad;
    bool aps_slew_active;
    float aps_threat_origin_az_rad;
    float aps_threat_origin_el_rad;
} altay_safety_input_t;

typedef struct {
    altay_fire_state_t fire_state;
    altay_hk_mode_t hk_mode;
    uint32_t inhibit_mask;
    uint32_t fire_pulse_ticks_left;
    uint32_t recoil_lock_ticks_left;
    uint32_t shots_fired;
    bool solenoid_energized;
    bool lockstep_healthy;
    bool channel_a_permit;
    bool channel_b_permit;
    float active_cmd_az_rad;
    float active_cmd_el_rad;
    bool override_aim_cmd;
} altay_safety_ctrl_t;

altay_status_t altay_safety_init(altay_safety_ctrl_t *sc);

/**
 * @brief Step dual-channel firing interlock & Hunter-Killer arbiter (50 Hz = 20 ms tick).
 */
altay_status_t altay_safety_step(
    altay_safety_ctrl_t *sc,
    const altay_safety_input_t *in,
    const altay_hal_ops_t *hal);

/**
 * @brief Clear latched lockstep fault only when master switch is returned to SAFE.
 */
altay_status_t altay_safety_clear_fault(altay_safety_ctrl_t *sc, bool master_arm_switch);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_SAFETY_INTERLOCK_H */
