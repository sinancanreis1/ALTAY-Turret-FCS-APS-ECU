#include "altay/safety_interlock.h"

#include <string.h>

/* 50 Hz (20 ms/tick): 100 ms solenoid fire pulse, 1500 ms recoil lock & reload guard */
#define FIRE_PULSE_TICKS    5u
#define RECOIL_LOCK_TICKS   75u

static uint32_t eval_channel_a_inhibits(const altay_safety_ctrl_t *sc, const altay_safety_input_t *in) {
    uint32_t mask = 0u;
    if (!in->hw.master_arm_switch)       { mask |= ALTAY_INH_MASTER_SAFE; }
    if (!in->hw.gunner_palm_switch)      { mask |= ALTAY_INH_PALM_RELEASED; }
    if (!in->hw.breech_closed_locked)    { mask |= ALTAY_INH_BREECH_OPEN; }
    if (!in->hw.turret_hatches_closed)   { mask |= ALTAY_INH_HATCH_OPEN; }
    if (in->hw.e_stop_active)            { mask |= ALTAY_INH_ESTOP_ACTIVE; }
    if (sc->recoil_lock_ticks_left > 0u) { mask |= ALTAY_INH_RECOIL_LOCK; }
    if (in->deck_clearance_clamped)      { mask |= ALTAY_INH_DECK_NO_FIRE; }
    if (!in->coincidence_gate_ok)        { mask |= ALTAY_INH_STAB_OUT_OF_GATE; }
    if (!in->ballistic_solution_valid)   { mask |= ALTAY_INH_NO_BALLISTIC_SOL; }
    return mask;
}

/* Diverse Channel B independent permit evaluation (inverted-logic cross check) */
static bool eval_channel_b_permit(const altay_safety_ctrl_t *sc, const altay_safety_input_t *in) {
    const bool hw_ok =
        in->hw.master_arm_switch &&
        in->hw.gunner_palm_switch &&
        in->hw.breech_closed_locked &&
        in->hw.turret_hatches_closed &&
        (!in->hw.e_stop_active);

    const bool fcs_ok =
        (sc->recoil_lock_ticks_left == 0u) &&
        (!in->deck_clearance_clamped) &&
        in->coincidence_gate_ok &&
        in->ballistic_solution_valid;

    bool permit = hw_ok && fcs_ok;
    if (in->inject_lockstep_fault) {
        permit = !permit; /* Simulate single-channel MCU disagreement */
    }
    return permit;
}

altay_status_t altay_safety_init(altay_safety_ctrl_t *sc) {
    if (sc == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(sc, 0, sizeof(*sc));
    sc->fire_state = ALTAY_FIRE_STATE_SAFE;
    sc->hk_mode = ALTAY_HK_GUNNER_MANUAL;
    sc->lockstep_healthy = true;
    return ALTAY_OK;
}

altay_status_t altay_safety_clear_fault(altay_safety_ctrl_t *sc, bool master_arm_switch) {
    if (sc == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    if (master_arm_switch) {
        return ALTAY_ERR_SAFETY_INHIBIT;
    }
    sc->lockstep_healthy = true;
    sc->fire_state = ALTAY_FIRE_STATE_SAFE;
    sc->solenoid_energized = false;
    sc->inhibit_mask &= ~ALTAY_INH_LOCKSTEP_FAULT;
    return ALTAY_OK;
}

altay_status_t altay_safety_step(
    altay_safety_ctrl_t *sc,
    const altay_safety_input_t *in,
    const altay_hal_ops_t *hal) {
    if ((sc == NULL) || (in == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }

    /* 1. Hunter-Killer Priority Arbitration:
     *    Highest priority: Commander Override > AKKOR APS Auto-Slew > Commander Handover > Gunner Track > Gunner Manual */
    sc->override_aim_cmd = false;
    if (in->hw.commander_override_btn) {
        sc->hk_mode = ALTAY_HK_COMMANDER_OVERRIDE;
        sc->active_cmd_az_rad = in->commander_citv_az_rad;
        sc->active_cmd_el_rad = in->commander_citv_el_rad;
        sc->override_aim_cmd = true;
    } else if (in->aps_slew_active) {
        sc->hk_mode = ALTAY_HK_APS_COUNTERFIRE_SLEW;
        sc->active_cmd_az_rad = in->aps_threat_origin_az_rad;
        sc->active_cmd_el_rad = in->aps_threat_origin_el_rad;
        sc->override_aim_cmd = true;
    } else if (in->commander_handover_req) {
        sc->hk_mode = ALTAY_HK_COMMANDER_HANDOVER;
        sc->active_cmd_az_rad = in->commander_citv_az_rad;
        sc->active_cmd_el_rad = in->commander_citv_el_rad;
        sc->override_aim_cmd = true;
    } else if (in->gunner_track_active) {
        sc->hk_mode = ALTAY_HK_GUNNER_TRACK;
    } else {
        sc->hk_mode = ALTAY_HK_GUNNER_MANUAL;
    }

    /* 2. Decrement recoil/fire timers */
    if (sc->fire_pulse_ticks_left > 0u) {
        sc->fire_pulse_ticks_left--;
    }
    if (sc->recoil_lock_ticks_left > 0u) {
        sc->recoil_lock_ticks_left--;
    }

    /* 3. Dual-Channel Lockstep Voting */
    const uint32_t inh_a = eval_channel_a_inhibits(sc, in);
    const bool permit_a = (inh_a == 0u);
    const bool permit_b = eval_channel_b_permit(sc, in);

    sc->channel_a_permit = permit_a;
    sc->channel_b_permit = permit_b;
    sc->inhibit_mask = inh_a;

    if (permit_a != permit_b) {
        sc->lockstep_healthy = false;
        sc->inhibit_mask |= ALTAY_INH_LOCKSTEP_FAULT;
        sc->fire_state = ALTAY_FIRE_STATE_FAULT_LOCKSTEP;
        sc->solenoid_energized = false;
        sc->fire_pulse_ticks_left = 0u;
        if ((hal != NULL) && (hal->fire_main_gun_solenoid != NULL)) {
            hal->fire_main_gun_solenoid(hal->ctx, false);
        }
        return ALTAY_ERR_LOCKSTEP_MISMATCH;
    }

    /* Latched lockstep fault stays safe until explicitly cleared in SAFE */
    if (!sc->lockstep_healthy) {
        sc->inhibit_mask |= ALTAY_INH_LOCKSTEP_FAULT;
        sc->fire_state = ALTAY_FIRE_STATE_FAULT_LOCKSTEP;
        sc->solenoid_energized = false;
        if ((hal != NULL) && (hal->fire_main_gun_solenoid != NULL)) {
            hal->fire_main_gun_solenoid(hal->ctx, false);
        }
        return ALTAY_ERR_LOCKSTEP_MISMATCH;
    }

    /* 4. Firing Safety State Machine */
    if (sc->fire_pulse_ticks_left > 0u) {
        if (in->hw.e_stop_active || (!in->hw.master_arm_switch)) {
            sc->fire_pulse_ticks_left = 0u;
            sc->solenoid_energized = false;
            sc->fire_state = ALTAY_FIRE_STATE_SAFE;
        } else {
            sc->fire_state = ALTAY_FIRE_STATE_FIRING;
            sc->solenoid_energized = true;
        }
    } else if (sc->recoil_lock_ticks_left > 0u) {
        sc->fire_state = ALTAY_FIRE_STATE_RECOIL_LOCK;
        sc->solenoid_energized = false;
    } else if (!in->hw.master_arm_switch || in->hw.e_stop_active) {
        sc->fire_state = ALTAY_FIRE_STATE_SAFE;
        sc->solenoid_energized = false;
    } else if (permit_a && permit_b) {
        if (in->trigger_pulled) {
            sc->fire_state = ALTAY_FIRE_STATE_FIRING;
            sc->solenoid_energized = true;
            sc->fire_pulse_ticks_left = FIRE_PULSE_TICKS;
            sc->recoil_lock_ticks_left = RECOIL_LOCK_TICKS;
            sc->shots_fired++;
        } else {
            sc->fire_state = ALTAY_FIRE_STATE_READY;
            sc->solenoid_energized = false;
        }
    } else {
        sc->fire_state = ALTAY_FIRE_STATE_ARMED;
        sc->solenoid_energized = false;
    }

    if ((hal != NULL) && (hal->fire_main_gun_solenoid != NULL)) {
        hal->fire_main_gun_solenoid(hal->ctx, sc->solenoid_energized);
    }
    return ALTAY_OK;
}
