#include "altay/akkor_aps.h"

#include <math.h>
#include <string.h>

#define TANK_HIT_CORRIDOR_M     4.5f
#define INTERCEPT_MAX_RANGE_M   34.0f
#define INTERCEPT_MIN_RANGE_M   6.0f
#define INTERCEPT_MAX_TTI_S     0.15f
#define SLEW_CUE_HOLD_TICKS     4000u /* Hold auto-slew cue for 4 seconds at 1 kHz */

static altay_threat_class_t classify_threat(float closing_mps) {
    if (closing_mps < 60.0f) {
        return ALTAY_THREAT_CLUTTER;
    }
    if (closing_mps > 700.0f) {
        return ALTAY_THREAT_KE_SABOT;
    }
    if (closing_mps >= 200.0f) {
        return ALTAY_THREAT_ATGM;
    }
    return ALTAY_THREAT_RPG;
}

static altay_aps_track_t *find_or_alloc_track(altay_akkor_aps_t *aps, uint8_t id, uint32_t tick_ms) {
    altay_aps_track_t *free_slot = NULL;
    for (uint8_t i = 0u; i < ALTAY_APS_MAX_TRACKS; ++i) {
        if ((aps->tracks[i].state != ALTAY_APS_TRK_INACTIVE) && (aps->tracks[i].id == id)) {
            return &aps->tracks[i];
        }
        if ((free_slot == NULL) && (aps->tracks[i].state == ALTAY_APS_TRK_INACTIVE)) {
            free_slot = &aps->tracks[i];
        }
    }
    if (free_slot != NULL) {
        (void)memset(free_slot, 0, sizeof(*free_slot));
        free_slot->id = id;
        free_slot->state = ALTAY_APS_TRK_TRACKING;
        free_slot->detect_tick = tick_ms;
        aps->threats_detected++;
    }
    return free_slot;
}

altay_status_t altay_aps_init(altay_akkor_aps_t *aps) {
    if (aps == NULL) {
        return ALTAY_ERR_NULL_PTR;
    }
    (void)memset(aps, 0, sizeof(*aps));
    aps->mode = ALTAY_APS_MODE_ACTIVE;
    aps->auto_slew_enabled = true;
    altay_aps_reload(aps);
    return ALTAY_OK;
}

void altay_aps_reload(altay_akkor_aps_t *aps) {
    if (aps == NULL) {
        return;
    }
    for (uint8_t i = 0u; i < ALTAY_APS_NUM_LAUNCHERS; ++i) {
        aps->ammo_left[i] = ALTAY_APS_ROUNDS_PER_LNCH;
    }
}

altay_status_t altay_aps_step(
    altay_akkor_aps_t *aps,
    uint32_t tick_ms,
    const altay_aps_radar_det_t *dets,
    uint8_t det_count,
    float turret_inertial_az_rad,
    const altay_hal_interlocks_t *interlocks,
    const altay_hal_ops_t *hal) {
    if ((aps == NULL) || (interlocks == NULL)) {
        return ALTAY_ERR_NULL_PTR;
    }

    if (aps->slew_cue_ticks_left > 0u) {
        aps->slew_cue_ticks_left--;
        if (aps->slew_cue_ticks_left == 0u) {
            aps->slew_cue_active = false;
        }
    }

    aps->blast_inhibit_active = interlocks->friendly_infantry_near || (!interlocks->turret_hatches_closed) || interlocks->e_stop_active;

    if (aps->mode == ALTAY_APS_MODE_OFF) {
        aps->active_track_count = 0u;
        return ALTAY_OK;
    }

    /* Mark tracks not seen in this scan cycle as inactive */
    bool seen[ALTAY_APS_MAX_TRACKS];
    (void)memset(seen, 0, sizeof(seen));

    if ((dets != NULL) && (det_count > 0u)) {
        const uint8_t n = (det_count < ALTAY_APS_MAX_TRACKS) ? det_count : ALTAY_APS_MAX_TRACKS;
        for (uint8_t d = 0u; d < n; ++d) {
            if (!dets[d].active) {
                continue;
            }
            altay_aps_track_t *trk = find_or_alloc_track(aps, dets[d].id, tick_ms);
            if (trk == NULL) {
                continue;
            }
            const ptrdiff_t slot = trk - aps->tracks;
            if ((slot >= 0) && (slot < (ptrdiff_t)ALTAY_APS_MAX_TRACKS)) {
                seen[slot] = true;
            }

            /* Validate finite radar vectors (NaN/Inf sensor hardening) */
            if ((!altay_isfinite_f(dets[d].rel_pos_m.x)) ||
                (!altay_isfinite_f(dets[d].rel_pos_m.y)) ||
                (!altay_isfinite_f(dets[d].rel_pos_m.z)) ||
                (!altay_isfinite_f(dets[d].rel_vel_mps.x)) ||
                (!altay_isfinite_f(dets[d].rel_vel_mps.y)) ||
                (!altay_isfinite_f(dets[d].rel_vel_mps.z))) {
                aps->spoof_rejections++;
                continue;
            }

            /* Anti-Spoofing M-of-N Kinematic Continuity Check (1 ms scan interval) */
            if (!trk->has_prev_pos) {
                trk->confirm_count = 1u;
                trk->has_prev_pos = true;
            } else {
                const float exp_x = trk->prev_pos_m.x + (trk->vel_mps.x * 0.001f);
                const float exp_y = trk->prev_pos_m.y + (trk->vel_mps.y * 0.001f);
                const float exp_z = trk->prev_pos_m.z + (trk->vel_mps.z * 0.001f);
                const float dx = dets[d].rel_pos_m.x - exp_x;
                const float dy = dets[d].rel_pos_m.y - exp_y;
                const float dz = dets[d].rel_pos_m.z - exp_z;
                const float jump_m = sqrtf((dx * dx) + (dy * dy) + (dz * dz));
                if (jump_m > 2.5f) {
                    /* Teleporting / discontinuous EW radar spoof -> reset confirmation */
                    trk->confirm_count = 0u;
                    aps->spoof_rejections++;
                } else if (trk->confirm_count < 255u) {
                    trk->confirm_count++;
                }
            }
            trk->prev_pos_m = dets[d].rel_pos_m;

            trk->pos_m = dets[d].rel_pos_m;
            trk->vel_mps = dets[d].rel_vel_mps;

            const float px = trk->pos_m.x;
            const float py = trk->pos_m.y;
            const float pz = trk->pos_m.z;
            const float vx = trk->vel_mps.x;
            const float vy = trk->vel_mps.y;
            const float vz = trk->vel_mps.z;

            const float range = sqrtf((px * px) + (py * py) + (pz * pz));
            const float v_sq = (vx * vx) + (vy * vy) + (vz * vz);
            const float p_dot_v = (px * vx) + (py * vy) + (pz * vz);

            trk->range_m = range;
            trk->closing_speed_mps = (range > 0.1f) ? (-p_dot_v / range) : 0.0f;
            trk->threat_class = classify_threat(trk->closing_speed_mps);

            /* 3D Closest Point of Approach (CPA) along linear trajectory */
            float t_cpa = 0.0f;
            if ((v_sq > 1.0f) && (p_dot_v < 0.0f)) {
                t_cpa = -p_dot_v / v_sq;
            }
            const float cx = px + (vx * t_cpa);
            const float cy = py + (vy * t_cpa);
            const float cz = pz + (vz * t_cpa);
            trk->miss_distance_m = sqrtf((cx * cx) + (cy * cy) + (cz * cz));
            trk->tti_s = (trk->closing_speed_mps > 1.0f) ? (range / trk->closing_speed_mps) : 99.0f;

            /* Counter-fire origin direction (vector pointing toward incoming threat) */
            const float horiz = sqrtf((px * px) + (py * py));
            trk->origin_az_rad = atan2f(py, px);
            trk->origin_el_rad = altay_clamp_f(atan2f(pz, (horiz > 1.0f) ? horiz : 1.0f), -0.10f, 0.30f);

            if ((trk->state == ALTAY_APS_TRK_ENGAGED) || (trk->state == ALTAY_APS_TRK_INHIBITED_SAFE)) {
                continue;
            }

            /* Clutter or miss-distance outside tank corridor -> do not waste interceptor */
            if ((trk->threat_class == ALTAY_THREAT_CLUTTER) || (trk->miss_distance_m > TANK_HIT_CORRIDOR_M)) {
                trk->state = ALTAY_APS_TRK_NON_LETHAL;
                continue;
            }

            trk->state = ALTAY_APS_TRK_TRACKING;

            /* Require M-of-N kinematic confirmation before Auto-Slew or Hard-Kill firing */
            const bool track_confirmed = (trk->confirm_count >= ALTAY_APS_CONFIRM_TICKS);

            /* Immediately queue Counter-Fire Auto-Slew cue for confirmed lethal incoming threats */
            if (track_confirmed && aps->auto_slew_enabled && (trk->tti_s < 1.5f)) {
                aps->slew_cue_active = true;
                aps->slew_cue_az_rad = trk->origin_az_rad;
                aps->slew_cue_el_rad = trk->origin_el_rad;
                aps->slew_cue_ticks_left = SLEW_CUE_HOLD_TICKS;
            }

            /* Hard-Kill Engagement Decision Window (still <= 3 ms total reaction time) */
            const bool in_envelope =
                track_confirmed &&
                (range <= INTERCEPT_MAX_RANGE_M) &&
                (range >= INTERCEPT_MIN_RANGE_M) &&
                (trk->tti_s <= INTERCEPT_MAX_TTI_S);

            if ((aps->mode == ALTAY_APS_MODE_ACTIVE) && in_envelope) {
                if (trk->envelope_enter_tick == 0u) {
                    trk->envelope_enter_tick = tick_ms;
                }
                if (aps->blast_inhibit_active || (trk->threat_class == ALTAY_THREAT_KE_SABOT)) {
                    /* Blast-zone safety active or KE round -> Soft-Kill smoke fallback */
                    trk->state = ALTAY_APS_TRK_INHIBITED_SAFE;
                    aps->soft_kill_smokes++;
                    if ((hal != NULL) && (hal->deploy_soft_kill_smoke != NULL)) {
                        hal->deploy_soft_kill_smoke(hal->ctx, trk->origin_az_rad);
                    }
                } else {
                    /* Select Left (0) or Right (1) turret launcher based on relative threat bearing */
                    const float rel_bearing = altay_wrap_pi_f(trk->origin_az_rad - turret_inertial_az_rad);
                    const uint8_t pref = (rel_bearing < 0.0f) ? (uint8_t)0u : (uint8_t)1u;
                    const uint8_t alt_l = (pref == 0u) ? (uint8_t)1u : (uint8_t)0u;
                    const uint8_t chosen = (aps->ammo_left[pref] > 0u) ? pref : alt_l;

                    if (aps->ammo_left[chosen] > 0u) {
                        const uint8_t slot_id = (uint8_t)(ALTAY_APS_ROUNDS_PER_LNCH - aps->ammo_left[chosen]);
                        aps->ammo_left[chosen]--;
                        trk->state = ALTAY_APS_TRK_ENGAGED;
                        trk->intercept_tick = tick_ms;
                        trk->reaction_ms = (tick_ms >= trk->envelope_enter_tick) ? (tick_ms - trk->envelope_enter_tick + 1u) : 1u;
                        aps->last_reaction_ms = trk->reaction_ms;
                        aps->intercepts_fired++;

                        if ((hal != NULL) && (hal->fire_aps_launcher != NULL)) {
                            hal->fire_aps_launcher(hal->ctx, chosen, slot_id, trk->origin_az_rad, trk->origin_el_rad);
                        }
                    }
                }
            }
        }
    }

    uint8_t active_cnt = 0u;
    for (uint8_t i = 0u; i < ALTAY_APS_MAX_TRACKS; ++i) {
        if (!seen[i]) {
            aps->tracks[i].state = ALTAY_APS_TRK_INACTIVE;
        } else {
            active_cnt++;
        }
    }
    aps->active_track_count = active_cnt;
    return ALTAY_OK;
}
