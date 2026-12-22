/**
 * @file akkor_aps.h
 * @brief AKKOR-Class Hard-Kill Active Protection System (APS) Embedded Software:
 *        360-deg 4-Panel Radar Threat Tracker, 3D CPA Miss-Distance Discriminator,
 *        <5ms Hard-Kill Intercept Controller, Blast-Zone Infantry Safety Interlock,
 *        and Counter-Fire Auto-Slew Cue Generator for VOLKAN-II FCS.
 */

#ifndef ALTAY_AKKOR_APS_H
#define ALTAY_AKKOR_APS_H

#include "altay/altay_types.h"
#include "altay/hal_platform.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ALTAY_APS_MAX_TRACKS      8u
#define ALTAY_APS_NUM_LAUNCHERS   2u  /* Left (0) and Right (1) turret launchers */
#define ALTAY_APS_ROUNDS_PER_LNCH 2u  /* 2 ready interceptors per rotatable launcher */
#define ALTAY_APS_CONFIRM_TICKS   3u  /* M-of-N kinematic confirmation against RF spoofing */

typedef enum {
    ALTAY_APS_MODE_OFF = 0u,
    ALTAY_APS_MODE_STANDBY = 1u,      /**< Track & warn only, no hard-kill launch */
    ALTAY_APS_MODE_ACTIVE = 2u        /**< Full autonomous hard-kill engagement */
} altay_aps_mode_t;

typedef enum {
    ALTAY_THREAT_NONE = 0u,
    ALTAY_THREAT_CLUTTER = 1u,
    ALTAY_THREAT_RPG = 2u,
    ALTAY_THREAT_ATGM = 3u,
    ALTAY_THREAT_KE_SABOT = 4u
} altay_threat_class_t;

typedef enum {
    ALTAY_APS_TRK_INACTIVE = 0u,
    ALTAY_APS_TRK_TRACKING = 1u,
    ALTAY_APS_TRK_NON_LETHAL = 2u,    /**< Miss-distance outside hull corridor */
    ALTAY_APS_TRK_ENGAGED = 3u,       /**< Hard-kill countermeasure fired */
    ALTAY_APS_TRK_INHIBITED_SAFE = 4u /**< Hard-kill blocked by infantry/hatch safety */
} altay_aps_track_state_t;

typedef struct {
    uint8_t id;
    bool active;
    altay_vec3_t rel_pos_m;           /**< Threat position relative to tank center (inertial) */
    altay_vec3_t rel_vel_mps;         /**< Threat velocity relative to tank (inertial) */
} altay_aps_radar_det_t;

typedef struct {
    uint8_t id;
    altay_aps_track_state_t state;
    altay_threat_class_t threat_class;
    altay_vec3_t pos_m;
    altay_vec3_t vel_mps;
    float range_m;
    float closing_speed_mps;
    float miss_distance_m;
    float tti_s;
    float origin_az_rad;              /**< Azimuth toward launch origin for counter-fire slew */
    float origin_el_rad;
    uint32_t detect_tick;
    uint32_t envelope_enter_tick;
    uint32_t intercept_tick;
    uint32_t reaction_ms;
    uint8_t confirm_count;            /**< Consecutive kinematically consistent radar scans */
    bool has_prev_pos;
    altay_vec3_t prev_pos_m;
} altay_aps_track_t;

typedef struct {
    altay_aps_mode_t mode;
    bool auto_slew_enabled;
    uint8_t ammo_left[ALTAY_APS_NUM_LAUNCHERS];
    altay_aps_track_t tracks[ALTAY_APS_MAX_TRACKS];
    uint8_t active_track_count;

    /* Counter-fire auto-slew cue to VOLKAN-II FCS */
    bool slew_cue_active;
    float slew_cue_az_rad;
    float slew_cue_el_rad;
    uint32_t slew_cue_ticks_left;

    /* Statistics */
    uint32_t threats_detected;
    uint32_t intercepts_fired;
    uint32_t soft_kill_smokes;
    uint32_t spoof_rejections;        /**< Rejected single-frame / teleporting EW decoys */
    uint32_t last_reaction_ms;
    bool blast_inhibit_active;
} altay_akkor_aps_t;

altay_status_t altay_aps_init(altay_akkor_aps_t *aps);
void altay_aps_reload(altay_akkor_aps_t *aps);

/**
 * @brief Step AKKOR APS at 1000 Hz (1 ms tick) with radar detections and safety interlocks.
 */
altay_status_t altay_aps_step(
    altay_akkor_aps_t *aps,
    uint32_t tick_ms,
    const altay_aps_radar_det_t *dets,
    uint8_t det_count,
    float turret_inertial_az_rad,
    const altay_hal_interlocks_t *interlocks,
    const altay_hal_ops_t *hal);

#ifdef __cplusplus
}
#endif

#endif /* ALTAY_AKKOR_APS_H */
