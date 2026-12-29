/* =========================================================================
 * include/cs_dem_presets.h
 * CoreScalar DEM Engine — Appendix A Canonical Industrial DEM Presets
 * Header-Only | Pure C99 | 0 B Heap | 0 B .data/.bss
 * Profiles: HOPPER_POWDER, ROTATING_DRUM, EXCAVATOR_SOIL,
 *           ROVER_REGOLITH, ROBOT_GRIPPER
 * ========================================================================= */
#ifndef CS_DEM_PRESETS_H
#define CS_DEM_PRESETS_H

#include "cs_dem.h"
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum cs_dem_preset {
    CS_DEM_PRESET_HOPPER_POWDER  = 0, /* Battery cathode / pharma hopper & silo flow */
    CS_DEM_PRESET_ROTATING_DRUM  = 1, /* Industrial rotating drum blender / kiln */
    CS_DEM_PRESET_EXCAVATOR_SOIL = 2, /* Heavy-machinery excavation bucket / gravel */
    CS_DEM_PRESET_ROVER_REGOLITH = 3, /* Lunar / planetary rover wheel terramechanics */
    CS_DEM_PRESET_ROBOT_GRIPPER  = 4  /* Parallel gripper / parts-feeder co-simulation */
} cs_dem_preset_t;

/* Recommended co-simulation command staleness timeout (ms) per preset.
 * Returns 0u for static equipment (HOPPER_POWDER). */
static inline uint32_t cs_dem_preset_recommended_max_age_ms(cs_dem_preset_t preset) {
    switch (preset) {
        case CS_DEM_PRESET_HOPPER_POWDER:  return 0u;
        case CS_DEM_PRESET_ROTATING_DRUM:  return 50u;
        case CS_DEM_PRESET_EXCAVATOR_SOIL: return 50u;
        case CS_DEM_PRESET_ROVER_REGOLITH: return 100u;
        case CS_DEM_PRESET_ROBOT_GRIPPER:  return 20u;
        default:                           return 50u;
    }
}

/* Populate cfg_opt, mat_opt, and/or field_opt (each NULL-safe) with
 * Appendix A baseline tuning parameters for the selected industrial preset. */
static inline cs_dem_status_t cs_dem_apply_preset(
    cs_dem_preset_t preset,
    cs_dem_cfg_t *cfg_opt,
    cs_dem_mat_pair_t *mat_opt,
    cs_dem_field_cfg_t *field_opt
) {
    double d_hat = 1.0e-3;

    if ((uint32_t)preset > (uint32_t)CS_DEM_PRESET_ROBOT_GRIPPER) {
        return CS_DEM_ERR_INVALID_ARG;
    }

    switch (preset) {
        case CS_DEM_PRESET_HOPPER_POWDER:  d_hat = 5.0e-4; break;
        case CS_DEM_PRESET_ROTATING_DRUM:  d_hat = 1.0e-3; break;
        case CS_DEM_PRESET_EXCAVATOR_SOIL: d_hat = 3.0e-3; break;
        case CS_DEM_PRESET_ROVER_REGOLITH: d_hat = 1.5e-3; break;
        case CS_DEM_PRESET_ROBOT_GRIPPER:  d_hat = 5.0e-4; break;
        default:                           return CS_DEM_ERR_INVALID_ARG;
    }

    if (cfg_opt != NULL) {
        memset(cfg_opt, 0, sizeof(*cfg_opt));
        cfg_opt->abi_version     = CS_DEM_ABI_VERSION;
        cfg_opt->backend         = (uint32_t)CS_DEM_BACKEND_CPU_C99;
        cfg_opt->feature_flags   = CS_DEM_FEAT_DEFAULT;
        cfg_opt->max_bodies      = CS_DEM_DEFAULT_MAX_BODIES;
        cfg_opt->max_boundaries  = CS_DEM_DEFAULT_MAX_BOUNDARIES;
        cfg_opt->max_pairs       = CS_DEM_DEFAULT_MAX_PAIRS;
        cfg_opt->num_threads     = 0u;
        cfg_opt->d_hat_m         = d_hat;
        cfg_opt->d_clamp_m       = 1.0e-9;
        cfg_opt->eps_u_target_m  = 1.0e-4;
        cfg_opt->u_stribeck_m    = 2.0e-3;
        cfg_opt->eta_fp          = 0.80;
        cfg_opt->eta_ccd         = 0.85;
        cfg_opt->cont_sweeps     = 8u;

        if (preset == CS_DEM_PRESET_HOPPER_POWDER) {
            cfg_opt->accuracy_mode   = (uint32_t)CS_DEM_ACCURACY_STRICT;
            cfg_opt->e_crit          = 0.08;
            cfg_opt->margin_frame_m  = 6.0e-3;
            cfg_opt->refract_gamma0  = 0.20;
            cfg_opt->momentum_max    = 0.65;
            cfg_opt->warm_start_gain = 0.40;
            cfg_opt->tol_grad_n      = 1.0e-3;
            cfg_opt->tol_dx_m        = 5.0e-6;
            cfg_opt->max_sweeps      = 120u;
        } else if (preset == CS_DEM_PRESET_ROTATING_DRUM) {
            cfg_opt->accuracy_mode   = (uint32_t)CS_DEM_ACCURACY_FAST;
            cfg_opt->e_crit          = 0.10;
            cfg_opt->margin_frame_m  = 1.5e-2;
            cfg_opt->refract_gamma0  = 0.25;
            cfg_opt->momentum_max    = 0.70;
            cfg_opt->warm_start_gain = 0.35;
            cfg_opt->tol_grad_n      = 5.0e-3;
            cfg_opt->tol_dx_m        = 1.0e-5;
            cfg_opt->max_sweeps      = 100u;
        } else if (preset == CS_DEM_PRESET_EXCAVATOR_SOIL) {
            cfg_opt->accuracy_mode   = (uint32_t)CS_DEM_ACCURACY_FAST;
            cfg_opt->feature_flags  |= CS_DEM_FEAT_COHESION;
            cfg_opt->e_crit          = 0.15;
            cfg_opt->margin_frame_m  = 4.0e-2;
            cfg_opt->refract_gamma0  = 0.30;
            cfg_opt->momentum_max    = 0.60;
            cfg_opt->warm_start_gain = 0.40;
            cfg_opt->tol_grad_n      = 1.0e-2;
            cfg_opt->tol_dx_m        = 1.0e-5;
            cfg_opt->max_sweeps      = 120u;
        } else if (preset == CS_DEM_PRESET_ROVER_REGOLITH) {
            cfg_opt->accuracy_mode   = (uint32_t)CS_DEM_ACCURACY_STRICT;
            cfg_opt->feature_flags  |= CS_DEM_FEAT_COHESION;
            cfg_opt->e_crit          = 0.05;
            cfg_opt->margin_frame_m  = 2.0e-2;
            cfg_opt->refract_gamma0  = 0.25;
            cfg_opt->momentum_max    = 0.60;
            cfg_opt->warm_start_gain = 0.35;
            cfg_opt->tol_grad_n      = 2.0e-3;
            cfg_opt->tol_dx_m        = 5.0e-6;
            cfg_opt->max_sweeps      = 120u;
        } else { /* CS_DEM_PRESET_ROBOT_GRIPPER */
            cfg_opt->accuracy_mode   = (uint32_t)CS_DEM_ACCURACY_STRICT;
            cfg_opt->e_crit          = 0.12;
            cfg_opt->margin_frame_m  = 1.0e-2;
            cfg_opt->refract_gamma0  = 0.20;
            cfg_opt->momentum_max    = 0.55;
            cfg_opt->warm_start_gain = 0.30;
            cfg_opt->tol_grad_n      = 1.0e-3;
            cfg_opt->tol_dx_m        = 5.0e-6;
            cfg_opt->max_sweeps      = 140u;
        }
    }

    if (mat_opt != NULL) {
        memset(mat_opt, 0, sizeof(*mat_opt));
        if (preset == CS_DEM_PRESET_HOPPER_POWDER) {
            mat_opt->mu_static        = 0.45;
            mat_opt->mu_dynamic       = 0.35;
            mat_opt->restitution      = 0.20;
            mat_opt->mu_roll          = 0.12;
            mat_opt->cohesion_e       = 0.0;
            mat_opt->cohesion_range_m = 2.0 * d_hat;
        } else if (preset == CS_DEM_PRESET_ROTATING_DRUM) {
            mat_opt->mu_static        = 0.55;
            mat_opt->mu_dynamic       = 0.45;
            mat_opt->restitution      = 0.25;
            mat_opt->mu_roll          = 0.15;
            mat_opt->cohesion_e       = 0.0;
            mat_opt->cohesion_range_m = 2.0 * d_hat;
        } else if (preset == CS_DEM_PRESET_EXCAVATOR_SOIL) {
            mat_opt->mu_static        = 0.70;
            mat_opt->mu_dynamic       = 0.55;
            mat_opt->restitution      = 0.10;
            mat_opt->mu_roll          = 0.30;
            mat_opt->cohesion_e       = 4.0;
            mat_opt->cohesion_range_m = 2.5 * d_hat;
        } else if (preset == CS_DEM_PRESET_ROVER_REGOLITH) {
            mat_opt->mu_static        = 0.75;
            mat_opt->mu_dynamic       = 0.60;
            mat_opt->restitution      = 0.10;
            mat_opt->mu_roll          = 0.40;
            mat_opt->cohesion_e       = 2.5;
            mat_opt->cohesion_range_m = 2.0 * d_hat;
        } else { /* CS_DEM_PRESET_ROBOT_GRIPPER */
            mat_opt->mu_static        = 0.80;
            mat_opt->mu_dynamic       = 0.65;
            mat_opt->restitution      = 0.15;
            mat_opt->mu_roll          = 0.15;
            mat_opt->cohesion_e       = 0.0;
            mat_opt->cohesion_range_m = d_hat;
        }
    }

    if (field_opt != NULL) {
        memset(field_opt, 0, sizeof(*field_opt));
        field_opt->gravity_w[0]   = 0.0;
        field_opt->gravity_w[1]   = 0.0;
        field_opt->gravity_w[2]   = (preset == CS_DEM_PRESET_ROVER_REGOLITH)
                                    ? -1.622 : -9.80665;
        field_opt->lambda_bar     = 1.0;
        field_opt->principal_u[2] = 1.0;
    }

    return CS_DEM_OK;
}

#ifdef __cplusplus
}
#endif
#endif /* CS_DEM_PRESETS_H */
