#ifndef CS_6DOF_H
#define CS_6DOF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) || defined(__CYGWIN__)
  #ifdef CS6DOF_BUILDING_DLL
    #define CS6DOF_API __declspec(dllexport)
  #else
    #define CS6DOF_API __declspec(dllimport)
  #endif
#else
  #if defined(__GNUC__) && __GNUC__ >= 4
    #define CS6DOF_API __attribute__((visibility("default")))
  #else
    #define CS6DOF_API
  #endif
#endif

#define CS6DOF_ABI_VERSION 1u

/* Solver accuracy/throughput presets */
typedef enum cs6dof_preset {
    CS6DOF_PRESET_DEFAULT = 0,
    CS6DOF_PRESET_FAST    = 1,
    CS6DOF_PRESET_STRICT  = 2
} cs6dof_preset_t;

/* Preset capability bitmask flags */
#define CS6DOF_CAP_FAST   (1u << 0)
#define CS6DOF_CAP_STRICT (1u << 1)

/* Status and error codes */
typedef enum cs6dof_status {
    CS6DOF_OK                     =   0,
    CS6DOF_ERR_INVALID_ARG        =  -1,
    CS6DOF_ERR_OOM                =  -2,
    CS6DOF_ERR_EXPIRED            = -10,
    CS6DOF_ERR_FRAME_LIMIT        = -11,
    CS6DOF_ERR_BODY_LIMIT         = -12,
    CS6DOF_ERR_LICENSE_INVALID    = -13,
    CS6DOF_ERR_CLOCK_TAMPER       = -14,
    CS6DOF_ERR_PRESET_UNAVAILABLE = -15
} cs6dof_status_t;

/* Per-frame solver telemetry */
typedef struct cs6dof_step_stats {
    int32_t total_passes;
    int32_t cap_hits;
    int32_t bp_rebuilds;
    int32_t reserved;
    double  worst_dq;
    double  worst_grad;
} cs6dof_step_stats_t;

/* Engine build & evaluation status metadata */
typedef struct cs6dof_engine_info {
    uint32_t abi_version;
    uint32_t is_eval_build;
    uint32_t supported_presets_mask;
    uint32_t default_preset;
    uint64_t serial_u64;
    int64_t  expires_utc;
    uint64_t max_frames;
    uint64_t used_frames;
    uint32_t max_bodies;
    uint32_t license_valid;
} cs6dof_engine_info_t;

/* Opaque solver context (owns persistent zero-allocation workspace buffers) */
typedef struct cs6dof_ctx cs6dof_ctx_t;

/* Returns static version identifier string (e.g., "CoreScalar-6DOF v3.6.3") */
CS6DOF_API const char* cs6dof_version_string(void);

/* Creates a solver context for the requested preset (returns NULL on failure) */
CS6DOF_API cs6dof_ctx_t* cs6dof_create(int32_t preset);

/* Releases all memory owned by a solver context */
CS6DOF_API void cs6dof_destroy(cs6dof_ctx_t* ctx);

/* Queries engine capabilities and (if evaluation build) active license/usage limits */
CS6DOF_API int32_t cs6dof_get_info(const cs6dof_ctx_t* ctx, cs6dof_engine_info_t* out_info);

/*
 * Advances a polydisperse 6-DOF sphere system by one frame (dt_frame split into substeps).
 * Arrays x, v, omega, f_ext have row-major layout [n_bodies * 3].
 * Arrays radii, masses, c_lin, c_ang have length [n_bodies].
 * x_substeps_out is optional (NULL to disable recording; otherwise [substeps * n_bodies * 3]).
 * out_stats is optional (NULL to ignore telemetry).
 */
CS6DOF_API int32_t cs6dof_step_frame(
    cs6dof_ctx_t*        ctx,
    int32_t              n_bodies,
    double*              x,
    double*              v,
    double*              omega,
    const double*        f_ext,
    double               box_w_x,
    double               box_w_y,
    const double*        radii,
    const double*        masses,
    double               mu,
    const double*        c_lin,
    const double*        c_ang,
    double               dt_frame,
    int32_t              substeps,
    double               margin_dist,
    int32_t              max_passes,
    double*              x_substeps_out,
    cs6dof_step_stats_t* out_stats
);

/*
 * Convenience entry point for uniform (monodisperse) sphere scenes.
 * Reuses internal persistent property buffers with zero per-frame allocation.
 */
CS6DOF_API int32_t cs6dof_step_frame_uniform(
    cs6dof_ctx_t*        ctx,
    int32_t              n_bodies,
    double*              x,
    double*              v,
    double*              omega,
    const double*        f_ext,
    double               box_w_x,
    double               box_w_y,
    double               radius,
    double               mass,
    double               mu,
    double               c_lin,
    double               c_ang,
    double               dt_frame,
    int32_t              substeps,
    double               margin_dist,
    int32_t              max_passes,
    double*              x_substeps_out,
    cs6dof_step_stats_t* out_stats
);

#ifdef __cplusplus
}
#endif

#endif /* CS_6DOF_H */
