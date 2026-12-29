/* =========================================================================
 * include/cs_dem.h
 * CoreScalar DEM Engine — Non-Penetrating 6-DOF Granular & Tool Interaction SDK
 * Pure C99 | 0 B Runtime Heap | 0 B .data/.bss | 64-Byte Aligned Static Arena
 * Cross-Engine Collision-Free Prefix: CS_DEM_* / cs_dem_*
 * ========================================================================= */
#ifndef CS_DEM_H
#define CS_DEM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. ABI Version, Alignment, Tier Defaults & Symbol Visibility              */
/* ========================================================================= */
#define CS_DEM_ABI_MAJOR            1u
#define CS_DEM_ABI_MINOR            0u
#define CS_DEM_ABI_PATCH            0u
#define CS_DEM_ABI_VERSION \
    (((uint32_t)CS_DEM_ABI_MAJOR << 16) | \
     ((uint32_t)CS_DEM_ABI_MINOR << 8)  | \
     (uint32_t)CS_DEM_ABI_PATCH)

#define CS_DEM_WORKSPACE_ALIGN      64u
#define CS_DEM_CTX_MAGIC            0x4353444Du /* "CSDM" */

#define CS_DEM_MAX_CLUMP_SPHERES    8u
#define CS_DEM_MAX_MATERIALS        16u
#define CS_DEM_MAX_VORTICES         16u

#if defined(CS_DEM_BUILD_LITE)
    #define CS_DEM_DEFAULT_MAX_BODIES       512u
    #define CS_DEM_DEFAULT_MAX_BOUNDARIES   32u
    #define CS_DEM_DEFAULT_MAX_PAIRS        16384u
#else
    #define CS_DEM_DEFAULT_MAX_BODIES       8192u
    #define CS_DEM_DEFAULT_MAX_BOUNDARIES   128u
    #define CS_DEM_DEFAULT_MAX_PAIRS        262144u
#endif

#if defined(_WIN32) || defined(__CYGWIN__)
    #if defined(CS_DEM_BUILD_DLL)
        #define CS_DEM_API __declspec(dllexport)
    #elif defined(CS_DEM_USE_DLL)
        #define CS_DEM_API __declspec(dllimport)
    #else
        #define CS_DEM_API
    #endif
#elif defined(__GNUC__) || defined(__clang__)
    #if defined(CS_DEM_BUILD_SHARED)
        #define CS_DEM_API __attribute__((visibility("default")))
    #else
        #define CS_DEM_API
    #endif
#else
    #define CS_DEM_API
#endif

/* ========================================================================= */
/* 2. Unified CoreScalar Status Codes & Binary-Identical License Blob        */
/* ========================================================================= */
typedef enum cs_dem_status {
    CS_DEM_OK                      = 0,
    CS_DEM_ERR_NULL_PTR            = -1,
    CS_DEM_ERR_INVALID_ARG         = -2,
    CS_DEM_ERR_ALIGN               = -3,
    CS_DEM_ERR_WORKSPACE_SMALL     = -4,
    CS_DEM_ERR_NOT_INITIALIZED     = -5,
    CS_DEM_ERR_CAPACITY            = -6,   /* max_bodies / max_boundaries / max_pairs exceeded */
    CS_DEM_ERR_UNCONVERGED         = -7,   /* sweep CAP hit with residual above strict limit */
    CS_DEM_ERR_NUMERICAL           = -8,   /* NaN/Inf or invalid positive-definite inertia */
    CS_DEM_ERR_BACKEND_UNAVAILABLE = -9,   /* requested MT/CUDA backend not compiled/present */
    CS_DEM_ERR_LICENSE_INVALID     = -100,
    CS_DEM_ERR_LICENSE_EXPIRED     = -101
} cs_dem_status_t;

/* Binary-layout identical across all 7 CoreScalar engines (NULL-safe) */
typedef struct cs_dem_license_blob {
    const uint8_t *data;
    size_t         size;
    uint64_t       device_id;
} cs_dem_license_blob_t;

typedef struct cs_dem_ctx cs_dem_ctx_t; /* Opaque handle inside caller static arena */

/* ========================================================================= */
/* 3. Backend, Accuracy Presets & Feature Flags                              */
/* ========================================================================= */
typedef enum cs_dem_backend {
    CS_DEM_BACKEND_CPU_C99 = 0, /* Tier 1: Deterministic pure C99 FP64, 0-Heap */
    CS_DEM_BACKEND_CPU_MT  = 1, /* Tier 2A: Vertex-colored multi-threaded CPU FP64 */
    CS_DEM_BACKEND_CUDA    = 2  /* Tier 2B: IEEE-754 hardened FP32 CUDA + FP64 audit */
} cs_dem_backend_t;

typedef enum cs_dem_accuracy_mode {
    CS_DEM_ACCURACY_FAST   = 0, /* tol_dx = 10 um (real-time simulators / OEM) */
    CS_DEM_ACCURACY_STRICT = 1  /* tol_dx = 5 um  (CAE / high-precision DEM) */
} cs_dem_accuracy_mode_t;

#define CS_DEM_FEAT_2LEVEL_HASH      (1u << 0)  /* Polydisperse spatial hash */
#define CS_DEM_FEAT_HEAVY_TO_LIGHT   (1u << 1)  /* Mass-ordered contact sweeps */
#define CS_DEM_FEAT_SPECTRAL_MOM     (1u << 2)  /* Adaptive momentum acceleration */
#define CS_DEM_FEAT_WARM_START       (1u << 3)  /* Inter-substep warm-start */
#define CS_DEM_FEAT_SMW_PINCH        (1u << 4)  /* High-mass-ratio micro-step stabilizer */
#define CS_DEM_FEAT_UNIAXIAL_GUARD   (1u << 5)  /* Distance-varying non-penetration guard */
#define CS_DEM_FEAT_DYNAMIC_CAP      (1u << 6)  /* Open-system damping envelope */
#define CS_DEM_FEAT_ROLLING_RESIST   (1u << 7)  /* Rolling resistance torque */
#define CS_DEM_FEAT_COHESION         (1u << 8)  /* Smooth cohesive pull-off */
#define CS_DEM_FEAT_FLUID_DRAG       (1u << 9)  /* Anisotropic fluid drag & vortex field (opt-in) */
#define CS_DEM_FEAT_FP64_AUDIT       (1u << 10) /* Post-step FP64 clearance audit flag */
#define CS_DEM_FEAT_DEFAULT          (0x00FFu)  /* Core DEM features ON; cohesion/fluid opt-in */

/* ========================================================================= */
/* 4. Shapes (Sphere, Capsule, Multi-Sphere Clump) & Material Pair Table     */
/* ========================================================================= */
typedef enum cs_dem_shape_type {
    CS_DEM_SHAPE_SPHERE  = 0, /* Fast-path compact Cholesky */
    CS_DEM_SHAPE_CAPSULE = 1, /* compact Cholesky (half_len_z + radius) */
    CS_DEM_SHAPE_CLUMP   = 2  /* compact Cholesky (2..8 rigidly bonded spheres) */
} cs_dem_shape_type_t;

typedef struct cs_dem_body_desc {
    uint32_t shape_type;          /* cs_dem_shape_type_t */
    uint32_t material_id;         /* Index in [0, CS_DEM_MAX_MATERIALS - 1] */
    uint32_t num_sub_spheres;     /* 1 for sphere/capsule; 2..8 for clump */
    uint32_t flags;               /* Reserved (bit 0: 1 = frozen/static body) */

    double   mass_kg;             /* m_i (> 0) */
    double   inertia_body[3];     /* Principal inertia J_1, J_2, J_3 [kg*m^2] (> 0) */
    double   radius_m;            /* Sphere/capsule radius [m] (bounding r for clump if 0) */
    double   half_len_m;          /* Capsule half-length along body +z [m] */
    double   c_lin;               /* Linear viscous damping [N*s/m] */
    double   c_ang;               /* Angular viscous damping [N*m*s/rad] */

    double   sub_offset_b[CS_DEM_MAX_CLUMP_SPHERES][3];
    double   sub_radius_m[CS_DEM_MAX_CLUMP_SPHERES];
} cs_dem_body_desc_t;

typedef struct cs_dem_mat_pair {
    double mu_static;             /* Static Coulomb friction mu_s (>= mu_dynamic >= 0) */
    double mu_dynamic;            /* Dynamic Coulomb friction mu_d (>= 0) */
    double restitution;           /* Normal restitution e_n in [0, 1] */
    double mu_roll;               /* Rolling resistance coefficient mu_r (>= 0) */
    double cohesion_e;            /* Cohesive pull-off strength c_coh [m/s^2] (>= 0) */
    double cohesion_range_m;      /* Capillary rupture gap d_coh [m] (>= d_hat) */
} cs_dem_mat_pair_t;

/* ========================================================================= */
/* 5. Generalized Static / Moving Kinematic Boundaries & 6-Axis Wrench       */
/* ========================================================================= */
typedef enum cs_dem_bdry_type {
    CS_DEM_BDRY_PLANE    = 0, /* Infinite or finite rectangular plane (hopper/chute) */
    CS_DEM_BDRY_CYLINDER = 1, /* Hollow/solid cylinder or conical frustum (drum/funnel) */
    CS_DEM_BDRY_CAPSULE  = 2, /* Moving bar / paddle / bucket tooth / gripper finger */
    CS_DEM_BDRY_OBB      = 3  /* Oriented bounding box (bucket plate / jaw / belt) */
} cs_dem_bdry_type_t;

typedef struct cs_dem_boundary {
    uint32_t bdry_type;           /* cs_dem_bdry_type_t */
    uint32_t material_id;         /* Index in [0, CS_DEM_MAX_MATERIALS - 1] */
    uint32_t inward_flag;         /* Cylinder/frustum: 1 = interior cavity, 0 = exterior */
    uint32_t valid;               /* 1 = active; 0 = disabled / fail-safe zero velocity */

    double   pos[3];              /* World pivot position p_b [m] */
    double   quat[4];             /* Scalar-first Hamilton [w, x, y, z] (Body -> World) */
    double   vel[3];              /* Prescribed linear velocity v_b [m/s] */
    double   omega[3];            /* Prescribed angular velocity omega_b [rad/s] */

    /* Type-dependent geometry extents [m]:
     *   PLANE   : {W_u, W_v, 0.0} (0.0 => infinite along that axis)
     *   CYLINDER: {R_bot, R_top, H_b} (half-height along local +z)
     *   CAPSULE : {radius_m, half_len_z_m, 0.0}
     *   OBB     : {h_x, h_y, h_z} (local half-extents) */
    double   extents[3];
    uint32_t age_ms;              /* Relative age of external co-sim command (0 = fresh) */
    uint32_t max_age_ms;          /* >0: zero vel/omega if age_ms > max_age_ms (Fail-Safe) */
} cs_dem_boundary_t;

typedef struct cs_dem_bdry_wrench {
    double   force_w[3];          /* Net reaction force on boundary in world frame [N] */
    double   torque_w[3];         /* Net reaction torque about boundary pivot p_b [N*m] */
    double   min_clearance_m;     /* Minimum body-boundary gap during frame [m] */
    uint32_t active_contacts;     /* Count of active barrier contacts on last substep */
    uint32_t clamped_contacts;    /* Count of CCD clamps against this boundary */
} cs_dem_bdry_wrench_t;

/* ========================================================================= */
/* 6. Anisotropic Interstitial Drag & Vortex Field Configuration             */
/* ========================================================================= */
typedef struct cs_dem_vortex {
    double center[3];             /* Vortex center x_m [m] */
    double j_vec[3];              /* Spin angular momentum vector j_m */
    double core_r_m;              /* Core regularization radius rho_m (> 0) [m] */
    double vortex_spin_r_m;       /* Vortex angular-radius parameter (>= 0) [m] */
} cs_dem_vortex_t;

typedef struct cs_dem_field_cfg {
    double   gravity_w[3];        /* World gravity [m/s^2] (default {0, 0, -9.80665}) */
    double   bg_flow_mps[3];      /* Uniform ambient flow v_bg [m/s] */
    double   fluid_drag_gain;     /* Linear drag coeff C_D (0 disables fluid coupling) */
    double   vorticity_spin_gain; /* Rotational vorticity coupling C_Omega */
    double   lambda_bar;          /* CoreScalar mean anisotropic drag impedance (> 0) */
    double   delta_lambda;        /* CoreScalar anisotropy amplitude Delta_lambda */
    double   principal_u[3];      /* Unit principal drag director p_hat */
    double   asym_cross_vec[3];   /* Non-conservative skew-symmetric vector a_asym */
    uint32_t num_vortices;        /* <= CS_DEM_MAX_VORTICES */
    uint32_t reserved;
    cs_dem_vortex_t vortices[CS_DEM_MAX_VORTICES];
} cs_dem_field_cfg_t;

/* ========================================================================= */
/* 7. Engine Configuration, SoA State View, Step Stats & Diagnostics         */
/* ========================================================================= */
typedef struct cs_dem_cfg {
    uint32_t abi_version;         /* Must match CS_DEM_ABI_VERSION (or 0 for default) */
    uint32_t backend;             /* cs_dem_backend_t */
    uint32_t accuracy_mode;       /* cs_dem_accuracy_mode_t */
    uint32_t feature_flags;       /* CS_DEM_FEAT_* bitmask */

    uint32_t max_bodies;          /* Static arena upper bound N_max */
    uint32_t max_boundaries;      /* Static arena upper bound B_max */
    uint32_t max_pairs;           /* Static broadphase edge capacity E_max */
    uint32_t num_threads;         /* MT backend only (0 = auto; ignored on CPU_C99) */

    double   d_hat_m;             /* Barrier activation distance [m] */
    double   e_crit;              /* Unit-mass barrier energy coefficient [J/kg] */
    double   d_clamp_m;           /* Gap denominator safety floor [m] */
    double   eps_u_target_m;      /* Friction smoothing displacement scale [m] */
    double   u_stribeck_m;        /* Static-to-dynamic friction transition scale [m] */

    double   margin_frame_m;      /* Frame broadphase skin margin [m] */
    double   eta_fp;              /* Fast-path CCD step ratio */
    double   eta_ccd;             /* Analytical CCD safety factor */
    double   refract_gamma0;      /* Non-penetration guard amplitude parameter */
    double   momentum_max;        /* Maximum adaptive momentum factor */
    double   warm_start_gain;     /* Inter-substep warm-start gain */
    double   tol_grad_n;          /* Force/torque residual convergence tol [N] */
    double   tol_dx_m;            /* 6-DOF displacement convergence tol [m] */
    uint32_t cont_sweeps;         /* Friction continuation sweeps per substep */
    uint32_t max_sweeps;          /* Hard per-substep sweep cap */
} cs_dem_cfg_t;

typedef struct cs_dem_state_view {
    double       *pos;            /* [3 * num_bodies] world positions [m] */
    double       *quat;           /* [4 * num_bodies] scalar-first [w,x,y,z] */
    double       *vel;            /* [3 * num_bodies] world linear velocities [m/s] */
    double       *omega;          /* [3 * num_bodies] world angular velocities [rad/s] */
    const double *f_ext_opt;      /* [3 * num_bodies] extra external forces [N] or NULL */
    const double *t_ext_opt;      /* [3 * num_bodies] extra external torques [N*m] or NULL */
} cs_dem_state_view_t;

typedef struct cs_dem_step_stats {
    uint32_t total_sweeps;
    uint32_t cap_hits;
    uint32_t bp_rebuilds;
    uint32_t sub_csr_rebuilds;
    uint32_t fast_path_hits;
    uint32_t ccd_clamps;
    uint32_t smw_pinch_fixes;
    uint32_t active_pairs;
    double   worst_dq_m;
    double   worst_grad_n;
    double   min_clearance_m;     /* Strictly >= 0.0 (0.0000 mm non-penetration audit) */
    double   kinetic_energy_j;
} cs_dem_step_stats_t;

typedef struct cs_dem_diag {
    size_t   workspace_bytes_used;
    uint64_t heap_alloc_bytes;    /* Structurally guaranteed 0 on CPU_C99 */
    uint64_t total_frames;
    uint64_t total_substeps;
    uint32_t active_backend;
    uint32_t num_bodies_loaded;
    uint32_t num_boundaries_loaded;
    uint32_t two_level_hash_active;
    double   mass_ratio;
    double   radius_ratio;
} cs_dem_diag_t;

typedef char cs_dem_assert_mat_pair_48[(sizeof(cs_dem_mat_pair_t) == 48u) ? 1 : -1];
typedef char cs_dem_assert_wrench_64[(sizeof(cs_dem_bdry_wrench_t) == 64u) ? 1 : -1];
typedef char cs_dem_assert_vortex_64[(sizeof(cs_dem_vortex_t) == 64u) ? 1 : -1];

/* ========================================================================= */
/* 8. Public C99 ABI — 15 Exported Symbols (Hidden-Visibility Whitelist)     */
/* ========================================================================= */
CS_DEM_API uint32_t cs_dem_get_abi_version(void);
CS_DEM_API cs_dem_status_t cs_dem_default_config(
    cs_dem_accuracy_mode_t accuracy_mode,
    cs_dem_cfg_t *out_cfg
);
CS_DEM_API void cs_dem_default_field(cs_dem_field_cfg_t *out_field);
CS_DEM_API void cs_dem_default_mat_pair(cs_dem_mat_pair_t *out_pair);
CS_DEM_API size_t cs_dem_workspace_size(const cs_dem_cfg_t *cfg);
CS_DEM_API cs_dem_status_t cs_dem_init(
    void *workspace_mem,
    size_t workspace_bytes,
    const cs_dem_cfg_t *cfg,
    const cs_dem_license_blob_t *license_opt,
    cs_dem_ctx_t **out_ctx
);
CS_DEM_API cs_dem_status_t cs_dem_reset(cs_dem_ctx_t *ctx);
CS_DEM_API cs_dem_status_t cs_dem_set_bodies(
    cs_dem_ctx_t *ctx,
    const cs_dem_body_desc_t *bodies,
    uint32_t num_bodies
);
CS_DEM_API cs_dem_status_t cs_dem_set_material_pair(
    cs_dem_ctx_t *ctx,
    uint32_t mat_a,
    uint32_t mat_b,
    const cs_dem_mat_pair_t *pair_law
);
CS_DEM_API cs_dem_status_t cs_dem_set_field(
    cs_dem_ctx_t *ctx,
    const cs_dem_field_cfg_t *field
);
CS_DEM_API cs_dem_status_t cs_dem_set_boundaries(
    cs_dem_ctx_t *ctx,
    const cs_dem_boundary_t *boundaries,
    uint32_t num_boundaries
);
CS_DEM_API cs_dem_status_t cs_dem_step_frame(
    cs_dem_ctx_t *ctx,
    cs_dem_state_view_t *state,
    double dt_frame_s,
    uint32_t substeps,
    cs_dem_bdry_wrench_t *out_wrenches_opt,
    cs_dem_step_stats_t *out_stats_opt
);
CS_DEM_API cs_dem_status_t cs_dem_audit_clearance(
    const cs_dem_ctx_t *ctx,
    const cs_dem_state_view_t *state,
    double *out_min_body_gap_m,
    double *out_min_bdry_gap_m
);
CS_DEM_API cs_dem_status_t cs_dem_get_diagnostics(
    const cs_dem_ctx_t *ctx,
    cs_dem_diag_t *out_diag
);
CS_DEM_API const char *cs_dem_status_string(cs_dem_status_t status);

#ifdef __cplusplus
}
#endif
#endif /* CS_DEM_H */
